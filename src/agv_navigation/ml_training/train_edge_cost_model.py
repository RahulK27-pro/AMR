#!/usr/bin/env python3
"""Train, benchmark, select, and export Model 2 (Congestion-Aware Edge Traversal Cost).

Benchmarks 4 distinct model families using 5-fold GroupKFold (grouped by run /
spatial tile) AND Leave-One-Map-Out (LOMO) generalization:
  1. RidgeRegressor (linear baseline)
  2. CompactMLP (PyTorch 12 -> 32 -> 16 -> 1 with LayerNorm + ReLU + Softplus)
  3. RandomForestRegressor (sklearn, packed into pure-NumPy tree_ensemble)
  4. GradientBoostingRegressor (sklearn n_estimators=80, max_depth=3, packed into gbdt_ensemble)

Evaluates RMSE, MAE, R2, Spearman rho, Top-20% congested recall, and pure-NumPy
inference latency (ms per 1,000 edges). Selects the best pure-NumPy-exportable
model, verifies numerical parity (< 1e-4) and monotonicity/routing sanity checks,
and writes:
  - ``src/agv_navigation/models/edge_cost_model.npz``
  - ``src/agv_navigation/models/edge_cost_metrics.json``
(Never touches ``model_metadata.json``.)
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import tempfile
import time
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
from scipy.stats import spearmanr
from sklearn.ensemble import GradientBoostingRegressor, RandomForestRegressor
from sklearn.linear_model import Ridge
from sklearn.metrics import mean_absolute_error, mean_squared_error, r2_score
from sklearn.model_selection import GroupKFold
import torch
import torch.nn as nn
import torch.nn.functional as F
from torch.utils.data import DataLoader, TensorDataset

# Allow standalone CLI execution without ROS 2 PYTHONPATH setup
_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
_PKG_PARENT = os.path.abspath(os.path.join(_THIS_DIR, ".."))
if _PKG_PARENT not in sys.path:
    sys.path.insert(0, _PKG_PARENT)

from agv_navigation.ml_perception.edge_cost_runtime import (
    EDGE_FEATURE_NAMES,
    EdgeCostRuntime,
    MAX_MULTIPLIER,
    MIN_MULTIPLIER,
)

DEFAULT_WS_ROOT = os.path.abspath(os.path.join(_THIS_DIR, "..", "..", ".."))


class CompactEdgeMLP(nn.Module):
    """12 -> 32 -> 16 -> 1 regressor with LayerNorm + ReLU + (1.0 + Softplus)."""

    def __init__(self, in_dim: int = 12):
        super().__init__()
        self.fc1 = nn.Linear(in_dim, 32)
        self.ln1 = nn.LayerNorm(32)
        self.fc2 = nn.Linear(32, 16)
        self.ln2 = nn.LayerNorm(16)
        self.fc3 = nn.Linear(16, 1)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        h1 = torch.relu(self.ln1(self.fc1(x)))
        h2 = torch.relu(self.ln2(self.fc2(h1)))
        raw = self.fc3(h2).squeeze(-1)
        return 1.0 + F.softplus(raw)


def _fit_predict_ridge(
    X_tr: np.ndarray,
    y_tr: np.ndarray,
    X_va: np.ndarray,
    alpha: float = 5.0,
) -> Tuple[np.ndarray, Dict[str, Any]]:
    mean = np.mean(X_tr, axis=0).astype(np.float32)
    std = np.maximum(np.std(X_tr, axis=0), 1e-4).astype(np.float32)
    X_tr_n = (X_tr - mean) / std
    X_va_n = (X_va - mean) / std

    model = Ridge(alpha=alpha, random_state=42)
    model.fit(X_tr_n, y_tr)
    pred = np.clip(model.predict(X_va_n), MIN_MULTIPLIER, MAX_MULTIPLIER).astype(np.float32)
    payload = {
        "model_type": np.array("ridge"),
        "mean": mean,
        "std": std,
        "coef": model.coef_.astype(np.float32),
        "intercept": np.float32(model.intercept_),
        "_sk_model": model,
    }
    return pred, payload


def _fit_predict_mlp(
    X_tr: np.ndarray,
    y_tr: np.ndarray,
    X_va: np.ndarray,
    epochs: int = 60,
    seed: int = 42,
) -> Tuple[np.ndarray, Dict[str, Any]]:
    torch.manual_seed(seed)
    np.random.seed(seed)
    mean = np.mean(X_tr, axis=0).astype(np.float32)
    std = np.maximum(np.std(X_tr, axis=0), 1e-4).astype(np.float32)
    X_tr_n = ((X_tr - mean) / std).astype(np.float32)
    X_va_n = ((X_va - mean) / std).astype(np.float32)

    n_tr = len(X_tr_n)
    perm = np.random.default_rng(seed).permutation(n_tr)
    n_es = max(16, int(0.15 * n_tr))
    es_idx, tr_idx = perm[:n_es], perm[n_es:]
    if len(tr_idx) == 0:
        tr_idx, es_idx = perm, perm

    model = CompactEdgeMLP(in_dim=X_tr.shape[1])
    opt = torch.optim.AdamW(model.parameters(), lr=3e-3, weight_decay=3e-4)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=epochs)
    loss_fn = nn.HuberLoss(delta=0.25)

    ds = TensorDataset(
        torch.from_numpy(X_tr_n[tr_idx]),
        torch.from_numpy(y_tr[tr_idx].astype(np.float32)),
    )
    dl = DataLoader(ds, batch_size=128, shuffle=True)
    x_es_t = torch.from_numpy(X_tr_n[es_idx])
    y_es_t = torch.from_numpy(y_tr[es_idx].astype(np.float32))

    best_loss = float("inf")
    best_state = {k: v.detach().cpu().numpy().copy() for k, v in model.state_dict().items()}

    for _ in range(epochs):
        model.train()
        for bx, by in dl:
            bx_aug = bx + 0.01 * torch.randn_like(bx)
            opt.zero_grad()
            out = model(bx_aug)
            loss = loss_fn(out, by)
            loss.backward()
            opt.step()
        sched.step()

        model.eval()
        with torch.no_grad():
            va_out = model(x_es_t)
            va_loss = float(loss_fn(va_out, y_es_t).item())
        if va_loss < best_loss:
            best_loss = va_loss
            best_state = {k: v.detach().cpu().numpy().copy() for k, v in model.state_dict().items()}

    model.load_state_dict({k: torch.from_numpy(v) for k, v in best_state.items()})
    model.eval()
    with torch.no_grad():
        raw_pred = model(torch.from_numpy(X_va_n)).numpy()
    pred = np.clip(raw_pred, MIN_MULTIPLIER, MAX_MULTIPLIER).astype(np.float32)

    payload = {
        "model_type": np.array("mlp"),
        "out_mode": np.array("softplus1"),
        "mean": mean,
        "std": std,
        "fc1_w": best_state["fc1.weight"].astype(np.float32),
        "fc1_b": best_state["fc1.bias"].astype(np.float32),
        "ln1_w": best_state["ln1.weight"].astype(np.float32),
        "ln1_b": best_state["ln1.bias"].astype(np.float32),
        "fc2_w": best_state["fc2.weight"].astype(np.float32),
        "fc2_b": best_state["fc2.bias"].astype(np.float32),
        "ln2_w": best_state["ln2.weight"].astype(np.float32),
        "ln2_b": best_state["ln2.bias"].astype(np.float32),
        "fc3_w": best_state["fc3.weight"].astype(np.float32),
        "fc3_b": best_state["fc3.bias"].astype(np.float32),
        "_torch_model": model,
    }
    return pred, payload


def _pack_sklearn_trees(estimators: List[Any]) -> Dict[str, np.ndarray]:
    """Pack a list of sklearn DecisionTreeRegressor estimators into flat NumPy arrays."""
    n_trees = len(estimators)
    max_nodes = max(est.tree_.node_count for est in estimators)

    tree_features = np.full((n_trees, max_nodes), -2, dtype=np.int32)
    tree_thresholds = np.zeros((n_trees, max_nodes), dtype=np.float32)
    tree_left = np.zeros((n_trees, max_nodes), dtype=np.int32)
    tree_right = np.zeros((n_trees, max_nodes), dtype=np.int32)
    tree_values = np.zeros((n_trees, max_nodes), dtype=np.float32)

    for idx, est in enumerate(estimators):
        tr = est.tree_
        n_c = tr.node_count
        tree_features[idx, :n_c] = tr.feature.astype(np.int32)
        tree_thresholds[idx, :n_c] = tr.threshold.astype(np.float32)
        tree_left[idx, :n_c] = tr.children_left.astype(np.int32)
        tree_right[idx, :n_c] = tr.children_right.astype(np.int32)
        tree_values[idx, :n_c] = tr.value[:, 0, 0].astype(np.float32)

    return {
        "n_trees": np.int32(n_trees),
        "max_nodes": np.int32(max_nodes),
        "tree_features": tree_features,
        "tree_thresholds": tree_thresholds,
        "tree_left": tree_left,
        "tree_right": tree_right,
        "tree_values": tree_values,
    }


def _fit_predict_rf(
    X_tr: np.ndarray,
    y_tr: np.ndarray,
    X_va: np.ndarray,
) -> Tuple[np.ndarray, Dict[str, Any]]:
    mean = np.mean(X_tr, axis=0).astype(np.float32)
    std = np.maximum(np.std(X_tr, axis=0), 1e-4).astype(np.float32)
    X_tr_n = ((X_tr - mean) / std).astype(np.float32)
    X_va_n = ((X_va - mean) / std).astype(np.float32)

    rf = RandomForestRegressor(
        n_estimators=80,
        max_depth=8,
        min_samples_leaf=4,
        n_jobs=-1,
        random_state=42,
    )
    rf.fit(X_tr_n, y_tr)
    pred = np.clip(rf.predict(X_va_n), MIN_MULTIPLIER, MAX_MULTIPLIER).astype(np.float32)
    packed = _pack_sklearn_trees(list(rf.estimators_))
    payload = {
        "model_type": np.array("tree_ensemble"),
        "mean": mean,
        "std": std,
        **packed,
        "_sk_model": rf,
    }
    return pred, payload


def _fit_predict_gbdt(
    X_tr: np.ndarray,
    y_tr: np.ndarray,
    X_va: np.ndarray,
) -> Tuple[np.ndarray, Dict[str, Any]]:
    mean = np.mean(X_tr, axis=0).astype(np.float32)
    std = np.maximum(np.std(X_tr, axis=0), 1e-4).astype(np.float32)
    X_tr_n = ((X_tr - mean) / std).astype(np.float32)
    X_va_n = ((X_va - mean) / std).astype(np.float32)

    gbr = GradientBoostingRegressor(
        n_estimators=80,
        max_depth=3,
        learning_rate=0.06,
        subsample=0.85,
        min_samples_leaf=4,
        random_state=42,
    )
    gbr.fit(X_tr_n, y_tr)
    pred = np.clip(gbr.predict(X_va_n), MIN_MULTIPLIER, MAX_MULTIPLIER).astype(np.float32)
    init_pred = float(gbr.init_.predict(X_tr_n[:1])[0])
    packed = _pack_sklearn_trees([gbr.estimators_[i, 0] for i in range(len(gbr.estimators_))])
    payload = {
        "model_type": np.array("gbdt_ensemble"),
        "mean": mean,
        "std": std,
        "init_pred": np.float32(init_pred),
        "learning_rate": np.float32(gbr.learning_rate),
        **packed,
        "_sk_model": gbr,
    }
    return pred, payload


def _save_npz_payload(out_path: str, payload: Dict[str, Any]) -> None:
    clean = {k: v for k, v in payload.items() if not k.startswith("_")}
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    np.savez(out_path, **clean)


def _compute_regression_metrics(y_true: np.ndarray, y_pred: np.ndarray) -> Dict[str, float]:
    yt = np.asarray(y_true, dtype=np.float64)
    yp = np.asarray(y_pred, dtype=np.float64)
    rmse = float(np.sqrt(mean_squared_error(yt, yp)))
    mae = float(mean_absolute_error(yt, yp))
    r2 = float(r2_score(yt, yp)) if np.std(yt) > 1e-9 else 0.0

    rho_res = spearmanr(yt, yp)
    rho = float(rho_res.statistic) if hasattr(rho_res, "statistic") else float(rho_res[0])
    if not np.isfinite(rho):
        rho = 0.0

    # Top-20% congested recall (tie-safe cardinality matching)
    p80 = float(np.percentile(yt, 80))
    true_top = yt >= p80
    m = int(np.sum(true_top))
    k20 = max(1, int(round(0.20 * len(yt))))
    if m > int(0.45 * len(yt)):
        # If heavy ties at p80, select strict top-k20 by value/index
        top_idx_true = np.argsort(-yt, kind="stable")[:k20]
        true_top = np.zeros(len(yt), dtype=bool)
        true_top[top_idx_true] = True
        m = k20
    pred_top_idx = np.argsort(-yp, kind="stable")[:m]
    pred_top = np.zeros(len(yt), dtype=bool)
    pred_top[pred_top_idx] = True
    top20_recall = float(np.sum(true_top & pred_top) / max(1, m))

    return {
        "rmse": round(rmse, 5),
        "mae": round(mae, 5),
        "r2": round(r2, 5),
        "spearman_rho": round(rho, 5),
        "top20_congested_recall": round(top20_recall, 5),
    }


def _benchmark_runtime_latency_ms(payload: Dict[str, Any], X_sample_1000: np.ndarray) -> float:
    with tempfile.NamedTemporaryFile(suffix=".npz", delete=False) as tf:
        tmp_path = tf.name
    try:
        _save_npz_payload(tmp_path, payload)
        rt = EdgeCostRuntime(model_path=tmp_path)
        for _ in range(10):
            _ = rt.predict_edge_multipliers(X_sample_1000)
        t0 = time.perf_counter()
        iters = 80
        for _ in range(iters):
            _ = rt.predict_edge_multipliers(X_sample_1000)
        elapsed_ms = ((time.perf_counter() - t0) / iters) * 1000.0
        return round(float(elapsed_ms), 4)
    finally:
        if os.path.exists(tmp_path):
            os.remove(tmp_path)


def _composite_selection_score(metrics: Dict[str, float], y_std: float) -> float:
    """Balanced composite score: GroupKFold accuracy + ranking + LOMO generalization + speed."""
    lomo = metrics.get("lomo", {})
    lomo_rhos = [float(v.get("spearman_rho", 0.0)) for v in lomo.values()] if lomo else [0.0]
    lomo_rho_mean = float(np.mean(lomo_rhos))
    acc_term = 0.30 * max(0.0, metrics["r2"]) + 0.20 * max(0.0, 1.0 - metrics["rmse"] / max(1e-4, y_std))
    rank_term = 0.20 * max(0.0, metrics["spearman_rho"]) + 0.15 * metrics["top20_congested_recall"]
    lomo_term = 0.15 * max(-0.5, lomo_rho_mean)
    speed_pen = 0.02 * max(0.0, metrics["infer_1000_edges_ms"] - 20.0) / 10.0
    return round(float(acc_term + rank_term + lomo_term - speed_pen), 5)


def train_and_benchmark(
    dataset_path: str,
    model_out: str,
    metrics_out: str,
    mlp_epochs: int = 60,
) -> Dict[str, Any]:
    data = np.load(dataset_path, allow_pickle=False)
    X = data["X"].astype(np.float32)
    y = data["y"].astype(np.float32)
    group_ids = data["group_ids"].astype(np.int32)
    map_names = data["map_names"].astype(str)
    is_observed = data["is_observed"].astype(bool)

    y_std = float(np.std(y))
    n_splits = min(5, len(np.unique(group_ids)))
    gkf = GroupKFold(n_splits=n_splits)

    model_runners = {
        "RidgeRegressor": _fit_predict_ridge,
        "CompactMLP": lambda xtr, ytr, xva: _fit_predict_mlp(xtr, ytr, xva, epochs=mlp_epochs),
        "RandomForestRegressor": _fit_predict_rf,
        "GradientBoostingRegressor": _fit_predict_gbdt,
    }

    oof_preds: Dict[str, np.ndarray] = {name: np.zeros(len(y), dtype=np.float32) for name in model_runners}
    fold_times: Dict[str, List[float]] = {name: [] for name in model_runners}

    # 1. 5-fold GroupKFold Cross-Validation
    for fold_idx, (tr_idx, va_idx) in enumerate(gkf.split(X, y, groups=group_ids)):
        X_tr, y_tr = X[tr_idx], y[tr_idx]
        X_va, y_va = X[va_idx], y[va_idx]
        for name, fn in model_runners.items():
            t0 = time.perf_counter()
            preds, _ = fn(X_tr, y_tr, X_va)
            fold_times[name].append(time.perf_counter() - t0)
            oof_preds[name][va_idx] = preds

    # 2. Leave-One-Map-Out (LOMO) Generalization Check on observed maps + all maps
    lomo_results: Dict[str, Dict[str, Dict[str, float]]] = {name: {} for name in model_runners}
    obs_maps = sorted({str(m) for m in map_names[is_observed]})
    for hold_map in obs_maps:
        va_mask = map_names == hold_map
        tr_mask = ~va_mask
        for name, fn in model_runners.items():
            preds, _ = fn(X[tr_mask], y[tr_mask], X[va_mask])
            m_all = _compute_regression_metrics(y[va_mask], preds)
            obs_sub = is_observed[va_mask]
            if np.any(obs_sub):
                m_obs = _compute_regression_metrics(y[va_mask][obs_sub], preds[obs_sub])
                m_all["obs_rmse"] = m_obs["rmse"]
                m_all["obs_mae"] = m_obs["mae"]
            lomo_results[name][hold_map] = m_all

    # 3. Full-dataset fit for latency benchmark, parity check, and candidate export
    rng = np.random.default_rng(42)
    sample_idx = rng.choice(len(X), size=1000, replace=len(X) < 1000)
    X_1000 = X[sample_idx].astype(np.float32)

    benchmarks: Dict[str, Dict[str, Any]] = {}
    full_payloads: Dict[str, Dict[str, Any]] = {}

    print("\n=== Model 2: 5-Fold GroupKFold Benchmark ===")
    header = f"{'Model':26s} | {'RMSE':7s} | {'MAE':7s} | {'R2':7s} | {'Spearman':8s} | {'Top20Rec':8s} | {'1k_ms':7s} | {'Score':7s}"
    print(header)
    print("-" * len(header))

    for name, fn in model_runners.items():
        oof_m = _compute_regression_metrics(y, oof_preds[name])
        obs_m = _compute_regression_metrics(y[is_observed], oof_preds[name][is_observed])
        full_pred, payload = fn(X, y, X)
        infer_ms = _benchmark_runtime_latency_ms(payload, X_1000)

        entry = {
            **oof_m,
            "infer_1000_edges_ms": infer_ms,
            "train_fold_sec": round(float(np.mean(fold_times[name])), 3),
            "observed_only": obs_m,
            "lomo": lomo_results[name],
            "model_type": str(payload["model_type"].item()),
        }
        entry["composite_score"] = _composite_selection_score(entry, y_std)
        benchmarks[name] = entry
        full_payloads[name] = payload

        print(
            f"{name:26s} | {entry['rmse']:7.4f} | {entry['mae']:7.4f} | "
            f"{entry['r2']:7.4f} | {entry['spearman_rho']:8.4f} | "
            f"{entry['top20_congested_recall']:8.4f} | {entry['infer_1000_edges_ms']:7.3f} | "
            f"{entry['composite_score']:7.4f}"
        )

    selected_name = max(benchmarks.keys(), key=lambda k: benchmarks[k]["composite_score"])
    selected_payload = full_payloads[selected_name]

    # Export selected model
    _save_npz_payload(model_out, selected_payload)

    # Verify pure-NumPy runtime parity against reference PyTorch/sklearn model (< 1e-4)
    rt = EdgeCostRuntime(model_path=model_out)
    rt_preds = rt.predict_edge_multipliers(X)

    mean = selected_payload["mean"]
    std = selected_payload["std"]
    X_n = ((X - mean) / std).astype(np.float32)

    if "_torch_model" in selected_payload:
        tm = selected_payload["_torch_model"]
        tm.eval()
        with torch.no_grad():
            ref_preds = np.clip(tm(torch.from_numpy(X_n)).numpy(), MIN_MULTIPLIER, MAX_MULTIPLIER).astype(np.float32)
    else:
        sk = selected_payload["_sk_model"]
        ref_preds = np.clip(sk.predict(X_n), MIN_MULTIPLIER, MAX_MULTIPLIER).astype(np.float32)

    max_abs_diff = float(np.max(np.abs(rt_preds - ref_preds)))
    mean_abs_diff = float(np.mean(np.abs(rt_preds - ref_preds)))
    if max_abs_diff >= 1e-4:
        raise AssertionError(f"NumPy parity check FAILED: max_abs_diff={max_abs_diff:.6f} >= 1e-4")

    # Monotonicity & routing sanity checks
    # [edge_len, min_clr, mean_clr, frac_door, frac_corr, frac_open, deg_max, hist_wt, hist_slow, hist_yield, hist_person, hist_drift]
    open_clear = np.array([[1.2, 0.95, 1.05, 0.0, 0.0, 1.0, 20.0, 0.0, 1.0, 0.0, 0.0, 0.0]], dtype=np.float32)
    narrow_door = np.array([[0.8, 0.23, 0.28, 0.85, 0.15, 0.0, 10.0, 0.0, 1.0, 0.0, 0.0, 0.0]], dtype=np.float32)
    congested_door = np.array([[0.8, 0.23, 0.28, 0.85, 0.15, 0.0, 10.0, 0.90, 2.75, 1.80, 1.50, 0.60]], dtype=np.float32)
    open_visited_fast = np.array([[1.2, 0.95, 1.05, 0.0, 0.0, 1.0, 20.0, 0.85, 1.05, 0.0, 0.0, 0.05]], dtype=np.float32)

    m_open = float(rt.predict_edge_multipliers(open_clear)[0])
    m_door = float(rt.predict_edge_multipliers(narrow_door)[0])
    m_cong = float(rt.predict_edge_multipliers(congested_door)[0])
    m_fast = float(rt.predict_edge_multipliers(open_visited_fast)[0])

    sanity_ok = (
        (MIN_MULTIPLIER <= m_open <= MAX_MULTIPLIER)
        and (MIN_MULTIPLIER <= m_door <= MAX_MULTIPLIER)
        and (MIN_MULTIPLIER <= m_cong <= MAX_MULTIPLIER)
        and (m_cong > m_open)
        and (m_cong > m_fast)
        and (m_door >= m_open)
    )
    if not sanity_ok:
        raise AssertionError(
            f"Sanity check FAILED: open={m_open:.3f}, door={m_door:.3f}, fast={m_fast:.3f}, congested={m_cong:.3f}"
        )

    # Feature importances if tree-based
    feat_importance: Dict[str, float] = {}
    if "_sk_model" in selected_payload and hasattr(selected_payload["_sk_model"], "feature_importances_"):
        imps = selected_payload["_sk_model"].feature_importances_
        feat_importance = {
            EDGE_FEATURE_NAMES[i]: round(float(imps[i]), 5)
            for i in np.argsort(-imps)
        }

    metrics_payload = {
        "selected_model": selected_name,
        "selected_model_type": str(selected_payload["model_type"].item()),
        "model_path": model_out,
        "dataset_path": dataset_path,
        "feature_names": list(EDGE_FEATURE_NAMES),
        "num_samples": int(len(y)),
        "num_observed": int(np.sum(is_observed)),
        "num_structural": int(np.sum(~is_observed)),
        "cv_folds": int(n_splits),
        "benchmarks": benchmarks,
        "feature_importance": feat_importance,
        "parity_check": {
            "max_abs_diff": max_abs_diff,
            "mean_abs_diff": mean_abs_diff,
            "passed": True,
        },
        "sanity_check": {
            "open_clear": round(m_open, 4),
            "narrow_door_unvisited": round(m_door, 4),
            "open_visited_fast": round(m_fast, 4),
            "congested_high_yield_narrow": round(m_cong, 4),
            "passed": True,
        },
    }

    os.makedirs(os.path.dirname(metrics_out), exist_ok=True)
    with open(metrics_out, "w", encoding="utf-8") as f:
        json.dump(metrics_payload, f, indent=2)

    print(f"\n[SELECT] Selected model: {selected_name} (type={metrics_payload['selected_model_type']})")
    print(f"[PARITY] max_abs_diff={max_abs_diff:.2e}, mean_abs_diff={mean_abs_diff:.2e} (< 1e-4 PASSED)")
    print(
        f"[SANITY] open_clear={m_open:.3f} | narrow_door={m_door:.3f} | "
        f"open_fast={m_fast:.3f} | congested_door={m_cong:.3f} (PASSED)"
    )
    print(f"[EXPORT] Model -> {model_out}")
    print(f"[EXPORT] Metrics -> {metrics_out}")
    return metrics_payload


def main():
    parser = argparse.ArgumentParser(description="Train and benchmark congestion-aware edge cost models.")
    parser.add_argument(
        "--dataset",
        default=os.path.join(DEFAULT_WS_ROOT, "ml_datasets", "edge_congestion_dataset.npz"),
    )
    parser.add_argument(
        "--out",
        default=os.path.join(DEFAULT_WS_ROOT, "src", "agv_navigation", "models", "edge_cost_model.npz"),
    )
    parser.add_argument(
        "--metrics-out",
        default=os.path.join(DEFAULT_WS_ROOT, "src", "agv_navigation", "models", "edge_cost_metrics.json"),
    )
    parser.add_argument("--epochs", type=int, default=60)
    args = parser.parse_args()
    train_and_benchmark(args.dataset, args.out, args.metrics_out, mlp_epochs=args.epochs)


if __name__ == "__main__":
    main()
