"""Pure-NumPy runtime inference for the Congestion-Aware Edge Traversal Cost Model."""

from __future__ import annotations

import json
import math
import os
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple, Union

import numpy as np

EDGE_FEATURE_NAMES: Tuple[str, ...] = (
    "edge_length_m",
    "min_clearance_m",
    "mean_clearance_m",
    "frac_doorway",
    "frac_corridor",
    "frac_open_room",
    "endpoint_degree_max",
    "hist_visit_weight",
    "hist_slowdown_ratio",
    "hist_yield_rate",
    "hist_person_density",
    "hist_drift_rate",
)

MIN_MULTIPLIER: float = 1.0
MAX_MULTIPLIER: float = 4.0
DEFAULT_SIGMA_M: float = 0.55
DEFAULT_CELL_SIZE_M: float = 0.40


def _layer_norm(x: np.ndarray, w: np.ndarray, b: np.ndarray, eps: float = 1e-5) -> np.ndarray:
    mean = np.mean(x, axis=-1, keepdims=True)
    var = np.var(x, axis=-1, keepdims=True)
    return ((x - mean) / np.sqrt(var + eps)) * w + b


def _softplus(x: np.ndarray) -> np.ndarray:
    clipped = np.clip(x, -30.0, 30.0)
    return np.where(x > 25.0, x, np.log1p(np.exp(clipped)))


def morphological_region_probs(clearance_m: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Map local wall clearance (m) to smooth [doorway, corridor, open_room] fractions.

    Because the doorway ramp ends at 0.42 m and the open-room ramp begins at 0.58 m,
    the three probabilities are non-negative and sum identically to 1.0 everywhere.
    """
    c = np.asarray(clearance_m, dtype=np.float32)
    p_door = np.clip((0.42 - c) / 0.18, 0.0, 1.0)
    p_open = np.clip((c - 0.58) / 0.35, 0.0, 1.0)
    p_corr = np.maximum(0.0, 1.0 - p_door - p_open)
    return p_door, p_corr, p_open


def compute_morphological_edge_features(
    x0: np.ndarray,
    y0: np.ndarray,
    x1: np.ndarray,
    y1: np.ndarray,
    deg_max: np.ndarray,
    dist_transform_m: Optional[np.ndarray],
    resolution: float,
    origin: Sequence[float],
    width: int,
    height: int,
    seg_probs: Optional[np.ndarray] = None,
    fallback_clearances: Optional[np.ndarray] = None,
) -> np.ndarray:
    """Compute the 7 structural/morphological edge features for E edges in pure NumPy.

    Returns shape (E, 7):
      [edge_length_m, min_clearance_m, mean_clearance_m,
       frac_doorway, frac_corridor, frac_open_room, endpoint_degree_max]
    """
    x0_arr = np.asarray(x0, dtype=np.float32)
    y0_arr = np.asarray(y0, dtype=np.float32)
    x1_arr = np.asarray(x1, dtype=np.float32)
    y1_arr = np.asarray(y1, dtype=np.float32)
    deg_arr = np.asarray(deg_max, dtype=np.float32)
    n_edges = len(x0_arr)
    if n_edges == 0:
        return np.empty((0, 7), dtype=np.float32)

    edge_len = np.hypot(x1_arr - x0_arr, y1_arr - y0_arr).astype(np.float32)

    if dist_transform_m is None or width <= 0 or height <= 0 or resolution <= 0.0:
        clr = (
            np.asarray(fallback_clearances, dtype=np.float32)
            if fallback_clearances is not None
            else np.full(n_edges, 0.50, dtype=np.float32)
        )
        p_door, p_corr, p_open = morphological_region_probs(clr)
        return np.column_stack((edge_len, clr, clr, p_door, p_corr, p_open, deg_arr)).astype(np.float32)

    res = float(resolution)
    ox = float(origin[0])
    oy = float(origin[1])

    # Fixed 17-point quadrature covers 2.5m max edges at ~0.15m spacing cleanly in vectorized form;
    # for unusually long edges (>2.5m), scale K proportionally.
    max_len = float(np.max(edge_len)) if n_edges > 0 else 1.0
    n_samples = int(np.clip(math.ceil(max_len / max(res * 1.5, 0.06)) + 1, 9, 41))
    ts = np.linspace(0.0, 1.0, n_samples, dtype=np.float32)[None, :]  # (1, K)

    wx = x0_arr[:, None] + ts * (x1_arr - x0_arr)[:, None]  # (E, K)
    wy = y0_arr[:, None] + ts * (y1_arr - y0_arr)[:, None]  # (E, K)

    px = np.clip(np.rint((wx - ox) / res).astype(np.int32), 0, width - 1)
    py = np.clip((height - 1) - np.rint((wy - oy) / res).astype(np.int32), 0, height - 1)

    c_samples = np.asarray(dist_transform_m, dtype=np.float32)[py, px]  # (E, K)
    min_clr = np.min(c_samples, axis=1)
    mean_clr = np.mean(c_samples, axis=1)

    if seg_probs is not None:
        sp = np.asarray(seg_probs, dtype=np.float32)
        if (
            sp.ndim == 3
            and sp.shape[0] in (3, 4)
            and sp.shape[1] == height
            and sp.shape[2] == width
            and sp.shape[:2] != (height, width)
        ):
            sp = np.transpose(sp, (1, 2, 0))
        if sp.ndim == 3 and sp.shape[:2] == (height, width) and sp.shape[2] in (3, 4):
            pts_sp = sp[py, px]  # (E, K, C)
            if sp.shape[2] == 4:
                # MapSegmenterRuntime order: [0=NON_TRAVERSABLE, 1=CORRIDOR, 2=DOORWAY, 3=OPEN_ROOM]
                pts_sp = pts_sp[:, :, [2, 1, 3]]
            mean_sp = np.mean(pts_sp, axis=1)
            sp_sum = np.maximum(1e-6, np.sum(mean_sp, axis=1, keepdims=True))
            mean_sp = mean_sp / sp_sum
            frac_door = mean_sp[:, 0]
            frac_corr = mean_sp[:, 1]
            frac_open = mean_sp[:, 2]
        else:
            p_door, p_corr, p_open = morphological_region_probs(c_samples)
            frac_door = np.mean(p_door, axis=1)
            frac_corr = np.mean(p_corr, axis=1)
            frac_open = np.mean(p_open, axis=1)
    else:
        p_door, p_corr, p_open = morphological_region_probs(c_samples)
        frac_door = np.mean(p_door, axis=1)
        frac_corr = np.mean(p_corr, axis=1)
        frac_open = np.mean(p_open, axis=1)

    return np.column_stack(
        (edge_len, min_clr, mean_clr, frac_door, frac_corr, frac_open, deg_arr)
    ).astype(np.float32)


def _normalize_map_key(map_name: str) -> str:
    base = os.path.basename((map_name or "").strip())
    for suffix in ("_graph.json", ".json", ".yaml", ".yml", ".pgm", ".png"):
        if base.endswith(suffix):
            base = base[: -len(suffix)]
            break
    return base.lower()


class EdgeCostRuntime:
    """Zero-dependency pure-NumPy runtime for congestion-aware edge cost prediction.

    Supports exported 'gbdt_ensemble', 'tree_ensemble', 'mlp', and 'ridge' models
    from ``edge_cost_model.npz`` plus spatial grid history from ``congestion_priors.json``,
    with a calibrated morphological + historical heuristic fallback when weights are absent.
    """

    def __init__(self, model_path: Optional[str] = None, priors_path: Optional[str] = None):
        self.loaded: bool = False
        self.model_type: str = "heuristic"
        self.weights: Dict[str, Any] = {}
        self.priors: Dict[str, Dict[str, np.ndarray]] = {}
        self.sigma_m: float = DEFAULT_SIGMA_M

        if model_path and os.path.exists(model_path):
            self.load(model_path)
        if priors_path and os.path.exists(priors_path):
            self.load_priors(priors_path)

    @staticmethod
    def default_model_path() -> str:
        here = os.path.dirname(os.path.abspath(__file__))
        return os.path.abspath(os.path.join(here, "..", "..", "models", "edge_cost_model.npz"))

    @staticmethod
    def default_priors_path() -> str:
        here = os.path.dirname(os.path.abspath(__file__))
        return os.path.abspath(os.path.join(here, "..", "..", "models", "congestion_priors.json"))

    def load(self, model_path: str) -> None:
        """Load exported pure-NumPy edge cost model weights (.npz)."""
        with np.load(model_path, allow_pickle=False) as data:
            if "model_type" in data:
                mt = data["model_type"]
                model_type = str(mt.item() if mt.ndim == 0 else mt[0])
            elif "init_pred" in data and "tree_features" in data:
                model_type = "gbdt_ensemble"
            elif "tree_features" in data:
                model_type = "tree_ensemble"
            elif "fc1_w" in data:
                model_type = "mlp"
            elif "coef" in data:
                model_type = "ridge"
            else:
                raise ValueError(f"Unrecognized edge cost model format in {model_path}")

            mean = data["mean"].astype(np.float32)
            std = np.maximum(data["std"].astype(np.float32), 1e-5)

            if model_type in ("tree_ensemble", "gbdt_ensemble"):
                n_trees = int(np.asarray(data["n_trees"]).item())
                max_nodes = int(np.asarray(data["max_nodes"]).item())
                offsets = np.arange(n_trees, dtype=np.int32) * max_nodes
                t_left = data["tree_left"].astype(np.int32)
                t_right = data["tree_right"].astype(np.int32)
                self.weights = {
                    "mean": mean,
                    "std": std,
                    "flat_feat": data["tree_features"].astype(np.int32).ravel(),
                    "flat_thresh": data["tree_thresholds"].astype(np.float32).ravel(),
                    "flat_left": (t_left + offsets[:, None]).ravel(),
                    "flat_right": (t_right + offsets[:, None]).ravel(),
                    "flat_values": data["tree_values"].astype(np.float32).reshape(n_trees * max_nodes),
                    "offsets": offsets,
                    "n_trees": n_trees,
                    "max_depth_bound": max(20, int(math.ceil(math.log2(max(2, max_nodes)))) + 4),
                    "init_pred": float(np.asarray(data["init_pred"]).item()) if "init_pred" in data else 0.0,
                    "learning_rate": float(np.asarray(data["learning_rate"]).item()) if "learning_rate" in data else 1.0,
                }
            elif model_type == "mlp":
                out_mode = "softplus1"
                if "out_mode" in data:
                    om = data["out_mode"]
                    out_mode = str(om.item() if om.ndim == 0 else om[0])
                self.weights = {
                    "mean": mean,
                    "std": std,
                    "fc1_w": data["fc1_w"].astype(np.float32),
                    "fc1_b": data["fc1_b"].astype(np.float32),
                    "ln1_w": data["ln1_w"].astype(np.float32),
                    "ln1_b": data["ln1_b"].astype(np.float32),
                    "fc2_w": data["fc2_w"].astype(np.float32),
                    "fc2_b": data["fc2_b"].astype(np.float32),
                    "ln2_w": data["ln2_w"].astype(np.float32),
                    "ln2_b": data["ln2_b"].astype(np.float32),
                    "fc3_w": data["fc3_w"].astype(np.float32),
                    "fc3_b": data["fc3_b"].astype(np.float32),
                    "out_mode": out_mode,
                }
            elif model_type == "ridge":
                self.weights = {
                    "mean": mean,
                    "std": std,
                    "coef": data["coef"].astype(np.float32).ravel(),
                    "intercept": float(np.asarray(data["intercept"]).item()),
                }
            else:
                raise ValueError(f"Unsupported model_type '{model_type}' in {model_path}")

            self.model_type = model_type
            self.loaded = True

    def load_priors(self, priors_path: str) -> None:
        """Load spatial grid congestion priors from ``congestion_priors.json``."""
        with open(priors_path, "r", encoding="utf-8") as f:
            raw = json.load(f)

        self.sigma_m = float(raw.get("sigma_m", DEFAULT_SIGMA_M))
        maps_dict = raw.get("maps", raw) if isinstance(raw, dict) else {}
        parsed: Dict[str, Dict[str, np.ndarray]] = {}

        for mname, entry in maps_dict.items():
            if not isinstance(entry, dict):
                continue
            cells = entry.get("cells", [])
            if not cells:
                continue
            xy = np.array([[float(c["x"]), float(c["y"])] for c in cells], dtype=np.float32)
            visits = np.array([float(c["visits"]) for c in cells], dtype=np.float32)
            slow = np.array([float(c["slowdown_mean"]) for c in cells], dtype=np.float32)
            yields = np.array([float(c["yield_count"]) for c in cells], dtype=np.float32)
            person = np.array([float(c["person_mean"]) for c in cells], dtype=np.float32)
            drift = np.array([float(c["drift_mean"]) for c in cells], dtype=np.float32)
            parsed[_normalize_map_key(mname)] = {
                "xy": xy,
                "visits": visits,
                "slowdown_mean": slow,
                "yield_count": yields,
                "person_mean": person,
                "drift_mean": drift,
            }
        self.priors = parsed

    def lookup_spatial_history_batch(
        self,
        map_name: str,
        x0: np.ndarray,
        y0: np.ndarray,
        x1: np.ndarray,
        y1: np.ndarray,
    ) -> np.ndarray:
        """Vectorized Gaussian-kernel spatial history lookup along E edge segments.

        Returns shape (E, 5):
          [hist_visit_weight, hist_slowdown_ratio, hist_yield_rate, hist_person_density, hist_drift_rate]
        """
        x0_arr = np.asarray(x0, dtype=np.float32)
        y0_arr = np.asarray(y0, dtype=np.float32)
        x1_arr = np.asarray(x1, dtype=np.float32)
        y1_arr = np.asarray(y1, dtype=np.float32)
        n_edges = len(x0_arr)
        default_out = np.zeros((n_edges, 5), dtype=np.float32)
        default_out[:, 1] = 1.0  # neutral slowdown_ratio = 1.0

        mkey = _normalize_map_key(map_name)
        if not mkey or mkey not in self.priors or n_edges == 0:
            return default_out

        grid = self.priors[mkey]
        c_xy = grid["xy"]  # (C, 2)
        if len(c_xy) == 0:
            return default_out

        inv_2sig2 = 1.0 / (2.0 * max(0.10, self.sigma_m) ** 2)
        cutoff2 = (3.0 * max(0.10, self.sigma_m)) ** 2

        lengths = np.hypot(x1_arr - x0_arr, y1_arr - y0_arr)
        max_len = float(np.max(lengths)) if n_edges > 0 else 1.0
        n_q = int(np.clip(math.ceil(max_len / 0.35) + 1, 3, 15))
        ts = np.linspace(0.0, 1.0, n_q, dtype=np.float32)[None, :]

        qx = x0_arr[:, None] + ts * (x1_arr - x0_arr)[:, None]  # (E, Q)
        qy = y0_arr[:, None] + ts * (y1_arr - y0_arr)[:, None]  # (E, Q)
        q_pts = np.stack((qx, qy), axis=-1)  # (E, Q, 2)

        visits = grid["visits"]
        slow = grid["slowdown_mean"]
        yields = grid["yield_count"]
        person = grid["person_mean"]
        drift = grid["drift_mean"]

        out = default_out.copy()
        chunk_sz = 256
        for start in range(0, n_edges, chunk_sz):
            end = min(n_edges, start + chunk_sz)
            qc = q_pts[start:end]  # (B, Q, 2)
            # Squared distances (B, Q, C)
            diff = qc[:, :, None, :] - c_xy[None, None, :, :]
            d2 = np.sum(diff * diff, axis=-1)
            min_d2 = np.min(d2, axis=1)  # (B, C): closest point along segment to each cell
            w = np.where(min_d2 <= cutoff2, np.exp(-min_d2 * inv_2sig2), 0.0).astype(np.float32)

            w_vis = w * visits[None, :]  # (B, C)
            sum_vis = np.sum(w_vis, axis=1)
            has_hist = sum_vis > 1e-4
            if not np.any(has_hist):
                continue

            denom = np.where(has_hist, sum_vis, 1.0)
            visit_wt = np.where(has_hist, 1.0 - np.exp(-sum_vis / 4.0), 0.0)
            slow_r = np.where(has_hist, np.sum(w_vis * slow[None, :], axis=1) / denom, 1.0)
            yield_r = np.where(has_hist, np.sum(w * yields[None, :], axis=1) / np.maximum(1.0, denom), 0.0)
            person_d = np.where(has_hist, np.sum(w_vis * person[None, :], axis=1) / denom, 0.0)
            drift_r = np.where(has_hist, np.sum(w_vis * drift[None, :], axis=1) / denom, 0.0)

            out[start:end, 0] = np.clip(visit_wt, 0.0, 1.0)
            out[start:end, 1] = np.clip(slow_r, 1.0, 3.0)
            out[start:end, 2] = np.clip(yield_r, 0.0, 5.0)
            out[start:end, 3] = np.clip(person_d, 0.0, 10.0)
            out[start:end, 4] = np.clip(drift_r, 0.0, 5.0)

        return out

    def lookup_spatial_history(
        self,
        map_name: str,
        x0: float,
        y0: float,
        x1: float,
        y1: float,
    ) -> Tuple[float, float, float, float, float]:
        """Sample ``congestion_priors.json`` along a single edge with a Gaussian kernel (sigma=0.55m)."""
        res = self.lookup_spatial_history_batch(
            map_name,
            np.array([x0], dtype=np.float32),
            np.array([y0], dtype=np.float32),
            np.array([x1], dtype=np.float32),
            np.array([y1], dtype=np.float32),
        )[0]
        return (float(res[0]), float(res[1]), float(res[2]), float(res[3]), float(res[4]))

    def _eval_trees(self, x_norm: np.ndarray) -> np.ndarray:
        """Vectorized pure-NumPy traversal across packed decision trees."""
        w = self.weights
        n_samples = len(x_norm)
        n_trees = w["n_trees"]
        feat = w["flat_feat"]
        thresh = w["flat_thresh"]
        left = w["flat_left"]
        right = w["flat_right"]
        values = w["flat_values"]

        nodes = np.broadcast_to(w["offsets"][None, :], (n_samples, n_trees)).copy()
        x_flat = np.ascontiguousarray(x_norm, dtype=np.float32).ravel()
        row_off = np.arange(n_samples, dtype=np.int32)[:, None] * x_norm.shape[1]
        for _ in range(w["max_depth_bound"]):
            cur_f = feat[nodes]
            is_leaf = cur_f < 0
            if is_leaf.all():
                break
            vals = x_flat[row_off + np.maximum(0, cur_f)]
            nxt = np.where(vals <= thresh[nodes], left[nodes], right[nodes])
            nodes = np.where(is_leaf, nodes, nxt)
        return values[nodes]  # (N, n_trees)

    def predict_edge_multipliers(self, features: np.ndarray) -> np.ndarray:
        """Predict congestion cost multipliers in [1.0, 4.0] for (N, 12) edge features."""
        feats = np.asarray(features, dtype=np.float32)
        if feats.ndim == 1:
            feats = feats[None, :]
        if len(feats) == 0:
            return np.empty((0,), dtype=np.float32)
        if feats.shape[1] != len(EDGE_FEATURE_NAMES):
            raise ValueError(f"Expected {len(EDGE_FEATURE_NAMES)} features, got {feats.shape[1]}")

        if not self.loaded:
            return self._heuristic_fallback(feats)

        w = self.weights
        x = (feats - w["mean"]) / w["std"]

        if self.model_type == "gbdt_ensemble":
            leaf_vals = self._eval_trees(x)
            pred = float(w["init_pred"]) + float(w["learning_rate"]) * np.sum(leaf_vals, axis=1)
        elif self.model_type == "tree_ensemble":
            leaf_vals = self._eval_trees(x)
            pred = np.mean(leaf_vals, axis=1)
        elif self.model_type == "mlp":
            h1 = np.maximum(0.0, _layer_norm(x @ w["fc1_w"].T + w["fc1_b"], w["ln1_w"], w["ln1_b"]))
            h2 = np.maximum(0.0, _layer_norm(h1 @ w["fc2_w"].T + w["fc2_b"], w["ln2_w"], w["ln2_b"]))
            raw = (h2 @ w["fc3_w"].T + w["fc3_b"]).reshape(-1)
            if w.get("out_mode") == "log":
                pred = np.exp(np.clip(raw, 0.0, 1.5))
            else:
                pred = 1.0 + _softplus(raw)
        elif self.model_type == "ridge":
            pred = x @ w["coef"] + float(w["intercept"])
        else:
            return self._heuristic_fallback(feats)

        return np.clip(pred, MIN_MULTIPLIER, MAX_MULTIPLIER).astype(np.float32)

    @staticmethod
    def _heuristic_fallback(feats: np.ndarray) -> np.ndarray:
        """Physics-calibrated morphological + historical fallback when .npz is missing."""
        min_clr = feats[:, 1]
        frac_door = feats[:, 3]
        frac_corr = feats[:, 4]
        hist_wt = np.clip(feats[:, 7], 0.0, 1.0)
        hist_slow = np.clip(feats[:, 8], 1.0, 3.0)
        hist_yield = np.clip(feats[:, 9], 0.0, 5.0)
        hist_person = np.clip(feats[:, 10], 0.0, 10.0)
        hist_drift = np.clip(feats[:, 11], 0.0, 5.0)

        clr_pen = np.clip((0.60 - min_clr) / 0.40, 0.0, 1.0)
        bottleneck = 0.35 * frac_door + 0.14 * frac_corr + 0.22 * clr_pen
        struct_prior = 1.0 + np.clip(0.55 * bottleneck, 0.0, 0.35)

        hist_mult = (
            0.55 * hist_slow
            + 0.45 * (1.0 + np.minimum(2.0, 0.60 * hist_yield + 0.25 * hist_person + 0.15 * hist_drift))
        )
        blended = (1.0 - hist_wt) * struct_prior + hist_wt * np.maximum(struct_prior, hist_mult)
        return np.clip(blended, MIN_MULTIPLIER, MAX_MULTIPLIER).astype(np.float32)

    def score_graph_edges(
        self,
        nodes: Union[Sequence[Dict[str, Any]], Dict[str, Dict[str, Any]]],
        edges: Sequence[Union[Dict[str, Any], Tuple[Any, ...]]],
        dist_transform_m: Optional[np.ndarray],
        resolution: float,
        origin: Sequence[float],
        width: int,
        height: int,
        seg_probs: Optional[np.ndarray] = None,
        map_name: str = "",
    ) -> Dict[Tuple[str, str], float]:
        """Score all graph edges and return {(u, v): multiplier} in [1.0, 4.0].

        Supports both ``graph_extractor.py`` (list of node dicts / edge dicts) and
        ``route_runner.py`` (``map_data`` dict / edge tuples).
        """
        if not edges or not nodes:
            return {}

        if isinstance(nodes, dict):
            node_xy: Dict[str, Tuple[float, float, float]] = {
                str(nid): (float(d["x"]), float(d["y"]), float(d.get("clearance", 0.50)))
                for nid, d in nodes.items()
            }
        else:
            node_xy = {
                str(n["id"]): (float(n["x"]), float(n["y"]), float(n.get("clearance", 0.50)))
                for n in nodes
            }

        edge_pairs: List[Tuple[str, str]] = []
        adj: Dict[str, set] = {nid: set() for nid in node_xy}
        for e in edges:
            if isinstance(e, dict):
                u = str(e.get("from", e.get("u", "")))
                v = str(e.get("to", e.get("v", "")))
            else:
                u = str(e[0])
                v = str(e[1])
            if u in node_xy and v in node_xy and u != v:
                edge_pairs.append((u, v))
                adj[u].add(v)
                adj[v].add(u)

        if not edge_pairs:
            return {}

        # Deduplicate undirected pairs for fast symmetric scoring
        unique_undir: List[Tuple[str, str]] = []
        undir_idx: Dict[Tuple[str, str], int] = {}
        for u, v in edge_pairs:
            key = (u, v) if u <= v else (v, u)
            if key not in undir_idx:
                undir_idx[key] = len(unique_undir)
                unique_undir.append(key)

        x0 = np.array([node_xy[u][0] for u, _ in unique_undir], dtype=np.float32)
        y0 = np.array([node_xy[u][1] for u, _ in unique_undir], dtype=np.float32)
        x1 = np.array([node_xy[v][0] for _, v in unique_undir], dtype=np.float32)
        y1 = np.array([node_xy[v][1] for _, v in unique_undir], dtype=np.float32)
        deg_max = np.array([max(len(adj[u]), len(adj[v])) for u, v in unique_undir], dtype=np.float32)
        fb_clr = np.array([min(node_xy[u][2], node_xy[v][2]) for u, v in unique_undir], dtype=np.float32)

        geom = compute_morphological_edge_features(
            x0=x0,
            y0=y0,
            x1=x1,
            y1=y1,
            deg_max=deg_max,
            dist_transform_m=dist_transform_m,
            resolution=resolution,
            origin=origin,
            width=width,
            height=height,
            seg_probs=seg_probs,
            fallback_clearances=fb_clr,
        )
        hist = self.lookup_spatial_history_batch(map_name, x0, y0, x1, y1)
        feats = np.hstack((geom, hist)).astype(np.float32)
        mults = self.predict_edge_multipliers(feats)

        out: Dict[Tuple[str, str], float] = {}
        for u, v in edge_pairs:
            key = (u, v) if u <= v else (v, u)
            out[(u, v)] = float(mults[undir_idx[key]])
        return out
