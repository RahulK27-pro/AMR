#!/usr/bin/env python3
"""Train, benchmark, and export the Learned Motor Feedforward controller.

Supports two automatic operating regimes:
1. "real_hardware": activated when >= 400 active /motor_telemetry rows exist
   across logs/navigation_run_*.csv (columns: duty_l, duty_r, v_tgt_l, v_tgt_r,
   v_meas_l, v_meas_r, integ_l, integ_r). Trains directly on real effective
   feedforward targets (duty - kp * (speed_tgt - speed_meas)) with run-level
   splitting and 15% physics anchor regularization for unseen speeds.
2. "calibrated_bootstrap": activated when < 400 real /motor_telemetry rows exist.
   Samples realistic velocity trajectories (cmd_v, cmd_w) from calibrated hardware
   runs (>= navigation_run_20261125_065225.csv) plus full-envelope sweep coverage
   anchored to the verified RMCS-2305 physics (ff_offset=10.5, ff_slope=55.0,
   breakaway_pwm=17.5, max_pwm_cap=35.0, wheel_separation=0.240), keeping L/R
   motor bias strictly symmetric (0.0 unverified asymmetry) on first-boot export.

Also executes an independent Synthetic Asymmetric Hardware Adaptation Benchmark
(simulating +/- 1.8% L/R deadband asymmetry, battery sag, and nonlinear carpet
drag) to verify the CompactFF MLP learns per-wheel asymmetry and nonlinear load
once /motor_telemetry logs are collected.

Exports the winning MLP to:
- src/agv_description/config/motor_feedforward.json  (pure JSON, zero numpy on Pi)
- src/agv_navigation/models/motor_feedforward.npz    (pure numeric/unicode NumPy)
- src/agv_navigation/models/model_metadata.json      (under key "motor_feedforward")
"""

import argparse
import csv
import glob
import json
import math
import os
import time
from typing import Dict, List, Optional, Tuple

import numpy as np
import torch
import torch.nn as nn
from torch.utils.data import DataLoader, TensorDataset


MOTOR_FF_FEATURE_NAMES = [
    "side_sign",
    "speed_tgt",
    "dir_sign",
    "abs_wz_tgt",
    "dv_tgt",
    "still_blend",
    "slow_integ_bias",
]

# Verified calibrated RMCS-2305 physics constants (matching amr_hardware_drive_node.py)
FF_OFFSET = 10.5
FF_SLOPE = 55.0
BREAKAWAY_PWM = 17.5
MAX_KICK_PWM = 5.5
MAX_PWM_CAP = 35.0
WHEEL_SEPARATION = 0.240
PID_KP = 75.0
STILL_BLEND_SIGMA = 0.012
STALL_STEP_THRESH = 0.008
STILL_BLEND_STEP_CUTOFF = math.exp(-((STALL_STEP_THRESH / STILL_BLEND_SIGMA) ** 2))
RESIDUAL_BOUND = 15.0
CALIBRATED_RUN_MIN_NAME = "navigation_run_20261125_065225.csv"
REAL_TELEMETRY_MIN_ROWS = 400


class CompactFFMLP(nn.Module):
    """Compact 2-hidden-layer ReLU MLP predicting bounded residual around linear anchor."""

    def __init__(
        self,
        in_dim: int = 7,
        h1: int = 16,
        h2: int = 8,
        residual_bound: float = RESIDUAL_BOUND,
    ):
        super().__init__()
        self.fc1 = nn.Linear(in_dim, h1)
        self.fc2 = nn.Linear(h1, h2)
        self.fc3 = nn.Linear(h2, 1)
        self.residual_bound = float(residual_bound)

    def forward(self, z: torch.Tensor, anchor: torch.Tensor) -> torch.Tensor:
        h = torch.relu(self.fc1(z))
        h = torch.relu(self.fc2(h))
        res = self.residual_bound * torch.tanh(self.fc3(h).squeeze(-1))
        return anchor + res


def _compute_anchor(speed_tgt: np.ndarray) -> np.ndarray:
    """Verified RMCS-2305 linear kinetic feedforward anchor."""
    return (FF_OFFSET + FF_SLOPE * speed_tgt).astype(np.float32)


def _compute_smooth_kick(speed_tgt: np.ndarray, still_blend: np.ndarray) -> np.ndarray:
    """Smooth stiction assist replacing the discontinuous 0.008 m/s breakaway jump."""
    ff_base = _compute_anchor(speed_tgt)
    return (np.clip(BREAKAWAY_PWM - ff_base, 0.0, MAX_KICK_PWM) * still_blend).astype(np.float32)


def _calibrated_physics_target(features: np.ndarray) -> np.ndarray:
    """Smooth calibrated RMCS-2305 feedforward target (strictly L/R symmetric)."""
    speed_tgt = features[:, 1]
    abs_wz = features[:, 3]
    dv_tgt = features[:, 4]
    still_blend = features[:, 5]
    slow_integ = features[:, 6]

    anchor = _compute_anchor(speed_tgt)
    kick = _compute_smooth_kick(speed_tgt, still_blend)
    target = anchor + kick + 0.8 * dv_tgt + 0.8 * abs_wz + 38.0 * slow_integ
    return np.clip(target, 0.0, MAX_PWM_CAP).astype(np.float32)


def _fixed_linear_baseline_predict(features: np.ndarray) -> np.ndarray:
    """Exact replica of hand-tuned discontinuous linear FF + 0.008 m/s step kick."""
    speed_tgt = features[:, 1]
    still_blend = features[:, 5]
    ff_base = _compute_anchor(speed_tgt)
    is_stalled = still_blend > STILL_BLEND_STEP_CUTOFF
    kick = np.where(is_stalled, np.clip(BREAKAWAY_PWM - ff_base, 0.0, MAX_KICK_PWM), 0.0)
    return np.clip(ff_base + kick, 0.0, MAX_PWM_CAP).astype(np.float32)


def _eval_mlp_numpy(features: np.ndarray, weights: Dict[str, np.ndarray]) -> np.ndarray:
    """Pure-NumPy forward pass matching CompactFFMLP and JSON export."""
    z = (features - weights["mean"]) / weights["std"]
    h1 = np.maximum(0.0, z @ weights["w1"].T + weights["b1"])
    h2 = np.maximum(0.0, h1 @ weights["w2"].T + weights["b2"])
    raw = (h2 @ weights["w3"].T + weights["b3"]).reshape(-1)
    anchor = float(weights["ff_offset"]) + float(weights["ff_slope"]) * features[:, 1]
    res = float(weights["residual_bound"]) * np.tanh(raw)
    return np.clip(anchor + res, 0.0, float(weights["max_pwm_cap"])).astype(np.float32)


def _eval_mlp_pure_python(feature_row: List[float], cfg: Dict) -> float:
    """Zero-NumPy pure-Python forward pass matching Raspberry Pi 5 JSON runtime."""
    mean = cfg["mean"]
    std = cfg["std"]
    z = [(feature_row[i] - mean[i]) / std[i] for i in range(len(mean))]

    h1 = []
    for row_w, b in zip(cfg["w1"], cfg["b1"]):
        acc = b
        for wi, zi in zip(row_w, z):
            acc += wi * zi
        h1.append(acc if acc > 0.0 else 0.0)

    h2 = []
    for row_w, b in zip(cfg["w2"], cfg["b2"]):
        acc = b
        for wi, hi in zip(row_w, h1):
            acc += wi * hi
        h2.append(acc if acc > 0.0 else 0.0)

    raw = cfg["b3"][0]
    for wi, hi in zip(cfg["w3"][0], h2):
        raw += wi * hi

    anchor = cfg["ff_offset"] + cfg["ff_slope"] * feature_row[1]
    pred = anchor + cfg["residual_bound"] * math.tanh(raw)
    return max(0.0, min(cfg["max_pwm_cap"], pred))


def _load_real_motor_telemetry(ws_root: str) -> Tuple[np.ndarray, np.ndarray, np.ndarray, int]:
    """Scan logs/navigation_run_*.csv for real /motor_telemetry wheel samples."""
    required_cols = (
        "duty_l",
        "duty_r",
        "v_tgt_l",
        "v_tgt_r",
        "v_meas_l",
        "v_meas_r",
        "integ_l",
        "integ_r",
    )
    csv_files = sorted(glob.glob(os.path.join(ws_root, "logs", "navigation_run_*.csv")))
    feats: List[List[float]] = []
    targets: List[float] = []
    run_ids: List[int] = []

    for run_idx, path in enumerate(csv_files):
        try:
            with open(path, "r") as fh:
                reader = csv.DictReader(fh)
                if not reader.fieldnames or not all(c in reader.fieldnames for c in required_cols):
                    continue
                prev_t: Optional[float] = None
                prev_vtgt = {"l": None, "r": None}
                slow_integ = {"l": 0.0, "r": 0.0}

                for row in reader:
                    try:
                        t_sec = float(row.get("ros_time_sec", 0.0))
                        abs_wz = abs(float(row.get("cmd_w", 0.0)))
                    except (TypeError, ValueError):
                        continue

                    dt = (t_sec - prev_t) if (prev_t is not None) else 0.10
                    valid_dt = 0.01 <= dt <= 0.35

                    for side_key, side_sign in (("l", -1.0), ("r", 1.0)):
                        try:
                            duty = float(row[f"duty_{side_key}"])
                            v_tgt = float(row[f"v_tgt_{side_key}"])
                            v_meas = float(row[f"v_meas_{side_key}"])
                            integ = float(row[f"integ_{side_key}"])
                        except (TypeError, ValueError):
                            prev_vtgt[side_key] = None
                            continue

                        if duty <= 0.0 or abs(v_tgt) < 0.005:
                            prev_vtgt[side_key] = None
                            slow_integ[side_key] = 0.98 * slow_integ[side_key]
                            continue

                        speed_tgt = abs(v_tgt)
                        dir_sign = 1.0 if v_tgt >= 0.0 else -1.0
                        speed_meas = v_meas if dir_sign > 0.0 else -v_meas

                        dv_col = f"dv_tgt_{side_key}"
                        if dv_col in row and row[dv_col] not in (None, ""):
                            dv_tgt = float(np.clip(float(row[dv_col]), -1.5, 1.5))
                        elif valid_dt and prev_vtgt[side_key] is not None:
                            dv_tgt = float(np.clip((speed_tgt - prev_vtgt[side_key]) / dt, -1.5, 1.5))
                        else:
                            dv_tgt = 0.0

                        prev_vtgt[side_key] = speed_tgt
                        slow_col = f"slow_integ_{side_key}"
                        if slow_col in row and row[slow_col] not in (None, ""):
                            slow_val = float(np.clip(float(row[slow_col]), -0.20, 0.20))
                        else:
                            slow_integ[side_key] = 0.92 * slow_integ[side_key] + 0.08 * float(np.clip(integ, -0.20, 0.20))
                            slow_val = slow_integ[side_key]

                        still_blend = math.exp(-((v_meas / STILL_BLEND_SIGMA) ** 2))
                        eff_ff = float(np.clip(duty - PID_KP * (speed_tgt - speed_meas), 0.0, MAX_PWM_CAP))

                        feats.append([
                            side_sign,
                            speed_tgt,
                            dir_sign,
                            abs_wz,
                            dv_tgt,
                            still_blend,
                            slow_val,
                        ])
                        targets.append(eff_ff)
                        run_ids.append(run_idx)

                        # Upweight clean steady-state observations directly
                        if abs(speed_tgt - speed_meas) <= 0.012 and abs(dv_tgt) <= 0.12:
                            feats.append(feats[-1])
                            targets.append(float(np.clip(duty, 0.0, MAX_PWM_CAP)))
                            run_ids.append(run_idx)

                    prev_t = t_sec
        except Exception:
            continue

    if not feats:
        return (
            np.empty((0, 7), dtype=np.float32),
            np.empty((0,), dtype=np.float32),
            np.empty((0,), dtype=np.int64),
            0,
        )
    return (
        np.asarray(feats, dtype=np.float32),
        np.asarray(targets, dtype=np.float32),
        np.asarray(run_ids, dtype=np.int64),
        len(feats),
    )


def _extract_calibrated_velocity_profiles(ws_root: str) -> List[Tuple[int, np.ndarray]]:
    """Load real (cmd_v, cmd_w, dv_body) active profiles grouped by run file."""
    files = sorted(glob.glob(os.path.join(ws_root, "logs", "navigation_run_*.csv")))
    runs: List[Tuple[int, np.ndarray]] = []
    for run_idx, path in enumerate(files):
        if os.path.basename(path) < CALIBRATED_RUN_MIN_NAME:
            continue
        seq = []
        try:
            with open(path, "r") as fh:
                prev_t: Optional[float] = None
                prev_v: Optional[float] = None
                for row in csv.DictReader(fh):
                    if row.get("state") != "NAVIGATING":
                        prev_t = None
                        prev_v = None
                        continue
                    t = float(row["ros_time_sec"])
                    v = float(row["cmd_v"])
                    w = float(row["cmd_w"])
                    if abs(v) < 0.005 and abs(w) < 0.005:
                        prev_t = t
                        prev_v = v
                        continue
                    dv = 0.0
                    if prev_t is not None and prev_v is not None and 0.02 <= (t - prev_t) <= 0.25:
                        dv = float(np.clip((v - prev_v) / (t - prev_t), -0.8, 0.8))
                    seq.append((v, w, dv))
                    prev_t = t
                    prev_v = v
        except Exception:
            continue
        if len(seq) >= 20:
            runs.append((run_idx, np.asarray(seq, dtype=np.float32)))
    return runs


def _profiles_to_wheel_features(
    rng: np.random.Generator,
    profiles: np.ndarray,
    run_ids_in: np.ndarray,
    symmetrize_lr: bool = True,
) -> Tuple[np.ndarray, np.ndarray]:
    """Convert body (v, w, dv) points into realistic 7-dim wheel feature vectors."""
    feats: List[List[float]] = []
    rids: List[int] = []
    half_l = 0.5 * WHEEL_SEPARATION

    for (v_cmd, w_cmd, dv_body), rid in zip(profiles, run_ids_in):
        abs_wz = float(abs(w_cmd))
        # Mix steady cruising (v_filt ~ speed_tgt), startup stiction ramp, and floor/battery bias
        mode_draw = float(rng.random())
        if mode_draw < 0.25:
            # Breakaway / low-speed stiction regime
            v_filt_ratio = float(rng.uniform(0.0, 0.35))
        elif mode_draw < 0.45:
            # Acceleration / transient ramp
            v_filt_ratio = float(rng.uniform(0.35, 0.90))
        else:
            # Nominal closed-loop tracking
            v_filt_ratio = float(rng.uniform(0.88, 1.06))

        slow_integ = float(rng.uniform(-0.15, 0.15)) if rng.random() < 0.70 else 0.0

        wheel_targets = [
            (-1.0, float(v_cmd - w_cmd * half_l)),
            (1.0, float(v_cmd + w_cmd * half_l)),
        ]
        for side_sign, v_whl in wheel_targets:
            if abs(v_whl) < 0.005:
                continue
            speed_tgt = abs(v_whl)
            dir_sign = 1.0 if v_whl >= 0.0 else -1.0
            v_filt = speed_tgt * v_filt_ratio * dir_sign
            still_blend = math.exp(-((v_filt / STILL_BLEND_SIGMA) ** 2))
            dv_whl = float(np.clip(dv_body * dir_sign + rng.normal(0.0, 0.08), -0.8, 0.8))

            row = [side_sign, speed_tgt, dir_sign, abs_wz, dv_whl, still_blend, slow_integ]
            feats.append(row)
            rids.append(int(rid))
            if symmetrize_lr:
                # Mirror side_sign to enforce strict L/R symmetry in bootstrap mode
                feats.append([-side_sign, speed_tgt, dir_sign, abs_wz, dv_whl, still_blend, slow_integ])
                rids.append(int(rid))

    return np.asarray(feats, dtype=np.float32), np.asarray(rids, dtype=np.int64)


def _generate_full_coverage_profiles(
    rng: np.random.Generator,
    n_episodes: int = 24,
    pts_per_ep: int = 220,
    start_run_id: int = 1000,
) -> Tuple[np.ndarray, np.ndarray]:
    """Generate full-envelope (v, w, dv) profiles covering [-0.20, 0.20] x [-0.50, 0.50]."""
    profs: List[np.ndarray] = []
    rids: List[int] = []
    for ep in range(n_episodes):
        rid = start_run_id + ep
        v = rng.uniform(-0.20, 0.20, size=pts_per_ep)
        w = rng.uniform(-0.50, 0.50, size=pts_per_ep)
        dv = rng.uniform(-0.80, 0.80, size=pts_per_ep)
        # Include dedicated low-speed breakaway & pure-pivot points in each episode
        n_low = pts_per_ep // 5
        v[:n_low] = rng.uniform(-0.04, 0.04, size=n_low)
        w[: n_low // 2] = rng.choice([-1.0, 1.0], size=n_low // 2) * rng.uniform(0.15, 0.50, size=n_low // 2)
        profs.append(np.column_stack((v, w, dv)).astype(np.float32))
        rids.extend([rid] * pts_per_ep)
    return np.vstack(profs), np.asarray(rids, dtype=np.int64)


def _split_by_run_id(run_ids: np.ndarray, val_frac: float = 0.25, seed: int = 42) -> Tuple[np.ndarray, np.ndarray]:
    unique_runs = np.unique(run_ids)
    if len(unique_runs) < 2:
        n = len(run_ids)
        split = int(n * (1.0 - val_frac))
        tr = np.zeros(n, dtype=bool)
        tr[:split] = True
        return tr, ~tr
    rng = np.random.default_rng(seed)
    perm = unique_runs.copy()
    rng.shuffle(perm)
    n_val = max(1, int(round(len(perm) * val_frac)))
    val_set = set(perm[:n_val].tolist())
    val_mask = np.array([int(r) in val_set for r in run_ids], dtype=bool)
    return ~val_mask, val_mask


def _build_bootstrap_dataset(ws_root: str, seed: int = 42) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Build train/val split from calibrated CSV velocity profiles + full-envelope coverage."""
    rng = np.random.default_rng(seed)
    cal_runs = _extract_calibrated_velocity_profiles(ws_root)

    all_profs: List[np.ndarray] = []
    all_rids: List[int] = []
    for rid, arr in cal_runs:
        all_profs.append(arr)
        all_rids.extend([rid] * len(arr))

    cov_profs, cov_rids = _generate_full_coverage_profiles(rng, n_episodes=24, pts_per_ep=220, start_run_id=1000)
    if all_profs:
        cal_mat = np.vstack(all_profs)
        cal_rid_arr = np.asarray(all_rids, dtype=np.int64)
        # Split calibrated CSV runs and coverage episodes independently by run_id
        tr_cal, va_cal = _split_by_run_id(cal_rid_arr, val_frac=0.25, seed=seed)
        tr_cov, va_cov = _split_by_run_id(cov_rids, val_frac=0.25, seed=seed + 1)

        X_tr_c, _ = _profiles_to_wheel_features(rng, cal_mat[tr_cal], cal_rid_arr[tr_cal], symmetrize_lr=True)
        X_va_c, _ = _profiles_to_wheel_features(rng, cal_mat[va_cal], cal_rid_arr[va_cal], symmetrize_lr=True)
        X_tr_g, _ = _profiles_to_wheel_features(rng, cov_profs[tr_cov], cov_rids[tr_cov], symmetrize_lr=True)
        X_va_g, _ = _profiles_to_wheel_features(rng, cov_profs[va_cov], cov_rids[va_cov], symmetrize_lr=True)

        X_tr = np.vstack((X_tr_c, X_tr_g))
        X_va = np.vstack((X_va_c, X_va_g))
    else:
        tr_cov, va_cov = _split_by_run_id(cov_rids, val_frac=0.25, seed=seed)
        X_tr, _ = _profiles_to_wheel_features(rng, cov_profs[tr_cov], cov_rids[tr_cov], symmetrize_lr=True)
        X_va, _ = _profiles_to_wheel_features(rng, cov_profs[va_cov], cov_rids[va_cov], symmetrize_lr=True)

    y_tr = _calibrated_physics_target(X_tr)
    y_va = _calibrated_physics_target(X_va)
    return X_tr, y_tr, X_va, y_va


def _build_synthetic_asymmetric_dataset(ws_root: str, seed: int = 123) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Simulate realistic +/- 1.8% L/R deadband asymmetry + battery sag + carpet drag."""
    rng = np.random.default_rng(seed)
    cov_profs, cov_rids = _generate_full_coverage_profiles(rng, n_episodes=32, pts_per_ep=240, start_run_id=2000)
    cal_runs = _extract_calibrated_velocity_profiles(ws_root)
    if cal_runs:
        cal_profs = np.vstack([a for _, a in cal_runs])
        cal_rids = np.asarray([rid for rid, a in cal_runs for _ in range(len(a))], dtype=np.int64)
        profs = np.vstack((cal_profs, cov_profs))
        rids = np.concatenate((cal_rids, cov_rids))
    else:
        profs = cov_profs
        rids = cov_rids

    tr_mask, va_mask = _split_by_run_id(rids, val_frac=0.25, seed=seed)
    # Do NOT symmetrize L/R here: each wheel keeps its authentic asymmetric hardware physics
    X_tr, _ = _profiles_to_wheel_features(rng, profs[tr_mask], rids[tr_mask], symmetrize_lr=False)
    X_va, _ = _profiles_to_wheel_features(rng, profs[va_mask], rids[va_mask], symmetrize_lr=False)

    def _asymmetric_hardware_plant(X: np.ndarray, noisy: bool) -> np.ndarray:
        side = X[:, 0]       # -1 left, +1 right
        spd = X[:, 1]
        dir_s = X[:, 2]
        abs_wz = X[:, 3]
        dv = X[:, 4]
        still = X[:, 5]
        slow_integ = X[:, 6]

        anchor = _compute_anchor(spd)
        kick = _compute_smooth_kick(spd, still)
        # +/- 1.8% L/R deadband asymmetry + minor slope asymmetry + directional backlash
        lr_deadband = np.where(side < 0.0, 1.8, -1.8) + np.where(side < 0.0, 4.0, -3.5) * spd
        dir_bias = np.where(dir_s < 0.0, 0.55, 0.0)
        # Nonlinear carpet viscous drag + caster scrub + battery voltage sag via slow_integ
        carpet_drag = 2.1 * np.tanh(spd / 0.08) + 14.0 * (spd ** 2)
        scrub = 1.35 * abs_wz + 0.65 * (abs_wz ** 2)
        battery_and_load = 38.0 * slow_integ + 0.9 * dv
        y = anchor + kick + lr_deadband + dir_bias + carpet_drag + scrub + battery_and_load
        if noisy:
            y = y + rng.normal(0.0, 0.18, size=len(y))
        return np.clip(y, 0.0, MAX_PWM_CAP).astype(np.float32)

    y_tr = _asymmetric_hardware_plant(X_tr, noisy=True)
    y_va = _asymmetric_hardware_plant(X_va, noisy=False)
    return X_tr, y_tr, X_va, y_va


def _compute_breakaway_step_jump(predict_fn) -> float:
    """Measure max PWM step jump across the v_filt = 0.008 m/s stiction boundary."""
    grid_rows = []
    v_filts = np.array([0.0075, 0.0085], dtype=np.float32)
    for speed in (0.02, 0.05, 0.08, 0.11):
        for side in (-1.0, 1.0):
            for vf in v_filts:
                sb = math.exp(-((vf / STILL_BLEND_SIGMA) ** 2))
                grid_rows.append([side, speed, 1.0, 0.0, 0.0, sb, 0.0])
    arr = np.asarray(grid_rows, dtype=np.float32)
    preds = predict_fn(arr).reshape(-1, 2)
    return float(np.max(np.abs(preds[:, 0] - preds[:, 1])))


def _measure_1sample_latency_ms(predict_one_fn, sample: np.ndarray, n_iters: int = 2000) -> float:
    for _ in range(100):
        predict_one_fn(sample)
    t0 = time.perf_counter()
    for _ in range(n_iters):
        predict_one_fn(sample)
    return (time.perf_counter() - t0) * 1000.0 / n_iters


def _train_ridge_residual(
    X_tr: np.ndarray,
    y_tr: np.ndarray,
    mean: np.ndarray,
    std: np.ndarray,
    l2_alpha: float = 5.0,
) -> Tuple[np.ndarray, float]:
    """Closed-form L2 ridge regression predicting linear residual around anchor."""
    z_tr = (X_tr - mean) / std
    anchor_tr = _compute_anchor(X_tr[:, 1])
    res_tr = y_tr - anchor_tr
    design = np.column_stack((z_tr, np.ones(len(z_tr), dtype=np.float64)))
    reg = np.eye(design.shape[1], dtype=np.float64) * l2_alpha
    reg[-1, -1] = 1e-6  # unpenalized intercept
    theta = np.linalg.solve(design.T @ design + reg, design.T @ res_tr.astype(np.float64))
    return theta[:-1].astype(np.float32), float(theta[-1])


def _train_compact_mlp(
    X_tr: np.ndarray,
    y_tr: np.ndarray,
    X_va: np.ndarray,
    y_va: np.ndarray,
    mean: np.ndarray,
    std: np.ndarray,
    h1: int,
    h2: int,
    epochs: int = 55,
    seed: int = 42,
    zero_side_col: bool = False,
) -> Tuple[Dict[str, np.ndarray], float]:
    """Train CompactFFMLP with cosine annealing and return best pure-NumPy weight dict."""
    torch.manual_seed(seed)
    np.random.seed(seed)

    z_tr = ((X_tr - mean) / std).astype(np.float32)
    z_va = ((X_va - mean) / std).astype(np.float32)
    anc_tr = _compute_anchor(X_tr[:, 1])
    anc_va = _compute_anchor(X_va[:, 1])

    model = CompactFFMLP(in_dim=X_tr.shape[1], h1=h1, h2=h2, residual_bound=RESIDUAL_BOUND)
    dl = DataLoader(
        TensorDataset(torch.from_numpy(z_tr), torch.from_numpy(anc_tr), torch.from_numpy(y_tr)),
        batch_size=256,
        shuffle=True,
    )
    opt = torch.optim.AdamW(model.parameters(), lr=4e-3, weight_decay=2e-4)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=epochs)

    t0 = time.perf_counter()
    best_rmse = float("inf")
    best_sd: Optional[Dict[str, np.ndarray]] = None

    z_va_t = torch.from_numpy(z_va)
    anc_va_t = torch.from_numpy(anc_va)
    y_va_c = np.clip(y_va, 0.0, MAX_PWM_CAP)

    for ep in range(epochs):
        model.train()
        for bz, ba, by in dl:
            opt.zero_grad()
            pred = model(bz, ba)
            loss = torch.nn.functional.smooth_l1_loss(pred, by, beta=0.25)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(model.parameters(), 2.0)
            opt.step()
        sched.step()

        if (ep % 3 == 2) or (ep == epochs - 1):
            model.eval()
            with torch.no_grad():
                vp = torch.clamp(model(z_va_t, anc_va_t), 0.0, MAX_PWM_CAP).numpy()
            rmse = float(np.sqrt(np.mean((vp - y_va_c) ** 2)))
            if rmse < best_rmse:
                best_rmse = rmse
                best_sd = {k: v.detach().cpu().numpy().copy() for k, v in model.state_dict().items()}

    train_sec = time.perf_counter() - t0
    assert best_sd is not None
    w1 = best_sd["fc1.weight"].astype(np.float32)
    if zero_side_col:
        # Strictly guarantee zero unverified L/R asymmetry in bootstrap deployment
        w1[:, 0] = 0.0

    weights = {
        "mean": mean.astype(np.float32),
        "std": std.astype(np.float32),
        "w1": w1,
        "b1": best_sd["fc1.bias"].astype(np.float32),
        "w2": best_sd["fc2.weight"].astype(np.float32),
        "b2": best_sd["fc2.bias"].astype(np.float32),
        "w3": best_sd["fc3.weight"].astype(np.float32),
        "b3": best_sd["fc3.bias"].astype(np.float32),
        "ff_offset": np.float32(FF_OFFSET),
        "ff_slope": np.float32(FF_SLOPE),
        "breakaway_pwm": np.float32(BREAKAWAY_PWM),
        "max_pwm_cap": np.float32(MAX_PWM_CAP),
        "wheel_separation": np.float32(WHEEL_SEPARATION),
        "still_blend_sigma": np.float32(STILL_BLEND_SIGMA),
        "residual_bound": np.float32(RESIDUAL_BOUND),
    }
    return weights, train_sec


def _compute_regression_metrics(
    name: str,
    preds: np.ndarray,
    targets: np.ndarray,
    X_val: np.ndarray,
    predict_fn,
    one_fn,
    train_sec: float,
) -> Dict[str, float]:
    err = preds - targets
    rmse = float(np.sqrt(np.mean(err ** 2)))
    mae = float(np.mean(np.abs(err)))
    max_err = float(np.max(np.abs(err)))

    # L/R differential accuracy on paired opposite-side predictions
    left_mask = X_val[:, 0] < 0.0
    right_mask = X_val[:, 0] > 0.0
    lr_bias_diff = float(np.mean(preds[right_mask]) - np.mean(preds[left_mask])) if (left_mask.any() and right_mask.any()) else 0.0
    target_lr_diff = float(np.mean(targets[right_mask]) - np.mean(targets[left_mask])) if (left_mask.any() and right_mask.any()) else 0.0

    step_jump = _compute_breakaway_step_jump(predict_fn)
    infer_ms = _measure_1sample_latency_ms(one_fn, X_val[0:1])

    metrics = {
        "rmse_pwm": round(rmse, 4),
        "mae_pwm": round(mae, 4),
        "max_err_pwm": round(max_err, 4),
        "breakaway_step_jump_pwm": round(step_jump, 4),
        "lr_mean_diff_pwm": round(lr_bias_diff, 4),
        "target_lr_mean_diff_pwm": round(target_lr_diff, 4),
        "train_sec": round(train_sec, 3),
        "infer_1sample_ms": round(infer_ms, 5),
    }
    print(
        f"[FF_EVAL] {name:24s} | RMSE={metrics['rmse_pwm']:.4f}% | MAE={metrics['mae_pwm']:.4f}% | "
        f"Max={metrics['max_err_pwm']:.4f}% | StepJump={metrics['breakaway_step_jump_pwm']:.3f}% | "
        f"LR_diff={metrics['lr_mean_diff_pwm']:+.3f}% (tgt {metrics['target_lr_mean_diff_pwm']:+.3f}%) | "
        f"{metrics['infer_1sample_ms']:.5f} ms",
        flush=True,
    )
    return metrics


def _run_suite_on_split(
    suite_label: str,
    X_tr: np.ndarray,
    y_tr: np.ndarray,
    X_va: np.ndarray,
    y_va: np.ndarray,
    epochs: int,
    zero_side_col: bool,
) -> Tuple[Dict[str, Dict], str, Dict[str, np.ndarray]]:
    print(f"\n[MOTOR_FF] === {suite_label} (train={len(X_tr)}, val={len(X_va)}) ===", flush=True)
    mean = np.mean(X_tr, axis=0).astype(np.float32)
    std = np.maximum(np.std(X_tr, axis=0), 1e-4).astype(np.float32)

    benchmarks: Dict[str, Dict] = {}

    # 1. FixedLinearBaseline
    pred_lin = _fixed_linear_baseline_predict(X_va)
    benchmarks["FixedLinearBaseline"] = _compute_regression_metrics(
        "FixedLinearBaseline",
        pred_lin,
        y_va,
        X_va,
        _fixed_linear_baseline_predict,
        lambda x: _fixed_linear_baseline_predict(x)[0],
        0.0,
    )

    # 2. RidgeAffineResidual
    t0 = time.perf_counter()
    rw, rb = _train_ridge_residual(X_tr, y_tr, mean, std, l2_alpha=5.0)
    ridge_sec = time.perf_counter() - t0

    def _ridge_pred(X_in: np.ndarray) -> np.ndarray:
        z = (X_in - mean) / std
        return np.clip(_compute_anchor(X_in[:, 1]) + z @ rw + rb, 0.0, MAX_PWM_CAP).astype(np.float32)

    pred_ridge = _ridge_pred(X_va)
    benchmarks["RidgeAffineResidual"] = _compute_regression_metrics(
        "RidgeAffineResidual",
        pred_ridge,
        y_va,
        X_va,
        _ridge_pred,
        lambda x: float(_ridge_pred(x)[0]),
        ridge_sec,
    )

    # 3 & 4. CompactFF_MLP_16_8 and CompactFF_MLP_24_12
    candidates: List[Tuple[float, str, Dict[str, np.ndarray]]] = []
    for name, (h1, h2) in (("CompactFF_MLP_16_8", (16, 8)), ("CompactFF_MLP_24_12", (24, 12))):
        weights, tr_sec = _train_compact_mlp(
            X_tr,
            y_tr,
            X_va,
            y_va,
            mean,
            std,
            h1=h1,
            h2=h2,
            epochs=epochs,
            seed=42,
            zero_side_col=zero_side_col,
        )
        preds = _eval_mlp_numpy(X_va, weights)
        m = _compute_regression_metrics(
            name,
            preds,
            y_va,
            X_va,
            lambda x, w=weights: _eval_mlp_numpy(x, w),
            lambda x, w=weights: float(_eval_mlp_numpy(x, w)[0]),
            tr_sec,
        )
        benchmarks[name] = m
        # Tiny parsimony tie-breaker favors 16_8 when RMSE is virtually identical
        param_count = h1 * 7 + h1 + h2 * h1 + h2 + h2 + 1
        score = m["rmse_pwm"] + 0.005 * (param_count / 1000.0)
        candidates.append((score, name, weights))

    candidates.sort(key=lambda item: item[0])
    _, best_name, best_weights = candidates[0]
    print(f"[SELECTED_FF:{suite_label}] Winner = {best_name} (RMSE={benchmarks[best_name]['rmse_pwm']:.4f}%)", flush=True)
    return benchmarks, best_name, best_weights


def train_and_export(ws_root: str, epochs: int = 55) -> Dict:
    json_out = os.path.join(ws_root, "src", "agv_description", "config", "motor_feedforward.json")
    npz_out = os.path.join(ws_root, "src", "agv_navigation", "models", "motor_feedforward.npz")
    meta_out = os.path.join(ws_root, "src", "agv_navigation", "models", "model_metadata.json")
    os.makedirs(os.path.dirname(json_out), exist_ok=True)
    os.makedirs(os.path.dirname(npz_out), exist_ok=True)

    X_real, y_real, rids_real, n_real = _load_real_motor_telemetry(ws_root)
    if n_real >= REAL_TELEMETRY_MIN_ROWS:
        mode = "real_hardware"
        tr_m, va_m = _split_by_run_id(rids_real, val_frac=0.25, seed=42)
        X_tr_r, y_tr_r = X_real[tr_m], y_real[tr_m]
        X_va_r, y_va_r = X_real[va_m], y_real[va_m]
        # 15% physics anchor regularization for unseen speeds/regimes
        X_boot_tr, y_boot_tr, _, _ = _build_bootstrap_dataset(ws_root, seed=42)
        n_reg = max(1, int(0.15 * len(X_tr_r)))
        rng = np.random.default_rng(42)
        reg_idx = rng.choice(len(X_boot_tr), size=min(n_reg, len(X_boot_tr)), replace=False)
        X_tr_main = np.vstack((X_tr_r, X_boot_tr[reg_idx]))
        y_tr_main = np.concatenate((y_tr_r, y_boot_tr[reg_idx]))
        X_va_main, y_va_main = X_va_r, y_va_r
        zero_side = False
    else:
        mode = "calibrated_bootstrap"
        X_tr_main, y_tr_main, X_va_main, y_va_main = _build_bootstrap_dataset(ws_root, seed=42)
        zero_side = True

    print(f"[MOTOR_FF] Operating mode = '{mode}' (real /motor_telemetry rows = {n_real})", flush=True)
    main_bench, best_name, best_weights = _run_suite_on_split(
        f"Primary ({mode})",
        X_tr_main,
        y_tr_main,
        X_va_main,
        y_va_main,
        epochs=epochs,
        zero_side_col=zero_side,
    )

    # Independent Synthetic Asymmetric Hardware Adaptation Benchmark
    X_tr_asym, y_tr_asym, X_va_asym, y_va_asym = _build_synthetic_asymmetric_dataset(ws_root, seed=123)
    asym_bench, asym_best_name, _ = _run_suite_on_split(
        "Synthetic Asymmetric Hardware Adaptation (+/-1.8% L/R + Sag + Drag)",
        X_tr_asym,
        y_tr_asym,
        X_va_asym,
        y_va_asym,
        epochs=epochs,
        zero_side_col=False,
    )

    # Verify exact symmetry in calibrated_bootstrap mode
    if mode == "calibrated_bootstrap":
        test_l = X_va_main[:128].copy()
        test_r = test_l.copy()
        test_l[:, 0] = -1.0
        test_r[:, 0] = 1.0
        max_lr_asym = float(np.max(np.abs(_eval_mlp_numpy(test_l, best_weights) - _eval_mlp_numpy(test_r, best_weights))))
        print(f"[MOTOR_FF] Bootstrap L/R max asymmetry check = {max_lr_asym:.8f}% PWM", flush=True)
    else:
        max_lr_asym = None

    h1 = int(best_weights["w1"].shape[0])
    h2 = int(best_weights["w2"].shape[0])

    # Export pure-JSON configuration for zero-NumPy Raspberry Pi 5 runtime
    json_payload = {
        "format_version": 1,
        "mode": mode,
        "selected_model": best_name,
        "feature_names": list(MOTOR_FF_FEATURE_NAMES),
        "hidden_dims": [h1, h2],
        "ff_offset": float(FF_OFFSET),
        "ff_slope": float(FF_SLOPE),
        "breakaway_pwm": float(BREAKAWAY_PWM),
        "max_pwm_cap": float(MAX_PWM_CAP),
        "wheel_separation": float(WHEEL_SEPARATION),
        "still_blend_sigma": float(STILL_BLEND_SIGMA),
        "residual_bound": float(RESIDUAL_BOUND),
        "mean": [float(v) for v in best_weights["mean"].tolist()],
        "std": [float(v) for v in best_weights["std"].tolist()],
        "w1": [[float(x) for x in row] for row in best_weights["w1"].tolist()],
        "b1": [float(v) for v in best_weights["b1"].tolist()],
        "w2": [[float(x) for x in row] for row in best_weights["w2"].tolist()],
        "b2": [float(v) for v in best_weights["b2"].tolist()],
        "w3": [[float(x) for x in row] for row in best_weights["w3"].tolist()],
        "b3": [float(v) for v in best_weights["b3"].tolist()],
    }
    with open(json_out, "w") as f:
        json.dump(json_payload, f, indent=2)

    # Export pure numeric/unicode NumPy .npz (NO pickle / object arrays)
    np.savez(
        npz_out,
        mode=np.array(mode),
        selected_model=np.array(best_name),
        feature_names=np.array(MOTOR_FF_FEATURE_NAMES),
        mean=best_weights["mean"].astype(np.float32),
        std=best_weights["std"].astype(np.float32),
        w1=best_weights["w1"].astype(np.float32),
        b1=best_weights["b1"].astype(np.float32),
        w2=best_weights["w2"].astype(np.float32),
        b2=best_weights["b2"].astype(np.float32),
        w3=best_weights["w3"].astype(np.float32),
        b3=best_weights["b3"].astype(np.float32),
        ff_offset=np.float32(FF_OFFSET),
        ff_slope=np.float32(FF_SLOPE),
        breakaway_pwm=np.float32(BREAKAWAY_PWM),
        max_pwm_cap=np.float32(MAX_PWM_CAP),
        wheel_separation=np.float32(WHEEL_SEPARATION),
        still_blend_sigma=np.float32(STILL_BLEND_SIGMA),
        residual_bound=np.float32(RESIDUAL_BOUND),
    )

    # Parity check between NumPy .npz and pure-Python JSON forward pass
    np_preds = _eval_mlp_numpy(X_va_main[:64], best_weights)
    py_preds = np.array([_eval_mlp_pure_python(row.tolist(), json_payload) for row in X_va_main[:64]], dtype=np.float32)
    parity_err = float(np.max(np.abs(np_preds - py_preds)))
    print(f"[MOTOR_FF] NumPy vs pure-Python JSON max abs diff = {parity_err:.2e}% PWM", flush=True)

    # Preserve existing keys in model_metadata.json
    meta = {}
    if os.path.exists(meta_out):
        with open(meta_out, "r") as f:
            meta = json.load(f)

    meta["motor_feedforward"] = {
        "mode": mode,
        "real_telemetry_rows_found": int(n_real),
        "feature_names": list(MOTOR_FF_FEATURE_NAMES),
        "selected_model": best_name,
        "hidden_dims": [h1, h2],
        "train_samples": int(len(X_tr_main)),
        "val_samples": int(len(X_va_main)),
        "lr_symmetry_verified_max_diff_pwm": round(max_lr_asym, 8) if max_lr_asym is not None else None,
        "numpy_vs_json_max_diff_pwm": float(f"{parity_err:.2e}"),
        "physics_anchor": {
            "ff_offset": FF_OFFSET,
            "ff_slope": FF_SLOPE,
            "breakaway_pwm": BREAKAWAY_PWM,
            "max_pwm_cap": MAX_PWM_CAP,
            "wheel_separation": WHEEL_SEPARATION,
            "still_blend_sigma": STILL_BLEND_SIGMA,
            "residual_bound": RESIDUAL_BOUND,
        },
        "benchmarks": main_bench,
        "synthetic_asymmetric_adaptation": {
            "selected_model": asym_best_name,
            "train_samples": int(len(X_tr_asym)),
            "val_samples": int(len(X_va_asym)),
            "benchmarks": asym_bench,
        },
    }
    with open(meta_out, "w") as f:
        json.dump(meta, f, indent=2)

    print(f"[MOTOR_FF] Exported JSON -> {json_out}")
    print(f"[MOTOR_FF] Exported NPZ  -> {npz_out}")
    print(f"[MOTOR_FF] Updated meta  -> {meta_out}")
    return meta["motor_feedforward"]


def main():
    parser = argparse.ArgumentParser(description="Train & export Learned Motor Feedforward MLP")
    parser.add_argument("--ws-root", default=os.path.expanduser("~/AMR/AMR-main"))
    parser.add_argument("--epochs", type=int, default=55)
    args = parser.parse_args()
    train_and_export(args.ws_root, epochs=args.epochs)


if __name__ == "__main__":
    main()
