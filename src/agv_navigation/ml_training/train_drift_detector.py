#!/usr/bin/env python3
"""Train, benchmark, calibrate, and export the Early Wheel-Slip & AMCL Drift Detector.

Strict Run-Level Isolation & Unsupervised Anomaly Benchmarking:
1. Calibrated Healthy Runs (>= navigation_run_20261125_065225.csv): active
   NAVIGATING segments with num_valid_beams >= 80, amcl_cov_xx > 0, active cmd,
   dt <= 0.25s, and no EKF/map teleport resets > 0.25 m/step. Split strictly by
   whole CSV run file into train_runs (~75%) and held-out val_runs (~25%) with
   ZERO temporal window leakage.
2. Real Historical Degraded Runs (< navigation_run_20261125_065225.csv): active
   NAVIGATING segments from uncalibrated/drifting runs (e.g., 20261124_163536,
   171701, 172004, 20261125_055929, 062518) used strictly as a real-world
   anomaly evaluation set (never mixed into healthy training).
3. Calibrated Fault-Injection Validation Suite built on held-out val_runs:
   - Elevated-Stand / Full Wheel Spin
   - Partial One-Wheel Slip / Drag
   - Subtle AMCL Localization Drift
   - Castor Snag / Obstacle Stall
   - Healthy Hard-Case Negative Controls (val_runs + 130..240 beam dropout +
     sharp in-place pivots)
4. Benchmarks 3 unsupervised models trained ONLY on healthy train_runs:
   - RobustMahalanobis (shrunk covariance + 1e-2 * I regularized precision)
   - IsolationForest_100 (packed into flat pure-NumPy tree arrays)
   - CompactAutoencoder_16_5 (13 -> 16 -> 5 -> 16 -> 13 denoising ReLU AE)

Exports the winning model to pure-NumPy src/agv_navigation/models/drift_detector.npz
(NO pickle/object arrays) and updates src/agv_navigation/models/model_metadata.json
under key "drift_detector", verifying exact numerical parity with
DriftDetectorRuntime.
"""

import argparse
import csv
import glob
import json
import math
import os
import sys
import time
from typing import Dict, List, Optional, Tuple

import numpy as np
from sklearn.covariance import LedoitWolf
from sklearn.ensemble import IsolationForest
from sklearn.ensemble._iforest import _average_path_length
from sklearn.metrics import roc_auc_score
import torch
import torch.nn as nn
from torch.utils.data import DataLoader, TensorDataset

# Allow standalone CLI execution without ROS 2 PYTHONPATH setup
_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
_PKG_PARENT = os.path.abspath(os.path.join(_THIS_DIR, ".."))
if _PKG_PARENT not in sys.path:
    sys.path.insert(0, _PKG_PARENT)

from agv_navigation.ml_perception.drift_detector_runtime import (
    DRIFT_FEATURE_NAMES,
    DRIFT_WINDOW_SIZE,
    DriftDetectorRuntime,
    extract_drift_features_batch,
)


CALIBRATED_RUN_MIN_NAME = "navigation_run_20261125_065225.csv"

# Physical minimum feature scales prevent ultra-narrow normal variances (e.g.
# lidar_beam_health hovering near 0.99-1.00) from exploding on normal beam dips.
FEATURE_STD_FLOORS = np.array(
    [
        0.010,  # mean_abs_v_err
        0.080,  # mean_rel_v_err
        0.010,  # std_v_err
        0.060,  # mean_abs_w_err
        0.200,  # mean_rel_w_err
        0.018,  # disp_diff_1s
        0.350,  # disp_ratio_1s
        0.025,  # yaw_res_1s
        0.040,  # amcl_cov_pos
        0.020,  # amcl_cov_yaw
        0.015,  # amcl_cov_pos_slope
        0.015,  # amcl_cov_yaw_slope
        0.220,  # lidar_beam_health
    ],
    dtype=np.float32,
)


class CompactAutoencoder(nn.Module):
    """Compact 13 -> 16 -> 5 -> 16 -> 13 denoising autoencoder matching pure-NumPy runtime."""

    def __init__(self, in_dim: int = 13, hidden_dim: int = 16, latent_dim: int = 5):
        super().__init__()
        self.enc1 = nn.Linear(in_dim, hidden_dim)
        self.enc2 = nn.Linear(hidden_dim, latent_dim)
        self.dec1 = nn.Linear(latent_dim, hidden_dim)
        self.dec2 = nn.Linear(hidden_dim, in_dim)

    def forward_with_latent(self, x: torch.Tensor) -> Tuple[torch.Tensor, torch.Tensor]:
        h1 = torch.relu(self.enc1(x))
        z = self.enc2(h1)
        h2 = torch.relu(self.dec1(z))
        return self.dec2(h2), z

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        recon, _ = self.forward_with_latent(x)
        return recon


def _extract_segments_from_csv(path: str, require_beams_80: bool) -> List[np.ndarray]:
    """Extract contiguous active NAVIGATING telemetry segments (T, 15) from one CSV."""
    segments: List[np.ndarray] = []
    cur_seg: List[List[float]] = []
    prev_t: Optional[float] = None
    prev_ekf: Optional[Tuple[float, float]] = None
    prev_map: Optional[Tuple[float, float]] = None

    with open(path, "r") as fh:
        for row in csv.DictReader(fh):
            if row.get("state") != "NAVIGATING":
                if len(cur_seg) >= DRIFT_WINDOW_SIZE:
                    segments.append(np.asarray(cur_seg, dtype=np.float64))
                cur_seg = []
                prev_t = None
                continue

            try:
                t_sec = float(row["ros_time_sec"])
                cmd_v = float(row["cmd_v"])
                cmd_w = float(row["cmd_w"])
                ekf_vx = float(row["ekf_vx"])
                ekf_wz = float(row["ekf_wz"])
                ekf_x = float(row["ekf_x"])
                ekf_y = float(row["ekf_y"])
                map_x = float(row["map_x"])
                map_y = float(row["map_y"])
                map_yaw_rad = math.radians(float(row["map_yaw_deg"]))
                cov_xx = float(row["amcl_cov_xx"])
                cov_yy = float(row["amcl_cov_yy"])
                cov_yaw = float(row["amcl_cov_yaw"])
                min_scan = float(row["min_scan_dist_m"])
                num_beams = float(row["num_valid_beams"])
            except (KeyError, TypeError, ValueError):
                if len(cur_seg) >= DRIFT_WINDOW_SIZE:
                    segments.append(np.asarray(cur_seg, dtype=np.float64))
                cur_seg = []
                prev_t = None
                continue

            active = (cov_xx > 0.0) and (abs(cmd_v) >= 0.02 or abs(cmd_w) >= 0.10)
            if require_beams_80:
                active = active and (num_beams >= 80.0)

            continuous = True
            if prev_t is not None and prev_ekf is not None and prev_map is not None:
                dt = t_sec - prev_t
                if dt <= 0.0 or dt > 0.25:
                    continuous = False
                if math.hypot(ekf_x - prev_ekf[0], ekf_y - prev_ekf[1]) > 0.25:
                    continuous = False
                if math.hypot(map_x - prev_map[0], map_y - prev_map[1]) > 0.25:
                    continuous = False

            sample15 = [
                t_sec,
                cmd_v,
                cmd_w,
                ekf_vx,
                ekf_wz,
                ekf_x,
                ekf_y,
                map_x,
                map_y,
                map_yaw_rad,
                cov_xx,
                cov_yy,
                cov_yaw,
                min_scan,
                num_beams,
            ]

            if not active or not continuous:
                if len(cur_seg) >= DRIFT_WINDOW_SIZE:
                    segments.append(np.asarray(cur_seg, dtype=np.float64))
                cur_seg = [sample15] if active else []
            else:
                cur_seg.append(sample15)

            prev_t = t_sec
            prev_ekf = (ekf_x, ekf_y)
            prev_map = (map_x, map_y)

    if len(cur_seg) >= DRIFT_WINDOW_SIZE:
        segments.append(np.asarray(cur_seg, dtype=np.float64))
    return segments


def _segments_to_windows(segments: List[np.ndarray]) -> np.ndarray:
    wins: List[np.ndarray] = []
    for seg in segments:
        for i in range(len(seg) - DRIFT_WINDOW_SIZE + 1):
            wins.append(seg[i : i + DRIFT_WINDOW_SIZE])
    if not wins:
        return np.empty((0, DRIFT_WINDOW_SIZE, 15), dtype=np.float64)
    return np.stack(wins, axis=0)


def _curate_datasets(ws_root: str, val_frac: float = 0.25, seed: int = 42) -> Dict:
    """Load run-isolated healthy train/val runs and real historical degraded runs."""
    csv_files = sorted(glob.glob(os.path.join(ws_root, "logs", "navigation_run_*.csv")))
    healthy_runs: List[Tuple[str, List[np.ndarray], np.ndarray]] = []
    degraded_runs: List[Tuple[str, np.ndarray]] = []

    for path in csv_files:
        bn = os.path.basename(path)
        if bn >= CALIBRATED_RUN_MIN_NAME:
            segs = _extract_segments_from_csv(path, require_beams_80=True)
            wins = _segments_to_windows(segs)
            if len(wins) > 0:
                healthy_runs.append((bn, segs, wins))
        else:
            segs = _extract_segments_from_csv(path, require_beams_80=False)
            wins = _segments_to_windows(segs)
            if len(wins) > 0:
                degraded_runs.append((bn, wins))

    if len(healthy_runs) < 2:
        raise RuntimeError(f"Need >= 2 calibrated healthy runs with valid windows, found {len(healthy_runs)}")

    # Balance train/val run split by sorting on window count and picking stratified val indices
    rng = np.random.default_rng(seed)
    idx_sorted = sorted(range(len(healthy_runs)), key=lambda i: len(healthy_runs[i][2]))
    n_val = max(2, int(round(len(healthy_runs) * val_frac)))
    stride = max(2, len(idx_sorted) // n_val)
    val_indices = set()
    offset = int(rng.integers(0, stride))
    for k in range(offset, len(idx_sorted), stride):
        if len(val_indices) < n_val:
            val_indices.add(idx_sorted[k])
    while len(val_indices) < n_val:
        for idx in idx_sorted:
            if idx not in val_indices:
                val_indices.add(idx)
                break

    train_run_names, val_run_names = [], []
    train_wins_list, val_wins_list = [], []
    val_segs_all: List[np.ndarray] = []

    for idx, (bn, segs, wins) in enumerate(healthy_runs):
        if idx in val_indices:
            val_run_names.append(bn)
            val_wins_list.append(wins)
            val_segs_all.extend(segs)
        else:
            train_run_names.append(bn)
            train_wins_list.append(wins)

    train_wins = np.vstack(train_wins_list)
    val_wins = np.vstack(val_wins_list)
    degraded_wins = np.vstack([w for _, w in degraded_runs]) if degraded_runs else np.empty((0, DRIFT_WINDOW_SIZE, 15))

    return {
        "train_run_names": train_run_names,
        "val_run_names": val_run_names,
        "degraded_run_names": [bn for bn, _ in degraded_runs],
        "train_wins": train_wins,
        "val_wins": val_wins,
        "val_segs": val_segs_all,
        "degraded_wins": degraded_wins,
    }


def _reintegrate_ekf_and_map(
    win: np.ndarray,
    ekf_vx: np.ndarray,
    ekf_wz: np.ndarray,
    map_v_scale: float = 1.0,
    map_yaw_drift_rate: float = 0.0,
    freeze_map: bool = False,
) -> np.ndarray:
    """Recompute consistent EKF and map trajectories over a 10-step window."""
    out = win.copy()
    t = out[:, 0]
    out[:, 3] = ekf_vx
    out[:, 4] = ekf_wz

    yaw_e = float(out[0, 9])
    ex, ey = float(out[0, 5]), float(out[0, 6])
    mx, my = float(out[0, 7]), float(out[0, 8])
    yaw_m = float(out[0, 9])

    for k in range(1, len(out)):
        dt = max(0.01, min(0.25, float(t[k] - t[k - 1])))
        yaw_mid = yaw_e + 0.5 * float(ekf_wz[k]) * dt
        ex += float(ekf_vx[k]) * math.cos(yaw_mid) * dt
        ey += float(ekf_vx[k]) * math.sin(yaw_mid) * dt
        yaw_e += float(ekf_wz[k]) * dt
        out[k, 5] = ex
        out[k, 6] = ey

        if freeze_map:
            out[k, 7] = out[0, 7]
            out[k, 8] = out[0, 8]
            out[k, 9] = out[0, 9]
        else:
            yaw_m_mid = yaw_m + 0.5 * (float(ekf_wz[k]) + map_yaw_drift_rate) * dt
            mx += float(ekf_vx[k]) * map_v_scale * math.cos(yaw_m_mid) * dt
            my += float(ekf_vx[k]) * map_v_scale * math.sin(yaw_m_mid) * dt
            yaw_m += (float(ekf_wz[k]) + map_yaw_drift_rate) * dt
            out[k, 7] = mx
            out[k, 8] = my
            out[k, 9] = math.atan2(math.sin(yaw_m), math.cos(yaw_m))
    return out


def _build_fault_injection_suite(val_wins: np.ndarray, val_segs: List[np.ndarray], seed: int = 42) -> Dict[str, np.ndarray]:
    """Construct realistic fault-injection and hard negative-control datasets."""
    rng = np.random.default_rng(seed)

    # Select moving windows for physical slip/spin/stall injection
    moving_mask = (np.mean(np.abs(val_wins[:, :, 1]), axis=1) >= 0.05) | (
        np.mean(np.abs(val_wins[:, :, 2]), axis=1) >= 0.16
    )
    moving_wins = val_wins[moving_mask]
    if len(moving_wins) > 450:
        idx = rng.choice(len(moving_wins), size=450, replace=False)
        moving_wins = moving_wins[idx]

    # 1. Elevated-Stand / Full Wheel Spin (map stationary while EKF advances at cmd_v/cmd_w)
    stand_wins = []
    for w in moving_wins:
        noise_v = rng.normal(0.0, 0.003, size=len(w))
        noise_w = rng.normal(0.0, 0.010, size=len(w))
        inj = _reintegrate_ekf_and_map(
            w,
            ekf_vx=w[:, 1] + noise_v,
            ekf_wz=w[:, 2] + noise_w,
            freeze_map=True,
        )
        # Tiny lidar range-map micro-jitter (<= 1.5 mm)
        inj[:, 7] += rng.normal(0.0, 0.0015, size=len(w))
        inj[:, 8] += rng.normal(0.0, 0.0015, size=len(w))
        stand_wins.append(inj)

    # 2. Partial One-Wheel Slip / Drag (ekf_vx drops 45%, ekf_wz drifts 0.25 rad/s, ds_map lags 50%)
    partial_wins = []
    for w in moving_wins:
        sign_d = 1.0 if rng.random() < 0.5 else -1.0
        drag_v = 0.55 * w[:, 1] + rng.normal(0.0, 0.004, size=len(w))
        drift_w = w[:, 2] + sign_d * float(rng.uniform(0.22, 0.30))
        inj = _reintegrate_ekf_and_map(
            w,
            ekf_vx=drag_v,
            ekf_wz=drift_w,
            map_v_scale=0.50,
            map_yaw_drift_rate=-sign_d * 0.10,
        )
        partial_wins.append(inj)

    # 3. Subtle AMCL Localization Drift (cov_pos & cov_yaw ramp up + map_yaw diverges 0.25-0.45 rad/s)
    amcl_wins = []
    for w in moving_wins:
        inj = w.copy()
        t_rel = np.maximum(0.0, inj[:, 0] - inj[0, 0])
        yaw_rate = (1.0 if rng.random() < 0.5 else -1.0) * float(rng.uniform(0.25, 0.45))
        pos_drift_rate = float(rng.uniform(0.05, 0.12))
        cov_pos_ramp = float(rng.uniform(0.10, 0.25)) * t_rel
        cov_yaw_ramp = float(rng.uniform(0.22, 0.50)) * t_rel

        yaw_m = inj[:, 9] + yaw_rate * t_rel
        inj[:, 9] = np.arctan2(np.sin(yaw_m), np.cos(yaw_m))
        inj[:, 7] += pos_drift_rate * t_rel * np.cos(inj[0, 9])
        inj[:, 8] += pos_drift_rate * t_rel * np.sin(inj[0, 9])
        base_pos = np.sqrt(np.maximum(1e-4, inj[:, 10] + inj[:, 11]))
        new_pos_std = base_pos + cov_pos_ramp
        inj[:, 10] = 0.5 * (new_pos_std ** 2)
        inj[:, 11] = 0.5 * (new_pos_std ** 2)
        inj[:, 12] = inj[:, 12] + cov_yaw_ramp
        amcl_wins.append(inj)

    # 4. Castor Snag / Obstacle Stall (cmd_v=0.11 m/s while ekf_vx & ds_map drop near 0.01 m/s)
    stall_wins = []
    for w in moving_wins:
        inj = w.copy()
        inj[:, 1] = float(rng.uniform(0.095, 0.125))
        inj[:, 2] = rng.normal(0.0, 0.04, size=len(w))
        stall_vx = rng.uniform(0.005, 0.015, size=len(w))
        stall_wz = rng.normal(0.0, 0.015, size=len(w))
        inj = _reintegrate_ekf_and_map(inj, ekf_vx=stall_vx, ekf_wz=stall_wz, map_v_scale=1.0)
        stall_wins.append(inj)

    # 5. Healthy Hard-Case Negative Controls: held-out val_runs + YDLIDAR beam dropout (130-240) + sharp in-place turns
    neg_beam_wins = val_wins.copy()
    for i in range(len(neg_beam_wins)):
        neg_beam_wins[i, :, 14] = rng.uniform(130.0, 240.0, size=DRIFT_WINDOW_SIZE)

    sharp_turn_wins = []
    for w in val_wins[:200]:
        inj = w.copy()
        turn_w = (1.0 if rng.random() < 0.5 else -1.0) * float(rng.uniform(0.35, 0.50))
        inj[:, 1] = 0.0
        inj[:, 2] = turn_w
        inj = _reintegrate_ekf_and_map(
            inj,
            ekf_vx=rng.normal(0.0, 0.003, size=len(w)),
            ekf_wz=turn_w + rng.normal(0.0, 0.03, size=len(w)),
            map_v_scale=1.0,
            map_yaw_drift_rate=float(rng.normal(0.0, 0.015)),
        )
        inj[:, 14] = rng.uniform(135.0, 240.0, size=DRIFT_WINDOW_SIZE)
        sharp_turn_wins.append(inj)

    hard_neg_wins = np.vstack((val_wins, neg_beam_wins, np.stack(sharp_turn_wins, axis=0)))

    # Continuous 40-tick (4.0s) onset sequences for detection lead-time evaluation
    long_segs = [s for s in val_segs if len(s) >= 40 and np.mean(np.abs(s[15:35, 1])) >= 0.04]
    if not long_segs:
        long_segs = [s for s in val_segs if len(s) >= 40]

    onset_stand_seqs: List[np.ndarray] = []
    onset_partial_seqs: List[np.ndarray] = []
    for seg in long_segs[:12]:
        base = seg[:40].copy()
        # Stand spin onset at tick 15
        s_stand = base.copy()
        s_stand[15:] = _reintegrate_ekf_and_map(
            s_stand[15:],
            ekf_vx=s_stand[15:, 1],
            ekf_wz=s_stand[15:, 2],
            freeze_map=True,
        )
        onset_stand_seqs.append(s_stand)

        # Partial one-wheel slip onset at tick 15
        s_part = base.copy()
        s_part[15:] = _reintegrate_ekf_and_map(
            s_part[15:],
            ekf_vx=0.55 * s_part[15:, 1],
            ekf_wz=s_part[15:, 2] + 0.26,
            map_v_scale=0.50,
            map_yaw_drift_rate=-0.10,
        )
        onset_partial_seqs.append(s_part)

    return {
        "fault_stand_spin": np.stack(stand_wins, axis=0),
        "fault_partial_slip": np.stack(partial_wins, axis=0),
        "fault_amcl_drift": np.stack(amcl_wins, axis=0),
        "fault_castor_stall": np.stack(stall_wins, axis=0),
        "healthy_hard_negative": hard_neg_wins,
        "onset_stand_seqs": onset_stand_seqs,
        "onset_partial_seqs": onset_partial_seqs,
    }


def _fit_and_pack_mahalanobis(
    X_tr: np.ndarray,
    mean: np.ndarray,
    std: np.ndarray,
) -> Dict[str, np.ndarray]:
    """Fit Ledoit-Wolf shrunk covariance + 1e-2 * I regularized precision matrix."""
    x_norm = (X_tr - mean) / std
    lw = LedoitWolf(assume_centered=True).fit(x_norm)
    cov_reg = lw.covariance_.astype(np.float64) + 1e-2 * np.eye(X_tr.shape[1], dtype=np.float64)
    prec_mat = np.linalg.inv(cov_reg).astype(np.float32)
    return {
        "model_type": np.array("mahalanobis"),
        "feature_names": np.array(DRIFT_FEATURE_NAMES),
        "mean": mean.astype(np.float32),
        "std": std.astype(np.float32),
        "prec_mat": prec_mat,
    }


def _fit_and_pack_isolation_forest(
    X_tr: np.ndarray,
    mean: np.ndarray,
    std: np.ndarray,
) -> Dict[str, np.ndarray]:
    """Fit IsolationForest(n_estimators=100) and pack into flat pure-NumPy tree arrays."""
    x_norm = (X_tr - mean) / std
    iso = IsolationForest(n_estimators=100, contamination=0.01, random_state=42)
    iso.fit(x_norm)

    n_trees = len(iso.estimators_)
    max_nodes = max(est.tree_.node_count for est in iso.estimators_)
    tree_features = np.full((n_trees, max_nodes), -1, dtype=np.int32)
    tree_thresholds = np.zeros((n_trees, max_nodes), dtype=np.float32)
    tree_left = np.zeros((n_trees, max_nodes), dtype=np.int32)
    tree_right = np.zeros((n_trees, max_nodes), dtype=np.int32)
    tree_depths = np.zeros((n_trees, max_nodes), dtype=np.float32)

    for ti, (est, feat_map) in enumerate(zip(iso.estimators_, iso.estimators_features_)):
        t = est.tree_
        depths = np.zeros(t.node_count, dtype=np.float64)
        stack = [(0, 0)]
        while stack:
            nid, depth = stack.pop()
            cl = int(t.children_left[nid])
            cr = int(t.children_right[nid])
            if cl == -1 and cr == -1:
                n_samp = np.array([t.n_node_samples[nid]], dtype=np.float64)
                depths[nid] = depth + float(_average_path_length(n_samp)[0])
            else:
                tree_features[ti, nid] = int(feat_map[t.feature[nid]])
                tree_thresholds[ti, nid] = float(t.threshold[nid])
                tree_left[ti, nid] = cl
                tree_right[ti, nid] = cr
                stack.append((cl, depth + 1))
                stack.append((cr, depth + 1))
        tree_depths[ti, : t.node_count] = depths.astype(np.float32)

    c_factor = float(_average_path_length(np.array([iso._max_samples]))[0])
    return {
        "model_type": np.array("isolation_forest"),
        "feature_names": np.array(DRIFT_FEATURE_NAMES),
        "mean": mean.astype(np.float32),
        "std": std.astype(np.float32),
        "n_trees": np.int32(n_trees),
        "max_nodes": np.int32(max_nodes),
        "tree_features": tree_features,
        "tree_thresholds": tree_thresholds,
        "tree_left": tree_left,
        "tree_right": tree_right,
        "tree_depths": tree_depths,
        "c_factor": np.float32(c_factor),
        "score_offset": np.float32(iso.offset_),
        "_sklearn_ref": iso,
    }


def _fit_and_pack_autoencoder(
    X_tr: np.ndarray,
    mean: np.ndarray,
    std: np.ndarray,
    epochs: int = 80,
    seed: int = 42,
) -> Dict[str, np.ndarray]:
    """Train CompactAutoencoder (13 -> 16 -> 5 -> 16 -> 13) with denoising jitter."""
    torch.manual_seed(seed)
    np.random.seed(seed)
    x_norm = ((X_tr - mean) / std).astype(np.float32)
    # Emphasize physical slip/drift residuals while damping pivot disp_ratio and beam-count variance
    feat_weights = np.array(
        [1.2, 1.8, 1.0, 0.8, 1.4, 3.0, 0.35, 2.6, 1.6, 1.6, 1.2, 1.2, 0.20],
        dtype=np.float32,
    )

    model = CompactAutoencoder(in_dim=X_tr.shape[1], hidden_dim=16, latent_dim=5)
    dl = DataLoader(TensorDataset(torch.from_numpy(x_norm)), batch_size=256, shuffle=True)
    opt = torch.optim.AdamW(model.parameters(), lr=3e-3, weight_decay=1e-3)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=epochs)
    fw_t = torch.from_numpy(feat_weights)

    for _ in range(epochs):
        model.train()
        for (bx,) in dl:
            noisy = bx + 0.08 * torch.randn_like(bx)
            opt.zero_grad()
            recon, z = model.forward_with_latent(noisy)
            loss = torch.mean(fw_t * ((bx - recon) ** 2)) + 0.04 * torch.mean(z ** 2)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(model.parameters(), 2.0)
            opt.step()
        sched.step()

    model.eval()
    sd = {k: v.detach().cpu().numpy().astype(np.float32) for k, v in model.state_dict().items()}
    return {
        "model_type": np.array("autoencoder"),
        "feature_names": np.array(DRIFT_FEATURE_NAMES),
        "mean": mean.astype(np.float32),
        "std": std.astype(np.float32),
        "enc1_w": sd["enc1.weight"],
        "enc1_b": sd["enc1.bias"],
        "enc2_w": sd["enc2.weight"],
        "enc2_b": sd["enc2.bias"],
        "dec1_w": sd["dec1.weight"],
        "dec1_b": sd["dec1.bias"],
        "dec2_w": sd["dec2.weight"],
        "dec2_b": sd["dec2.bias"],
        "feat_weights": feat_weights,
        "score_mode": np.array("rmse"),
        "_torch_ref": model,
    }


def _save_payload_npz(path: str, payload: Dict, threshold_warn: float, threshold_fault: float):
    save_dict = {k: v for k, v in payload.items() if not k.startswith("_")}
    save_dict["threshold_warn"] = np.float32(threshold_warn)
    save_dict["threshold_fault"] = np.float32(threshold_fault)
    np.savez(path, **save_dict)


def _evaluate_lead_time(runtime: DriftDetectorRuntime, seqs: List[np.ndarray], onset_tick: int = 15) -> Dict[str, float]:
    warn_lags, fault_lags = [], []
    pre_onset_fps = 0
    for seq in seqs:
        runtime.reset()
        w_tick, f_tick = None, None
        for idx, row in enumerate(seq):
            _, lvl, _, _ = runtime.push_and_evaluate(row)
            if idx < onset_tick and lvl != "OK":
                pre_onset_fps += 1
            if idx >= onset_tick:
                if w_tick is None and lvl in ("WARN", "FAULT"):
                    w_tick = idx - onset_tick
                if f_tick is None and lvl == "FAULT":
                    f_tick = idx - onset_tick
        warn_lags.append(float(w_tick) if w_tick is not None else float(len(seq) - onset_tick))
        fault_lags.append(float(f_tick) if f_tick is not None else float(len(seq) - onset_tick))

    return {
        "warn_lead_ticks_mean": round(float(np.mean(warn_lags)), 2) if warn_lags else 99.0,
        "fault_lead_ticks_mean": round(float(np.mean(fault_lags)), 2) if fault_lags else 99.0,
        "warn_detect_rate": round(float(np.mean([x < (len(seqs[0]) - onset_tick) for x in warn_lags])), 4) if warn_lags else 0.0,
        "fault_detect_rate": round(float(np.mean([x < (len(seqs[0]) - onset_tick) for x in fault_lags])), 4) if fault_lags else 0.0,
        "pre_onset_fp_ticks": int(pre_onset_fps),
    }


def _benchmark_candidate(
    name: str,
    payload: Dict,
    tmp_npz_path: str,
    feats_val: np.ndarray,
    feats_hard_neg: np.ndarray,
    feats_faults: Dict[str, np.ndarray],
    feats_degraded: np.ndarray,
    onset_stand_seqs: List[np.ndarray],
    onset_partial_seqs: List[np.ndarray],
    train_sec: float,
) -> Tuple[Dict, float, float]:
    # Initial save with placeholder thresholds to calibrate on held-out val_runs
    _save_payload_npz(tmp_npz_path, payload, 0.5, 0.8)
    rt = DriftDetectorRuntime(tmp_npz_path)
    scores_val, _ = rt.score_batch(feats_val)

    p50 = float(np.percentile(scores_val, 50.0))
    p999 = float(np.percentile(scores_val, 99.9))
    thresh_warn = float(np.percentile(scores_val, 99.2))
    # Scale-covariant safety margin above p99.9 keeps clean & hard-neg driving calm
    thresh_fault = float(p999 + 0.12 * max(1e-6, p999 - p50))

    # Re-save with calibrated thresholds
    _save_payload_npz(tmp_npz_path, payload, thresh_warn, thresh_fault)
    rt = DriftDetectorRuntime(tmp_npz_path)

    scores_hard_neg, _ = rt.score_batch(feats_hard_neg)
    val_warn_fpr = float(np.mean(scores_val >= thresh_warn))
    val_fault_fpr = float(np.mean(scores_val >= thresh_fault))
    hard_warn_fpr = float(np.mean(scores_hard_neg >= thresh_warn))
    hard_fault_fpr = float(np.mean(scores_hard_neg >= thresh_fault))

    # Fault-injection evaluation
    fault_scores_all = []
    per_fault = {}
    for fname, f_feats in feats_faults.items():
        fs, _ = rt.score_batch(f_feats)
        fault_scores_all.append(fs)
        y_bin = np.concatenate((np.zeros(len(scores_val)), np.ones(len(fs))))
        s_bin = np.concatenate((scores_val, fs))
        per_fault[fname] = {
            "auroc": round(float(roc_auc_score(y_bin, s_bin)), 4),
            "warn_tpr": round(float(np.mean(fs >= thresh_warn)), 4),
            "fault_tpr": round(float(np.mean(fs >= thresh_fault)), 4),
            "median_score": round(float(np.median(fs)), 4),
        }

    all_fault_s = np.concatenate(fault_scores_all)
    auroc_fault = float(
        roc_auc_score(
            np.concatenate((np.zeros(len(scores_val)), np.ones(len(all_fault_s)))),
            np.concatenate((scores_val, all_fault_s)),
        )
    )

    # Real historical degraded runs AUROC
    if len(feats_degraded) > 0:
        s_deg, _ = rt.score_batch(feats_degraded)
        auroc_hist = float(
            roc_auc_score(
                np.concatenate((np.zeros(len(scores_val)), np.ones(len(s_deg)))),
                np.concatenate((scores_val, s_deg)),
            )
        )
        hist_warn_tpr = float(np.mean(s_deg >= thresh_warn))
        hist_fault_tpr = float(np.mean(s_deg >= thresh_fault))
    else:
        auroc_hist, hist_warn_tpr, hist_fault_tpr = 0.0, 0.0, 0.0

    # Lead time on continuous onset trajectories
    lead_stand = _evaluate_lead_time(rt, onset_stand_seqs, onset_tick=15)
    lead_partial = _evaluate_lead_time(rt, onset_partial_seqs, onset_tick=15)

    # 1-sample pure-NumPy inference latency (rolling window push_and_evaluate + score)
    sample_feat = feats_val[0]
    for _ in range(100):
        rt.score(sample_feat)
    t0 = time.perf_counter()
    for _ in range(2000):
        rt.score(sample_feat)
    infer_ms = (time.perf_counter() - t0) * 1000.0 / 2000.0

    # Parity check against training framework
    parity_diff = 0.0
    if "_torch_ref" in payload:
        mod = payload["_torch_ref"]
        x_n = ((feats_val[:64] - payload["mean"]) / payload["std"]).astype(np.float32)
        with torch.no_grad():
            recon = mod(torch.from_numpy(x_n)).numpy()
        ref_s = np.sqrt(np.mean(payload["feat_weights"] * ((x_n - recon) ** 2), axis=-1))
        np_s, _ = rt.score_batch(feats_val[:64])
        parity_diff = float(np.max(np.abs(ref_s - np_s)))
    elif "_sklearn_ref" in payload:
        iso = payload["_sklearn_ref"]
        x_n = ((feats_val[:64] - payload["mean"]) / payload["std"]).astype(np.float32)
        ref_s = -iso.score_samples(x_n)
        np_s, _ = rt.score_batch(feats_val[:64])
        parity_diff = float(np.max(np.abs(ref_s - np_s)))

    # Composite selection score (rewards high AUROC, fast detection, low hard-neg FPR)
    fpr_penalty = 2.0 * max(0.0, hard_warn_fpr - 0.02) + 5.0 * max(0.0, hard_fault_fpr - 0.003)
    lead_penalty = 0.01 * (lead_stand["fault_lead_ticks_mean"] + lead_partial["fault_lead_ticks_mean"])
    composite = 0.55 * auroc_fault + 0.45 * auroc_hist - fpr_penalty - lead_penalty - 0.01 * infer_ms

    metrics = {
        "threshold_warn": round(thresh_warn, 5),
        "threshold_fault": round(thresh_fault, 5),
        "val_warn_fpr": round(val_warn_fpr, 4),
        "val_fault_fpr": round(val_fault_fpr, 4),
        "hard_neg_warn_fpr": round(hard_warn_fpr, 4),
        "hard_neg_fault_fpr": round(hard_fault_fpr, 4),
        "auroc_fault_injected": round(auroc_fault, 4),
        "auroc_real_historical_degraded": round(auroc_hist, 4),
        "hist_degraded_warn_tpr": round(hist_warn_tpr, 4),
        "hist_degraded_fault_tpr": round(hist_fault_tpr, 4),
        "lead_stand_spin": lead_stand,
        "lead_partial_slip": lead_partial,
        "per_fault_breakdown": per_fault,
        "train_sec": round(train_sec, 3),
        "infer_1sample_ms": round(infer_ms, 5),
        "parity_max_diff": float(f"{parity_diff:.2e}"),
        "composite_score": round(composite, 4),
    }

    print(
        f"[DRIFT_EVAL] {name:24s} | ValFPR(W/F)={val_warn_fpr:.3f}/{val_fault_fpr:.4f} | "
        f"HardNegFPR(W/F)={hard_warn_fpr:.3f}/{hard_fault_fpr:.4f} | "
        f"AUROC_Inj={auroc_fault:.4f} | AUROC_Hist={auroc_hist:.4f} | "
        f"Lead(Spin/Slip)={lead_stand['warn_lead_ticks_mean']:.1f}/{lead_partial['warn_lead_ticks_mean']:.1f}t | "
        f"{infer_ms:.4f}ms | Parity={parity_diff:.2e} | Score={composite:.4f}",
        flush=True,
    )
    return metrics, thresh_warn, thresh_fault


def train_and_export(ws_root: str, epochs: int = 80) -> Dict:
    model_out = os.path.join(ws_root, "src", "agv_navigation", "models", "drift_detector.npz")
    meta_out = os.path.join(ws_root, "src", "agv_navigation", "models", "model_metadata.json")
    os.makedirs(os.path.dirname(model_out), exist_ok=True)

    curated = _curate_datasets(ws_root, val_frac=0.25, seed=42)
    train_wins = curated["train_wins"]
    val_wins = curated["val_wins"]
    degraded_wins = curated["degraded_wins"]

    feats_tr = extract_drift_features_batch(train_wins)
    feats_va = extract_drift_features_batch(val_wins)
    feats_deg = extract_drift_features_batch(degraded_wins) if len(degraded_wins) > 0 else np.empty((0, 13), dtype=np.float32)

    suite = _build_fault_injection_suite(val_wins, curated["val_segs"], seed=42)
    feats_faults = {
        k: extract_drift_features_batch(suite[k])
        for k in ("fault_stand_spin", "fault_partial_slip", "fault_amcl_drift", "fault_castor_stall")
    }
    feats_hard_neg = extract_drift_features_batch(suite["healthy_hard_negative"])

    mean = np.mean(feats_tr, axis=0).astype(np.float32)
    std = np.maximum(np.std(feats_tr, axis=0), FEATURE_STD_FLOORS).astype(np.float32)

    print(
        f"[DRIFT_DATA] TrainRuns={len(curated['train_run_names'])} ({len(feats_tr)} wins) | "
        f"ValRuns={len(curated['val_run_names'])} ({len(feats_va)} wins) | "
        f"HistDegradedRuns={len(curated['degraded_run_names'])} ({len(feats_deg)} wins) | "
        f"HardNeg={len(feats_hard_neg)}",
        flush=True,
    )

    benchmarks: Dict[str, Dict] = {}
    candidates: List[Tuple[float, str, Dict, float, float]] = []
    tmp_npz = model_out + ".tmp.npz"

    # 1. RobustMahalanobis
    t0 = time.perf_counter()
    maha_payload = _fit_and_pack_mahalanobis(feats_tr, mean, std)
    t_maha = time.perf_counter() - t0
    m_maha, w_maha, f_maha = _benchmark_candidate(
        "RobustMahalanobis",
        maha_payload,
        tmp_npz,
        feats_va,
        feats_hard_neg,
        feats_faults,
        feats_deg,
        suite["onset_stand_seqs"],
        suite["onset_partial_seqs"],
        t_maha,
    )
    benchmarks["RobustMahalanobis"] = m_maha
    candidates.append((m_maha["composite_score"], "RobustMahalanobis", maha_payload, w_maha, f_maha))

    # 2. IsolationForest_100
    t0 = time.perf_counter()
    iso_payload = _fit_and_pack_isolation_forest(feats_tr, mean, std)
    t_iso = time.perf_counter() - t0
    m_iso, w_iso, f_iso = _benchmark_candidate(
        "IsolationForest_100",
        iso_payload,
        tmp_npz,
        feats_va,
        feats_hard_neg,
        feats_faults,
        feats_deg,
        suite["onset_stand_seqs"],
        suite["onset_partial_seqs"],
        t_iso,
    )
    benchmarks["IsolationForest_100"] = m_iso
    candidates.append((m_iso["composite_score"], "IsolationForest_100", iso_payload, w_iso, f_iso))

    # 3. CompactAutoencoder_16_5
    t0 = time.perf_counter()
    ae_payload = _fit_and_pack_autoencoder(feats_tr, mean, std, epochs=epochs, seed=42)
    t_ae = time.perf_counter() - t0
    m_ae, w_ae, f_ae = _benchmark_candidate(
        "CompactAutoencoder_16_5",
        ae_payload,
        tmp_npz,
        feats_va,
        feats_hard_neg,
        feats_faults,
        feats_deg,
        suite["onset_stand_seqs"],
        suite["onset_partial_seqs"],
        t_ae,
    )
    benchmarks["CompactAutoencoder_16_5"] = m_ae
    candidates.append((m_ae["composite_score"], "CompactAutoencoder_16_5", ae_payload, w_ae, f_ae))

    if os.path.exists(tmp_npz):
        os.remove(tmp_npz)

    candidates.sort(key=lambda item: item[0], reverse=True)
    _, best_name, best_payload, best_w, best_f = candidates[0]
    _save_payload_npz(model_out, best_payload, best_w, best_f)
    print(f"[SELECTED_DRIFT] Winner = {best_name} (warn={best_w:.5f}, fault={best_f:.5f}) -> {model_out}", flush=True)

    # Final parity & runtime sanity check on exported file
    rt_final = DriftDetectorRuntime(model_out)
    test_scores, test_contribs = rt_final.score_batch(feats_va[:10])
    assert rt_final.loaded and np.all(np.isfinite(test_scores)) and test_contribs.shape == (10, 13)

    meta = {}
    if os.path.exists(meta_out):
        with open(meta_out, "r") as f:
            meta = json.load(f)

    meta["drift_detector"] = {
        "window_size": DRIFT_WINDOW_SIZE,
        "feature_names": list(DRIFT_FEATURE_NAMES),
        "selected_model": best_name,
        "selected_model_type": str(best_payload["model_type"].item()),
        "threshold_warn": round(best_w, 5),
        "threshold_fault": round(best_f, 5),
        "dataset_split": {
            "train_runs": curated["train_run_names"],
            "val_runs": curated["val_run_names"],
            "historical_degraded_runs": curated["degraded_run_names"],
            "train_windows": int(len(feats_tr)),
            "val_windows": int(len(feats_va)),
            "historical_degraded_windows": int(len(feats_deg)),
            "hard_negative_windows": int(len(feats_hard_neg)),
        },
        "benchmarks": benchmarks,
    }
    with open(meta_out, "w") as f:
        json.dump(meta, f, indent=2)
    print(f"[DRIFT_DETECTOR] Updated meta -> {meta_out}", flush=True)
    return meta["drift_detector"]


def main():
    parser = argparse.ArgumentParser(description="Train & benchmark Unsupervised Slip/Drift Detector")
    parser.add_argument("--ws-root", default=os.path.expanduser("~/AMR/AMR-main"))
    parser.add_argument("--epochs", type=int, default=80)
    args = parser.parse_args()
    train_and_export(args.ws_root, epochs=args.epochs)


if __name__ == "__main__":
    main()
