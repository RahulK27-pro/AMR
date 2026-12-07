"""Pure-NumPy runtime anomaly detection for wheel slip, motor lag, and AMCL drift."""

from collections import deque
import os
from typing import Deque, Dict, Optional, Tuple

import numpy as np

DRIFT_WINDOW_SIZE = 10

DRIFT_FEATURE_NAMES = (
    "mean_abs_v_err",
    "mean_rel_v_err",
    "std_v_err",
    "mean_abs_w_err",
    "mean_rel_w_err",
    "disp_diff_1s",
    "disp_ratio_1s",
    "yaw_res_1s",
    "amcl_cov_pos",
    "amcl_cov_yaw",
    "amcl_cov_pos_slope",
    "amcl_cov_yaw_slope",
    "lidar_beam_health",
)

_SLIP_INDICES = (1, 4, 5, 6)
_AMCL_INDICES = (7, 8, 9, 10, 11)


def _wrap_angle(angles: np.ndarray) -> np.ndarray:
    return np.arctan2(np.sin(angles), np.cos(angles))


def extract_drift_features_batch(windows: np.ndarray) -> np.ndarray:
    """Vectorized 13-feature extraction from (N, W, 15) telemetry windows.

    Columns of each sample row (15):
      [0: t_sec, 1: cmd_v, 2: cmd_w, 3: ekf_vx, 4: ekf_wz, 5: ekf_x, 6: ekf_y,
       7: map_x, 8: map_y, 9: map_yaw_rad, 10: amcl_cov_xx, 11: amcl_cov_yy,
       12: amcl_cov_yaw, 13: min_scan_dist_m, 14: num_valid_beams]
    """
    w = np.asarray(windows, dtype=np.float64)
    if w.ndim == 2:
        w = w[None, :, :]
    if w.ndim != 3 or w.shape[2] != 15 or w.shape[1] < 1:
        raise ValueError(f"Expected windows shape (N, W>=1, 15), got {w.shape}")

    n_samples, win_len, _ = w.shape
    if n_samples == 0:
        return np.empty((0, len(DRIFT_FEATURE_NAMES)), dtype=np.float32)

    t_sec = w[:, :, 0]
    cmd_v = w[:, :, 1]
    cmd_w = w[:, :, 2]
    ekf_vx = w[:, :, 3]
    ekf_wz = w[:, :, 4]
    ekf_x = w[:, :, 5]
    ekf_y = w[:, :, 6]
    map_x = w[:, :, 7]
    map_y = w[:, :, 8]
    map_yaw = w[:, :, 9]
    cov_xx = w[:, :, 10]
    cov_yy = w[:, :, 11]
    cov_yaw = w[:, :, 12]
    valid_beams = w[:, :, 14]

    v_err = ekf_vx - cmd_v
    mean_abs_v_err = np.mean(np.abs(v_err), axis=1)
    rel_v = np.clip(v_err / np.maximum(np.abs(cmd_v), 0.06), -2.0, 2.0)
    mean_rel_v_err = np.mean(rel_v, axis=1)
    std_v_err = np.std(v_err, axis=1)

    w_err = ekf_wz - cmd_w
    mean_abs_w_err = np.mean(np.abs(w_err), axis=1)
    rel_w = np.clip(w_err / np.maximum(np.abs(cmd_w), 0.15), -2.0, 2.0)
    mean_rel_w_err = np.mean(rel_w, axis=1)

    ds_map_1s = np.hypot(map_x[:, -1] - map_x[:, 0], map_y[:, -1] - map_y[:, 0])
    ds_ekf_1s = np.hypot(ekf_x[:, -1] - ekf_x[:, 0], ekf_y[:, -1] - ekf_y[:, 0])
    disp_diff_1s = np.abs(ds_map_1s - ds_ekf_1s)
    raw_disp_ratio_1s = np.clip((ds_map_1s + 0.015) / (ds_ekf_1s + 0.015) - 1.0, -1.5, 1.5)
    # Require meaningful physical translation difference (>= 0.06 m) and motion (>= 0.06 m)
    # so stationary-pivot AMCL micro-corrections do not spike disp_ratio_1s.
    disp_ratio_1s = np.where(
        (disp_diff_1s < 0.06) | (np.maximum(ds_ekf_1s, ds_map_1s) < 0.06),
        0.0,
        raw_disp_ratio_1s,
    )

    dyaw_map = _wrap_angle(map_yaw[:, -1] - map_yaw[:, 0])
    if win_len >= 2:
        dt_steps = np.clip(np.diff(t_sec, axis=1), 0.0, 1.0)
        dyaw_ekf = np.sum(ekf_wz[:, 1:] * dt_steps, axis=1)
    else:
        dyaw_ekf = np.zeros(n_samples, dtype=np.float64)
    yaw_res_1s = np.clip(np.abs(_wrap_angle(dyaw_map - dyaw_ekf)), 0.0, 3.14)

    has_cov_end = cov_xx[:, -1] > 0.0
    has_cov_both = (cov_xx[:, 0] > 0.0) & has_cov_end
    amcl_cov_pos = np.where(has_cov_end, np.sqrt(np.maximum(0.0, cov_xx[:, -1] + cov_yy[:, -1])), 0.03)
    amcl_cov_yaw = np.where(has_cov_end, np.maximum(0.0, cov_yaw[:, -1]), 0.015)

    dt_win = np.maximum(0.2, t_sec[:, -1] - t_sec[:, 0])
    cov_pos_start = np.sqrt(np.maximum(0.0, cov_xx[:, 0] + cov_yy[:, 0]))
    cov_yaw_start = np.maximum(0.0, cov_yaw[:, 0])
    amcl_cov_pos_slope = np.where(
        has_cov_both,
        np.clip((amcl_cov_pos - cov_pos_start) / dt_win, -1.0, 1.0),
        0.0,
    )
    amcl_cov_yaw_slope = np.where(
        has_cov_both,
        np.clip((amcl_cov_yaw - cov_yaw_start) / dt_win, -2.0, 2.0),
        0.0,
    )

    lidar_beam_health = np.clip(np.mean(valid_beams, axis=1) / 220.0, 0.0, 1.0)

    out = np.column_stack((
        mean_abs_v_err,
        mean_rel_v_err,
        std_v_err,
        mean_abs_w_err,
        mean_rel_w_err,
        disp_diff_1s,
        disp_ratio_1s,
        yaw_res_1s,
        amcl_cov_pos,
        amcl_cov_yaw,
        amcl_cov_pos_slope,
        amcl_cov_yaw_slope,
        lidar_beam_health,
    ))
    return out.astype(np.float32)


def extract_drift_window_features(window_rows: np.ndarray) -> np.ndarray:
    """Extract 13-element drift/slip feature vector from a single (W, 15) window."""
    arr = np.asarray(window_rows, dtype=np.float64)
    if arr.ndim != 2 or arr.shape[1] != 15 or arr.shape[0] < 1:
        raise ValueError(f"Expected window_rows shape (W>=1, 15), got {arr.shape}")
    return extract_drift_features_batch(arr[None, :, :])[0]


class DriftDetectorRuntime:
    """Pure-NumPy sliding-window anomaly detector for slip, lag, and AMCL drift.

    Supports exported 'autoencoder', 'mahalanobis', and 'isolation_forest' .npz
    artifacts with a physics-grounded heuristic fallback when no model is loaded.
    """

    def __init__(self, model_path: Optional[str] = None):
        self._buf: Deque[np.ndarray] = deque(maxlen=DRIFT_WINDOW_SIZE)
        self.loaded = False
        self.model_type = "heuristic"
        self.weights: Dict[str, np.ndarray] = {}
        self.threshold_warn = 0.55
        self.threshold_fault = 0.80
        self._score_mode = "rmse"
        if model_path and os.path.exists(model_path):
            self.load(model_path)

    def reset(self):
        """Clear the rolling 1.0 s telemetry window buffer."""
        self._buf.clear()

    def load(self, model_path: str):
        """Load pure-NumPy drift detector weights (.npz) from disk."""
        with np.load(model_path, allow_pickle=False) as data:
            if "model_type" in data:
                mt = data["model_type"]
                model_type = str(mt.item() if mt.ndim == 0 else mt[0])
            elif "enc1_w" in data:
                model_type = "autoencoder"
            elif "prec_mat" in data:
                model_type = "mahalanobis"
            elif "tree_features" in data:
                model_type = "isolation_forest"
            else:
                raise ValueError(f"Unrecognized drift detector format in {model_path}")

            mean = data["mean"].astype(np.float32)
            std = np.maximum(data["std"].astype(np.float32), 1e-5)
            thresh_warn = float(np.asarray(data["threshold_warn"]).item())
            thresh_fault = float(np.asarray(data["threshold_fault"]).item())

            if model_type == "autoencoder":
                weights: Dict[str, np.ndarray] = {
                    "mean": mean,
                    "std": std,
                    "enc1_w": data["enc1_w"].astype(np.float32),
                    "enc1_b": data["enc1_b"].astype(np.float32),
                    "enc2_w": data["enc2_w"].astype(np.float32),
                    "enc2_b": data["enc2_b"].astype(np.float32),
                    "dec1_w": data["dec1_w"].astype(np.float32),
                    "dec1_b": data["dec1_b"].astype(np.float32),
                    "dec2_w": data["dec2_w"].astype(np.float32),
                    "dec2_b": data["dec2_b"].astype(np.float32),
                    "feat_weights": (
                        data["feat_weights"].astype(np.float32)
                        if "feat_weights" in data
                        else np.ones(len(DRIFT_FEATURE_NAMES), dtype=np.float32)
                    ),
                }
                if "score_mode" in data:
                    sm = data["score_mode"]
                    self._score_mode = str(sm.item() if sm.ndim == 0 else sm[0]).lower()
                else:
                    self._score_mode = "rmse"
            elif model_type == "mahalanobis":
                weights = {
                    "mean": mean,
                    "std": std,
                    "prec_mat": data["prec_mat"].astype(np.float32),
                }
            elif model_type == "isolation_forest":
                n_trees = int(np.asarray(data["n_trees"]).item())
                max_nodes = int(np.asarray(data["max_nodes"]).item())
                offsets = np.arange(n_trees, dtype=np.int32) * max_nodes
                t_left = data["tree_left"].astype(np.int32)
                t_right = data["tree_right"].astype(np.int32)
                c_factor = float(np.asarray(data["c_factor"]).item())
                score_offset = (
                    float(np.asarray(data["score_offset"]).item())
                    if "score_offset" in data
                    else -0.5
                )
                weights = {
                    "mean": mean,
                    "std": std,
                    "flat_feat": data["tree_features"].astype(np.int32).ravel(),
                    "flat_thresh": data["tree_thresholds"].astype(np.float32).ravel(),
                    "flat_left": (t_left + offsets[:, None]).ravel(),
                    "flat_right": (t_right + offsets[:, None]).ravel(),
                    "flat_depths": data["tree_depths"].astype(np.float32).ravel(),
                    "offsets": offsets,
                    "n_trees": np.int32(n_trees),
                    "max_nodes": np.int32(max_nodes),
                    "c_factor": np.float32(max(1e-6, c_factor)),
                    "score_offset": np.float32(score_offset),
                }
            else:
                raise ValueError(f"Unsupported drift detector model_type: {model_type}")

        self.model_type = model_type
        self.weights = weights
        self.threshold_warn = thresh_warn
        self.threshold_fault = thresh_fault
        self.loaded = True

    def _score_isolation_forest(self, x_norm: np.ndarray) -> np.ndarray:
        w = self.weights
        n_samples = len(x_norm)
        n_trees = int(w["n_trees"])
        max_nodes = int(w["max_nodes"])
        feat = w["flat_feat"]
        thresh = w["flat_thresh"]
        left = w["flat_left"]
        right = w["flat_right"]
        depths = w["flat_depths"]
        c_factor = float(w["c_factor"])

        nodes = np.broadcast_to(w["offsets"][None, :], (n_samples, n_trees)).copy()
        x_flat = np.ascontiguousarray(x_norm, dtype=np.float32).ravel()
        row_off = np.arange(n_samples, dtype=np.int32)[:, None] * x_norm.shape[1]

        max_iters = min(max_nodes, 64)
        for _ in range(max_iters):
            cur_f = feat[nodes]
            is_leaf = cur_f < 0
            if is_leaf.all():
                break
            vals = x_flat[row_off + np.maximum(0, cur_f)]
            nxt = np.where(vals <= thresh[nodes], left[nodes], right[nodes])
            nodes = np.where(is_leaf, nodes, nxt)

        mean_depth = depths[nodes].mean(axis=1)
        scores = np.power(2.0, -mean_depth / c_factor)
        return np.clip(scores, 0.0, 1.0).astype(np.float32)

    @staticmethod
    def _heuristic_score_and_contrib(feats: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        """Dimensionless physics-residual anomaly scoring when no .npz is loaded."""
        n = len(feats)
        contrib = np.zeros((n, len(DRIFT_FEATURE_NAMES)), dtype=np.float32)

        abs_v = np.abs(feats[:, 0])
        rel_v = np.abs(feats[:, 1])
        std_v = np.abs(feats[:, 2])
        abs_w = np.abs(feats[:, 3])
        rel_w = np.abs(feats[:, 4])
        disp_diff = np.abs(feats[:, 5])
        disp_ratio = np.abs(feats[:, 6])
        yaw_res = np.abs(feats[:, 7])
        cov_pos = feats[:, 8]
        cov_yaw = feats[:, 9]
        cov_pos_sl = np.maximum(0.0, feats[:, 10])
        cov_yaw_sl = np.maximum(0.0, feats[:, 11])
        beam_health = feats[:, 12]

        # Gate disp_ratio by minimum physical displacement diff (>= 0.06 m) to avoid pivot/low-speed noise
        disp_gate = np.where(disp_diff < 0.06, 0.0, np.clip(disp_diff / 0.06, 0.0, 1.0))
        contrib[:, 0] = np.maximum(0.0, abs_v - 0.04) / 0.14
        contrib[:, 1] = np.maximum(0.0, rel_v - 0.25) / 0.85
        contrib[:, 2] = np.maximum(0.0, std_v - 0.03) / 0.10
        contrib[:, 3] = np.maximum(0.0, abs_w - 0.10) / 0.35
        contrib[:, 4] = np.maximum(0.0, rel_w - 0.25) / 0.85
        contrib[:, 5] = disp_diff / 0.10
        contrib[:, 6] = (disp_ratio / 0.55) * disp_gate
        contrib[:, 7] = yaw_res / 0.36
        contrib[:, 8] = np.maximum(0.0, cov_pos - 0.06) / 0.24
        contrib[:, 9] = np.maximum(0.0, cov_yaw - 0.04) / 0.50
        contrib[:, 10] = cov_pos_sl / 0.35
        contrib[:, 11] = cov_yaw_sl / 0.70
        contrib[:, 12] = np.maximum(0.0, 0.25 - beam_health) / 0.25

        scores = np.clip(np.max(contrib, axis=1), 0.0, 1.0).astype(np.float32)
        return scores, contrib

    def score_batch(self, features: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        """Evaluate anomaly scores (N,) and per-feature contributions (N, 13)."""
        feats = np.asarray(features, dtype=np.float32)
        if feats.ndim == 1:
            feats = feats[None, :]
        if len(feats) == 0:
            return np.empty((0,), dtype=np.float32), np.empty((0, len(DRIFT_FEATURE_NAMES)), dtype=np.float32)

        if not self.loaded:
            return self._heuristic_score_and_contrib(feats)

        w = self.weights
        x_norm = (feats - w["mean"]) / w["std"]

        if self.model_type == "autoencoder":
            h1 = np.maximum(0.0, x_norm @ w["enc1_w"].T + w["enc1_b"])
            z = h1 @ w["enc2_w"].T + w["enc2_b"]
            h2 = np.maximum(0.0, z @ w["dec1_w"].T + w["dec1_b"])
            x_hat = h2 @ w["dec2_w"].T + w["dec2_b"]
            sq_err = w["feat_weights"] * ((x_norm - x_hat) ** 2)
            mean_sq = np.mean(sq_err, axis=-1)
            scores = mean_sq if self._score_mode == "mse" else np.sqrt(np.maximum(0.0, mean_sq))
            return scores.astype(np.float32), sq_err.astype(np.float32)

        if self.model_type == "mahalanobis":
            proj = x_norm @ w["prec_mat"]
            quad = np.sum(proj * x_norm, axis=-1)
            scores = np.sqrt(np.maximum(0.0, quad))
            contrib = np.abs(x_norm * proj) + 0.05 * (x_norm ** 2)
            return scores.astype(np.float32), contrib.astype(np.float32)

        scores = self._score_isolation_forest(x_norm)
        contrib = x_norm ** 2
        return scores.astype(np.float32), contrib.astype(np.float32)

    def score(self, feat13: np.ndarray) -> float:
        """Score a single 13-element feature vector."""
        scores, _ = self.score_batch(np.asarray(feat13, dtype=np.float32)[None, :])
        return float(scores[0])

    def push_and_evaluate(self, sample15: np.ndarray) -> Tuple[float, str, str, dict]:
        """Push one 15-col sample and evaluate drift/slip on the rolling 1.0 s window."""
        row = np.asarray(sample15, dtype=np.float64).ravel()
        if row.shape != (15,):
            raise ValueError(f"Expected 15-element sample, got shape {row.shape}")

        self._buf.append(row)
        if len(self._buf) < DRIFT_WINDOW_SIZE:
            return 0.0, "OK", "NONE", {}

        win = np.stack(self._buf, axis=0)
        feat13 = extract_drift_window_features(win)
        scores, contribs = self.score_batch(feat13[None, :])
        score = float(scores[0])
        contrib = contribs[0]

        if score >= self.threshold_fault:
            level = "FAULT"
        elif score >= self.threshold_warn:
            level = "WARN"
        else:
            level = "OK"

        if level == "OK":
            cause = "NONE"
        else:
            top_idx = int(np.argmax(contrib))
            if top_idx in _SLIP_INDICES:
                cause = "SLIP_SUSPECT"
            elif top_idx in _AMCL_INDICES:
                cause = "AMCL_DRIFT"
            else:
                cause = "TRACKING_LAG"

        channel_dict = {
            "disp_ratio_1s": round(float(feat13[6]), 4),
            "disp_diff_1s": round(float(feat13[5]), 4),
            "yaw_res_1s": round(float(feat13[7]), 4),
            "mean_rel_v_err": round(float(feat13[1]), 4),
            "amcl_cov_pos": round(float(feat13[8]), 4),
            "amcl_cov_yaw": round(float(feat13[9]), 4),
        }
        return score, level, cause, channel_dict
