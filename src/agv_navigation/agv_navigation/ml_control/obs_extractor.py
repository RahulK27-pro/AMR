"""Pure-NumPy observation extraction for the RL Adaptive MPPI Meta-Controller."""

from __future__ import annotations

import math
from typing import Optional

import numpy as np

NUM_LIDAR_SECTORS: int = 24
SECTOR_MIN_RANGE: float = 0.15
SECTOR_MAX_RANGE: float = 4.0
OBS_DIM: int = 36

OBS_FEATURE_NAMES: tuple[str, ...] = (
    tuple(f"sector_{i:02d}" for i in range(NUM_LIDAR_SECTORS))
    + (
        "left_clear_norm",
        "right_clear_norm",
        "front_gap_width_norm",
        "sin_heading_err",
        "cos_heading_err",
        "path_curvature_norm",
        "dist_to_goal_norm",
        "cross_track_err_norm",
        "v_norm",
        "w_norm",
        "nearest_dyn_dist_norm",
        "min_cpa_norm",
    )
)


def compute_front_gap_width(
    scan_local: Optional[np.ndarray],
    max_gap: float = 2.0,
) -> float:
    """Estimate navigable lateral gap width in front of the robot in ``base_link``.

    Filters ``(N, 2)`` scan points (``x`` forward, ``y`` left) to the forward box
    ``0.14 < x < 1.60`` and ``abs(y) < 1.20``. Finds the closest left obstacle
    (``y > 0.05``, default ``1.0``) and closest right obstacle (``y < -0.05``,
    default ``1.0``), returning ``min(max_gap, left_y + right_y)``.
    """
    if scan_local is None:
        return float(max_gap)

    pts = np.asarray(scan_local, dtype=np.float32)
    if pts.ndim != 2 or pts.shape[0] == 0 or pts.shape[1] < 2:
        return float(max_gap)

    x = pts[:, 0]
    y = pts[:, 1]
    mask = np.isfinite(x) & np.isfinite(y) & (x > 0.14) & (x < 1.60) & (np.abs(y) < 1.20)
    if not np.any(mask):
        return float(max_gap)

    y_front = y[mask]
    left_pts = y_front[y_front > 0.05]
    right_pts = y_front[y_front < -0.05]

    left_y = float(np.min(left_pts)) if left_pts.size > 0 else 1.0
    right_y = float(np.min(-right_pts)) if right_pts.size > 0 else 1.0
    return float(min(max_gap, left_y + right_y))


def build_tuner_observation(
    scan_local: Optional[np.ndarray],
    left_clear: float,
    right_clear: float,
    heading_error: float,
    path_curvature: float,
    dist_to_final: float,
    cross_track_err: float,
    last_pub_v: float,
    last_pub_w: float,
    base_v_max: float,
    base_w_max: float,
    nearest_dyn_dist: float = 99.0,
    min_cpa: float = 99.0,
) -> np.ndarray:
    """Build the normalized 36-D ``float32`` observation vector for MPPI tuning.

    Layout:
      - ``[0:24]``: 24-sector min-pooled LiDAR ranges normalized from ``[0.15, 4.0]`` m.
      - ``[24]``: ``left_clear_norm``
      - ``[25]``: ``right_clear_norm``
      - ``[26]``: ``front_gap_width_norm``
      - ``[27]``: ``sin_heading_err``
      - ``[28]``: ``cos_heading_err``
      - ``[29]``: ``path_curvature_norm``
      - ``[30]``: ``dist_to_goal_norm``
      - ``[31]``: ``cross_track_err_norm``
      - ``[32]``: ``v_norm``
      - ``[33]``: ``w_norm``
      - ``[34]``: ``nearest_dyn_dist_norm``
      - ``[35]``: ``min_cpa_norm``
    """
    obs = np.zeros(OBS_DIM, dtype=np.float32)

    sectors = np.full(NUM_LIDAR_SECTORS, SECTOR_MAX_RANGE, dtype=np.float64)
    if scan_local is not None:
        pts = np.asarray(scan_local, dtype=np.float64)
        if pts.ndim == 2 and pts.shape[0] > 0 and pts.shape[1] >= 2:
            x = pts[:, 0]
            y = pts[:, 1]
            r = np.hypot(x, y)
            valid = np.isfinite(r) & (r > 0.12)
            if np.any(valid):
                r_valid = r[valid]
                ang = np.arctan2(y[valid], x[valid])
                bins = (
                    np.floor((ang + math.pi) / (2.0 * math.pi) * NUM_LIDAR_SECTORS).astype(np.int32)
                    % NUM_LIDAR_SECTORS
                )
                np.minimum.at(sectors, bins, r_valid)

    sectors = np.clip(sectors, SECTOR_MIN_RANGE, SECTOR_MAX_RANGE)
    obs[0:NUM_LIDAR_SECTORS] = (
        (sectors - SECTOR_MIN_RANGE) / (SECTOR_MAX_RANGE - SECTOR_MIN_RANGE)
    ).astype(np.float32)

    obs[24] = float(np.clip(left_clear / 2.0, 0.0, 1.0))
    obs[25] = float(np.clip(right_clear / 2.0, 0.0, 1.0))
    obs[26] = float(np.clip(compute_front_gap_width(scan_local, 2.0) / 2.0, 0.0, 1.0))
    obs[27] = float(math.sin(heading_error))
    obs[28] = float(math.cos(heading_error))
    obs[29] = float(np.clip(abs(path_curvature) / math.pi, 0.0, 1.0))
    obs[30] = float(np.clip(dist_to_final / 3.0, 0.0, 1.0))
    obs[31] = float(np.clip(cross_track_err / 1.0, 0.0, 1.0))
    obs[32] = float(np.clip(last_pub_v / max(0.05, base_v_max), -1.0, 1.0))
    obs[33] = float(np.clip(last_pub_w / max(0.10, base_w_max), -1.0, 1.0))
    obs[34] = float(np.clip(nearest_dyn_dist / 3.0, 0.0, 1.0))
    obs[35] = float(np.clip(min_cpa / 1.5, 0.0, 1.0))

    return obs
