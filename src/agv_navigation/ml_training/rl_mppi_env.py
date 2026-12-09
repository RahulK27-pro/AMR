"""Fast vectorized Python/NumPy RL simulation environment for Adaptive MPPI Meta-Control.

Models the ``warehouse_agv`` differential-drive kinematics, 360-beam YDLIDAR scan
(with domain-randomized beam dropout, range noise, and max range), inner vectorized
MPPI controller (80 samples x 15 horizon steps), dynamic pedestrian obstacles, and
real workspace occupancy grids loaded from ``ml_datasets/rl_tuner_scenarios.npz``.

No gymnasium or stable-baselines3 dependency required — pure NumPy/SciPy for ``.venv_ml``.
"""

from __future__ import annotations

import math
import os
import sys
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np
from scipy.spatial import cKDTree

# Ensure package imports work whether invoked as `python3 -m ml_training.rl_mppi_env`
# or as a standalone script inside `.venv_ml`.
_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
_PKG_PARENT = os.path.dirname(_THIS_DIR)
if _PKG_PARENT not in sys.path:
    sys.path.insert(0, _PKG_PARENT)

from agv_navigation.map_paths import get_workspace_root
from agv_navigation.ml_control.mppi_tuner_runtime import (
    ACTION_DIM,
    DEFAULT_ACTION_HIGH,
    DEFAULT_ACTION_LOW,
)
from agv_navigation.ml_control.obs_extractor import OBS_DIM, build_tuner_observation
from agv_navigation.scurve_profiler import DifferentialSCurveFilter, SCurveLimits
from ml_training.generate_rl_scenarios import CATEGORIES, generate_rl_scenarios

# Nominal MPPI base weights matching `route_runner.py`
BASE_W_CROSS_TRACK: float = 8.0
BASE_W_HEADING: float = 4.5
BASE_STATIC_REP_DIST: float = 0.22
BASE_STATIC_W_REP: float = 50.0
SPEED_CAP_RATIO: float = 0.70
W_VEL_OVERSHOOT: float = 40.0

# Sim vs Hardware Pi 5 kinematic regime endpoints (70% speed cap applied, matching `route_runner.py`)
SIM_REGIME: Dict[str, float] = {
    "v_max": 0.75 * SPEED_CAP_RATIO,
    "cruise_v": 0.45 * SPEED_CAP_RATIO,
    "min_v": 0.08,
    "w_max": 1.80,
    "lookahead": 0.75,
    "accel_v": 0.60,
    "decel_v": 0.90,
    "jerk_v": 1.50,
    "accel_w": 1.60,
    "jerk_w": 4.00,
    "w_vel": 6.0,
    "lat_accel_max": 0.45,
    "kp_heading": 1.40,
    "noise_v": 0.30,
    "noise_w": 0.50,
    "dyn_rep_dist": 0.65,
    "evasion_range": 1.20,
    "swerve_strength": 0.35,
    "person_social_margin": 0.16,
}

PI5_REGIME: Dict[str, float] = {
    "v_max": 0.28 * SPEED_CAP_RATIO,
    "cruise_v": 0.20 * SPEED_CAP_RATIO,
    "min_v": 0.04,
    "w_max": 0.45,
    "lookahead": 0.25,
    "accel_v": 0.25,
    "decel_v": 0.38,
    "jerk_v": 0.55,
    "accel_w": 0.90,
    "jerk_w": 1.80,
    "w_vel": 18.0,
    "lat_accel_max": 0.16,
    "kp_heading": 0.90,
    "noise_v": 0.04,
    "noise_w": 0.24,
    "dyn_rep_dist": 0.42,
    "evasion_range": 0.80,
    "swerve_strength": 0.15,
    "person_social_margin": 0.12,
}


def _wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def nominal_raw_action() -> np.ndarray:
    """Return raw action in ``[-1, 1]^6`` that maps to exact ``[1, 1, 1, 1, 1, 1]`` scales."""
    span = np.maximum(DEFAULT_ACTION_HIGH - DEFAULT_ACTION_LOW, 1e-6)
    raw = 2.0 * (1.0 - DEFAULT_ACTION_LOW) / span - 1.0
    return np.clip(raw, -1.0, 1.0).astype(np.float32)


class ScenarioDataset:
    """In-memory scenario bank loaded from ``rl_tuner_scenarios.npz`` (`allow_pickle=False`)."""

    def __init__(self, npz_path: Optional[str] = None) -> None:
        ws_root = get_workspace_root()
        if npz_path is None:
            npz_path = os.path.join(ws_root, "ml_datasets", "rl_tuner_scenarios.npz")
        if not os.path.exists(npz_path):
            generate_rl_scenarios(out_path=npz_path, ws_root=ws_root)

        self.npz_path = npz_path
        with np.load(npz_path, allow_pickle=False) as d:
            self.split = np.asarray(d["split"])
            self.category = np.asarray(d["category"])
            self.category_id = np.asarray(d["category_id"], dtype=np.int32)
            self.is_val = np.asarray(d["is_val"], dtype=bool)
            self.start_pose = np.asarray(d["start_pose"], dtype=np.float32)
            self.goal_pos = np.asarray(d["goal_pos"], dtype=np.float32)
            self.waypoints = np.asarray(d["waypoints"], dtype=np.float32)
            self.num_waypoints = np.asarray(d["num_waypoints"], dtype=np.int32)
            self.boxes = np.asarray(d["boxes"], dtype=np.float32)
            self.num_boxes = np.asarray(d["num_boxes"], dtype=np.int32)
            self.scircles = np.asarray(d["scircles"], dtype=np.float32)
            self.num_scircles = np.asarray(d["num_scircles"], dtype=np.int32)
            self.dyn_obs = np.asarray(d["dyn_obs"], dtype=np.float32)
            self.num_dyn = np.asarray(d["num_dyn"], dtype=np.int32)
            self.map_idx = np.asarray(d["map_idx"], dtype=np.int32)
            self.path_lengths = np.asarray(d["path_lengths"], dtype=np.float32)

            self.map_names = np.asarray(d["map_names"])
            self.map_shapes = np.asarray(d["map_shapes"], dtype=np.int32)
            self.map_meta = np.asarray(d["map_meta"], dtype=np.float32)
            raw_grids = np.asarray(d["map_occ_grids"], dtype=bool)
            self.maps: List[Dict[str, Any]] = []
            for mi in range(len(self.map_names)):
                mh, mw = int(self.map_shapes[mi, 0]), int(self.map_shapes[mi, 1])
                res, ox, oy = float(self.map_meta[mi, 0]), float(self.map_meta[mi, 1]), float(self.map_meta[mi, 2])
                self.maps.append(
                    {
                        "name": str(self.map_names[mi]),
                        "occ": raw_grids[mi, :mh, :mw],
                        "h": mh,
                        "w": mw,
                        "res": res,
                        "ox": ox,
                        "oy": oy,
                    }
                )

    def get_indices(self, split: str = "train", category: Optional[str] = None) -> np.ndarray:
        """Return episode indices matching ``split`` ('train'|'val'|'all') and optional category."""
        if split == "train":
            mask = ~self.is_val
        elif split == "val":
            mask = self.is_val.copy()
        elif split == "all":
            mask = np.ones(len(self.is_val), dtype=bool)
        else:
            raise ValueError(f"Unknown split {split!r}; expected 'train', 'val', or 'all'.")

        if category is not None:
            if category not in CATEGORIES:
                raise ValueError(f"Unknown category {category!r}; expected one of {CATEGORIES}.")
            mask &= (self.category == category)

        idx = np.flatnonzero(mask)
        if len(idx) == 0:
            raise RuntimeError(f"No episodes match split={split!r}, category={category!r}.")
        return idx


class AdaptiveMPPIEnv:
    """Vectorized NumPy RL environment wrapping the Adaptive MPPI inner controller."""

    OBS_DIM: int = OBS_DIM
    ACTION_DIM: int = ACTION_DIM

    def __init__(
        self,
        dataset: Optional[ScenarioDataset] = None,
        npz_path: Optional[str] = None,
        split: str = "train",
        category: Optional[str] = None,
        seed: int = 42,
        max_steps: int = 220,
        adaptive_max_steps: bool = True,
        regime: str = "random",
        domain_randomize: bool = True,
        num_samples: int = 80,
        horizon: int = 15,
    ) -> None:
        self.dataset = dataset if dataset is not None else ScenarioDataset(npz_path)
        self.split = split
        self.category = category
        self.ep_indices = self.dataset.get_indices(split=split, category=category)
        self.rng = np.random.default_rng(seed)

        self.max_steps = int(max_steps)
        self.adaptive_max_steps = bool(adaptive_max_steps)
        self.regime = regime  # 'random' | 'sim' | 'pi5'
        self.domain_randomize = bool(domain_randomize)

        # Robot & MPPI physical invariants matching `route_runner.py`
        self.robot_radius: float = 0.11
        self.collision_radius: float = 0.15
        self.dt: float = 0.1
        self.num_samples: int = int(num_samples)
        self.horizon: int = int(horizon)
        self.lambda_weight: float = 0.5
        self.w_dist: float = 4.0
        self.w_collision: float = 5000.0
        self.dynamic_w_repulsive: float = 45.0
        self.ema_alpha_v: float = 0.70
        self.ema_alpha_w: float = 0.65
        self.goal_tolerance: float = 0.12
        self.collision_scan_thresh: float = 0.135

        # 360-beam YDLIDAR local scan angles [-pi, pi)
        self.num_beams: int = 360
        self.angles_local: np.ndarray = np.linspace(
            -math.pi, math.pi - (2.0 * math.pi / self.num_beams), self.num_beams, dtype=np.float32
        )
        self._cos_local: np.ndarray = np.cos(self.angles_local).astype(np.float32)
        self._sin_local: np.ndarray = np.sin(self.angles_local).astype(np.float32)

        # Preallocated MPPI time vector
        self._t_vec: np.ndarray = (np.arange(1, self.horizon + 1, dtype=np.float32) * self.dt)

        # Episode state (populated on reset)
        self._ep_cursor: int = 0
        self._ep_order: np.ndarray = self.rng.permutation(self.ep_indices)
        self.ep_id: int = 0
        self.ep_category: str = ""
        self.ep_max_steps: int = self.max_steps
        self.step_count: int = 0

        # Active kinematic parameters
        self.base_v_max: float = SIM_REGIME["v_max"]
        self.base_cruise_v: float = SIM_REGIME["cruise_v"]
        self.min_linear_speed: float = SIM_REGIME["min_v"]
        self.base_w_max: float = SIM_REGIME["w_max"]
        self.base_lookahead: float = SIM_REGIME["lookahead"]
        self.accel_lim_v: float = SIM_REGIME["accel_v"]
        self.decel_lim_v: float = SIM_REGIME["decel_v"]
        self.jerk_lim_v: float = SIM_REGIME["jerk_v"]
        self.accel_lim_w: float = SIM_REGIME["accel_w"]
        self.jerk_lim_w: float = SIM_REGIME["jerk_w"]
        self.w_vel: float = SIM_REGIME["w_vel"]
        self.w_vel_overshoot: float = W_VEL_OVERSHOOT
        self.lat_accel_max: float = SIM_REGIME["lat_accel_max"]
        self.kp_heading: float = SIM_REGIME["kp_heading"]
        self.noise_v: float = SIM_REGIME["noise_v"]
        self.noise_w: float = SIM_REGIME["noise_w"]
        self.dynamic_repulsive_dist: float = SIM_REGIME["dyn_rep_dist"]
        self.evasion_range: float = SIM_REGIME["evasion_range"]
        self.swerve_bias_strength: float = SIM_REGIME["swerve_strength"]
        self.person_social_margin: float = SIM_REGIME["person_social_margin"]
        self.swerve_lock_duration: int = 8
        self._scurve_filter = DifferentialSCurveFilter(
            v_limits=SCurveLimits(
                v_min=0.0,
                v_max=self.base_v_max,
                accel_max=self.accel_lim_v,
                decel_max=self.decel_lim_v,
                jerk_max=self.jerk_lim_v,
            ),
            w_limits=SCurveLimits(
                v_min=-self.base_w_max,
                v_max=self.base_w_max,
                accel_max=self.accel_lim_w,
                decel_max=self.accel_lim_w,
                jerk_max=self.jerk_lim_w,
            ),
        )

        # LiDAR noise parameters
        self.lidar_p_drop: float = 0.025
        self.lidar_sigma: float = 0.014
        self.lidar_max_range: float = 8.0
        self._r_steps: np.ndarray = np.arange(0.16, self.lidar_max_range, 0.035, dtype=np.float32)

        # Scenario geometry
        self._waypoints: np.ndarray = np.zeros((2, 3), dtype=np.float32)
        self._wpt_arc: np.ndarray = np.zeros(2, dtype=np.float32)
        self._total_path_len: float = 1.0
        self._goal_pos: np.ndarray = np.zeros(2, dtype=np.float32)
        self._boxes: np.ndarray = np.zeros((0, 5), dtype=np.float32)
        self._box_ct: np.ndarray = np.zeros(0, dtype=np.float32)
        self._box_st: np.ndarray = np.zeros(0, dtype=np.float32)
        self._scircles: np.ndarray = np.zeros((0, 3), dtype=np.float32)
        self._dyn_spec: np.ndarray = np.zeros((0, 8), dtype=np.float32)
        self._map_dict: Optional[Dict[str, Any]] = None

        # Dynamic robot & obstacle state
        self.x: float = 0.0
        self.y: float = 0.0
        self.yaw: float = 0.0
        self.current_target_index: int = 0
        self._is_pivoting: bool = False
        self._swerve_bias: float = 0.0
        self._swerve_lock_ticks: int = 0
        self.last_target_v: float = 0.0
        self.last_target_w: float = 0.0
        self.last_cmd_v: float = 0.0
        self.last_cmd_w: float = 0.0
        self.last_pub_v: float = 0.0
        self.last_pub_w: float = 0.0
        self._prev_action: np.ndarray = nominal_raw_action()
        self._prev_progress_m: float = 0.0

        self._dyn_pos: np.ndarray = np.zeros((0, 2), dtype=np.float32)
        self._dyn_vel: np.ndarray = np.zeros((0, 2), dtype=np.float32)
        self._dyn_r: np.ndarray = np.zeros(0, dtype=np.float32)

        # Cached current scan
        self._scan_local: np.ndarray = np.zeros((0, 2), dtype=np.float32)
        self._obstacles_world: np.ndarray = np.zeros((0, 2), dtype=np.float32)
        self._true_min_scan: float = 99.0

    def _sample_regime(self) -> None:
        if self.regime == "sim":
            u = 1.0
        elif self.regime == "pi5":
            u = 0.0
        else:
            # Mix exact endpoint regimes (25% Pi 5, 25% Sim) and intermediate scales (50%)
            draw = float(self.rng.random())
            if draw < 0.25:
                u = 0.0
            elif draw < 0.50:
                u = 1.0
            else:
                u = float(self.rng.uniform(0.05, 0.95))

        def _interp(key: str) -> float:
            return (1.0 - u) * PI5_REGIME[key] + u * SIM_REGIME[key]

        self.base_v_max = _interp("v_max")
        self.base_cruise_v = _interp("cruise_v")
        self.min_linear_speed = _interp("min_v")
        self.base_w_max = _interp("w_max")
        self.base_lookahead = _interp("lookahead")
        self.accel_lim_v = _interp("accel_v")
        self.decel_lim_v = _interp("decel_v")
        self.jerk_lim_v = _interp("jerk_v")
        self.accel_lim_w = _interp("accel_w")
        self.jerk_lim_w = _interp("jerk_w")
        self.w_vel = _interp("w_vel")
        self.lat_accel_max = _interp("lat_accel_max")
        self.kp_heading = _interp("kp_heading")
        self.noise_v = _interp("noise_v")
        self.noise_w = _interp("noise_w")
        self.dynamic_repulsive_dist = _interp("dyn_rep_dist")
        self.evasion_range = _interp("evasion_range")
        self.swerve_bias_strength = _interp("swerve_strength")
        self.person_social_margin = _interp("person_social_margin")
        self._scurve_filter.update_limits(
            v_limits=SCurveLimits(
                v_min=0.0,
                v_max=self.base_v_max,
                accel_max=self.accel_lim_v,
                decel_max=self.decel_lim_v,
                jerk_max=self.jerk_lim_v,
            ),
            w_limits=SCurveLimits(
                v_min=-self.base_w_max,
                v_max=self.base_w_max,
                accel_max=self.accel_lim_w,
                decel_max=self.accel_lim_w,
                jerk_max=self.jerk_lim_w,
            ),
        )

        if self.domain_randomize:
            self.lidar_p_drop = float(self.rng.uniform(0.0, 0.40))
            self.lidar_sigma = float(self.rng.uniform(0.005, 0.035))
            self.lidar_max_range = 12.0 if self.rng.random() < 0.5 else 8.0
        else:
            self.lidar_p_drop = 0.025
            self.lidar_sigma = 0.014
            self.lidar_max_range = 8.0

        self._r_steps = np.arange(0.16, self.lidar_max_range, 0.035, dtype=np.float32)

    def _update_dyn_obstacles(self, t_sec: float) -> None:
        nd = len(self._dyn_spec)
        if nd == 0:
            self._dyn_pos = np.zeros((0, 2), dtype=np.float32)
            self._dyn_vel = np.zeros((0, 2), dtype=np.float32)
            self._dyn_r = np.zeros(0, dtype=np.float32)
            return

        x0 = self._dyn_spec[:, 0]
        y0 = self._dyn_spec[:, 1]
        x1 = self._dyn_spec[:, 2]
        y1 = self._dyn_spec[:, 3]
        spd = self._dyn_spec[:, 4]
        rad = self._dyn_spec[:, 5]
        phase0 = self._dyn_spec[:, 7]

        dx = x1 - x0
        dy = y1 - y0
        seg_len = np.maximum(np.hypot(dx, dy), 1e-4)
        ux = dx / seg_len
        uy = dy / seg_len

        # Triangle-wave back-and-forth patrol along [p0, p1]
        total_dist = phase0 * seg_len + spd * t_sec
        period = 2.0 * seg_len
        cyc = np.mod(total_dist, period)
        forward = cyc <= seg_len
        s = np.where(forward, cyc, period - cyc)
        sign = np.where(forward, 1.0, -1.0)

        px = x0 + ux * s
        py = y0 + uy * s
        vx = ux * spd * sign
        vy = uy * spd * sign

        self._dyn_pos = np.column_stack((px, py)).astype(np.float32)
        self._dyn_vel = np.column_stack((vx, vy)).astype(np.float32)
        self._dyn_r = rad.astype(np.float32)

    def _raycast_world(self) -> Tuple[np.ndarray, np.ndarray, float]:
        """Vectorized 360-beam raycast returning (scan_local (M,2), obstacles_world (M,2), true_min_scan)."""
        max_r = self.lidar_max_range
        world_angles = self.yaw + self.angles_local
        dirs_x = np.cos(world_angles).astype(np.float32)
        dirs_y = np.sin(world_angles).astype(np.float32)

        best_r = np.full(self.num_beams, max_r + 1.0, dtype=np.float32)

        # 1. Real occupancy map grid raycast (if real_map_route)
        if self._map_dict is not None:
            m = self._map_dict
            r_steps = self._r_steps
            rx = self.x + dirs_x[:, None] * r_steps[None, :]
            ry = self.y + dirs_y[:, None] * r_steps[None, :]
            gx = np.floor((rx - m["ox"]) / m["res"]).astype(np.int32)
            gy = np.floor((ry - m["oy"]) / m["res"]).astype(np.int32)
            inside = (gx >= 0) & (gx < m["w"]) & (gy >= 0) & (gy < m["h"])
            hits = np.zeros_like(inside, dtype=bool)
            hits[inside] = m["occ"][gy[inside], gx[inside]]
            any_hit = np.any(hits, axis=1)
            first_idx = np.argmax(hits, axis=1)
            best_r[any_hit] = r_steps[first_idx[any_hit]]

        # 2. Vectorized ray-OBB intersection across all episode boxes simultaneously
        nb = len(self._boxes)
        if nb > 0:
            dx = self.x - self._boxes[:, 0]  # (B,)
            dy = self.y - self._boxes[:, 1]  # (B,)
            ct = self._box_ct                # (B,)
            st = self._box_st                # (B,)
            hw = self._boxes[:, 2]           # (B,)
            hh = self._boxes[:, 3]           # (B,)

            ro_x = (dx * ct - dy * st)[None, :]  # (1, B)
            ro_y = (dx * st + dy * ct)[None, :]  # (1, B)
            rd_x = dirs_x[:, None] * ct[None, :] - dirs_y[:, None] * st[None, :]  # (360, B)
            rd_y = dirs_x[:, None] * st[None, :] + dirs_y[:, None] * ct[None, :]  # (360, B)

            eps = 1e-7
            inv_x = 1.0 / np.where(np.abs(rd_x) > eps, rd_x, np.copysign(eps, rd_x))
            inv_y = 1.0 / np.where(np.abs(rd_y) > eps, rd_y, np.copysign(eps, rd_y))

            tx1 = (-hw[None, :] - ro_x) * inv_x
            tx2 = (hw[None, :] - ro_x) * inv_x
            ty1 = (-hh[None, :] - ro_y) * inv_y
            ty2 = (hh[None, :] - ro_y) * inv_y

            tmin = np.maximum(np.minimum(tx1, tx2), np.minimum(ty1, ty2))
            tmax = np.minimum(np.maximum(tx1, tx2), np.maximum(ty1, ty2))
            hit = (tmax >= np.maximum(tmin, 0.02)) & (tmin < max_r)
            t_box = np.where(hit, np.where(tmin > 0.02, tmin, tmax), max_r + 1.0)
            best_r = np.minimum(best_r, np.min(t_box, axis=1))

        # 3. Vectorized ray-circle intersection across static + dynamic circles simultaneously
        nc = len(self._scircles)
        nd = len(self._dyn_pos)
        if nc + nd > 0:
            if nc > 0 and nd > 0:
                cx = np.concatenate((self._scircles[:, 0], self._dyn_pos[:, 0]))
                cy = np.concatenate((self._scircles[:, 1], self._dyn_pos[:, 1]))
                cr = np.concatenate((self._scircles[:, 2], self._dyn_r))
            elif nc > 0:
                cx, cy, cr = self._scircles[:, 0], self._scircles[:, 1], self._scircles[:, 2]
            else:
                cx, cy, cr = self._dyn_pos[:, 0], self._dyn_pos[:, 1], self._dyn_r

            fx = (self.x - cx)[None, :]  # (1, C)
            fy = (self.y - cy)[None, :]  # (1, C)
            b = 2.0 * (fx * dirs_x[:, None] + fy * dirs_y[:, None])
            c_term = fx * fx + fy * fy - (cr * cr)[None, :]
            disc = b * b - 4.0 * c_term
            mask = disc >= 0.0
            t_circ = np.full_like(disc, max_r + 1.0)
            if np.any(mask):
                sq = np.sqrt(np.maximum(disc, 0.0))
                t1 = (-b - sq) * 0.5
                t2 = (-b + sq) * 0.5
                t_val = np.where(t1 > 0.02, t1, np.where(t2 > 0.02, t2, max_r + 1.0))
                t_circ = np.where(mask, t_val, max_r + 1.0)
            best_r = np.minimum(best_r, np.min(t_circ, axis=1))

        # Noise-free geometric minimum scan distance for safety evaluation
        true_min_scan = float(np.min(best_r))
        # Also guard against direct circle overlap if a dynamic pedestrian touches chassis
        if nd > 0:
            dyn_surface_d = np.hypot(self._dyn_pos[:, 0] - self.x, self._dyn_pos[:, 1] - self.y) - self._dyn_r
            true_min_scan = min(true_min_scan, float(np.min(dyn_surface_d)))

        # Apply YDLIDAR range noise, min/max range filtering, and random beam dropout
        noisy_r = best_r + self.rng.normal(0.0, self.lidar_sigma, size=self.num_beams).astype(np.float32)
        valid = (best_r <= max_r) & (noisy_r >= 0.14) & (noisy_r <= max_r)
        if self.lidar_p_drop > 0.0:
            valid &= self.rng.random(self.num_beams) >= self.lidar_p_drop

        if np.any(valid):
            r_v = noisy_r[valid]
            lx = r_v * self._cos_local[valid]
            ly = r_v * self._sin_local[valid]
            scan_local = np.column_stack((lx, ly)).astype(np.float32)

            wx = self.x + r_v * dirs_x[valid]
            wy = self.y + r_v * dirs_y[valid]
            obs_world = np.column_stack((wx, wy)).astype(np.float32)
        else:
            scan_local = np.zeros((0, 2), dtype=np.float32)
            obs_world = np.zeros((0, 2), dtype=np.float32)

        return scan_local, obs_world, true_min_scan

    def _compute_path_progress_and_cte(self) -> Tuple[float, float]:
        """Compute geodesic arc-length progress (m) and cross-track error (m) along waypoints."""
        wpts = self._waypoints[:, :2]
        n = len(wpts)
        if n < 2:
            d = math.hypot(float(wpts[0, 0]) - self.x, float(wpts[0, 1]) - self.y)
            return 0.0, d

        # Search segments around current_target_index for smooth, monotonic-friendly projection
        lo = max(0, self.current_target_index - 4)
        hi = min(n - 1, self.current_target_index + 14)
        p0 = wpts[lo:hi]
        p1 = wpts[lo + 1 : hi + 1]
        seg = p1 - p0
        seg_len_sq = np.sum(seg * seg, axis=1)
        rel_x = self.x - p0[:, 0]
        rel_y = self.y - p0[:, 1]
        dot = rel_x * seg[:, 0] + rel_y * seg[:, 1]
        t = np.where(seg_len_sq > 1e-8, np.clip(dot / np.maximum(seg_len_sq, 1e-8), 0.0, 1.0), 0.0)
        proj_x = p0[:, 0] + t * seg[:, 0]
        proj_y = p0[:, 1] + t * seg[:, 1]
        dists = np.hypot(self.x - proj_x, self.y - proj_y)
        best_local = int(np.argmin(dists))
        best_seg = lo + best_local
        seg_len = math.sqrt(float(seg_len_sq[best_local]))
        progress_m = float(self._wpt_arc[best_seg] + t[best_local] * seg_len)
        cte = float(dists[best_local])
        return progress_m, cte

    def _get_lookahead_and_curvature(self, lookahead_dist: float) -> Tuple[float, float, int, float]:
        """Match `route_runner.py` get_lookahead_target + compute upcoming path curvature."""
        wpts = self._waypoints
        n = len(wpts)
        start_search = max(0, min(self.current_target_index, n - 1))
        end_search = min(n, start_search + 8)
        pts_win = wpts[start_search:end_search, :2]
        dists = np.hypot(pts_win[:, 0] - self.x, pts_win[:, 1] - self.y)
        closest_idx = start_search + int(np.argmin(dists))
        self.current_target_index = closest_idx

        arc_target = self._wpt_arc[closest_idx] + lookahead_dist
        target_idx = int(np.searchsorted(self._wpt_arc, arc_target, side="left"))
        if target_idx >= n:
            target_idx = n - 1

        tx = float(wpts[target_idx, 0])
        ty = float(wpts[target_idx, 1])

        # Path curvature: max heading turn across upcoming ~1.0 m of waypoints
        curv_end = min(n - 1, closest_idx + 8)
        if curv_end > closest_idx + 1:
            yaw_a = float(wpts[closest_idx, 2])
            yaw_b = float(wpts[curv_end, 2])
            path_curv = abs(_wrap_angle(yaw_b - yaw_a))
        else:
            path_curv = 0.0

        return tx, ty, target_idx, path_curv

    def _compute_lateral_clearances(self, target_heading: float) -> Tuple[float, float]:
        """Match `route_runner._compute_lateral_corridor_clearances`."""
        left_clear = 2.0
        right_clear = 2.0
        obs = self._obstacles_world
        if len(obs) == 0:
            return left_clear, right_clear
        dx = obs[:, 0] - self.x
        dy = obs[:, 1] - self.y
        ch = math.cos(target_heading)
        sh = math.sin(target_heading)
        fwd = dx * ch + dy * sh
        lat = -dx * sh + dy * ch
        corridor = (fwd > -0.15) & (fwd < 1.80)
        if np.any(corridor):
            lat_c = lat[corridor]
            l_pts = lat_c[lat_c > 0.12]
            r_pts = -lat_c[lat_c < -0.12]
            if len(l_pts) > 0:
                left_clear = float(np.min(l_pts))
            if len(r_pts) > 0:
                right_clear = float(np.min(r_pts))
        return left_clear, right_clear

    def _dyn_metrics(self) -> Tuple[float, float]:
        """Compute (nearest_dyn_dist, min_cpa) matching `route_runner.py`."""
        nd = len(self._dyn_pos)
        if nd == 0:
            return 99.0, 99.0

        d_obs = np.hypot(self._dyn_pos[:, 0] - self.x, self._dyn_pos[:, 1] - self.y)
        nearest_dyn = float(np.min(d_obs))

        check_n = min(12, self.horizon)
        t_vec = self._t_vec[:check_n]  # (C,)
        nom_v = max(self.min_linear_speed, self.base_cruise_v * 0.7)
        ego_x = self.x + nom_v * math.cos(self.yaw) * t_vec
        ego_y = self.y + nom_v * math.sin(self.yaw) * t_vec

        pred_x = self._dyn_pos[:, 0:1] + self._dyn_vel[:, 0:1] * t_vec[None, :]
        pred_y = self._dyn_pos[:, 1:2] + self._dyn_vel[:, 1:2] * t_vec[None, :]
        cpa = np.hypot(pred_x - ego_x[None, :], pred_y - ego_y[None, :])
        min_cpa = float(np.min(cpa))
        return nearest_dyn, min_cpa

    def _build_obs(self, lookahead_dist: Optional[float] = None) -> Tuple[np.ndarray, float, float, float]:
        """Build 36-D observation and return (obs, heading_error, dist_to_final, cross_track_err)."""
        la = self.base_lookahead if lookahead_dist is None else lookahead_dist
        tx, ty, _, path_curv = self._get_lookahead_and_curvature(la)
        target_heading = math.atan2(ty - self.y, tx - self.x)
        heading_error = _wrap_angle(target_heading - self.yaw)
        left_clear, right_clear = self._compute_lateral_clearances(target_heading)
        dist_to_final = math.hypot(float(self._goal_pos[0]) - self.x, float(self._goal_pos[1]) - self.y)
        _, cte = self._compute_path_progress_and_cte()
        nearest_dyn, min_cpa = self._dyn_metrics()

        obs = build_tuner_observation(
            scan_local=self._scan_local,
            left_clear=left_clear,
            right_clear=right_clear,
            heading_error=heading_error,
            path_curvature=path_curv,
            dist_to_final=dist_to_final,
            cross_track_err=cte,
            last_pub_v=self.last_pub_v,
            last_pub_w=self.last_pub_w,
            base_v_max=self.base_v_max,
            base_w_max=self.base_w_max,
            nearest_dyn_dist=nearest_dyn,
            min_cpa=min_cpa,
        )
        return obs, heading_error, dist_to_final, cte

    def reset(
        self,
        episode_idx: Optional[int] = None,
        seed: Optional[int] = None,
    ) -> np.ndarray:
        """Reset environment to a new scenario episode and return initial 36-D observation."""
        if seed is not None:
            self.rng = np.random.default_rng(seed)

        if episode_idx is None:
            if self._ep_cursor >= len(self._ep_order):
                self._ep_order = self.rng.permutation(self.ep_indices)
                self._ep_cursor = 0
            ep_id = int(self._ep_order[self._ep_cursor])
            self._ep_cursor += 1
        else:
            ep_id = int(episode_idx)

        self.ep_id = ep_id
        self.ep_category = str(self.dataset.category[ep_id])
        self.step_count = 0

        # Load scenario geometry
        sp = self.dataset.start_pose[ep_id]
        self.x = float(sp[0])
        self.y = float(sp[1])
        self.yaw = float(sp[2])
        self._goal_pos = self.dataset.goal_pos[ep_id].copy()

        nw = int(self.dataset.num_waypoints[ep_id])
        self._waypoints = self.dataset.waypoints[ep_id, :nw].copy()
        if nw > 1:
            seg_d = np.linalg.norm(np.diff(self._waypoints[:, :2], axis=0), axis=1)
            self._wpt_arc = np.concatenate(([0.0], np.cumsum(seg_d))).astype(np.float32)
            self._total_path_len = float(self._wpt_arc[-1])
        else:
            self._wpt_arc = np.zeros(1, dtype=np.float32)
            self._total_path_len = 0.0

        nb = int(self.dataset.num_boxes[ep_id])
        self._boxes = self.dataset.boxes[ep_id, :nb].copy()
        if nb > 0:
            self._box_ct = np.cos(-self._boxes[:, 4]).astype(np.float32)
            self._box_st = np.sin(-self._boxes[:, 4]).astype(np.float32)
        else:
            self._box_ct = np.zeros(0, dtype=np.float32)
            self._box_st = np.zeros(0, dtype=np.float32)

        nc = int(self.dataset.num_scircles[ep_id])
        self._scircles = self.dataset.scircles[ep_id, :nc].copy()

        nd = int(self.dataset.num_dyn[ep_id])
        self._dyn_spec = self.dataset.dyn_obs[ep_id, :nd].copy()

        mi = int(self.dataset.map_idx[ep_id])
        self._map_dict = self.dataset.maps[mi] if mi >= 0 else None

        # Domain randomization
        self._sample_regime()
        if self.adaptive_max_steps:
            needed = int(math.ceil(self._total_path_len / max(0.005, self.base_cruise_v * self.dt) * 1.55)) + 40
            self.ep_max_steps = max(self.max_steps, min(650, needed))
        else:
            self.ep_max_steps = self.max_steps

        # Reset controller state
        self.current_target_index = 0
        self._is_pivoting = False
        self._swerve_bias = 0.0
        self._swerve_lock_ticks = 0
        self.last_target_v = 0.0
        self.last_target_w = 0.0
        self.last_cmd_v = 0.0
        self.last_cmd_w = 0.0
        self.last_pub_v = 0.0
        self.last_pub_w = 0.0
        self._scurve_filter.reset(0.0, 0.0)
        self._prev_action = nominal_raw_action()

        self._update_dyn_obstacles(0.0)
        self._scan_local, self._obstacles_world, self._true_min_scan = self._raycast_world()
        self._prev_progress_m, _ = self._compute_path_progress_and_cte()

        obs, _, _, _ = self._build_obs()
        return obs

    def _run_mppi(
        self,
        cruise_v: float,
        lookahead_dist: float,
        w_cross_track: float,
        w_heading: float,
        static_rep_dist: float,
        static_w_rep: float,
    ) -> Tuple[float, float, float]:
        """Run vectorized 80x15 MPPI inner loop and return (pub_v, pub_w, heading_error)."""
        tx, ty, target_idx, path_curv = self._get_lookahead_and_curvature(lookahead_dist)
        target_heading = math.atan2(ty - self.y, tx - self.x)
        heading_error = _wrap_angle(target_heading - self.yaw)
        dist_to_final = math.hypot(float(self._goal_pos[0]) - self.x, float(self._goal_pos[1]) - self.y)

        approach_scale = max(0.0, min(1.0, dist_to_final / 0.45)) if dist_to_final < 0.45 else 1.0

        # Dynamic obstacle predictive slowdown & swerve side commitment
        nd = len(self._dyn_pos)
        dyn_slowdown = 1.0
        close_dyn_idx: List[int] = []
        if nd > 0:
            d_obs = np.hypot(self._dyn_pos[:, 0] - self.x, self._dyn_pos[:, 1] - self.y)
            for i in range(nd):
                di = float(d_obs[i])
                if di < self.evasion_range:
                    close_dyn_idx.append(i)
                if di < 1.5:
                    check_n = min(12, self.horizon)
                    t_v = self._t_vec[:check_n]
                    nom_v = max(self.min_linear_speed, cruise_v * 0.7)
                    ego_x = self.x + nom_v * math.cos(self.yaw) * t_v
                    ego_y = self.y + nom_v * math.sin(self.yaw) * t_v
                    px = self._dyn_pos[i, 0] + self._dyn_vel[i, 0] * t_v
                    py = self._dyn_pos[i, 1] + self._dyn_vel[i, 1] * t_v
                    min_cpa = float(np.min(np.hypot(px - ego_x, py - ego_y)))
                    if min_cpa < 0.65:
                        dyn_slowdown = min(dyn_slowdown, max(0.35, min_cpa / 0.65))

        is_evading = len(close_dyn_idx) > 0

        # Heading-velocity coupling with hysteresis pivot alignment
        abs_h_err = abs(heading_error)
        pivot_enter = math.radians(28.0 if dist_to_final < 0.40 else 52.0)
        pivot_exit = math.radians(14.0 if dist_to_final < 0.40 else 18.0)
        if self._is_pivoting:
            if abs_h_err <= pivot_exit:
                self._is_pivoting = False
        elif abs_h_err > pivot_enter:
            self._is_pivoting = True

        # Approximate preview curvature kappa (1/m) from upcoming ~1.0m waypoint heading change
        kappa_est = path_curv / max(0.35, float(lookahead_dist))
        if self._is_pivoting:
            corner_scale = 0.0
            v_env = 0.0
        else:
            frac = min(1.0, abs_h_err / max(math.radians(20.0), pivot_enter))
            corner_scale = 0.35 + 0.65 * 0.5 * (1.0 + math.cos(math.pi * frac))
            v_kappa = min(
                math.sqrt(max(1e-4, self.lat_accel_max) / max(kappa_est, 1e-3)),
                0.85 * self.base_w_max / max(kappa_est, 1e-3),
            )
            v_env = float(np.clip(min(cruise_v * corner_scale * approach_scale * dyn_slowdown, v_kappa), 0.0, self.base_v_max))

        v_mean = v_env

        K = self.num_samples
        T = self.horizon
        if self._is_pivoting:
            v_seq = np.zeros((K, T), dtype=np.float32)
        else:
            v_seq = self.rng.normal(v_mean, self.noise_v, (K, T)).astype(np.float32)

        # Swerve commitment for dynamic obstacles
        if len(close_dyn_idx) > 0:
            if abs_h_err > math.radians(45.0):
                self._swerve_bias = 0.0
                self._swerve_lock_ticks = 0
            elif self._swerve_lock_ticks <= 0:
                nearest_i = min(close_dyn_idx, key=lambda idx: math.hypot(
                    float(self._dyn_pos[idx, 0]) - self.x, float(self._dyn_pos[idx, 1]) - self.y
                ))
                obs_dist = math.hypot(
                    float(self._dyn_pos[nearest_i, 0]) - self.x,
                    float(self._dyn_pos[nearest_i, 1]) - self.y,
                )
                check_n = min(10, T)
                t_v = self._t_vec[:check_n]
                ego_x = self.x + v_mean * math.cos(self.yaw) * t_v
                ego_y = self.y + v_mean * math.sin(self.yaw) * t_v
                px = self._dyn_pos[nearest_i, 0] + self._dyn_vel[nearest_i, 0] * t_v
                py = self._dyn_pos[nearest_i, 1] + self._dyn_vel[nearest_i, 1] * t_v
                cpa_idx = int(np.argmin(np.hypot(px - ego_x, py - ego_y)))
                dx_t = tx - self.x
                dy_t = ty - self.y
                dx_o = float(px[cpa_idx]) - self.x
                dy_o = float(py[cpa_idx]) - self.y
                cross = dx_t * dy_o - dy_t * dx_o
                proposed_sign = -1.0 if cross > 0 else 1.0
                left_c, right_c = self._compute_lateral_clearances(target_heading)
                min_side_clear = self.robot_radius + 0.14
                if proposed_sign < 0 and right_c < min_side_clear and left_c > right_c + 0.12:
                    proposed_sign = 1.0
                elif proposed_sign > 0 and left_c < min_side_clear and right_c > left_c + 0.12:
                    proposed_sign = -1.0

                raw_bias = self.swerve_bias_strength * (self.evasion_range / max(0.25, obs_dist))
                max_bias = 0.65 if self.base_v_max > 0.4 else 0.35
                bias_mag = min(max_bias, max(0.18, raw_bias))
                self._swerve_bias = proposed_sign * bias_mag
                self._swerve_lock_ticks = self.swerve_lock_duration
            else:
                self._swerve_lock_ticks -= 1
        else:
            if self._swerve_lock_ticks > 0:
                self._swerve_lock_ticks -= 1
            else:
                self._swerve_bias = 0.0

        w_guidance = self.kp_heading * heading_error
        if corner_scale == 0.0 and abs_h_err > math.radians(5.0):
            min_pivot_w = min(0.35, 0.85 * self.base_w_max)
            if abs(w_guidance) < min_pivot_w:
                w_guidance = math.copysign(min_pivot_w, heading_error)

        w_mean = float(np.clip(w_guidance + self._swerve_bias, -self.base_w_max, self.base_w_max))
        eff_noise_w = self.noise_w * (1.35 if is_evading else 1.0)
        w_seq = self.rng.normal(w_mean, eff_noise_w, (K, T)).astype(np.float32)

        v_seq = np.clip(v_seq, 0.0, self.base_v_max)
        w_seq = np.clip(w_seq, -self.base_w_max, self.base_w_max)

        # 2. Vectorized trajectory rollout (identical to route_runner.py lines 2515-2518)
        yaw_rollout = np.empty((K, T), dtype=np.float32)
        yaw_rollout[:, 0] = self.yaw
        yaw_rollout[:, 1:] = self.yaw + np.cumsum(w_seq[:, :-1], axis=1) * self.dt

        x_rollout = np.empty((K, T), dtype=np.float32)
        y_rollout = np.empty((K, T), dtype=np.float32)
        x_rollout[:, 0] = self.x
        y_rollout[:, 0] = self.y
        x_rollout[:, 1:] = self.x + np.cumsum(v_seq[:, :-1] * np.cos(yaw_rollout[:, :-1]) * self.dt, axis=1)
        y_rollout[:, 1:] = self.y + np.cumsum(v_seq[:, :-1] * np.sin(yaw_rollout[:, :-1]) * self.dt, axis=1)

        # 3. Vectorized MPPI costs
        costs = np.zeros(K, dtype=np.float32)

        # Velocity tracking cost J_vel against target envelope v_env
        if T > 1:
            v_err = v_seq[:, :-1] - v_env
        else:
            v_err = v_seq - v_env
        v_over = np.maximum(0.0, v_err)
        costs += self.w_vel * np.mean(v_err * v_err, axis=1) + self.w_vel_overshoot * np.mean(v_over * v_over, axis=1)

        # Terminal distance cost
        terminal_dists = np.hypot(x_rollout[:, -1] - tx, y_rollout[:, -1] - ty)
        costs += self.w_dist * terminal_dists

        # Horizon-wide heading cost
        h_err = np.arctan2(np.sin(target_heading - yaw_rollout), np.cos(target_heading - yaw_rollout))
        costs += (w_heading / float(T)) * np.sum(np.abs(h_err), axis=1)

        # Cross-track error cost along local upcoming path
        if not self._is_pivoting:
            lp_end = min(len(self._waypoints), target_idx + 2)
            local_path = self._waypoints[self.current_target_index : lp_end, :2]
            if len(local_path) > 0:
                dx_p = x_rollout[:, :, None] - local_path[None, None, :, 0]
                dy_p = y_rollout[:, :, None] - local_path[None, None, :, 1]
                min_p_dists = np.sqrt(np.min(dx_p * dx_p + dy_p * dy_p, axis=2))
                costs += w_cross_track * np.sum(min_p_dists, axis=1)

        # Dynamic obstacle collision + repulsion + Mahalanobis risk
        if nd > 0:
            roll_xy = np.stack((x_rollout, y_rollout), axis=-1)  # (K, T, 2)
            t_col = self._t_vec[:, None]  # (T, 1)
            std_t = np.full((T, 2), 0.08, dtype=np.float32) + 0.12 * t_col
            sigma_pad = np.minimum(0.16, 0.40 * np.hypot(std_t[:, 0], std_t[:, 1]))
            for i in range(nd):
                traj_t = self._dyn_pos[i][None, :] + self._dyn_vel[i][None, :] * t_col  # (T, 2)
                diff = roll_xy - traj_t[None, :, :]
                dists = np.hypot(diff[:, :, 0], diff[:, :, 1])
                r_obs = float(self._dyn_r[i])
                eff_coll_r = (self.robot_radius + 0.04 + r_obs + sigma_pad)[None, :]
                costs[np.any(dists < eff_coll_r, axis=1)] += self.w_collision

                eff_bubble = np.maximum(
                    self.dynamic_repulsive_dist,
                    eff_coll_r + self.person_social_margin + 0.20 + np.mean(std_t, axis=-1)[None, :],
                )
                rep_mask = dists < eff_bubble
                if np.any(rep_mask):
                    pen = np.where(rep_mask, eff_bubble - dists, 0.0)
                    costs += self.dynamic_w_repulsive * np.sum(pen + 0.75 * pen * pen, axis=1)

                sx2 = (std_t[:, 0] + r_obs + self.robot_radius) ** 2 + 1e-4
                sy2 = (std_t[:, 1] + r_obs + self.robot_radius) ** 2 + 1e-4
                maha2 = (diff[:, :, 0] ** 2) / sx2[None, :] + (diff[:, :, 1] ** 2) / sy2[None, :]
                costs += 18.0 * np.sum(np.exp(-0.5 * np.minimum(maha2, 20.0)), axis=1)

        # Static obstacle collision & quadratic repulsion (reachable-radius filter + cKDTree)
        obs = self._obstacles_world
        if len(obs) > 0 and not self._is_pivoting:
            reach_r = self.base_v_max * T * self.dt + max(static_rep_dist, self.collision_radius) + 0.15
            near_mask = ((obs[:, 0] - self.x) ** 2 + (obs[:, 1] - self.y) ** 2) <= (reach_r * reach_r)
            near_obs = obs[near_mask]
            if len(near_obs) > 0:
                if nd > 0:
                    keep_static = np.ones(len(near_obs), dtype=bool)
                    for i in range(nd):
                        dr = float(self._dyn_r[i]) + 0.14
                        keep_static &= (np.hypot(near_obs[:, 0] - self._dyn_pos[i, 0], near_obs[:, 1] - self._dyn_pos[i, 1]) > dr)
                    static_obs = near_obs[keep_static]
                else:
                    static_obs = near_obs

                d_ub = max(static_rep_dist, self.collision_radius) + 1e-4

                def _min_dists_to(pts_xy: np.ndarray, x_r: np.ndarray, y_r: np.ndarray) -> np.ndarray:
                    flat_xy = np.column_stack((x_r.ravel(), y_r.ravel()))
                    dists, _ = cKDTree(pts_xy).query(flat_xy, k=1, distance_upper_bound=d_ub)
                    return dists.reshape(x_r.shape)

                if nd == 0 or len(static_obs) == len(near_obs):
                    min_dists = _min_dists_to(near_obs, x_rollout, y_rollout)
                    costs += self.w_collision * np.sum(min_dists < self.collision_radius, axis=1)
                    pen = np.clip(static_rep_dist - min_dists, 0.0, static_rep_dist)
                    costs += static_w_rep * np.sum(pen * pen, axis=1)
                else:
                    min_imm = _min_dists_to(near_obs, x_rollout[:, :2], y_rollout[:, :2])
                    costs += self.w_collision * np.sum(min_imm < self.collision_radius, axis=1)
                    pen_imm = np.clip(static_rep_dist - min_imm, 0.0, static_rep_dist)
                    costs += static_w_rep * np.sum(pen_imm * pen_imm, axis=1)
                    if len(static_obs) > 0 and T > 2:
                        min_fut = _min_dists_to(static_obs, x_rollout[:, 2:], y_rollout[:, 2:])
                        costs += self.w_collision * np.sum(min_fut < self.collision_radius, axis=1)
                        pen_fut = np.clip(static_rep_dist - min_fut, 0.0, static_rep_dist)
                        costs += static_w_rep * np.sum(pen_fut * pen_fut, axis=1)

        # 4. Softmax weighting
        beta = float(np.min(costs))
        weights = np.exp(-(costs - beta) / self.lambda_weight)
        w_sum = float(np.sum(weights))
        if w_sum > 1e-12 and np.isfinite(w_sum):
            weights /= w_sum
        else:
            weights = np.full(K, 1.0 / K, dtype=np.float32)

        optimal_v = float(np.sum(weights * v_seq[:, 0]))
        optimal_w = float(np.sum(weights * w_seq[:, 0]))

        # 5. EMA Low-Pass Filter + Jerk-Limited S-Curve Filter + Motor Deadband (matching route_runner.py)
        target_v = self.ema_alpha_v * optimal_v + (1.0 - self.ema_alpha_v) * self.last_target_v
        target_w = self.ema_alpha_w * optimal_w + (1.0 - self.ema_alpha_w) * self.last_target_w
        self.last_target_v = target_v
        self.last_target_w = target_w

        slew_v, slew_w = self._scurve_filter.step(target_v, target_w, self.dt, bypass=False)
        slew_v = float(np.clip(slew_v, 0.0, self.base_v_max))
        slew_w = float(np.clip(slew_w, -self.base_w_max, self.base_w_max))
        self.last_cmd_v = slew_v
        self.last_cmd_w = slew_w

        pub_v = slew_v
        pub_w = slew_w
        if self._is_pivoting or (abs(pub_w) > 0.06 and pub_v < 0.03):
            pub_v = 0.0
            if abs(target_w) > 0.04 and (target_w * pub_w) < 0.0:
                pub_w = 0.0
            elif 0.04 < abs(pub_w) < min(0.22, 0.7 * self.base_w_max):
                pub_w = math.copysign(min(0.22, 0.7 * self.base_w_max), pub_w)
        elif (
            abs(self.last_pub_v) < 0.015
            and target_v >= self.min_linear_speed
            and pub_v > 0.0
            and pub_v < self.min_linear_speed
        ):
            pub_v = min(self.base_v_max, self.min_linear_speed)
            self._scurve_filter.v_state.pos_v = pub_v
            self.last_cmd_v = pub_v
        elif abs(pub_v) <= 0.005:
            pub_v = 0.0

        return pub_v, pub_w, heading_error

    def step(self, action: np.ndarray) -> Tuple[np.ndarray, float, bool, Dict[str, Any]]:
        """Advance simulation by one 0.1s control tick given a 6-D continuous action in [-1, 1]."""
        a = np.clip(np.asarray(action, dtype=np.float32).reshape(ACTION_DIM), -1.0, 1.0)
        scales = DEFAULT_ACTION_LOW + 0.5 * (a + 1.0) * (DEFAULT_ACTION_HIGH - DEFAULT_ACTION_LOW)

        cruise_v = min(self.base_v_max, float(scales[0]) * self.base_cruise_v)
        lookahead_dist = float(scales[1]) * self.base_lookahead
        w_cross_track = float(scales[2]) * BASE_W_CROSS_TRACK
        w_heading = float(scales[3]) * BASE_W_HEADING
        static_rep_dist = float(scales[4]) * BASE_STATIC_REP_DIST
        static_w_rep = float(scales[5]) * BASE_STATIC_W_REP

        prev_pub_v = self.last_pub_v
        prev_pub_w = self.last_pub_w

        pub_v, pub_w, heading_error = self._run_mppi(
            cruise_v=cruise_v,
            lookahead_dist=lookahead_dist,
            w_cross_track=w_cross_track,
            w_heading=w_heading,
            static_rep_dist=static_rep_dist,
            static_w_rep=static_w_rep,
        )

        # Integrate differential-drive kinematics (midpoint yaw integration)
        mid_yaw = self.yaw + 0.5 * pub_w * self.dt
        self.x += pub_v * math.cos(mid_yaw) * self.dt
        self.y += pub_v * math.sin(mid_yaw) * self.dt
        self.yaw = _wrap_angle(self.yaw + pub_w * self.dt)

        self.last_pub_v = pub_v
        self.last_pub_w = pub_w
        self.step_count += 1

        # Advance dynamic pedestrians and re-sense LiDAR
        self._update_dyn_obstacles(self.step_count * self.dt)
        self._scan_local, self._obstacles_world, self._true_min_scan = self._raycast_world()

        progress_m, _ = self._compute_path_progress_and_cte()
        delta_progress = progress_m - self._prev_progress_m
        self._prev_progress_m = progress_m

        dist_to_goal = math.hypot(float(self._goal_pos[0]) - self.x, float(self._goal_pos[1]) - self.y)
        min_scan = self._true_min_scan

        # Regime-invariant dense reward scaled to [-12, +25] across sim and pi5
        path_scale = max(1.0, self._total_path_len)
        reward = 14.0 * delta_progress / path_scale
        if delta_progress > 0.0 and min_scan > 0.26:
            reward += 0.04 * (pub_v / max(0.05, self.base_cruise_v))
        reward -= 0.03 * float(np.mean((a - self._prev_action) ** 2))
        reward -= 0.02 * (
            abs(pub_v - prev_pub_v) / max(0.05, self.base_v_max)
            + abs(pub_w - prev_pub_w) / max(0.10, self.base_w_max)
        )
        if min_scan < 0.21:
            reward -= 0.35 * (0.21 - min_scan) / 0.07
        if pub_v < 0.15 * self.base_cruise_v and abs(heading_error) < math.radians(25.0):
            reward -= 0.03

        self._prev_action = a.copy()

        # Terminal conditions
        collided = min_scan < self.collision_scan_thresh
        arrived = (not collided) and (dist_to_goal < self.goal_tolerance)
        timed_out = (not collided) and (not arrived) and (self.step_count >= self.ep_max_steps)

        done = bool(collided or arrived or timed_out)
        outcome = "ongoing"
        if collided:
            reward -= 12.0
            outcome = "collision"
        elif arrived:
            reward += 10.0
            outcome = "success"
        elif timed_out:
            reward -= 2.0
            outcome = "timeout"

        obs, _, _, cte = self._build_obs(lookahead_dist=lookahead_dist)
        info: Dict[str, Any] = {
            "ep_id": self.ep_id,
            "category": self.ep_category,
            "step": self.step_count,
            "outcome": outcome,
            "success": arrived,
            "collision": collided,
            "timeout": timed_out,
            "min_scan": min_scan,
            "dist_to_goal": dist_to_goal,
            "progress_m": progress_m,
            "cte": cte,
            "v": pub_v,
            "w": pub_w,
            "base_cruise_v": self.base_cruise_v,
        }
        return obs, float(reward), done, info


class VecAdaptiveMPPIEnv:
    """Fast vectorized wrapper managing ``num_envs`` independent ``AdaptiveMPPIEnv`` instances."""

    def __init__(
        self,
        num_envs: int = 8,
        npz_path: Optional[str] = None,
        split: str = "train",
        category: Optional[str] = None,
        seed: int = 42,
        max_steps: int = 220,
        adaptive_max_steps: bool = True,
        regime: str = "random",
        domain_randomize: bool = True,
    ) -> None:
        self.num_envs = int(num_envs)
        self.dataset = ScenarioDataset(npz_path)
        self.envs: List[AdaptiveMPPIEnv] = [
            AdaptiveMPPIEnv(
                dataset=self.dataset,
                split=split,
                category=category,
                seed=seed + 1009 * i,
                max_steps=max_steps,
                adaptive_max_steps=adaptive_max_steps,
                regime=regime,
                domain_randomize=domain_randomize,
            )
            for i in range(self.num_envs)
        ]
        self.obs_dim = OBS_DIM
        self.action_dim = ACTION_DIM

    def reset(self) -> np.ndarray:
        obs_list = [env.reset() for env in self.envs]
        return np.stack(obs_list, axis=0).astype(np.float32)

    def step(
        self, actions: np.ndarray
    ) -> Tuple[np.ndarray, np.ndarray, np.ndarray, List[Dict[str, Any]]]:
        act_arr = np.asarray(actions, dtype=np.float32)
        obs_out = np.empty((self.num_envs, OBS_DIM), dtype=np.float32)
        rew_out = np.empty(self.num_envs, dtype=np.float32)
        done_out = np.empty(self.num_envs, dtype=bool)
        infos: List[Dict[str, Any]] = []

        for i, env in enumerate(self.envs):
            obs, rew, done, info = env.step(act_arr[i])
            if done:
                info["terminal_info"] = dict(info)
                obs = env.reset()
            obs_out[i] = obs
            rew_out[i] = rew
            done_out[i] = done
            infos.append(info)

        return obs_out, rew_out, done_out, infos


def _rollout_policy(
    env: AdaptiveMPPIEnv,
    policy_fn,
    episodes: int = 30,
    seed: int = 123,
) -> Dict[str, Any]:
    t0 = time.perf_counter()
    total_steps = 0
    successes = 0
    collisions = 0
    timeouts = 0
    returns: List[float] = []
    min_scans: List[float] = []
    ep_steps: List[int] = []

    for ep in range(episodes):
        obs = env.reset(episode_idx=int(env.ep_indices[ep % len(env.ep_indices)]), seed=seed + ep)
        done = False
        ep_ret = 0.0
        ep_min_scan = 99.0
        info: Dict[str, Any] = {}
        while not done:
            act = policy_fn(obs, env)
            obs, rew, done, info = env.step(act)
            ep_ret += rew
            ep_min_scan = min(ep_min_scan, float(info["min_scan"]))
            total_steps += 1
        successes += int(info["success"])
        collisions += int(info["collision"])
        timeouts += int(info["timeout"])
        returns.append(ep_ret)
        min_scans.append(ep_min_scan)
        ep_steps.append(int(info["step"]))

    elapsed = max(1e-6, time.perf_counter() - t0)
    return {
        "episodes": episodes,
        "success_rate": round(successes / episodes, 3),
        "collision_rate": round(collisions / episodes, 3),
        "timeout_rate": round(timeouts / episodes, 3),
        "mean_return": round(float(np.mean(returns)), 3),
        "mean_steps": round(float(np.mean(ep_steps)), 1),
        "mean_min_scan_m": round(float(np.mean(min_scans)), 3),
        "steps_per_sec": round(total_steps / elapsed, 1),
    }


def evaluate_baseline_vs_params(
    episodes: int = 25,
    split: str = "val",
    regime: str = "sim",
    seed: int = 123,
) -> Dict[str, Dict[str, Any]]:
    """Compare fixed nominal MPPI vs random actions vs tuned heuristic actions."""
    ds = ScenarioDataset()
    nom_act = nominal_raw_action()

    def _nominal_fn(_obs: np.ndarray, _env: AdaptiveMPPIEnv) -> np.ndarray:
        return nom_act

    rng_rand = np.random.default_rng(seed + 999)

    def _random_fn(_obs: np.ndarray, _env: AdaptiveMPPIEnv) -> np.ndarray:
        return rng_rand.uniform(-1.0, 1.0, size=ACTION_DIM).astype(np.float32)

    def _heuristic_fn(obs: np.ndarray, _env: AdaptiveMPPIEnv) -> np.ndarray:
        # Tight clearance or close dynamic obstacle -> slow down, shorten lookahead, relax cross-track
        front_gap_norm = float(obs[26])
        dyn_norm = float(obs[34])
        if front_gap_norm < 0.35 or dyn_norm < 0.45:
            # Slower speed, shorter lookahead, looser cross-track, stronger wall repulsion
            return np.array([-0.25, -0.40, -0.75, 0.25, 0.20, 0.30], dtype=np.float32)
        return np.array([0.45, 0.20, 0.15, 0.0, -0.15, -0.10], dtype=np.float32)

    results: Dict[str, Dict[str, Any]] = {}
    for label, fn in (
        ("fixed_nominal", _nominal_fn),
        ("random_actions", _random_fn),
        ("heuristic_tuned", _heuristic_fn),
    ):
        env = AdaptiveMPPIEnv(
            dataset=ds,
            split=split,
            seed=seed,
            regime=regime,
            domain_randomize=False,
        )
        results[label] = _rollout_policy(env, fn, episodes=episodes, seed=seed)
    return results


def main() -> None:
    import json

    results = evaluate_baseline_vs_params(episodes=25, split="val", regime="sim")
    print(json.dumps(results, indent=2))


if __name__ == "__main__":
    main()
