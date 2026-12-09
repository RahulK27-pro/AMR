"""Pure-NumPy runtime inference for the RL Adaptive MPPI Meta-Controller."""

from __future__ import annotations

import os
import time
from typing import Any, Dict, Optional

import numpy as np

ACTION_DIM: int = 6

ACTION_NAMES: tuple[str, ...] = (
    "speed_scale",
    "lookahead_scale",
    "w_cross_track_scale",
    "w_heading_scale",
    "static_rep_dist_scale",
    "static_w_rep_scale",
)

DEFAULT_ACTION_LOW: np.ndarray = np.array(
    [0.45, 0.65, 0.25, 0.60, 0.65, 0.40], dtype=np.float32
)
DEFAULT_ACTION_HIGH: np.ndarray = np.array(
    [1.15, 1.45, 1.60, 1.60, 1.35, 1.60], dtype=np.float32
)

_REQUIRED_KEYS = ("obs_mean", "obs_std", "w1", "b1", "w2", "b2", "w3", "b3")


class MPPITunerRuntime:
    """Zero-dependency pure-NumPy 3-layer tanh MLP runtime for adaptive MPPI parameter scaling.

    Loads exported ``.npz`` policy weights without pickle and applies exponential moving
    average (EMA) smoothing plus safety derating before emitting MPPI parameters. If no
    valid model is loaded, safely falls back to nominal base parameters.
    """

    def __init__(self, model_path: Optional[str] = None, ema_alpha: float = 0.50) -> None:
        self._default_ema_alpha: float = float(np.clip(ema_alpha, 0.0, 1.0))
        self.ema_alpha: float = self._default_ema_alpha
        self.loaded: bool = False
        self.model_path: Optional[str] = None
        self.model_type: str = ""
        self.prev_action: Optional[np.ndarray] = None

        self.obs_mean: Optional[np.ndarray] = None
        self.obs_std: Optional[np.ndarray] = None
        self.w1: Optional[np.ndarray] = None
        self.b1: Optional[np.ndarray] = None
        self.w2: Optional[np.ndarray] = None
        self.b2: Optional[np.ndarray] = None
        self.w3: Optional[np.ndarray] = None
        self.b3: Optional[np.ndarray] = None
        self.action_low: np.ndarray = DEFAULT_ACTION_LOW.copy()
        self.action_high: np.ndarray = DEFAULT_ACTION_HIGH.copy()

        if model_path:
            self.reload(model_path)

    def _clear_weights(self) -> None:
        self.loaded = False
        self.model_path = None
        self.model_type = ""
        self.prev_action = None
        self.obs_mean = None
        self.obs_std = None
        self.w1 = None
        self.b1 = None
        self.w2 = None
        self.b2 = None
        self.w3 = None
        self.b3 = None
        self.action_low = DEFAULT_ACTION_LOW.copy()
        self.action_high = DEFAULT_ACTION_HIGH.copy()
        self.ema_alpha = self._default_ema_alpha

    def reload(self, model_path: Optional[str]) -> bool:
        """Load or reload ``.npz`` policy weights from disk.

        Returns ``True`` if the model was loaded and validated, ``False`` otherwise
        (leaving the runtime in safe nominal fallback mode).
        """
        self._clear_weights()
        if not model_path or not os.path.isfile(model_path):
            return False

        try:
            with np.load(model_path, allow_pickle=False) as data:
                for key in _REQUIRED_KEYS:
                    if key not in data.files:
                        return False

                obs_mean = np.asarray(data["obs_mean"], dtype=np.float32).reshape(-1)
                obs_std = np.asarray(data["obs_std"], dtype=np.float32).reshape(-1)
                w1 = np.asarray(data["w1"], dtype=np.float32)
                b1 = np.asarray(data["b1"], dtype=np.float32).reshape(-1)
                w2 = np.asarray(data["w2"], dtype=np.float32)
                b2 = np.asarray(data["b2"], dtype=np.float32).reshape(-1)
                w3 = np.asarray(data["w3"], dtype=np.float32)
                b3 = np.asarray(data["b3"], dtype=np.float32).reshape(-1)

                action_low = (
                    np.asarray(data["action_low"], dtype=np.float32).reshape(-1)
                    if "action_low" in data.files
                    else DEFAULT_ACTION_LOW.copy()
                )
                action_high = (
                    np.asarray(data["action_high"], dtype=np.float32).reshape(-1)
                    if "action_high" in data.files
                    else DEFAULT_ACTION_HIGH.copy()
                )
                ema_alpha = (
                    float(np.clip(float(np.asarray(data["ema_alpha"]).item()), 0.0, 1.0))
                    if "ema_alpha" in data.files
                    else self._default_ema_alpha
                )
                if "model_type" in data.files:
                    mt = data["model_type"]
                    model_type = str(mt.item() if mt.ndim == 0 else mt.reshape(-1)[0])
                else:
                    model_type = "mlp_tanh"
        except Exception:
            self._clear_weights()
            return False

        if (
            w1.ndim != 2
            or w2.ndim != 2
            or w3.ndim != 2
            or obs_mean.shape != obs_std.shape
            or w1.shape[1] != obs_mean.shape[0]
            or b1.shape != (w1.shape[0],)
            or w2.shape[1] != w1.shape[0]
            or b2.shape != (w2.shape[0],)
            or w3.shape[1] != w2.shape[0]
            or b3.shape != (ACTION_DIM,)
            or action_low.shape != (ACTION_DIM,)
            or action_high.shape != (ACTION_DIM,)
        ):
            self._clear_weights()
            return False

        arrays = (obs_mean, obs_std, w1, b1, w2, b2, w3, b3, action_low, action_high)
        if not all(bool(np.all(np.isfinite(arr))) for arr in arrays):
            self._clear_weights()
            return False

        self.obs_mean = obs_mean
        self.obs_std = obs_std
        self.w1 = w1
        self.b1 = b1
        self.w2 = w2
        self.b2 = b2
        self.w3 = w3
        self.b3 = b3
        self.action_low = action_low
        self.action_high = action_high
        self.ema_alpha = ema_alpha
        self.model_type = model_type
        self.model_path = str(model_path)
        self.prev_action = None
        self.loaded = True
        return True

    def reset(self) -> None:
        """Clear temporal EMA action history between navigation runs."""
        self.prev_action = None

    def forward_raw(self, obs: np.ndarray) -> np.ndarray:
        """Evaluate the 3-layer tanh MLP in pure NumPy, returning shape ``(6,)`` in ``[-1, 1]``."""
        if not self.loaded:
            return np.zeros(ACTION_DIM, dtype=np.float32)

        assert self.obs_mean is not None and self.obs_std is not None
        assert self.w1 is not None and self.b1 is not None
        assert self.w2 is not None and self.b2 is not None
        assert self.w3 is not None and self.b3 is not None

        x = np.asarray(obs, dtype=np.float32).reshape(-1)
        if not np.all(np.isfinite(x)):
            x = np.nan_to_num(x, nan=0.0, posinf=1.0, neginf=-1.0)

        z = (x - self.obs_mean) / np.maximum(self.obs_std, 1e-6)
        h1 = np.tanh(z @ self.w1.T + self.b1)
        h2 = np.tanh(h1 @ self.w2.T + self.b2)
        raw = np.tanh(h2 @ self.w3.T + self.b3)
        return np.clip(raw, -1.0, 1.0).astype(np.float32)

    def scales_from_raw(self, raw_action: np.ndarray) -> np.ndarray:
        """Map raw ``[-1, 1]`` policy outputs to ``[action_low, action_high]``."""
        raw = np.clip(np.asarray(raw_action, dtype=np.float32).reshape(-1), -1.0, 1.0)
        scales = self.action_low + 0.5 * (raw + 1.0) * (self.action_high - self.action_low)
        return np.clip(scales, self.action_low, self.action_high).astype(np.float32)

    def step(
        self,
        obs: np.ndarray,
        base_cruise_v: float,
        base_v_max: float,
        base_lookahead: float,
        base_w_cross_track: float = 8.0,
        base_w_heading: float = 4.5,
        base_static_rep_dist: float = 0.22,
        base_static_w_rep: float = 50.0,
        drift_derated: bool = False,
        speed_cap_ratio: float = 1.0,
    ) -> Dict[str, Any]:
        """Compute smoothed, bounded MPPI controller parameters for one control tick."""
        cap_ratio = float(np.clip(speed_cap_ratio, 0.0, 1.0)) if np.isfinite(speed_cap_ratio) else 1.0
        eff_v_max = max(0.0, float(base_v_max) * cap_ratio)
        eff_cruise_v = max(0.0, float(base_cruise_v) * cap_ratio)

        if not self.loaded:
            fb_cruise = float(min(eff_v_max, eff_cruise_v))
            fb_lookahead = float(base_lookahead)
            if drift_derated:
                fb_cruise = float(min(fb_cruise, eff_cruise_v * 0.65, eff_v_max * 0.65))
                fb_lookahead = float(min(fb_lookahead, max(0.18, float(base_lookahead) * 0.80)))
            return {
                "cruise_linear_speed": fb_cruise,
                "lookahead_dist": fb_lookahead,
                "w_cross_track": float(base_w_cross_track),
                "w_heading": float(base_w_heading),
                "static_rep_dist": float(base_static_rep_dist),
                "static_w_rep": float(base_static_w_rep),
                "scales": [1.0] * ACTION_DIM,
                "raw_action": [0.0] * ACTION_DIM,
                "active": False,
                "infer_ms": 0.0,
                "speed_cap_ratio": cap_ratio,
            }

        t0 = time.perf_counter()
        raw = self.forward_raw(obs)
        if self.prev_action is not None:
            alpha = self.ema_alpha
            raw = np.clip(
                alpha * raw + (1.0 - alpha) * self.prev_action, -1.0, 1.0
            ).astype(np.float32)
        self.prev_action = raw.copy()

        scales = self.scales_from_raw(raw)

        cruise_linear_speed = float(np.clip(float(scales[0]) * eff_cruise_v, 0.0, eff_v_max))
        lookahead_dist = float(float(scales[1]) * base_lookahead)
        w_cross_track = float(float(scales[2]) * base_w_cross_track)
        w_heading = float(float(scales[3]) * base_w_heading)
        static_rep_dist = float(float(scales[4]) * base_static_rep_dist)
        static_w_rep = float(float(scales[5]) * base_static_w_rep)

        if drift_derated:
            cruise_linear_speed = float(min(cruise_linear_speed, eff_cruise_v * 0.65, eff_v_max * 0.65))
            lookahead_dist = float(min(lookahead_dist, max(0.18, float(base_lookahead) * 0.80)))

        infer_ms = float((time.perf_counter() - t0) * 1000.0)

        return {
            "cruise_linear_speed": cruise_linear_speed,
            "lookahead_dist": lookahead_dist,
            "w_cross_track": w_cross_track,
            "w_heading": w_heading,
            "static_rep_dist": static_rep_dist,
            "static_w_rep": static_w_rep,
            "scales": [float(s) for s in scales],
            "raw_action": [float(r) for r in raw],
            "active": True,
            "infer_ms": infer_ms,
            "speed_cap_ratio": cap_ratio,
        }
