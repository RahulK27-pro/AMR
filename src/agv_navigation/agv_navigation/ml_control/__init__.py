"""Zero-dependency pure-NumPy runtime package for RL Adaptive MPPI Meta-Control."""

from .mppi_tuner_runtime import (
    ACTION_DIM,
    ACTION_NAMES,
    DEFAULT_ACTION_HIGH,
    DEFAULT_ACTION_LOW,
    MPPITunerRuntime,
)
from .obs_extractor import (
    NUM_LIDAR_SECTORS,
    OBS_DIM,
    OBS_FEATURE_NAMES,
    build_tuner_observation,
    compute_front_gap_width,
)

__all__ = [
    "OBS_DIM",
    "OBS_FEATURE_NAMES",
    "NUM_LIDAR_SECTORS",
    "build_tuner_observation",
    "compute_front_gap_width",
    "ACTION_DIM",
    "ACTION_NAMES",
    "DEFAULT_ACTION_LOW",
    "DEFAULT_ACTION_HIGH",
    "MPPITunerRuntime",
]
