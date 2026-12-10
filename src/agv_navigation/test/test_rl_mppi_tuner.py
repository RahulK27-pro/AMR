"""Unit, latency, safety-bound, and RouteRunner integration tests for the RL Adaptive MPPI Meta-Controller."""

import json
import math
import os
import platform
import sys
import time
from types import SimpleNamespace

import numpy as np
import pytest

PKG_SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
WS_ROOT = os.path.abspath(os.path.join(PKG_SRC, "..", ".."))
if PKG_SRC not in sys.path:
    sys.path.insert(0, PKG_SRC)

import rclpy
from rclpy.parameter import Parameter
from std_msgs.msg import String

from agv_navigation.ml_control import (
    ACTION_DIM,
    DEFAULT_ACTION_HIGH,
    DEFAULT_ACTION_LOW,
    NUM_LIDAR_SECTORS,
    OBS_DIM,
    MPPITunerRuntime,
    build_tuner_observation,
    compute_front_gap_width,
)


@pytest.fixture(scope="module", autouse=True)
def _ros_context():
    inited_here = False
    if not rclpy.ok():
        rclpy.init()
        inited_here = True
    yield
    if inited_here and rclpy.ok():
        rclpy.shutdown()


def _make_dummy_tuner_npz(
    path: str,
    hidden1: int = 64,
    hidden2: int = 64,
    ema_alpha: float = 0.5,
    bias_out: np.ndarray | None = None,
    weight_scale: float = 0.15,
    seed: int = 42,
) -> str:
    """Create a valid 3-layer tanh MLP .npz checkpoint without pickle."""
    rng = np.random.default_rng(seed)
    obs_mean = np.zeros(OBS_DIM, dtype=np.float32)
    obs_std = np.ones(OBS_DIM, dtype=np.float32)
    w1 = (rng.normal(0.0, weight_scale, size=(hidden1, OBS_DIM))).astype(np.float32)
    b1 = np.zeros(hidden1, dtype=np.float32)
    w2 = (rng.normal(0.0, weight_scale, size=(hidden2, hidden1))).astype(np.float32)
    b2 = np.zeros(hidden2, dtype=np.float32)
    w3 = (rng.normal(0.0, weight_scale, size=(ACTION_DIM, hidden2))).astype(np.float32)
    b3 = (
        np.asarray(bias_out, dtype=np.float32)
        if bias_out is not None
        else np.zeros(ACTION_DIM, dtype=np.float32)
    )
    np.savez(
        path,
        obs_mean=obs_mean,
        obs_std=obs_std,
        w1=w1,
        b1=b1,
        w2=w2,
        b2=b2,
        w3=w3,
        b3=b3,
        action_low=DEFAULT_ACTION_LOW.copy(),
        action_high=DEFAULT_ACTION_HIGH.copy(),
        ema_alpha=np.array(ema_alpha, dtype=np.float32),
        model_type=np.array("mlp_tanh_test"),
    )
    return path


# ── 1. obs_extractor Tests ──────────────────────────────────────────────────


def test_obs_extractor_shape_ranges_and_edge_cases():
    """Verify 36-D float32 shape, strict range bounds, and graceful handling of empty/NaN scans."""
    # Realistic scan with valid, too-close (<0.12m), and NaN/Inf points
    pts = np.array(
        [
            [1.0, 0.0],
            [0.05, 0.01],     # ignored (r < 0.12)
            [np.nan, 1.0],    # ignored
            [2.0, np.inf],    # ignored
            [-2.5, 0.8],
            [0.6, -0.5],
        ],
        dtype=np.float32,
    )
    obs = build_tuner_observation(
        scan_local=pts,
        left_clear=0.8,
        right_clear=1.4,
        heading_error=-0.45,
        path_curvature=1.2,
        dist_to_final=2.5,
        cross_track_err=0.25,
        last_pub_v=0.10,
        last_pub_w=-0.20,
        base_v_max=0.13,
        base_w_max=0.40,
        nearest_dyn_dist=1.1,
        min_cpa=0.6,
    )
    assert obs.shape == (OBS_DIM,)
    assert obs.dtype == np.float32
    assert np.all(np.isfinite(obs))
    assert np.all((obs[0:NUM_LIDAR_SECTORS] >= 0.0) & (obs[0:NUM_LIDAR_SECTORS] <= 1.0))
    assert np.all((obs[24:27] >= 0.0) & (obs[24:27] <= 1.0))
    assert -1.0 <= obs[27] <= 1.0 and -1.0 <= obs[28] <= 1.0
    assert math.isclose(obs[27] ** 2 + obs[28] ** 2, 1.0, abs_tol=1e-5)
    assert np.all((obs[29:32] >= 0.0) & (obs[29:32] <= 1.0))
    assert -1.0 <= obs[32] <= 1.0 and -1.0 <= obs[33] <= 1.0
    assert np.all((obs[34:36] >= 0.0) & (obs[34:36] <= 1.0))

    # Empty / None scan should return valid normalized defaults (all sectors saturated at 1.0)
    obs_none = build_tuner_observation(
        scan_local=None,
        left_clear=5.0,
        right_clear=-1.0,
        heading_error=0.0,
        path_curvature=10.0,
        dist_to_final=50.0,
        cross_track_err=5.0,
        last_pub_v=2.0,
        last_pub_w=-2.0,
        base_v_max=0.13,
        base_w_max=0.40,
    )
    assert obs_none.shape == (OBS_DIM,)
    assert np.allclose(obs_none[0:NUM_LIDAR_SECTORS], 1.0)
    assert obs_none[24] == pytest.approx(1.0)
    assert obs_none[25] == pytest.approx(0.0)
    assert obs_none[26] == pytest.approx(1.0)
    assert obs_none[29] == pytest.approx(1.0)
    assert obs_none[30] == pytest.approx(1.0)
    assert obs_none[31] == pytest.approx(1.0)
    assert obs_none[32] == pytest.approx(1.0)
    assert obs_none[33] == pytest.approx(-1.0)
    assert obs_none[34] == pytest.approx(1.0)
    assert obs_none[35] == pytest.approx(1.0)


def test_obs_extractor_24_sector_min_pooling_dropout_invariance():
    """Verify 24-sector min-pooling remains invariant under 35% LiDAR beam dropout."""
    rng = np.random.default_rng(123)
    # 720 rays (30 rays per 15-degree sector) with piecewise-constant sector ranges
    beams_per_sector = 30
    total_beams = NUM_LIDAR_SECTORS * beams_per_sector
    sector_ranges = rng.uniform(0.35, 3.8, size=NUM_LIDAR_SECTORS)
    angles = np.linspace(-math.pi + 1e-4, math.pi - 1e-4, total_beams, endpoint=True)
    # Assign exact bin-consistent ranges so each sector has 30 redundant beams
    bins = np.floor((angles + math.pi) / (2.0 * math.pi) * NUM_LIDAR_SECTORS).astype(np.int32) % NUM_LIDAR_SECTORS
    ranges = sector_ranges[bins]
    scan_full = np.column_stack((ranges * np.cos(angles), ranges * np.sin(angles))).astype(np.float32)

    # Drop 35% of beams randomly
    keep_mask = rng.random(total_beams) >= 0.35
    dropped_frac = 1.0 - float(np.mean(keep_mask))
    assert 0.30 <= dropped_frac <= 0.40
    scan_dropped = scan_full[keep_mask]

    common_kwargs = dict(
        left_clear=1.2,
        right_clear=1.0,
        heading_error=0.1,
        path_curvature=0.2,
        dist_to_final=1.5,
        cross_track_err=0.05,
        last_pub_v=0.1,
        last_pub_w=0.0,
        base_v_max=0.13,
        base_w_max=0.40,
    )
    obs_full = build_tuner_observation(scan_local=scan_full, **common_kwargs)
    obs_drop = build_tuner_observation(scan_local=scan_dropped, **common_kwargs)

    assert np.allclose(obs_full[0:NUM_LIDAR_SECTORS], obs_drop[0:NUM_LIDAR_SECTORS], atol=1e-5)


def test_compute_front_gap_width_narrow_doorway_vs_open_aisle():
    """Verify compute_front_gap_width distinguishes a narrow doorway (~0.36m) from an open aisle (>=1.6m)."""
    # Narrow doorway posts 0.8m ahead at y = +0.18m and y = -0.18m
    doorway_pts = np.array(
        [
            [0.80, 0.18],
            [0.85, 0.22],
            [0.80, -0.18],
            [0.85, -0.22],
            [0.80, 0.90],   # further wall outside doorway opening
            [0.80, -0.90],
        ],
        dtype=np.float32,
    )
    narrow_gap = compute_front_gap_width(doorway_pts)
    assert math.isclose(narrow_gap, 0.36, abs_tol=1e-4)

    # Open aisle: walls at y = +-0.90m (and rear/distant points ignored)
    aisle_pts = np.array(
        [
            [0.90, 0.90],
            [1.10, 0.95],
            [0.90, -0.90],
            [1.10, -0.95],
            [-0.50, 0.10],  # behind robot -> ignored
            [2.20, 0.10],   # beyond 1.60m -> ignored
        ],
        dtype=np.float32,
    )
    open_gap = compute_front_gap_width(aisle_pts)
    assert math.isclose(open_gap, 1.80, abs_tol=1e-4)
    assert narrow_gap < 0.50
    assert open_gap > 1.50
    assert narrow_gap < open_gap


# ── 2. MPPITunerRuntime Tests ───────────────────────────────────────────────


def test_mppi_tuner_runtime_fallback_safe_loading_ema_reset_drift_and_latency(tmp_path):
    """Verify fallback, allow_pickle=False safety, EMA smoothing, reset(), drift_derated cap, and <1ms latency."""
    obs_a = np.linspace(-0.5, 0.8, OBS_DIM, dtype=np.float32)
    obs_b = np.linspace(0.9, -0.4, OBS_DIM, dtype=np.float32)

    # A. Unloaded fallback
    rt_unloaded = MPPITunerRuntime(None)
    assert rt_unloaded.loaded is False
    out_fb = rt_unloaded.step(
        obs_a,
        base_cruise_v=0.10,
        base_v_max=0.13,
        base_lookahead=0.25,
        base_w_cross_track=8.0,
        base_w_heading=4.5,
        base_static_rep_dist=0.22,
        base_static_w_rep=50.0,
    )
    assert out_fb["active"] is False
    assert out_fb["cruise_linear_speed"] == pytest.approx(0.10)
    assert out_fb["lookahead_dist"] == pytest.approx(0.25)
    assert out_fb["w_cross_track"] == pytest.approx(8.0)
    assert out_fb["w_heading"] == pytest.approx(4.5)
    assert out_fb["static_rep_dist"] == pytest.approx(0.22)
    assert out_fb["static_w_rep"] == pytest.approx(50.0)
    assert out_fb["scales"] == [1.0] * ACTION_DIM

    # B. Safe .npz loading (allow_pickle=False rejects object arrays & malformed checkpoints)
    pickle_npz = str(tmp_path / "unsafe_pickle.npz")
    np.savez(pickle_npz, obs_mean=np.array([{"evil": 1}], dtype=object))
    rt_bad = MPPITunerRuntime(pickle_npz)
    assert rt_bad.loaded is False

    nan_npz = _make_dummy_tuner_npz(str(tmp_path / "nan_model.npz"))
    with np.load(nan_npz, allow_pickle=False) as d:
        payload = {k: d[k] for k in d.files}
    payload["w1"] = payload["w1"].copy()
    payload["w1"][0, 0] = np.nan
    nan_path = str(tmp_path / "nan_model_bad.npz")
    np.savez(nan_path, **payload)
    assert rt_bad.reload(nan_path) is False
    assert rt_bad.loaded is False

    # C. Valid .npz loading, EMA smoothing & reset()
    valid_npz = _make_dummy_tuner_npz(str(tmp_path / "valid_tuner.npz"), ema_alpha=0.40)
    rt = MPPITunerRuntime(valid_npz)
    assert rt.loaded is True
    assert rt.model_type == "mlp_tanh_test"

    raw_a = rt.forward_raw(obs_a)
    raw_b = rt.forward_raw(obs_b)
    assert not np.allclose(raw_a, raw_b)

    step1 = rt.step(obs_a, base_cruise_v=0.10, base_v_max=0.13, base_lookahead=0.25)
    assert step1["active"] is True
    assert np.allclose(step1["raw_action"], raw_a, atol=1e-6)

    step2 = rt.step(obs_b, base_cruise_v=0.10, base_v_max=0.13, base_lookahead=0.25)
    expected_ema_raw = np.clip(0.40 * raw_b + 0.60 * raw_a, -1.0, 1.0)
    assert np.allclose(step2["raw_action"], expected_ema_raw, atol=1e-6)

    rt.reset()
    assert rt.prev_action is None
    step_after_reset = rt.step(obs_b, base_cruise_v=0.10, base_v_max=0.13, base_lookahead=0.25)
    assert np.allclose(step_after_reset["raw_action"], raw_b, atol=1e-6)

    # D. drift_derated precedence cap even when policy strongly requests max speed & lookahead
    max_npz = _make_dummy_tuner_npz(
        str(tmp_path / "max_bias_tuner.npz"),
        bias_out=np.full(ACTION_DIM, 8.0, dtype=np.float32),
        weight_scale=0.0,
    )
    rt_max = MPPITunerRuntime(max_npz)
    assert rt_max.loaded is True
    out_nom = rt_max.step(obs_a, base_cruise_v=0.10, base_v_max=0.13, base_lookahead=0.25, drift_derated=False)
    assert out_nom["cruise_linear_speed"] > 0.10
    assert out_nom["lookahead_dist"] > 0.25

    rt_max.reset()
    out_derated = rt_max.step(obs_a, base_cruise_v=0.10, base_v_max=0.13, base_lookahead=0.25, drift_derated=True)
    assert out_derated["cruise_linear_speed"] <= 0.10 * 0.65 + 1e-6
    assert out_derated["lookahead_dist"] <= max(0.18, 0.25 * 0.80) + 1e-6

    # E. CPU inference latency benchmark (< 1.0 ms x86, 4x relaxed on ARM64) + deterministic output
    rt.reset()
    ref_step = rt.step(obs_a, base_cruise_v=0.10, base_v_max=0.13, base_lookahead=0.25)
    assert ref_step["active"] is True and np.all(np.isfinite(ref_step["raw_action"]))
    t0 = time.perf_counter()
    for _ in range(1000):
        rt.step(obs_a, base_cruise_v=0.10, base_v_max=0.13, base_lookahead=0.25)
    avg_ms = (time.perf_counter() - t0) * 1000.0 / 1000.0
    is_arm = platform.machine().lower().startswith(("aarch64", "arm"))
    assert avg_ms < (1.0 * 4.0 if is_arm else 1.0)
    stable_step = rt.step(obs_a, base_cruise_v=0.10, base_v_max=0.13, base_lookahead=0.25)
    assert np.allclose(stable_step["raw_action"], rt.forward_raw(obs_a), atol=1e-6)


# ── 3. RouteRunner ROS 2 Integration Tests ──────────────────────────────────


def _setup_navigating_route_runner(node, monkeypatch, tmp_path):
    """Configure a RouteRunner node for deterministic single-tick control_loop testing."""
    monkeypatch.setattr(node, "update_robot_pose", lambda: None)
    monkeypatch.setattr(node, "_check_wheel_slip", lambda: False)
    monkeypatch.setattr(node, "_check_runtime_map_consistency", lambda now: False)
    monkeypatch.setattr(node, "_check_ml_drift_and_slip", lambda now: False)
    monkeypatch.setattr(node, "restore_unblocked_edges", lambda: None)
    monkeypatch.setattr(node, "check_proximity_and_clearance", lambda: (2.0, 2.0))
    monkeypatch.setattr(node, "get_corridor_obstacle_analysis", lambda lookahead_horizon=1.2: None)

    node.cmd_pub = SimpleNamespace(publish=lambda msg: None)
    node.agv_state_pub = SimpleNamespace(publish=lambda msg: None)
    node.mission_pub = SimpleNamespace(publish=lambda msg: None)
    node.path_pub = SimpleNamespace(publish=lambda msg: None)

    node.state = "NAVIGATING"
    node._estop_active = False
    node._recovery_phase = None
    node._drift_derated = False
    node.odom_ready = True
    node.current_x = 0.0
    node.current_y = 0.0
    node.current_yaw = 0.0
    node.current_target_index = 0
    node.path_plan = [(float(k) * 0.25, 0.0, 0.0) for k in range(15)]
    node.obstacles = np.empty((0, 2), dtype=np.float32)
    node.dynamic_obstacles = []
    node._latest_scan_local = np.array([[1.2, 0.4], [1.2, -0.4], [2.0, 0.0]], dtype=np.float32)


def test_route_runner_rl_mppi_tuner_disabled_vs_enabled_and_hot_reload(monkeypatch, tmp_path):
    """Verify RouteRunner respects enable_rl_mppi_tuner=False/True, safety bounds, rate-limited pub, and reset."""
    from agv_navigation import route_runner as rr_mod

    monkeypatch.setenv("AMR_WS", WS_ROOT)
    node = rr_mod.RouteRunner()
    tuner_msgs = []

    try:
        node.mppi_tuner_pub = SimpleNamespace(publish=lambda m: tuner_msgs.append(json.loads(m.data)))
        _setup_navigating_route_runner(node, monkeypatch, tmp_path)

        # Hot-reload a strong non-nominal policy via ROS parameter + /ml_pipeline/reload_models
        model_path = _make_dummy_tuner_npz(
            str(tmp_path / "rr_tuner_policy.npz"),
            bias_out=np.array([-2.5, 2.5, -2.0, 2.5, 2.5, -2.5], dtype=np.float32),
            weight_scale=0.05,
            ema_alpha=1.0,
        )
        node.set_parameters([Parameter("mppi_tuner_model_path", Parameter.Type.STRING, model_path)])
        node._reload_ml_models_cb(String(data="unit_test_tuner_reload"))
        assert node.mppi_tuner.loaded is True

        # 1. Disabled: nominal weights remain untouched and no tuner telemetry published
        node.enable_rl_mppi_tuner = False
        # Dirty weights first to prove else-branch restores nominal
        node.w_heading = 9.9
        node.static_repulsive_dist = 0.99
        node.static_w_repulsive = 99.0
        node.cruise_linear_speed = 0.01
        node.lookahead_dist = 0.99

        now_holder = [100.0]
        monkeypatch.setattr(node, "_now_sec", lambda: now_holder[0])
        node.control_loop()

        assert len(tuner_msgs) == 0
        assert math.isclose(node.w_heading, node._base_w_heading, rel_tol=1e-6)
        assert math.isclose(node.static_repulsive_dist, node._base_static_repulsive_dist, rel_tol=1e-6)
        assert math.isclose(node.static_w_repulsive, node._base_static_w_repulsive, rel_tol=1e-6)
        assert math.isclose(node.cruise_linear_speed, node._base_cruise_v, rel_tol=1e-6)
        assert math.isclose(node.lookahead_dist, node._base_lookahead_dist, rel_tol=1e-6)
        assert math.isclose(node.w_cross_track, node.w_cross_track_nominal, rel_tol=1e-6)

        # Disabled + active evasion must preserve w_cross_track_evasion behavior
        node.dynamic_obstacles = [
            {"pos": np.array([0.4, 0.1], dtype=np.float32), "vel": np.array([0.0, 0.0], dtype=np.float32)}
        ]
        now_holder[0] = 100.1
        node.control_loop()
        assert math.isclose(node.w_cross_track, node.w_cross_track_evasion, rel_tol=1e-6)

        # 2. Enabled: adapts weights within safety bounds & publishes <= 2 Hz
        node.dynamic_obstacles = []
        node.enable_rl_mppi_tuner = True
        now_holder[0] = 100.6
        node.control_loop()

        assert len(tuner_msgs) == 1
        assert tuner_msgs[-1]["active"] is True
        assert tuner_msgs[-1]["is_evading"] is False

        # Check every adapted parameter lies strictly within [DEFAULT_ACTION_LOW, DEFAULT_ACTION_HIGH] * base
        assert (
            DEFAULT_ACTION_LOW[0] * node._base_cruise_v - 1e-6
            <= node.cruise_linear_speed
            <= min(node._base_v_max, DEFAULT_ACTION_HIGH[0] * node._base_cruise_v) + 1e-6
        )
        assert (
            DEFAULT_ACTION_LOW[1] * node._base_lookahead_dist - 1e-6
            <= node.lookahead_dist
            <= DEFAULT_ACTION_HIGH[1] * node._base_lookahead_dist + 1e-6
        )
        assert (
            DEFAULT_ACTION_LOW[2] * node._base_w_cross_track - 1e-6
            <= node.w_cross_track
            <= DEFAULT_ACTION_HIGH[2] * node._base_w_cross_track + 1e-6
        )
        assert (
            DEFAULT_ACTION_LOW[3] * node._base_w_heading - 1e-6
            <= node.w_heading
            <= DEFAULT_ACTION_HIGH[3] * node._base_w_heading + 1e-6
        )
        assert (
            DEFAULT_ACTION_LOW[4] * node._base_static_repulsive_dist - 1e-6
            <= node.static_repulsive_dist
            <= DEFAULT_ACTION_HIGH[4] * node._base_static_repulsive_dist + 1e-6
        )
        assert (
            DEFAULT_ACTION_LOW[5] * node._base_static_w_repulsive - 1e-6
            <= node.static_w_repulsive
            <= DEFAULT_ACTION_HIGH[5] * node._base_static_w_repulsive + 1e-6
        )
        # Verify policy actually moved weights away from nominal
        assert not math.isclose(node.w_heading, node._base_w_heading, rel_tol=1e-2)
        assert not math.isclose(node.static_w_repulsive, node._base_static_w_repulsive, rel_tol=1e-2)

        # Rate-limiter: 0.1s later should NOT publish a second message
        now_holder[0] = 100.7
        node.control_loop()
        assert len(tuner_msgs) == 1

        # 0.5s after first publish: publishes again
        now_holder[0] = 101.15
        node.control_loop()
        assert len(tuner_msgs) == 2

        # 3. _drift_derated=True caps speed & lookahead even when tuner is enabled
        node._drift_derated = True
        now_holder[0] = 101.7
        node.control_loop()
        assert node.cruise_linear_speed <= node._base_cruise_v * 0.65 + 1e-6
        assert node.lookahead_dist <= max(0.18, node._base_lookahead_dist * 0.80) + 1e-6

        # Restoring nominal while _drift_derated=True preserves derated speed/lookahead caps
        node._restore_nominal_mppi_params()
        assert math.isclose(node.w_heading, node._base_w_heading, rel_tol=1e-6)
        assert node.cruise_linear_speed <= node._base_cruise_v * 0.65 + 1e-6
        assert node.lookahead_dist <= max(0.18, node._base_lookahead_dist * 0.80) + 1e-6

        # 4. Transition to IDLE resets EMA state & restores nominal weights when not derated
        node._drift_derated = False
        node.mppi_tuner.prev_action = np.ones(ACTION_DIM, dtype=np.float32)
        node.state = "IDLE"
        now_holder[0] = 101.8
        node.control_loop()
        assert node.mppi_tuner.prev_action is None
        assert math.isclose(node.cruise_linear_speed, node._base_cruise_v, rel_tol=1e-6)
    finally:
        node.destroy_node()
