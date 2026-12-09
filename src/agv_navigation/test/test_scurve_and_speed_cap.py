"""Unit and integration tests for Component 5: S-curve velocity profiling,
70% global speed cap precedence, curvature-preview & open-space MPPI control,
50 Hz hardware drive S-curve & hurdle torque boost FSM, scurve_smoother_node,
and Nav2 YAML 70% cap validation.
"""

import json
import math
import os
import sys
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

PKG_SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
WS_ROOT = os.path.abspath(os.path.join(PKG_SRC, "..", ".."))
HW_DRIVE_DIR = os.path.join(WS_ROOT, "src", "agv_description", "scripts")
CONFIG_DIR = os.path.join(WS_ROOT, "src", "agv_description", "config")

for _p in (PKG_SRC, HW_DRIVE_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import rclpy
from geometry_msgs.msg import Twist
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, String

from agv_navigation.ml_control import ACTION_DIM, DEFAULT_ACTION_HIGH, DEFAULT_ACTION_LOW, OBS_DIM, MPPITunerRuntime
from agv_navigation.scurve_profiler import (
    DifferentialSCurveFilter,
    SCurveAxisState,
    SCurveLimits,
    step_scurve_axis,
)
from agv_navigation.scurve_smoother_node import HALT_STATES, SCurveSmootherNode


@pytest.fixture(scope="module", autouse=True)
def _ros_context():
    inited_here = False
    if not rclpy.ok():
        rclpy.init()
        inited_here = True
    yield
    if inited_here and rclpy.ok():
        rclpy.shutdown()


# ── Helpers ───────────────────────────────────────────────────────────────────


class _FakeClock:
    def __init__(self, start_ns: int = 1_000_000_000):
        self._ns = int(start_ns)

    def advance(self, dt_sec: float):
        self._ns += int(round(dt_sec * 1e9))

    def now(self):
        return rclpy.time.Time(nanoseconds=self._ns)


def _make_biased_tuner_npz(path: str, bias_value: float = 10.0) -> str:
    """Create a deterministic 3-layer tanh MLP .npz emitting constant raw_action = tanh(bias_value)."""
    hidden = 8
    np.savez(
        path,
        obs_mean=np.zeros(OBS_DIM, dtype=np.float32),
        obs_std=np.ones(OBS_DIM, dtype=np.float32),
        w1=np.zeros((hidden, OBS_DIM), dtype=np.float32),
        b1=np.zeros(hidden, dtype=np.float32),
        w2=np.zeros((hidden, hidden), dtype=np.float32),
        b2=np.zeros(hidden, dtype=np.float32),
        w3=np.zeros((ACTION_DIM, hidden), dtype=np.float32),
        b3=np.full(ACTION_DIM, float(bias_value), dtype=np.float32),
        action_low=DEFAULT_ACTION_LOW.copy(),
        action_high=DEFAULT_ACTION_HIGH.copy(),
        ema_alpha=np.array(1.0, dtype=np.float32),
        model_type=np.array("mlp_tanh_const"),
    )
    return path


def _make_route_runner(
    monkeypatch,
    *,
    use_sim_time: bool = False,
    enable_rl_tuner: bool = False,
    tuner_model_path: str = "",
    now_holder=None,
):
    from agv_navigation import route_runner as rr_mod

    monkeypatch.setenv("AMR_WS", WS_ROOT)
    orig_get_param = rr_mod.RouteRunner.get_parameter

    def _patched_get_param(self, name):
        if name == "use_sim_time":
            return Parameter("use_sim_time", Parameter.Type.BOOL, bool(use_sim_time))
        if name == "enable_rl_mppi_tuner":
            return Parameter("enable_rl_mppi_tuner", Parameter.Type.BOOL, bool(enable_rl_tuner))
        if name == "mppi_tuner_model_path":
            return Parameter("mppi_tuner_model_path", Parameter.Type.STRING, str(tuner_model_path))
        return orig_get_param(self, name)

    monkeypatch.setattr(rr_mod.RouteRunner, "get_parameter", _patched_get_param)
    node = rr_mod.RouteRunner()

    cmds = []
    tuner_msgs = []
    node.cmd_pub = SimpleNamespace(publish=lambda m: cmds.append((float(m.linear.x), float(m.angular.z))))
    node.path_pub = SimpleNamespace(publish=lambda m: None)
    node.agv_state_pub = SimpleNamespace(publish=lambda m: None)
    node.mission_pub = SimpleNamespace(publish=lambda m: None)
    node.obs_marker_pub = SimpleNamespace(publish=lambda m: None)
    node.obs_alert_pub = SimpleNamespace(publish=lambda m: None)
    node.ml_obs_pub = SimpleNamespace(publish=lambda m: None)
    node.health_ml_pub = SimpleNamespace(publish=lambda m: None)
    node.mppi_tuner_pub = SimpleNamespace(publish=lambda m: tuner_msgs.append(json.loads(m.data)))

    monkeypatch.setattr(node, "update_robot_pose", lambda: True)
    monkeypatch.setattr(node, "_check_wheel_slip", lambda: False)
    monkeypatch.setattr(node, "_check_runtime_map_consistency", lambda now: False)
    monkeypatch.setattr(node, "_check_ml_drift_and_slip", lambda now: False)
    monkeypatch.setattr(node, "get_corridor_obstacle_analysis", lambda lookahead_horizon=1.2: None)
    if now_holder is not None:
        monkeypatch.setattr(node, "_now_sec", lambda: now_holder[0])
    return node, cmds, tuner_msgs


def _make_hw_drive_node(monkeypatch):
    import amr_hardware_drive_node as hdn

    clock = _FakeClock(start_ns=100_000_000_000)
    monkeypatch.setattr(hdn.AMRHardwareDriveNode, "get_clock", lambda self: clock)
    node = hdn.AMRHardwareDriveNode()
    fault_msgs = []
    tel_msgs = []
    node.motor_fault_pub = SimpleNamespace(publish=lambda m: fault_msgs.append(json.loads(m.data)))
    node.motor_telemetry_pub = SimpleNamespace(publish=lambda m: tel_msgs.append(json.loads(m.data)))
    node.odom_pub = SimpleNamespace(publish=lambda m: None)
    node.joint_pub = SimpleNamespace(publish=lambda m: None)
    node.last_odom_time = clock.now()
    node.last_cmd_time = clock.now()
    return node, clock, fault_msgs, tel_msgs


# ── 1. SCurveAxis / DifferentialSCurveFilter Tests ───────────────────────────


def test_scurve_axis_accel_decel_jerk_bounds_and_zero_overshoot():
    """Verify 3rd-order S-curve respects accel/decel/jerk bounds and stops with zero overshoot."""
    limits = SCurveLimits(v_min=-0.196, v_max=0.196, accel_max=0.25, decel_max=0.40, jerk_max=1.20)
    dt = 0.02
    state = SCurveAxisState(pos_v=0.0, acc=0.0)

    # Accelerate from 0 toward v_ref > v_max (must clamp at v_max=0.196)
    vel_hist = [state.pos_v]
    acc_hist = [state.acc]
    for _ in range(120):
        v = step_scurve_axis(state, 0.50, dt, limits, bypass=False)
        vel_hist.append(v)
        acc_hist.append(state.acc)

    assert state.pos_v == pytest.approx(0.196, abs=1e-6)
    assert state.acc == pytest.approx(0.0, abs=1e-6)
    assert max(vel_hist) <= 0.196 + 1e-9
    assert min(vel_hist) >= -1e-9
    # S-curve starts with jerk-limited acceleration (not instant step to accel_max)
    assert acc_hist[1] <= limits.jerk_max * dt + 1e-9
    assert max(acc_hist) <= limits.accel_max + 1e-9
    for k in range(1, len(acc_hist)):
        jerk_k = abs(acc_hist[k] - acc_hist[k - 1]) / dt
        assert jerk_k <= limits.jerk_max + 1e-9

    # Decelerate smoothly to 0.0 with zero overshoot and asymmetric decel_max > accel_max
    decel_vel = [state.pos_v]
    decel_acc = [state.acc]
    for _ in range(100):
        v = step_scurve_axis(state, 0.0, dt, limits, bypass=False)
        decel_vel.append(v)
        decel_acc.append(state.acc)
        if state.pos_v == 0.0 and state.acc == 0.0:
            break

    assert state.pos_v == 0.0
    assert state.acc == 0.0
    assert min(decel_vel) >= 0.0  # zero overshoot below 0.0
    assert min(decel_acc) >= -limits.decel_max - 1e-9
    assert min(decel_acc) < -limits.accel_max  # asymmetric decel_max (0.40 > 0.25) utilized
    for k in range(1, len(decel_vel)):
        assert decel_vel[k] <= decel_vel[k - 1] + 1e-9
        # All trajectory steps prior to final zero-crossing snap respect jerk_max strictly
        if k < len(decel_vel) - 1:
            jerk_k = abs(decel_acc[k] - decel_acc[k - 1]) / dt
            assert jerk_k <= limits.jerk_max + 1e-9

    # Reverse acceleration to v_min and zero-overshoot decel back to 0.0
    for _ in range(120):
        step_scurve_axis(state, -0.40, dt, limits, bypass=False)
    assert state.pos_v == pytest.approx(-0.196, abs=1e-6)
    rev_decel = []
    for _ in range(100):
        rev_decel.append(step_scurve_axis(state, 0.0, dt, limits, bypass=False))
    assert max(rev_decel) <= 0.0
    assert state.pos_v == 0.0 and state.acc == 0.0


def test_differential_scurve_filter_bypass_nonfinite_and_update_limits():
    """Verify DifferentialSCurveFilter instant bypass=True reset, NaN safety, and limit updates."""
    v_lim = SCurveLimits(v_min=-0.196, v_max=0.196, accel_max=0.25, decel_max=0.40, jerk_max=1.20)
    w_lim = SCurveLimits(v_min=-0.45, v_max=0.45, accel_max=0.90, decel_max=0.90, jerk_max=1.80)
    filt = DifferentialSCurveFilter(v_lim, w_lim)

    for _ in range(10):
        v_out, w_out = filt.step(0.18, -0.40, 0.05, bypass=False)
    assert v_out > 0.0 and w_out < 0.0
    assert abs(filt.v_state.acc) > 0.0

    # Immediate bypass=True reset zeroes both velocity and acceleration on both axes
    v_byp, w_byp = filt.step(0.18, -0.40, 0.05, bypass=True)
    assert (v_byp, w_byp) == (0.0, 0.0)
    assert filt.v_state.pos_v == 0.0 and filt.v_state.acc == 0.0
    assert filt.w_state.pos_v == 0.0 and filt.w_state.acc == 0.0

    # Non-finite target resets axis cleanly
    filt.reset(0.12, 0.25)
    v_nan = step_scurve_axis(filt.v_state, float("nan"), 0.05, v_lim, bypass=False)
    assert v_nan == 0.0 and filt.v_state.pos_v == 0.0 and filt.v_state.acc == 0.0

    # Dynamic limit update clamps future steps to tighter v_max
    tight_v = SCurveLimits(v_min=-0.10, v_max=0.10, accel_max=0.25, decel_max=0.40, jerk_max=1.20)
    filt.update_limits(v_limits=tight_v)
    filt.reset(0.0, 0.0)
    for _ in range(80):
        v_step, _ = filt.step(0.196, 0.0, 0.05, bypass=False)
    assert v_step <= 0.10 + 1e-9


# ── 2. RouteRunner speed_cap_ratio=0.70 Precedence Tests ─────────────────────


def test_mppi_tuner_runtime_speed_cap_precedence_and_derating(tmp_path):
    """Verify MPPITunerRuntime applies speed_cap_ratio=0.70 before RL speed_scale=1.15 and 0.65x derating."""
    npz_path = _make_biased_tuner_npz(str(tmp_path / "max_speed_tuner.npz"), bias_value=12.0)
    tuner = MPPITunerRuntime(npz_path)
    assert tuner.loaded is True
    obs = np.zeros(OBS_DIM, dtype=np.float32)

    # Even with raw_action -> speed_scale=1.15, speed_cap_ratio=0.70 caps output <= 0.70 * base_v_max
    out = tuner.step(
        obs,
        base_cruise_v=0.28,
        base_v_max=0.28,
        base_lookahead=0.25,
        drift_derated=False,
        speed_cap_ratio=0.70,
    )
    assert out["scales"][0] == pytest.approx(float(DEFAULT_ACTION_HIGH[0]), abs=1e-4)  # 1.15
    assert out["cruise_linear_speed"] == pytest.approx(0.70 * 0.28, abs=1e-5)

    # With drift_derated=True, 0.65x stacks strictly beneath 0.70x cap
    tuner.reset()
    out_der = tuner.step(
        obs,
        base_cruise_v=0.20,
        base_v_max=0.28,
        base_lookahead=0.40,
        drift_derated=True,
        speed_cap_ratio=0.70,
    )
    assert out_der["cruise_linear_speed"] <= 0.65 * 0.70 * 0.20 + 1e-6
    assert out_der["lookahead_dist"] <= max(0.18, 0.80 * 0.40) + 1e-6

    # Unloaded fallback also enforces speed_cap_ratio=0.70 and 0.65x drift derating
    fb_tuner = MPPITunerRuntime(None)
    fb_nom = fb_tuner.step(obs, base_cruise_v=0.20, base_v_max=0.28, base_lookahead=0.40, speed_cap_ratio=0.70)
    assert fb_nom["cruise_linear_speed"] == pytest.approx(0.140, abs=1e-6)
    fb_der = fb_tuner.step(
        obs, base_cruise_v=0.20, base_v_max=0.28, base_lookahead=0.40, drift_derated=True, speed_cap_ratio=0.70
    )
    assert fb_der["cruise_linear_speed"] == pytest.approx(0.65 * 0.140, abs=1e-6)


def test_route_runner_speed_cap_precedence_over_rl_and_drift_amcl_derating(monkeypatch, tmp_path):
    """Verify RouteRunner speed_cap_ratio=0.70 overrides RL speed_scale=1.15 and stacks with 0.65x derating."""
    npz_path = _make_biased_tuner_npz(str(tmp_path / "rr_max_tuner.npz"), bias_value=12.0)
    now_holder = [100.0]
    node, cmds, tuner_msgs = _make_route_runner(
        monkeypatch,
        use_sim_time=False,
        enable_rl_tuner=True,
        tuner_model_path=npz_path,
        now_holder=now_holder,
    )
    try:
        assert node.speed_cap_ratio == pytest.approx(0.70)
        assert node._base_v_max == pytest.approx(0.196, abs=1e-6)
        assert node._base_cruise_v == pytest.approx(0.140, abs=1e-6)

        node.odom_ready = True
        node.state = "NAVIGATING"
        node.current_x = 0.0
        node.current_y = 0.0
        node.current_yaw = 0.0
        node.current_target_index = 0
        node.final_goal_x = 4.0
        node.final_goal_y = 0.0
        node.path_plan = [(0.1 * k, 0.0, 0.0) for k in range(41)]
        node.obstacles = np.empty((0, 2), dtype=np.float32)
        node.dynamic_obstacles = []
        monkeypatch.setattr(node, "check_proximity_and_clearance", lambda: (3.0, 3.0))

        # 1. Normal mode with RL tuner outputting speed_scale=1.15 and open-space clear
        for i in range(12):
            now_holder[0] = 100.0 + 0.1 * i
            node.control_loop()

        assert node.v_max == pytest.approx(0.196, abs=1e-6)
        assert node.cruise_linear_speed <= 0.196 + 1e-6
        assert node._last_v_env <= 0.196 + 1e-6
        assert all(v <= 0.196 + 1e-6 for v, _ in cmds)
        assert len(tuner_msgs) >= 1
        assert tuner_msgs[-1]["speed_cap_ratio"] == pytest.approx(0.70, abs=1e-4)
        assert tuner_msgs[-1]["v_cap_active"] == pytest.approx(0.196, abs=1e-4)

        # 2. ML drift derating stacks 0.65x beneath 0.70x even with RL speed_scale=1.15
        node._drift_derated = True
        node._amcl_cov_derated = False
        now_holder[0] = 102.0
        node.control_loop()
        assert node.v_max == pytest.approx(0.65 * 0.196, abs=1e-6)
        assert node.cruise_linear_speed <= 0.65 * 0.140 + 1e-6
        assert node._last_v_env <= 0.65 * 0.196 + 1e-6
        assert node.lookahead_dist <= max(0.18, 0.80 * node._base_lookahead_dist) + 1e-6

        # 3. AMCL covariance derating also stacks 0.65x beneath 0.70x
        node._drift_derated = False
        node._amcl_cov_derated = True
        now_holder[0] = 102.5
        node.control_loop()
        assert node.v_max == pytest.approx(0.65 * 0.196, abs=1e-6)
        assert node.cruise_linear_speed <= 0.65 * 0.140 + 1e-6
        assert node._last_v_env <= 0.65 * 0.196 + 1e-6
    finally:
        node.destroy_node()


# ── 3. Curvature Preview, Open-Space Boost, Arc vs Pivot & MPPI Cost ─────────


def test_curvature_preview_window_and_speed_scaled_lookahead(monkeypatch):
    """Verify curvature preview over [0.50, 1.20] m (sim) / [0.35, 0.95] m (hw) and speed/curvature-scaled lookahead_dist."""
    now_holder = [200.0]
    node, cmds, _ = _make_route_runner(
        monkeypatch, use_sim_time=True, enable_rl_tuner=False, now_holder=now_holder
    )
    try:
        assert node.preview_min_m == pytest.approx(0.50)
        assert node.preview_max_m == pytest.approx(1.20)

        # Straight path -> zero curvature and heading change
        node.path_plan = [(0.1 * k, 0.0, 0.0) for k in range(30)]
        kappa_str, dpsi_str = node._compute_path_curvature_preview(0, 1.0)
        assert kappa_str == pytest.approx(0.0, abs=1e-6)
        assert dpsi_str == pytest.approx(0.0, abs=1e-6)

        # Quarter-circle arc of radius R=0.50m (kappa=2.0 1/m) starting at x=0.4m (within 1.0m preview)
        R = 0.50
        straight = [(0.0 + 0.1 * k, 0.0, 0.0) for k in range(5)]  # 0.0..0.4
        arc = [
            (0.4 + R * math.sin(th), R * (1.0 - math.cos(th)), th)
            for th in np.linspace(0.2, math.pi / 2.0, 8)
        ]
        node.path_plan = straight + arc
        kappa_arc, dpsi_arc = node._compute_path_curvature_preview(0, 1.0)
        assert 1.5 <= kappa_arc <= 2.5
        assert dpsi_arc > 0.8

        # Turn located far ahead at x=2.2m (beyond preview_max_m=1.20m) stays invisible at preview=1.20m
        far_straight = [(0.1 * k, 0.0, 0.0) for k in range(23)]  # 0.0..2.2
        far_turn = [(2.2, 0.1 * k, math.pi / 2.0) for k in range(1, 10)]
        node.path_plan = far_straight + far_turn
        kappa_far, dpsi_far = node._compute_path_curvature_preview(0, 1.20)
        assert kappa_far == pytest.approx(0.0, abs=1e-6)
        assert dpsi_far == pytest.approx(0.0, abs=1e-6)

        # Speed-scaled lookahead_dist in control_loop (sim: la_min=0.35, lookahead_dist=0.75, la_max=1.05)
        node.odom_ready = True
        node.state = "NAVIGATING"
        node.current_x = 0.0
        node.current_y = 0.0
        node.current_yaw = 0.0
        node.current_target_index = 0
        node.final_goal_x = 3.0
        node.final_goal_y = 0.0
        node.obstacles = np.empty((0, 2), dtype=np.float32)
        node.dynamic_obstacles = []
        monkeypatch.setattr(node, "check_proximity_and_clearance", lambda: (3.0, 3.0))

        # Low speed straight -> smaller lookahead
        node.path_plan = [(0.1 * k, 0.0, 0.0) for k in range(31)]
        node.last_pub_v = 0.0
        node.control_loop()
        la_idle = node._last_eff_lookahead

        # High speed straight -> larger lookahead
        node.last_pub_v = node._base_v_max
        now_holder[0] = 200.1
        node.control_loop()
        la_fast = node._last_eff_lookahead
        assert la_fast > la_idle
        assert 0.35 <= la_idle < la_fast <= 1.05

        # Same high speed entering sharp curve within preview window -> curvature shrinks L_eff
        node.path_plan = straight + arc + [(0.4 + R, 0.5 + 0.1 * k, math.pi / 2.0) for k in range(1, 15)]
        node.current_target_index = 0
        node.last_pub_v = node._base_v_max
        now_holder[0] = 200.2
        node.control_loop()
        la_curved = node._last_eff_lookahead
        # With 0.32m chord smoothing over L_preview (~0.76m), entry curvature is ~1.0 1/m and shrinks L_eff
        assert node._last_preview_curvature > 0.8
        assert 0.35 <= la_curved < la_fast
    finally:
        node.destroy_node()


def test_open_space_boost_gating_and_smooth_arc_vs_pivot(monkeypatch):
    """Verify open-space boost gating and smooth arc vs _is_pivoting hysteresis."""
    now_holder = [300.0]
    node, cmds, _ = _make_route_runner(
        monkeypatch, use_sim_time=False, enable_rl_tuner=False, now_holder=now_holder
    )
    try:
        node.odom_ready = True
        node.state = "NAVIGATING"
        node.current_x = 0.0
        node.current_y = 0.0
        node.current_yaw = 0.0
        node.current_target_index = 0
        node.final_goal_x = 3.0
        node.final_goal_y = 0.0
        node.path_plan = [(0.1 * k, 0.0, 0.0) for k in range(31)]
        node.obstacles = np.empty((0, 2), dtype=np.float32)
        node.dynamic_obstacles = []
        monkeypatch.setattr(node, "check_proximity_and_clearance", lambda: (3.0, 3.0))

        # 1. Open, wide, straight corridor -> alpha_open == 1.0, v_env == v_max (0.196)
        node.control_loop()
        assert node._last_open_space_alpha == pytest.approx(1.0, abs=1e-6)
        assert node._last_v_env == pytest.approx(node.v_max, abs=1e-5)

        # 2. Tight corridor (lateral walls at y = +-0.16m <= 0.5*0.35=0.175m) -> alpha_open == 0.0
        node.obstacles = np.array(
            [[0.4, 0.16], [0.8, 0.16], [0.4, -0.16], [0.8, -0.16]], dtype=np.float32
        )
        now_holder[0] = 300.1
        node.control_loop()
        assert node._last_open_space_alpha == pytest.approx(0.0, abs=1e-6)
        assert node._last_v_env <= node.cruise_linear_speed + 1e-6

        # 2b. Normal 0.8-1.0m aisle (lateral walls at y = +-0.40m >= 0.35m) -> alpha_open == 1.0
        node.obstacles = np.array(
            [[0.4, 0.40], [0.8, 0.40], [0.4, -0.40], [0.8, -0.40]], dtype=np.float32
        )
        now_holder[0] = 300.15
        node.control_loop()
        assert node._last_open_space_alpha == pytest.approx(1.0, abs=1e-6)
        assert node._last_v_env == pytest.approx(node.v_max, abs=1e-5)

        # 3. Close front obstacle (d_front=0.40m < 0.70m) -> alpha_open == 0.0, s_front slows v_env
        node.obstacles = np.empty((0, 2), dtype=np.float32)
        monkeypatch.setattr(node, "check_proximity_and_clearance", lambda: (0.40, 3.0))
        now_holder[0] = 300.2
        node.control_loop()
        assert node._last_open_space_alpha == pytest.approx(0.0, abs=1e-6)
        assert node._last_v_env < node.cruise_linear_speed

        # 4. Near goal (< 0.60m) -> alpha_open == 0.0
        monkeypatch.setattr(node, "check_proximity_and_clearance", lambda: (3.0, 3.0))
        node.final_goal_x = 0.45
        node.path_plan = [(0.05 * k, 0.0, 0.0) for k in range(10)]
        now_holder[0] = 300.3
        node.control_loop()
        assert node._last_open_space_alpha == pytest.approx(0.0, abs=1e-6)

        # 5. Smooth arc vs _is_pivoting hysteresis (open_enter=52 deg, open_exit=18 deg, tight_enter=28 deg)
        node.final_goal_x = 3.0
        node.path_plan = [(0.1 * k, 0.0, 0.0) for k in range(31)]
        node._is_pivoting = False
        node.last_cmd_v = 0.08
        node.last_pub_v = 0.08

        # 35 deg heading error in open space -> smooth arc (NOT pivoting)
        node.current_yaw = math.radians(-35.0)
        node.last_cmd_w = 0.0
        node.last_pub_w = 0.0
        node.last_target_w = 0.0
        node._scurve_filter.reset(node.last_cmd_v, 0.0)
        node._scurve_synced_v = node.last_cmd_v
        node._scurve_synced_w = 0.0
        for step in range(3):
            now_holder[0] = 300.4 + 0.1 * step
            node.control_loop()
        assert node._is_pivoting is False
        assert node._last_v_env > 0.0
        assert cmds[-1][0] > 0.0 and cmds[-1][1] > 0.0

        # 70 deg heading error (> 52 deg) -> enters _is_pivoting=True with zero linear velocity
        node.current_yaw = math.radians(-70.0)
        now_holder[0] = 300.5
        node.control_loop()
        assert node._is_pivoting is True
        assert node._last_v_env == 0.0
        assert cmds[-1][0] == 0.0 and cmds[-1][1] > 0.0

        # 25 deg heading error (between exit 18 deg and enter 52 deg) -> holds _is_pivoting=True
        node.current_yaw = math.radians(-25.0)
        now_holder[0] = 300.6
        node.control_loop()
        assert node._is_pivoting is True
        assert cmds[-1][0] == 0.0

        # 10 deg heading error (< 18 deg) -> exits _is_pivoting=False and drives forward
        node.current_yaw = math.radians(-10.0)
        now_holder[0] = 300.7
        node.control_loop()
        assert node._is_pivoting is False
        assert node._last_v_env > 0.0 and cmds[-1][0] > 0.0

        # Tight mode (d_front=0.22 < 0.26): 35 deg (> tight_enter=28 deg) enters _is_pivoting=True
        monkeypatch.setattr(node, "check_proximity_and_clearance", lambda: (0.22, 3.0))
        node.current_yaw = math.radians(-35.0)
        now_holder[0] = 300.8
        node.control_loop()
        assert node._is_pivoting is True
        assert cmds[-1][0] == 0.0
    finally:
        node.destroy_node()


def test_mppi_velocity_tracking_open_space_corner_and_smooth_decel_no_floor_snap(monkeypatch):
    """Verify MPPI accelerates in open space, slows for corner/obstacle, and decelerates to 0 without floor snap."""
    np.random.seed(0)
    now_holder = [400.0]
    node, cmds, _ = _make_route_runner(
        monkeypatch, use_sim_time=False, enable_rl_tuner=False, now_holder=now_holder
    )
    try:
        node.odom_ready = True
        node.state = "NAVIGATING"
        node.current_x = 0.0
        node.current_y = 0.0
        node.current_yaw = 0.0
        node.current_target_index = 0
        node.final_goal_x = 4.0
        node.final_goal_y = 0.0
        node.path_plan = [(0.1 * k, 0.0, 0.0) for k in range(41)]
        node.obstacles = np.empty((0, 2), dtype=np.float32)
        node.dynamic_obstacles = []
        monkeypatch.setattr(node, "check_proximity_and_clearance", lambda: (3.0, 3.0))

        # Phase A: Open-space acceleration from rest -> ramps above cruise (0.140) toward cap (0.196)
        open_vels = []
        for i in range(18):
            now_holder[0] = 400.0 + 0.1 * i
            node.control_loop()
            open_vels.append(cmds[-1][0])
        assert open_vels[-1] > node.cruise_linear_speed + 0.02
        assert max(open_vels) <= node.v_max + 1e-6

        # Phase B: Corner/obstacle slowdown -> v_env drops and MPPI tracking slows smoothly
        monkeypatch.setattr(node, "check_proximity_and_clearance", lambda: (0.24, 3.0))
        slow_vels = []
        for i in range(10):
            now_holder[0] = 402.0 + 0.1 * i
            node.control_loop()
            slow_vels.append(cmds[-1][0])
        assert slow_vels[-1] < 0.10
        assert slow_vels[-1] < open_vels[-1]

        # Phase C: Smooth deceleration through sub-min_linear_speed (0.04) down to 0.0 without floor snap
        monkeypatch.setattr(node, "check_proximity_and_clearance", lambda: (0.19, 3.0))
        node._stuck_counter = 0
        node.final_goal_x = 0.10
        node.path_plan = [(0.0, 0.0, 0.0), (0.05, 0.0, 0.0), (0.10, 0.0, 0.0)]
        node.current_target_index = 0
        node.last_cmd_v = 0.10
        node.last_pub_v = 0.10
        node.last_target_v = 0.10
        node._scurve_filter.reset(0.10, 0.0)
        node._scurve_synced_v = 0.10
        node._scurve_synced_w = 0.0

        decel_vels = []
        for i in range(10):
            now_holder[0] = 404.0 + 0.1 * i
            node.control_loop()
            decel_vels.append(cmds[-1][0])

        # Verify smooth passage through (0.005, min_linear_speed=0.04) without snapping back up to 0.04
        sub_floor_idx = [idx for idx, v in enumerate(decel_vels) if 0.005 < v < node.min_linear_speed]
        assert len(sub_floor_idx) >= 1, f"Expected smooth decel samples below min_linear_speed, got {decel_vels}"
        first_below = sub_floor_idx[0]
        assert all(v < node.min_linear_speed for v in decel_vels[first_below:])

        # Final stop (v_env=0.0 via _base_cruise_v=0.0 with alpha_open=0.0) reaches 0.0 cleanly
        monkeypatch.setattr(node, "check_proximity_and_clearance", lambda: (0.20, 3.0))
        node.noise_v = 0.0
        node._base_cruise_v = 0.0
        stop_vels = []
        for i in range(12):
            now_holder[0] = 405.0 + 0.1 * i
            node.control_loop()
            stop_vels.append(cmds[-1][0])
        for k in range(1, len(stop_vels)):
            assert stop_vels[k] <= stop_vels[k - 1] + 1e-6
        assert stop_vels[-1] == 0.0
    finally:
        node.destroy_node()


# ── 4. AMRHardwareDriveNode 50 Hz S-Curve, 0.70 Cap & Hurdle Boost FSM ────────


def test_hw_drive_50hz_scurve_substep_and_speed_cap(monkeypatch):
    """Verify 50 Hz S-curve sub-step interpolation and 0.70 global speed cap in AMRHardwareDriveNode."""
    node, clock, _, _ = _make_hw_drive_node(monkeypatch)
    node_ref, _, _, _ = _make_hw_drive_node(monkeypatch)
    try:
        assert node.speed_cap_ratio == pytest.approx(0.70)
        assert node.max_linear_speed == pytest.approx(0.28)
        assert node.eff_max_linear_speed == pytest.approx(0.196, abs=1e-6)

        # /cmd_vel above 0.196 is strictly clamped to +/-0.196
        msg = Twist()
        msg.linear.x = 0.40
        msg.angular.z = 0.0
        node.cmd_vel_callback(msg)
        assert node.target_vx == pytest.approx(0.196, abs=1e-6)

        msg.linear.x = -0.40
        node.cmd_vel_callback(msg)
        assert node.target_vx == pytest.approx(-0.196, abs=1e-6)

        # Compare single coarse step dt=0.10 (5 sub-steps at 50 Hz) vs 5 steps of dt=0.02
        for n in (node, node_ref):
            n.stop_motors()
            n.target_vx = 0.30  # exceeds 0.196 -> _step_scurve_50hz also caps at 0.196
            n.target_wz = 0.35

        vx_coarse, wz_coarse = node._step_scurve_50hz(0.10)
        for _ in range(5):
            vx_fine, wz_fine = node_ref._step_scurve_50hz(0.02)
        assert vx_coarse == pytest.approx(vx_fine, abs=1e-9)
        assert wz_coarse == pytest.approx(wz_fine, abs=1e-9)

        # Step until steady state, then decelerate to 0.0 with zero overshoot
        v_hist = []
        for _ in range(100):
            vx_s, _ = node._step_scurve_50hz(0.02)
            v_hist.append(vx_s)
        assert v_hist[-1] == pytest.approx(0.196, abs=1e-6)
        assert max(v_hist) <= 0.196 + 1e-9

        node.target_vx = 0.0
        node.target_wz = 0.0
        decel_hist = []
        for _ in range(80):
            vx_s, _ = node._step_scurve_50hz(0.02)
            decel_hist.append(vx_s)
        assert min(decel_hist) >= 0.0
        assert decel_hist[-1] == 0.0
    finally:
        node.destroy_node()
        node_ref.destroy_node()


def test_hw_drive_hurdle_boost_fsm_imu_recovery_cooldown_and_stall(monkeypatch):
    """Verify hurdle boost FSM (35%->60% lag trigger, IMU acceleration, recovery, cooldown, MOTOR_STALL)."""
    node, clock, fault_msgs, _ = _make_hw_drive_node(monkeypatch)
    try:
        node.use_ml_feedforward = False
        node._load_ff_model()
        node.enable_imu_wz_trim = False
        node.enable_cross_wheel_coupling = False
        assert node.nominal_pwm_cap == pytest.approx(35.0)
        assert node.hurdle_pwm_cap == pytest.approx(60.0)
        assert node._effective_pwm_cap == pytest.approx(35.0)

        def _drive_tick(v_left_meas: float, v_right_meas: float):
            clock.advance(0.02)
            node.last_cmd_time = clock.now()
            node._wheel_pi["left"]["v_filt"] = v_left_meas
            node._wheel_pi["right"]["v_filt"] = v_right_meas
            node._apply_closed_loop_motors(0.02, clock.now().nanoseconds / 1e9)

        # 1. Trigger 35% -> 60% after hurdle_trigger_sec=0.12s of velocity lag + saturation
        # Note: tick 1 establishes last_u_unsat >= 0.90*35%; ticks 2..7 accumulate 6*0.02=0.12s.
        node.target_vx = 0.196
        node.target_wz = 0.0
        node._ramped_vx = 0.196  # bypass ramp-up lag so wheel_lag_saturated is isolated cleanly
        node._ramped_wz = 0.0
        for _ in range(6):  # tick 1 primes last_u_unsat + 5*0.02=0.10s < 0.12s -> not yet active
            _drive_tick(0.01, 0.01)
        assert node._hurdle_boost_active is False
        assert node._effective_pwm_cap == pytest.approx(35.0)
        assert node.active_duty_l <= 35.0 + 1e-6

        _drive_tick(0.01, 0.01)  # 0.12s of sustained saturation+lag -> active!
        assert node._hurdle_boost_active is True
        assert node._effective_pwm_cap == pytest.approx(60.0)
        assert node._hurdle_boost_reason == "wheel_lag_saturated"
        _drive_tick(0.01, 0.01)
        assert node.active_duty_l > 35.0
        assert node.active_duty_l <= 60.0 + 1e-6

        # 2. Revert to 35% on wheel velocity recovery (>= 0.75 * v_tgt for 0.10s)
        for _ in range(4):  # 0.08s < 0.10s -> still active
            _drive_tick(0.17, 0.17)
        assert node._hurdle_boost_active is True
        _drive_tick(0.17, 0.17)  # 0.10s -> recovered!
        assert node._hurdle_boost_active is False
        assert node._effective_pwm_cap == pytest.approx(35.0)
        assert node._hurdle_boost_reason == "recovered"

        # 3. IMU pitch/accel bump accelerates trigger from 0.12s down to 0.06s
        bump_imu = Imu()
        bump_imu.angular_velocity.z = 0.0
        bump_imu.linear_acceleration.x = -1.5  # |ax| >= 1.2 and |pitch| >= 0.06 rad
        bump_imu.linear_acceleration.y = 0.0
        bump_imu.linear_acceleration.z = 9.81
        node.imu_callback(bump_imu)
        _drive_tick(0.01, 0.01)  # prime last_u_unsat >= 0.90*35% after recovery
        for _ in range(2):       # 0.04s < 0.06s -> not yet active
            _drive_tick(0.01, 0.01)
        assert node._hurdle_boost_active is False
        _drive_tick(0.01, 0.01)  # 0.06s -> faster IMU bump trigger!
        assert node._hurdle_boost_active is True
        assert node._effective_pwm_cap == pytest.approx(60.0)
        assert node._hurdle_boost_reason == "imu_bump_lag"

        # 4. Max duration (1.2s) reverts boost and enforces cooldown (0.8s)
        for _ in range(60):  # 1.20s -> hits hurdle_max_duration_sec
            if not node._hurdle_boost_active:
                break
            _drive_tick(0.01, 0.01)
        assert node._hurdle_boost_active is False
        assert node._effective_pwm_cap == pytest.approx(35.0)
        assert node._hurdle_boost_reason == "max_duration_cooldown"

        # During 0.8s cooldown, boost stays suppressed even with continuous lag
        for _ in range(10):
            _drive_tick(0.01, 0.01)
            assert node._hurdle_boost_active is False
            assert node._hurdle_boost_reason == "cooldown"

        # 5. MOTOR_STALL latch still fires on delta_ticks == 0 after stall_timeout (0.60s)
        node.stop_motors()
        node.enable_stall_detection_in_mock = True
        msg = Twist()
        msg.linear.x = 0.196
        node.cmd_vel_callback(msg)
        node._ramped_vx = 0.196
        for _ in range(35):  # 0.70s > stall_timeout=0.60s with 0 encoder ticks
            if node.motor_stall_latched:
                break
            clock.advance(0.02)
            node.last_cmd_time = clock.now()
            node.update_odometry()

        assert node.motor_stall_latched is True
        assert len(fault_msgs) == 1
        assert fault_msgs[0]["fault"] == "MOTOR_STALL"
        assert fault_msgs[0]["delta_ticks"] == 0
        assert node.active_duty_l == 0.0 and node.active_duty_r == 0.0
        assert node._hurdle_boost_active is False
    finally:
        node.destroy_node()


# ── 5. scurve_smoother_node & Nav2 YAML 70% Cap Validation ───────────────────


def test_scurve_smoother_node_filtering_interlocks_and_param_updates(monkeypatch):
    """Verify SCurveSmootherNode 70% cap, smooth ramp, E-STOP/HALT/watchdog resets, and param validation."""
    clock = _FakeClock(start_ns=50_000_000_000)
    monkeypatch.setattr(SCurveSmootherNode, "get_clock", lambda self: clock)
    node = SCurveSmootherNode()
    published = []
    node.cmd_pub = SimpleNamespace(publish=lambda m: published.append((float(m.linear.x), float(m.angular.z))))
    try:
        assert node.speed_cap_ratio == pytest.approx(0.70)
        assert node._effective_v_cap() == pytest.approx(0.196, abs=1e-6)
        assert node._effective_v_min() == pytest.approx(-0.196, abs=1e-6)

        # Command exceeding 70% cap is clamped and ramped smoothly by S-curve at 25 Hz
        cmd = Twist()
        cmd.linear.x = 0.50
        cmd.angular.z = 0.20
        node._cmd_vel_callback(cmd)
        assert node._v_ref == pytest.approx(0.196, abs=1e-6)

        for _ in range(35):
            clock.advance(0.04)
            node._cmd_vel_callback(cmd)
            node._timer_callback()
        assert published[-1][0] == pytest.approx(0.196, abs=1e-3)
        assert all(v <= 0.196 + 1e-6 for v, _ in published)

        # With bypass_on_zero_cmd=False, zero command smoothly decelerates to 0 without overshoot
        node.bypass_on_zero_cmd = False
        zero_cmd = Twist()
        for _ in range(30):
            clock.advance(0.04)
            node._cmd_vel_callback(zero_cmd)
            node._timer_callback()
        assert all(v >= 0.0 for v, _ in published[-30:])
        assert published[-1][0] == 0.0

        # /agv_estop True immediately resets S-curve state and publishes zero
        node.bypass_on_zero_cmd = True
        clock.advance(0.04)
        node._cmd_vel_callback(cmd)
        node._timer_callback()
        assert published[-1][0] > 0.0
        node._estop_callback(Bool(data=True))
        assert node._estop_active is True
        assert node._filter.v_state.pos_v == 0.0 and node._filter.v_state.acc == 0.0
        assert published[-1] == (0.0, 0.0)
        node._estop_callback(Bool(data=False))
        assert node._estop_active is False

        # HALT_STATES on /agv_state reset S-curve immediately
        for halt_state in ("YIELDING", "OBSTACLE_BLOCKED", "MOTOR_STALL"):
            assert halt_state in HALT_STATES
            clock.advance(0.04)
            node._agv_state_callback(String(data="NAVIGATING"))
            node._cmd_vel_callback(cmd)
            node._timer_callback()
            assert published[-1][0] > 0.0
            node._agv_state_callback(String(data=halt_state))
            assert node._filter.v_state.pos_v == 0.0
            assert published[-1] == (0.0, 0.0)

        # Non-finite cmd_vel_in triggers immediate zero stop
        node._agv_state_callback(String(data="NAVIGATING"))
        bad_cmd = Twist()
        bad_cmd.linear.x = float("nan")
        node._cmd_vel_callback(bad_cmd)
        assert published[-1] == (0.0, 0.0)

        # Active-nav watchdog timeout (0.45s) forces zero stop when cmd stream goes silent
        clock.advance(0.04)
        node._cmd_vel_callback(cmd)
        node._timer_callback()
        assert published[-1][0] > 0.0
        clock.advance(0.50)  # > active_nav_timeout_sec (0.45s)
        node._timer_callback()
        assert published[-1] == (0.0, 0.0)

        # Dynamic parameter updates: valid updates apply, invalid updates reject
        res_ok = node._on_set_parameters([Parameter("speed_cap_ratio", Parameter.Type.DOUBLE, 0.50)])
        assert res_ok.successful is True
        assert node._effective_v_cap() == pytest.approx(0.140, abs=1e-6)

        res_bad_cap = node._on_set_parameters([Parameter("speed_cap_ratio", Parameter.Type.DOUBLE, 1.25)])
        assert res_bad_cap.successful is False
        res_bad_acc = node._on_set_parameters([Parameter("accel_lim_v", Parameter.Type.DOUBLE, -0.5)])
        assert res_bad_acc.successful is False
    finally:
        node.destroy_node()


def test_nav2_yaml_configs_enforce_70_percent_speed_cap():
    """Verify all Nav2 YAML configs enforce canonical 70% speed caps consistently."""
    hw_explore_path = os.path.join(CONFIG_DIR, "nav2_params_hardware_explore.yaml")
    sim_explore_path = os.path.join(CONFIG_DIR, "nav2_params_explore.yaml")
    sim_nav_path = os.path.join(CONFIG_DIR, "nav2_params.yaml")

    with open(hw_explore_path, "r") as f:
        hw_cfg = yaml.safe_load(f)
    with open(sim_explore_path, "r") as f:
        sim_exp_cfg = yaml.safe_load(f)
    with open(sim_nav_path, "r") as f:
        sim_nav_cfg = yaml.safe_load(f)

    # Hardware explore: 70% of 0.28 m/s -> 0.196 m/s
    hw_follow = hw_cfg["controller_server"]["ros__parameters"]["FollowPath"]
    hw_smooth = hw_cfg["velocity_smoother"]["ros__parameters"]
    assert hw_follow["vx_max"] == pytest.approx(0.196, abs=1e-6)
    assert hw_follow["vx_min"] == pytest.approx(-0.098, abs=1e-6)
    assert hw_smooth["max_velocity"][0] == pytest.approx(0.196, abs=1e-6)
    assert hw_smooth["min_velocity"][0] == pytest.approx(-0.098, abs=1e-6)
    assert hw_follow["vx_max"] == pytest.approx(hw_smooth["max_velocity"][0], abs=1e-6)

    # Sim explore: 70% of 0.65 m/s -> 0.455 m/s, 70% of -0.35 m/s -> -0.245 m/s
    se_follow = sim_exp_cfg["controller_server"]["ros__parameters"]["FollowPath"]
    se_smooth = sim_exp_cfg["velocity_smoother"]["ros__parameters"]
    assert se_follow["vx_max"] == pytest.approx(0.455, abs=1e-6)
    assert se_follow["vx_min"] == pytest.approx(-0.245, abs=1e-6)
    assert se_smooth["max_velocity"][0] == pytest.approx(0.455, abs=1e-6)
    assert se_smooth["min_velocity"][0] == pytest.approx(-0.245, abs=1e-6)
    assert se_follow["vx_max"] == pytest.approx(se_smooth["max_velocity"][0], abs=1e-6)

    # Legacy Nav2 DWB config: 70% of 0.40 m/s -> 0.28 m/s
    sn_follow = sim_nav_cfg["controller_server"]["ros__parameters"]["FollowPath"]
    sn_smooth = sim_nav_cfg["velocity_smoother"]["ros__parameters"]
    assert sn_follow["max_vel_x"] == pytest.approx(0.28, abs=1e-6)
    assert sn_follow["max_speed_xy"] == pytest.approx(0.28, abs=1e-6)
    assert sn_smooth["max_velocity"][0] == pytest.approx(0.28, abs=1e-6)
    assert sn_follow["max_vel_x"] == pytest.approx(sn_smooth["max_velocity"][0], abs=1e-6)


# ── 6. Curvature Smoothing, Open-Space Aisles, Active Floor & Drive Sync ─────


def test_chord_smoothed_curvature_preview_on_dense_polyline_corners(monkeypatch):
    """Verify 0.32m chord smoothing prevents 0.02 m/s speed collapse on 0.10m polyline 45-70 deg corners."""
    now_holder = [500.0]
    node, cmds, _ = _make_route_runner(
        monkeypatch, use_sim_time=False, enable_rl_tuner=False, now_holder=now_holder
    )
    try:
        assert node.preview_min_m == pytest.approx(0.35)
        assert node.preview_max_m == pytest.approx(0.95)

        def _make_corner_path(turn_deg: float):
            th = math.radians(turn_deg)
            pts = [(0.10 * k, 0.0, 0.0) for k in range(6)]  # 0.0..0.5m at 0.10m spacing
            x0, y0 = pts[-1][0], pts[-1][1]
            for k in range(1, 12):
                pts.append((x0 + 0.10 * k * math.cos(th), y0 + 0.10 * k * math.sin(th), th))
            return pts

        # 0.32m chord smoothing bounds curvature on sharp 45, 60, and 70 deg corners
        for turn_deg in (45.0, 60.0, 70.0):
            node.path_plan = _make_corner_path(turn_deg)
            kappa, dpsi = node._compute_path_curvature_preview(0, node.preview_max_m)
            assert dpsi > math.radians(turn_deg - 10.0)
            # Without 0.32m chord smoothing, 0.10m points at 60-70 deg yield kappa >= 10 1/m.
            assert kappa < 4.5
            v_kappa = min(
                math.sqrt(max(1e-4, node.lat_accel_max) / max(kappa, 1e-3)),
                0.85 * node.w_max / max(kappa, 1e-3),
            )
            assert v_kappa >= node.min_linear_speed

        # Closed-loop navigation into a 0.10m-spaced 48 deg corner keeps speed >= min_linear_speed (no 0.02 m/s collapse)
        node.odom_ready = True
        node.state = "NAVIGATING"
        node.current_x = 0.0
        node.current_y = 0.0
        node.current_yaw = 0.0
        node.current_target_index = 0
        node.path_plan = _make_corner_path(48.0)
        node.final_goal_x, node.final_goal_y, _ = node.path_plan[-1]
        node.obstacles = np.empty((0, 2), dtype=np.float32)
        node.dynamic_obstacles = []
        monkeypatch.setattr(node, "check_proximity_and_clearance", lambda: (3.0, 3.0))
        node.last_cmd_v = 0.10
        node.last_pub_v = 0.10
        node._scurve_filter.reset(0.10, 0.0)
        node._scurve_synced_v = 0.10
        node._scurve_synced_w = 0.0

        for step in range(5):
            now_holder[0] = 500.0 + 0.1 * step
            node.control_loop()
            assert node._last_v_env >= node.min_linear_speed
            assert cmds[-1][0] >= node.min_linear_speed - 1e-6
    finally:
        node.destroy_node()


def test_open_space_thresholds_in_normal_aisles(monkeypatch):
    """Verify open_lat_clear_m=0.35, open_front_clear_m=0.90, open_curv_max=1.50 boost in 0.8-1.0m aisles."""
    now_holder = [600.0]
    node, _, _ = _make_route_runner(
        monkeypatch, use_sim_time=False, enable_rl_tuner=False, now_holder=now_holder
    )
    try:
        assert node.open_lat_clear_m == pytest.approx(0.35)
        assert node.open_front_clear_m == pytest.approx(0.90)
        assert node.open_curv_max == pytest.approx(1.50)

        node.odom_ready = True
        node.state = "NAVIGATING"
        node.current_x = 0.0
        node.current_y = 0.0
        node.current_yaw = 0.0
        node.current_target_index = 0
        node.final_goal_x = 3.0
        node.final_goal_y = 0.0
        node.dynamic_obstacles = []
        monkeypatch.setattr(node, "check_proximity_and_clearance", lambda: (1.0, 2.0))

        # 0.80m wide straight aisle (walls at y = +-0.40m >= 0.35m, d_front=1.0m >= 0.90m) -> full boost
        node.path_plan = [(0.1 * k, 0.0, 0.0) for k in range(31)]
        node.obstacles = np.array(
            [[0.5, 0.40], [1.0, 0.40], [0.5, -0.40], [1.0, -0.40]], dtype=np.float32
        )
        node.control_loop()
        assert node._last_open_space_alpha == pytest.approx(1.0, abs=1e-6)
        assert node._last_v_env == pytest.approx(node.v_max, abs=1e-5)

        # 1.00m wide aisle with gentle curve (R=1.25m, kappa ~ 0.80 < open_curv_max=1.50) -> boost remains active
        R = 1.25
        node.path_plan = [
            (R * math.sin(th), R * (1.0 - math.cos(th)), th)
            for th in np.linspace(0.0, 1.0, 15)
        ]
        node.final_goal_x, node.final_goal_y, _ = node.path_plan[-1]
        node.obstacles = np.array(
            [[0.5, 0.50], [1.0, 0.50], [0.5, -0.50], [1.0, -0.50]], dtype=np.float32
        )
        now_holder[0] = 600.1
        node.control_loop()
        assert 0.4 < node._last_preview_curvature < 1.50
        assert node._last_open_space_alpha > 0.3
    finally:
        node.destroy_node()


@pytest.mark.parametrize("use_sim_time,expected_min_v", [(False, 0.04), (True, 0.08)])
def test_active_min_linear_speed_floor_holds_in_gentle_turns_and_stops_cleanly(
    monkeypatch, use_sim_time, expected_min_v
):
    """Verify active min_linear_speed floor (0.04 HW / 0.08 Sim) holds in gentle turns while stop/dock/pivot hit 0."""
    now_holder = [700.0]
    node, cmds, _ = _make_route_runner(
        monkeypatch, use_sim_time=use_sim_time, enable_rl_tuner=False, now_holder=now_holder
    )
    try:
        assert node.min_linear_speed == pytest.approx(expected_min_v)
        node.odom_ready = True
        node.state = "NAVIGATING"
        node.current_x = 0.0
        node.current_y = 0.0
        node.current_yaw = 0.0
        node.current_target_index = 0
        node.obstacles = np.empty((0, 2), dtype=np.float32)
        node.dynamic_obstacles = []
        monkeypatch.setattr(node, "check_proximity_and_clearance", lambda: (3.0, 3.0))

        # 1. Active navigation with gentle 28 deg turn (abs(w) > 0.06) starting from pub_v=0.02 (< 0.03):
        #    must NOT drop to 0.0 (<0.03 cutout removed) and must hold >= min_linear_speed.
        h_gentle = math.radians(28.0)
        node.path_plan = [(0.15 * k * math.cos(h_gentle), 0.15 * k * math.sin(h_gentle), h_gentle) for k in range(15)]
        node.final_goal_x, node.final_goal_y, _ = node.path_plan[-1]
        node._is_pivoting = False
        node.last_cmd_v = 0.02
        node.last_pub_v = 0.02
        node.last_target_v = 0.05
        node.last_cmd_w = 0.15
        node.last_pub_w = 0.15
        node.last_target_w = 0.15
        node._scurve_filter.reset(0.02, 0.15)
        node._scurve_synced_v = 0.02
        node._scurve_synced_w = 0.15
        node.control_loop()
        assert node._is_pivoting is False
        assert abs(cmds[-1][1]) > 0.06
        assert cmds[-1][0] >= expected_min_v - 1e-6

        # 2. Pure pivot (> pivot_enter_open_deg=52 deg) still commands 0.0 linear speed
        h_pivot = math.radians(70.0)
        node.path_plan = [(0.15 * k * math.cos(h_pivot), 0.15 * k * math.sin(h_pivot), h_pivot) for k in range(15)]
        node.final_goal_x, node.final_goal_y, _ = node.path_plan[-1]
        now_holder[0] = 700.1
        node.control_loop()
        assert node._is_pivoting is True
        assert cmds[-1][0] == 0.0

        # 3. Final docking/stopping (dist_to_final < 0.12 and v_env -> 0) tapers cleanly down to 0.0
        node._is_pivoting = False
        node.path_plan = [(0.0, 0.0, 0.0), (0.09, 0.0, 0.0)]
        node.final_goal_x = 0.09
        node.final_goal_y = 0.0
        node.noise_v = 0.0
        node._base_cruise_v = 0.0
        node._base_v_max = 0.0
        node.v_max = 0.0
        node.cruise_linear_speed = 0.0
        node.last_cmd_v = 0.04
        node.last_pub_v = 0.04
        node.last_target_v = 0.0
        node._scurve_filter.reset(0.04, 0.0)
        node._scurve_synced_v = 0.04
        node._scurve_synced_w = 0.0
        for step in range(1, 10):
            now_holder[0] = 700.2 + 0.1 * step
            node.control_loop()
        assert cmds[-1][0] == 0.0
    finally:
        node.destroy_node()


def test_hw_drive_transparent_mode_default_vs_scurve_interp_and_pwm_cap_sync(monkeypatch):
    """Verify AMRHardwareDriveNode defaults to transparent mode, supports enable_scurve_interp=True, and syncs PWM caps."""
    node, clock, _, _ = _make_hw_drive_node(monkeypatch)
    try:
        node.use_ml_feedforward = False
        node._load_ff_model()
        node.enable_imu_wz_trim = False
        node.enable_cross_wheel_coupling = False

        assert node.enable_scurve_interp is False
        assert node.max_angular_speed == pytest.approx(2.0)

        # cmd_vel_callback clamps wz to max_angular_speed=2.0 alongside vx clamping to 0.196
        msg = Twist()
        msg.linear.x = 0.50
        msg.angular.z = -3.50
        node.cmd_vel_callback(msg)
        assert node.target_vx == pytest.approx(0.196, abs=1e-6)
        assert node.target_wz == pytest.approx(-2.0, abs=1e-6)

        # 1. Default transparent mode: smooth 0.35 m/s^2 ramp tracks with zero double-S-curve lag
        node.stop_motors()
        for k in range(1, 11):
            v_cmd = 0.007 * k  # 0.35 m/s^2 at 50 Hz (< 1.2 * 0.02 = 0.024 protective step)
            node.target_vx = v_cmd
            node.target_wz = 0.0
            clock.advance(0.02)
            node.last_cmd_time = clock.now()
            node._apply_closed_loop_motors(0.02, clock.now().nanoseconds / 1e9)
            assert node._ramped_vx == pytest.approx(v_cmd, abs=1e-9)
            assert node._scurve_vx == pytest.approx(v_cmd, abs=1e-9)

        # 2. Immediate pass-through on deceleration
        node.target_vx = 0.03
        clock.advance(0.02)
        node.last_cmd_time = clock.now()
        node._apply_closed_loop_motors(0.02, clock.now().nanoseconds / 1e9)
        assert node._ramped_vx == pytest.approx(0.03, abs=1e-9)

        # 3. Step input above cap clamps to 0.196 and protective-ramps at >= 1.2 * dt = 0.024 per tick
        node.stop_motors()
        node.target_vx = 0.40
        node.target_wz = 0.0
        clock.advance(0.02)
        node.last_cmd_time = clock.now()
        node._apply_closed_loop_motors(0.02, clock.now().nanoseconds / 1e9)
        assert node._ramped_vx == pytest.approx(0.024, abs=1e-9)

        # 4. Enabling enable_scurve_interp=True routes _apply_closed_loop_motors through _step_scurve_50hz
        node.stop_motors()
        node.enable_scurve_interp = True
        node.target_vx = 0.196
        node.target_wz = 0.0
        clock.advance(0.02)
        node.last_cmd_time = clock.now()
        node._apply_closed_loop_motors(0.02, clock.now().nanoseconds / 1e9)
        assert 0.0 < node._ramped_vx < 0.024

        # 5. max_pwm_cap / nominal_pwm_cap / _effective_pwm_cap sync with enable_hurdle_boost=False
        node.enable_hurdle_boost = False
        node.max_pwm_cap = 19.0
        assert node.nominal_pwm_cap == pytest.approx(19.0)
        assert node._effective_pwm_cap == pytest.approx(19.0)
        clock.advance(0.02)
        node.last_cmd_time = clock.now()
        node._apply_closed_loop_motors(0.02, clock.now().nanoseconds / 1e9)
        assert node.nominal_pwm_cap == pytest.approx(19.0)
        assert node._effective_pwm_cap == pytest.approx(19.0)
    finally:
        node.destroy_node()
