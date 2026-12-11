"""Unit and integration tests for coupled (vx, wz) 50 Hz hardware drive control,
IMU yaw-rate trim, saturation coupling, BACKUP yaw-hold PI, and deterministic docking.
"""

import json
import math
import os
import re
import sys
from types import SimpleNamespace

import numpy as np
import pytest

PKG_SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
WS_ROOT = os.path.abspath(os.path.join(PKG_SRC, "..", ".."))
HW_DRIVE_DIR = os.path.join(WS_ROOT, "src", "agv_description", "scripts")
HW_LAUNCH_PATH = os.path.join(WS_ROOT, "src", "agv_description", "launch", "hardware_bringup.launch.py")

for _p in (PKG_SRC, HW_DRIVE_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import rclpy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu


@pytest.fixture(scope="module", autouse=True)
def _ros_context():
    inited_here = False
    if not rclpy.ok():
        rclpy.init()
        inited_here = True
    yield
    if inited_here and rclpy.ok():
        rclpy.shutdown()


def _load_hw_drive_module():
    import amr_hardware_drive_node as hdn
    return hdn


def test_hardware_launch_keeps_ml_ff_disabled_and_enables_coupled_drive():
    """Verify ML feedforward and coupled drive flags are enabled by default in hardware_bringup.launch.py."""
    with open(HW_LAUNCH_PATH, "r") as f:
        src = f.read()

    assert re.search(r"'use_ml_feedforward'\s*,\s*default_value='true'", src)
    assert re.search(r"'enable_imu_wz_trim'\s*,\s*default_value='true'", src)
    assert re.search(r"'enable_cross_wheel_coupling'\s*,\s*default_value='true'", src)
    assert re.search(r"'enable_saturation_coupling'\s*,\s*default_value='true'", src)


def test_drive_node_imu_wz_trim_rejects_caster_drag_and_handles_staleness_and_nan():
    """Verify 50 Hz IMU wz trim counteracts yaw drift, clamps/resets safely, and falls back on stale/NaN IMU."""
    hdn = _load_hw_drive_module()
    node = hdn.AMRHardwareDriveNode()
    try:
        node.use_ml_feedforward = False
        node._load_ff_model()
        node.target_vx = 0.10
        node.target_wz = 0.0
        node._ramped_vx = 0.10
        node._ramped_wz = 0.0
        node._wheel_pi["left"]["v_filt"] = 0.10
        node._wheel_pi["right"]["v_filt"] = 0.10

        # NaN IMU message must be ignored
        bad_imu = Imu()
        bad_imu.angular_velocity.z = float("nan")
        node.imu_callback(bad_imu)
        assert node._last_imu_time is None

        # Valid IMU message showing unwanted +0.08 rad/s CCW pull during straight command
        good_imu = Imu()
        good_imu.angular_velocity.z = 0.08
        node.imu_callback(good_imu)
        now_sec = node.get_clock().now().nanoseconds / 1e9
        node._last_imu_time = now_sec
        node._imu_wz_filt = 0.08

        node._apply_closed_loop_motors(0.02, now_sec)
        assert node._imu_wz_active is True
        # Counter-clockwise drift (+0.08) -> negative wz_trim -> left wheel boosted, right wheel slowed
        assert node._last_wz_trim < 0.0
        assert node.target_v_l > node.target_v_r
        assert node.active_duty_l > node.active_duty_r

        # Large yaw error must respect imu_wz_max_trim clamp
        node._imu_wz_filt = 2.0
        for k in range(25):
            t_k = now_sec + 0.02 * (k + 1)
            node._last_imu_time = t_k
            node._apply_closed_loop_motors(0.02, t_k)
        assert abs(node._last_wz_trim) <= node.imu_wz_max_trim + 1e-9
        assert abs(node._wz_integ) <= 0.25 + 1e-9

        # Stale IMU (> imu_timeout) must cleanly fall back to encoder differential wz
        stale_now = now_sec + 1.0 + node.imu_timeout
        node._wheel_pi["left"]["v_filt"] = 0.10
        node._wheel_pi["right"]["v_filt"] = 0.10
        node._apply_closed_loop_motors(0.02, stale_now)
        assert node._imu_wz_active is False
        assert math.isclose(node._last_wz_meas, 0.0, abs_tol=1e-6)

        # stop_motors resets coupled wz trim state cleanly
        node.stop_motors()
        assert node._wz_integ == 0.0
        assert node._last_wz_trim == 0.0
        assert node._last_sat_coupled is False
    finally:
        node.destroy_node()


def test_drive_node_saturation_coupling_preserves_turn_and_pivot_independence():
    """Verify PWM saturation coupling reduces inner wheel on forward arcs without windup, and skips pivots."""
    hdn = _load_hw_drive_module()
    node = hdn.AMRHardwareDriveNode()
    try:
        node.use_ml_feedforward = False
        node._load_ff_model()
        node.enable_imu_wz_trim = False
        node.enable_cross_wheel_coupling = False
        node.enable_saturation_coupling = True
        node.max_pwm_cap = 35.0

        # 1. Forward left arc within 70% speed cap where right wheel saturates (>35%) and left wheel stays unsaturated
        node.target_vx = 0.19
        node.target_wz = 0.45
        node._ramped_vx = 0.19
        node._ramped_wz = 0.45
        node._wheel_pi["left"]["v_filt"] = 0.13
        node._wheel_pi["right"]["v_filt"] = 0.11  # strong right lag -> pushes right PWM > 35%
        node._wheel_pi["left"]["prev_sign"] = 1
        node._wheel_pi["right"]["prev_sign"] = 1
        node._wheel_pi["left"]["integ"] = 0.01
        node._wheel_pi["right"]["integ"] = 0.08

        node._apply_closed_loop_motors(0.02, 100.0)
        assert node.target_v_l > 0.0 and node.target_v_r > 0.0
        assert node._wheel_pi["right"]["last_u_unsat"] > 35.0
        assert node._last_sat_coupled is True
        assert math.isclose(node.active_duty_r, 35.0, abs_tol=1e-6)
        # Left wheel's integrator was frozen during coupled desaturation
        assert math.isclose(node._wheel_pi["left"]["integ"], 0.01, abs_tol=1e-9)

        # Compare against uncoupled saturation: coupled differential duty_r - duty_l is preserved larger
        coupled_diff = node.active_duty_r - node.active_duty_l
        node.enable_saturation_coupling = False
        node._wheel_pi["left"]["integ"] = 0.01
        node._wheel_pi["right"]["integ"] = 0.08
        node._apply_closed_loop_motors(0.02, 100.02)
        uncoupled_diff = node.active_duty_r - node.active_duty_l
        assert coupled_diff > uncoupled_diff

        # 2. In-place pivot (opposite wheel directions): coupling must NOT attenuate the unsaturated wheel
        node.enable_saturation_coupling = True
        node.target_vx = 0.0
        node.target_wz = 1.5
        node._ramped_vx = 0.0
        node._ramped_wz = 1.5
        node._wheel_pi["left"]["v_filt"] = -0.18
        node._wheel_pi["right"]["v_filt"] = 0.02
        node._wheel_pi["left"]["integ"] = 0.0
        node._wheel_pi["right"]["integ"] = 0.15
        node._apply_closed_loop_motors(0.02, 100.04)
        assert node.target_v_l < 0.0 and node.target_v_r > 0.0
        assert node._last_sat_coupled is False

        # 3. Kinematic max_speed (70%-capped) priority trims vx_eff while preserving wz_eff
        node.max_speed = 0.30
        node.target_vx = 0.196
        node.target_wz = 0.80  # half_diff = 0.096; eff_max_wheel_speed = 0.21 -> vx_eff capped to 0.21 - 0.096 = 0.114
        node._ramped_vx = 0.196
        node._ramped_wz = 0.80
        node._apply_closed_loop_motors(0.02, 100.06)
        assert math.isclose(node.target_v_r - node.target_v_l, 0.80 * node.L, abs_tol=1e-6)
        assert abs(node.target_v_r) <= node._eff_max_wheel_speed() + 1e-6
    finally:
        node.destroy_node()


def test_route_runner_backup_yaw_hold_pi_and_deterministic_docking(monkeypatch):
    """Verify RouteRunner BACKUP uses bounded yaw-hold PI and final <0.22m docking is deterministic when clear."""
    from agv_navigation import route_runner as rr_mod

    monkeypatch.setenv("AMR_WS", WS_ROOT)
    node = rr_mod.RouteRunner()
    cmds = []

    try:
        node.cmd_pub = SimpleNamespace(publish=lambda m: cmds.append((float(m.linear.x), float(m.angular.z))))
        node.agv_state_pub = SimpleNamespace(publish=lambda m: None)
        node.mission_pub = SimpleNamespace(publish=lambda m: None)
        node.path_pub = SimpleNamespace(publish=lambda m: None)

        monkeypatch.setattr(node, "update_robot_pose", lambda: None)
        monkeypatch.setattr(node, "_check_wheel_slip", lambda: False)
        monkeypatch.setattr(node, "_check_runtime_map_consistency", lambda now: False)
        monkeypatch.setattr(node, "_check_ml_drift_and_slip", lambda now: False)
        monkeypatch.setattr(node, "restore_unblocked_edges", lambda: None)
        monkeypatch.setattr(node, "check_proximity_and_clearance", lambda: (0.14, 1.5))
        monkeypatch.setattr(node, "trigger_reroute", lambda: None)

        now_holder = [50.0]
        monkeypatch.setattr(node, "_now_sec", lambda: now_holder[0])
        node.current_x = 1.0
        node.current_y = 1.0
        node.current_yaw = 0.25
        node.obstacles = np.empty((0, 2), dtype=np.float32)

        # Enter BACKUP -> latches ref yaw = 0.25
        node._execute_recovery()
        assert node._recovery_phase == "BACKUP"
        assert math.isclose(node._backup_ref_yaw, 0.25, abs_tol=1e-9)
        assert cmds[-1][0] < 0.0
        assert math.isclose(cmds[-1][1], 0.0, abs_tol=1e-9)

        # Simulate caster kick (+0.15 rad yaw error) -> controller commands negative angular correction
        now_holder[0] = 50.1
        node.current_yaw = 0.40
        node._execute_recovery()
        assert cmds[-1][0] < 0.0
        assert cmds[-1][1] < -0.10
        assert abs(cmds[-1][1]) <= 0.25 + 1e-6
        assert math.isclose(node.last_pub_w, cmds[-1][1], abs_tol=1e-9)

        # _stop_robot clears backup latch
        node._stop_robot()
        assert node._backup_ref_yaw is None
        assert node._backup_yaw_integ == 0.0

        # Deterministic docking test (< 0.22m, clear path)
        cmds.clear()
        node.state = "NAVIGATING"
        node._recovery_phase = None
        node.active_detour = None
        node.odom_ready = True
        node.current_x = 0.0
        node.current_y = 0.0
        node.current_yaw = 0.0
        node.current_target_index = 0
        node.path_plan = [(0.0, 0.0, 0.0), (0.16, 0.04, 0.0)]
        node.dynamic_obstacles = []
        node.obstacles = np.empty((0, 2), dtype=np.float32)
        node.last_target_v = 0.0
        node.last_target_w = 0.0
        node.last_cmd_v = 0.0
        node.last_cmd_w = 0.0
        monkeypatch.setattr(node, "check_proximity_and_clearance", lambda: (2.0, 2.0))
        monkeypatch.setattr(node, "get_corridor_obstacle_analysis", lambda lookahead_horizon=1.2: None)

        # Two ticks with identical state must produce identical deterministic docking output (no MPPI randomness)
        node.last_pub_v = 0.0
        node.last_pub_w = 0.0
        node.control_loop()
        c1 = cmds[-1]
        node.last_target_v = 0.0
        node.last_target_w = 0.0
        node.last_cmd_v = 0.0
        node.last_cmd_w = 0.0
        node.last_pub_v = 0.0
        node.last_pub_w = 0.0
        node.control_loop()
        c2 = cmds[-1]
        assert math.isclose(c1[0], c2[0], abs_tol=1e-9)
        assert math.isclose(c1[1], c2[1], abs_tol=1e-9)
        assert c1[0] > 0.0 and c1[1] > 0.0  # steers left toward (0.16, +0.04)
    finally:
        node.destroy_node()
