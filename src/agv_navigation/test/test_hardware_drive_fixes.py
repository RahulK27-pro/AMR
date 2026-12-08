"""Unit tests verifying Fix Agent 3 hardware drive, feedforward, odometry scale,
launch/bridge ML flags, and Pi-to-Laptop clock synchronization fixes.
"""

import inspect
import json
import math
import os
import re
import subprocess
import sys
import time
from types import SimpleNamespace

import pytest

PKG_SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
WS_ROOT = os.path.abspath(os.path.join(PKG_SRC, "..", ".."))
HW_DRIVE_DIR = os.path.join(WS_ROOT, "src", "agv_description", "scripts")
BRIDGE_DIR = os.path.join(WS_ROOT, "app", "bridge")

HW_BRINGUP_LAUNCH = os.path.join(WS_ROOT, "src", "agv_description", "launch", "hardware_bringup.launch.py")
HW_NAV_LAUNCH = os.path.join(WS_ROOT, "src", "agv_description", "launch", "hardware_navigation.launch.py")
MOTOR_FF_JSON = os.path.join(WS_ROOT, "src", "agv_description", "config", "motor_feedforward.json")
START_NAV_SH = os.path.join(WS_ROOT, "scripts", "hardware", "start_hardware_nav.sh")

for _p in (PKG_SRC, HW_DRIVE_DIR, BRIDGE_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import rclpy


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


def test_motor_feedforward_json_is_real_hardware_and_loads_in_drive_node():
    """Verify motor_feedforward.json is trained in real_hardware mode and loads in AMRHardwareDriveNode."""
    assert os.path.isfile(MOTOR_FF_JSON)
    with open(MOTOR_FF_JSON, "r") as f:
        cfg = json.load(f)

    assert cfg["mode"] == "real_hardware"
    assert cfg["selected_model"].startswith("CompactFF_MLP_")
    assert len(cfg["feature_names"]) == 7
    assert len(cfg["w1"]) > 0 and len(cfg["w2"]) > 0 and len(cfg["w3"]) == 1

    hdn = _load_hw_drive_module()
    node = hdn.AMRHardwareDriveNode()
    try:
        assert node.use_ml_feedforward is True
        assert node.ml_ff_active is True
        assert node._ff_model is not None

        for side in ("left", "right"):
            node._wheel_pi[side]["v_filt"] = 0.08
            node._wheel_pi[side]["integ"] = 0.0
            duty = node._compute_wheel_duty(side, 0.08, 0.02)
            assert 0.0 < duty <= node.max_pwm_cap
            assert 0.0 < node._wheel_pi[side]["last_ff"] <= node.max_pwm_cap
    finally:
        node.destroy_node()


def test_linear_fallback_breakaway_reaches_full_breakaway_pwm_and_no_pivot_overshoot():
    """Verify linear fallback FF matches steady-state curve and reaches full breakaway_pwm from rest."""
    hdn = _load_hw_drive_module()
    node = hdn.AMRHardwareDriveNode()
    try:
        node.use_ml_feedforward = False
        node._load_ff_model()
        assert node.ml_ff_active is False
        assert math.isclose(node.ff_offset, 0.0, abs_tol=1e-9)
        assert math.isclose(node.ff_slope, 110.0, abs_tol=1e-9)
        assert math.isclose(node.breakaway_pwm, 14.5, abs_tol=1e-9)

        # Starts from rest (|v_filt| < 0.008) with any |v_tgt| >= 0.005 must reach breakaway_pwm (14.5%)
        # rather than being capped at ff + 5.5 (which previously stalled at 7-11%).
        for v_tgt in (0.006, 0.015, 0.048, 0.10):
            node._wheel_pi["left"]["v_filt"] = 0.0
            node._wheel_pi["left"]["integ"] = 0.0
            node._compute_wheel_duty("left", v_tgt, 0.02)
            expected_ff = max(node.ff_offset + node.ff_slope * abs(v_tgt), node.breakaway_pwm)
            assert math.isclose(node._wheel_pi["left"]["last_ff"], expected_ff, abs_tol=1e-6)
            assert node._wheel_pi["left"]["last_ff"] >= 14.5 - 1e-6

        # Moving pivot steady-state (v_filt = 0.048 m/s -> wz = 0.40 rad/s) uses 0.0 + 110*0.048 = 5.28%
        node._wheel_pi["right"]["v_filt"] = 0.048
        node._wheel_pi["right"]["integ"] = 0.0
        node._compute_wheel_duty("right", 0.048, 0.02)
        assert math.isclose(node._wheel_pi["right"]["last_ff"], 5.28, abs_tol=1e-6)

        # Below 0.005 m/s deadband -> zero output
        duty_zero = node._compute_wheel_duty("left", 0.004, 0.02)
        assert duty_zero == 0.0
        assert node._wheel_pi["left"]["last_ff"] == 0.0
    finally:
        node.destroy_node()


def test_ticks_per_rev_calibration_and_odometry_displacement():
    """Verify Dec 7 ticks_per_rev=4246 calibration preserves wheel_radius=0.035m and fixes 11% under-read."""
    with open(HW_BRINGUP_LAUNCH, "r") as f:
        bringup_src = f.read()

    assert re.search(r"'use_ml_feedforward'\s*,\s*default_value='false'", bringup_src)
    assert re.search(r"'wheel_radius'\s*:\s*0\.035", bringup_src)
    assert re.search(r"'ticks_per_rev'\s*:\s*4246\b", bringup_src)
    assert re.search(r"'ff_offset'\s*:\s*0\.0\b", bringup_src)
    assert re.search(r"'ff_slope'\s*:\s*110\.0\b", bringup_src)
    assert re.search(r"'breakaway_pwm'\s*:\s*14\.5\b", bringup_src)

    hdn = _load_hw_drive_module()
    node = hdn.AMRHardwareDriveNode()
    try:
        assert math.isclose(node.r, 0.035, abs_tol=1e-9)
        assert math.isclose(node.ticks_per_rev, 4246.0, abs_tol=1e-9)
        node.invert_odom_linear = False
        node.last_odom_time = rclpy.time.Time(
            nanoseconds=max(0, node.get_clock().now().nanoseconds - 20_000_000),
            clock_type=node.get_clock().clock_type,
        )
        with node._enc_lock:
            node.left_ticks = 4246
            node.right_ticks = 4246
        node.update_odometry()
        expected_circumference = 2.0 * math.pi * 0.035
        assert math.isclose(node.x, expected_circumference, rel_tol=1e-6)
        assert math.isclose(node.theta, 0.0, abs_tol=1e-6)
    finally:
        node.destroy_node()


def test_launch_and_bridge_ml_flags_and_start_script():
    """Verify all ML flags default false across launch, script, and bridge while flags remain wireable."""
    with open(HW_NAV_LAUNCH, "r") as f:
        nav_src = f.read()

    assert re.search(r"'enable_ml_perception'\s*,\s*default_value='false'", nav_src)
    assert re.search(r"'enable_ml_drift'\s*,\s*default_value='false'", nav_src)
    assert re.search(r"'enable_rl_mppi_tuner'\s*,\s*default_value='false'", nav_src)
    assert re.search(r"'enable_congestion_aware_routing'\s*,\s*default_value='false'", nav_src)

    with open(START_NAV_SH, "r") as f:
        sh_src = f.read()

    assert 'ENABLE_ML_PERCEPTION="${ENABLE_ML_PERCEPTION:-false}"' in sh_src
    assert 'ENABLE_ML_DRIFT="${ENABLE_ML_DRIFT:-false}"' in sh_src
    assert 'ENABLE_RL_MPPI_TUNER="${ENABLE_RL_MPPI_TUNER:-false}"' in sh_src
    assert 'ENABLE_CONGESTION_AWARE_ROUTING="${ENABLE_CONGESTION_AWARE_ROUTING:-false}"' in sh_src
    assert "enable_ml_perception:=" in sh_src
    assert "enable_ml_drift:=" in sh_src
    assert "enable_rl_mppi_tuner:=" in sh_src
    assert "enable_congestion_aware_routing:=" in sh_src
    assert "MAX_CLOCK_SKEW_MS" in sh_src
    assert "chronyc" in sh_src
    assert "timedatectl" in sh_src
    assert "hwclock -s" in sh_src

    import bridge_server as bs
    req = bs.SystemStartRequest()
    assert req.enable_ml_perception is False
    assert req.enable_ml_drift is False
    assert req.enable_rl_mppi_tuner is False
    assert req.enable_congestion_aware_routing is False

    sig = inspect.signature(bs.SystemLaunchManager.start)
    assert sig.parameters["enable_ml_perception"].default is False
    assert sig.parameters["enable_ml_drift"].default is False
    assert sig.parameters["enable_rl_mppi_tuner"].default is False
    assert sig.parameters["enable_congestion_aware_routing"].default is False


def test_bridge_sync_clock_measures_skew_and_warns_above_50ms(monkeypatch):
    """Verify PiRemoteManager.sync_clock measures RTT-compensated skew and warns when > 50 ms."""
    import bridge_server as bs

    pm = bs.PiRemoteManager()

    # Case A: Pre-sync +140 ms skew, sudo date -s succeeds, post-sync +2 ms -> synced True, no warning
    probes = iter([0.140, 0.002])

    def _mock_ssh_ok(pi_ip, remote_cmd, timeout=5.0):
        if "date -s" in remote_cmd:
            return subprocess.CompletedProcess(args=["ssh"], returncode=0, stdout="", stderr="")
        offset = next(probes)
        return subprocess.CompletedProcess(
            args=["ssh"], returncode=0, stdout=f"{time.time() + offset:.6f}\n", stderr=""
        )

    monkeypatch.setattr(pm, "_run_ssh", _mock_ssh_ok)
    assert pm.sync_clock("10.0.0.2") is True
    assert pm.clock_synced is True
    assert pm.clock_skew_ms is not None and abs(pm.clock_skew_ms) <= 50.0
    assert pm.clock_sync_warning is None

    # Case B: Skew +250 ms and passwordless sudo unavailable -> returns False with loud warning
    def _mock_ssh_skewed(pi_ip, remote_cmd, timeout=5.0):
        if "date -s" in remote_cmd:
            return subprocess.CompletedProcess(args=["ssh"], returncode=1, stdout="", stderr="sudo: a password is required")
        return subprocess.CompletedProcess(
            args=["ssh"], returncode=0, stdout=f"{time.time() + 0.250:.6f}\n", stderr=""
        )

    monkeypatch.setattr(pm, "_run_ssh", _mock_ssh_skewed)
    assert pm.sync_clock("10.0.0.2") is False
    assert pm.clock_synced is False
    assert pm.clock_skew_ms is not None and pm.clock_skew_ms > 200.0
    assert pm.clock_sync_warning is not None and "50 ms" in pm.clock_sync_warning

    # Case C: Already within 10 ms even without passwordless sudo -> synced True, no warning
    def _mock_ssh_within_tol(pi_ip, remote_cmd, timeout=5.0):
        if "date -s" in remote_cmd:
            return subprocess.CompletedProcess(args=["ssh"], returncode=1, stdout="", stderr="sudo: a password is required")
        return subprocess.CompletedProcess(
            args=["ssh"], returncode=0, stdout=f"{time.time() + 0.010:.6f}\n", stderr=""
        )

    monkeypatch.setattr(pm, "_run_ssh", _mock_ssh_within_tol)
    assert pm.sync_clock("10.0.0.2") is True
    assert pm.clock_synced is True
    assert pm.clock_sync_warning is None
