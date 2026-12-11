"""Unit tests verifying Fix Agent 3 hardware drive, feedforward, odometry scale,
launch/bridge ML flags, and Pi-to-Laptop clock synchronization fixes.
"""

import asyncio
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
HW_MAPPING_LAUNCH = os.path.join(WS_ROOT, "src", "agv_description", "launch", "hardware_mapping.launch.py")
HW_NAV_LAUNCH = os.path.join(WS_ROOT, "src", "agv_description", "launch", "hardware_navigation.launch.py")
WEB_DIST_DIR = os.path.join(WS_ROOT, "app", "web_dashboard", "dist")
MOTOR_FF_JSON = os.path.join(WS_ROOT, "src", "agv_description", "config", "motor_feedforward.json")
START_NAV_SH = os.path.join(WS_ROOT, "scripts", "hardware", "start_hardware_nav.sh")

for _p in (PKG_SRC, HW_DRIVE_DIR, BRIDGE_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import rclpy
from rclpy.qos import QoSDurabilityPolicy, QoSReliabilityPolicy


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


def _import_bridge_server():
    try:
        import bridge_server as bs
        return bs
    except ImportError as exc:
        pytest.skip(f"bridge_server optional dependency unavailable: {exc}")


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

        # Moving pivot steady-state (v_filt = 0.048 m/s -> wz = 0.40 rad/s) uses kinetic floor (6.0%)
        # with negligible Gaussian stiction tail (~0.0003%) — well below breakaway_pwm (14.5%), no overshoot.
        node._wheel_pi["right"]["v_filt"] = 0.048
        node._wheel_pi["right"]["integ"] = 0.0
        node._compute_wheel_duty("right", 0.048, 0.02)
        pivot_base_ff = max(node.ff_offset + node.ff_slope * 0.048, 6.0)
        expected_pivot_ff = pivot_base_ff + max(0.0, node.breakaway_pwm - pivot_base_ff) * math.exp(
            -((0.048 / 0.015) ** 2)
        )
        assert math.isclose(node._wheel_pi["right"]["last_ff"], expected_pivot_ff, abs_tol=1e-6)
        assert node._wheel_pi["right"]["last_ff"] < 6.1

        # Below 0.005 m/s deadband -> zero output
        duty_zero = node._compute_wheel_duty("left", 0.004, 0.02)
        assert duty_zero == 0.0
        assert node._wheel_pi["left"]["last_ff"] == 0.0
    finally:
        node.destroy_node()


def test_linear_fallback_smooth_gaussian_blend_no_chatter_at_0008(monkeypatch):
    """Verify smooth monotonic Gaussian breakaway blending across 0.004->0.008->0.020 m/s and LiDAR range_min=0.15."""
    hdn = _load_hw_drive_module()
    node = hdn.AMRHardwareDriveNode()
    try:
        node.use_ml_feedforward = False
        node._load_ff_model()
        assert node.ml_ff_active is False

        ff_samples = []
        for v_filt in (0.004, 0.008, 0.020):
            node._wheel_pi["left"]["v_filt"] = v_filt
            node._wheel_pi["left"]["integ"] = 0.0
            node._compute_wheel_duty("left", 0.05, 0.02)
            ff_samples.append(node._wheel_pi["left"]["last_ff"])

        # Smoothly & strictly decreasing with no hard step discontinuity at 0.008 m/s
        assert ff_samples[0] > ff_samples[1] > ff_samples[2]

        node._wheel_pi["left"]["v_filt"] = 0.0079
        node._wheel_pi["left"]["integ"] = 0.0
        node._compute_wheel_duty("left", 0.05, 0.02)
        ff_below = node._wheel_pi["left"]["last_ff"]

        node._wheel_pi["left"]["v_filt"] = 0.0081
        node._wheel_pi["left"]["integ"] = 0.0
        node._compute_wheel_duty("left", 0.05, 0.02)
        ff_above = node._wheel_pi["left"]["last_ff"]
        assert abs(ff_below - ff_above) < 0.25

        # Kinetic floor (6.0%) holds for low non-deadband speeds when moving
        node._wheel_pi["right"]["v_filt"] = 0.06
        node._wheel_pi["right"]["integ"] = 0.0
        node._compute_wheel_duty("right", 0.015, 0.02)
        assert node._wheel_pi["right"]["last_ff"] >= 6.0 - 1e-6
    finally:
        node.destroy_node()

    lidar_dir = os.path.join(WS_ROOT, "src", "agv_description", "scripts")
    if lidar_dir not in sys.path:
        sys.path.insert(0, lidar_dir)
    import amr_lidar_node as aln

    monkeypatch.setattr(aln.AMRLidarNode, "_lidar_worker_thread", lambda self: None)
    lidar_node = aln.AMRLidarNode()
    try:
        assert math.isclose(float(lidar_node.range_min), 0.15, abs_tol=1e-9)
    finally:
        lidar_node.destroy_node()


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

    bs = _import_bridge_server()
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
    bs = _import_bridge_server()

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


def test_bridge_local_pi_mode_skips_ssh_and_loopback_dds(monkeypatch):
    """Verify AMR_PI_IP in (127.0.0.1, localhost, ::1) uses local Pi mode without SSH or ROS_LOCALHOST_ONLY=1."""
    bs = _import_bridge_server()

    assert bs._is_local_pi("127.0.0.1") is True
    assert bs._is_local_pi("localhost") is True
    assert bs._is_local_pi("::1") is True
    assert bs._is_local_pi("10.244.248.208") is False

    pm = bs.PiRemoteManager()
    monkeypatch.setattr(
        pm,
        "_run_ssh",
        lambda *a, **kw: pytest.fail("SSH must not be invoked when running in local Pi mode"),
    )

    for local_ip in ("127.0.0.1", "localhost", "::1"):
        assert pm.sync_clock(local_ip) is True
        snap = pm.check_status(local_ip, force=True)
        assert isinstance(snap, dict)

    orig_env = {
        k: os.environ.get(k)
        for k in ("AMR_MODE", "AMR_PI_IP", "ROS_LOCALHOST_ONLY", "CYCLONEDDS_URI", "ROS_DOMAIN_ID")
    }
    try:
        bs._configure_dds_environment("hardware", "127.0.0.1")
        assert os.environ.get("ROS_LOCALHOST_ONLY") != "1"
        assert os.environ.get("AMR_PI_IP") == "127.0.0.1"
    finally:
        for k, v in orig_env.items():
            if v is None:
                os.environ.pop(k, None)
            else:
                os.environ[k] = v


def test_bridge_web_dashboard_dist_static_mount_returns_200():
    """Verify bridge_server mounts built app/web_dashboard/dist/ at / and returns HTTP 200."""
    if not os.path.isdir(WEB_DIST_DIR) or not os.path.isfile(os.path.join(WEB_DIST_DIR, "index.html")):
        pytest.skip("app/web_dashboard/dist/index.html not built")

    bs = _import_bridge_server()

    async def _asgi_get(path: str):
        status_code = None
        body_chunks = []
        scope = {
            "type": "http",
            "asgi": {"version": "3.0"},
            "http_version": "1.1",
            "method": "GET",
            "scheme": "http",
            "path": path,
            "raw_path": path.encode("utf-8"),
            "query_string": b"",
            "headers": [],
            "client": ("127.0.0.1", 12345),
            "server": ("127.0.0.1", 8000),
        }

        async def _receive():
            return {"type": "http.request", "body": b"", "more_body": False}

        async def _send(message):
            nonlocal status_code
            if message["type"] == "http.response.start":
                status_code = message["status"]
            elif message["type"] == "http.response.body":
                body_chunks.append(message.get("body", b""))

        await bs.app(scope, _receive, _send)
        return status_code, b"".join(body_chunks)

    status, body = asyncio.run(_asgi_get("/"))
    assert status == 200
    assert b"<html" in body.lower() or b"<!doctype" in body.lower()


def test_bridge_init_pose_pub_transient_local_qos():
    """Verify AmrBridgeNode.init_pose_pub uses TRANSIENT_LOCAL depth=1 RELIABLE QoS."""
    bs = _import_bridge_server()
    node = bs.AmrBridgeNode(use_sim_time=True)
    try:
        qos = node.init_pose_pub.qos_profile
        assert qos.durability == QoSDurabilityPolicy.TRANSIENT_LOCAL
        assert qos.reliability == QoSReliabilityPolicy.RELIABLE
        assert qos.depth == 1
    finally:
        node._tf_listener = None
        node._tf_buffer = None
        node.destroy_node()


def test_hardware_launches_default_headless_use_rviz_false():
    """Verify hardware_mapping.launch.py and hardware_navigation.launch.py default use_rviz to false."""
    for launch_path in (HW_MAPPING_LAUNCH, HW_NAV_LAUNCH):
        with open(launch_path, "r") as f:
            src = f.read()
        assert re.search(
            r"DeclareLaunchArgument\s*\(\s*'use_rviz'[^)]*default_value\s*=\s*'false'",
            src,
            re.DOTALL,
        ), f"Expected use_rviz default_value='false' in {launch_path}"
