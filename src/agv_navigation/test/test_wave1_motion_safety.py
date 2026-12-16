"""Wave 1 Motion Safety, Fault Interlock, Drive Dynamics, and Sensor Staleness Tests."""

import asyncio
import json
import math
import os
import re
import subprocess
import sys
import time
from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np
import pytest

PKG_SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
WS_ROOT = os.path.abspath(os.path.join(PKG_SRC, "..", ".."))
HW_DRIVE_DIR = os.path.join(WS_ROOT, "src", "agv_description", "scripts")
BRIDGE_DIR = os.path.join(WS_ROOT, "app", "bridge")
WEB_DIR = os.path.join(WS_ROOT, "app", "web_dashboard", "src")

for _p in (PKG_SRC, HW_DRIVE_DIR, BRIDGE_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Bool, String
from tf2_ros import TransformException


@pytest.fixture(scope="module", autouse=True)
def _ros_context():
    inited_here = False
    if not rclpy.ok():
        rclpy.init()
        inited_here = True
    yield
    if inited_here and rclpy.ok():
        rclpy.shutdown()


def _import_bridge():
    try:
        import bridge_server as bs
        return bs
    except ImportError as exc:
        pytest.skip(f"bridge_server optional dependency unavailable: {exc}")


class _FakeClock:
    def __init__(self, start_sec: float = 1000.0):
        self._ns = int(round(start_sec * 1e9))

    def now(self):
        return rclpy.time.Time(nanoseconds=self._ns)

    def advance(self, dt_sec: float):
        self._ns += int(round(dt_sec * 1e9))


# ── 1. Zero-Runaway Teleop Disconnect, Watchdog & Shutdown Zeroing ────────────


def test_ws_telemetry_disconnect_and_watchdog_zero_cmd_vel(monkeypatch):
    """Disconnecting teleop WS client or stalling >0.45s immediately publishes zero cmd_vel."""
    bs = _import_bridge()
    bridge_node = bs.AmrBridgeNode(use_sim_time=False)
    try:
        published_vel = []
        monkeypatch.setattr(
            bridge_node,
            "publish_cmd_vel",
            lambda l, a: published_vel.append((float(l), float(a))) or True,
        )
        monkeypatch.setattr(bs, "node", bridge_node)
        monkeypatch.setattr(bs, "mapping_mgr", SimpleNamespace(run_explore=False, explore_paused=False))
        bs._SHUTDOWN_FLAG.clear()
        bs.active_ws.clear()

        # Simulate a WS client that sends non-zero cmd_vel and then disconnects
        recv_items = iter([json.dumps({"type": "cmd_vel", "linear": 0.20, "angular": 0.0})])

        class _FakeWS:
            async def accept(self):
                return None

            async def receive_text(self):
                try:
                    return next(recv_items)
                except StopIteration:
                    raise bs.WebSocketDisconnect(code=1006)

            async def close(self, code=1000):
                return None

        ws = _FakeWS()
        asyncio.run(bs.ws_telemetry(ws))

        assert published_vel[0] == pytest.approx((0.20, 0.0))
        assert published_vel[-1] == pytest.approx((0.0, 0.0))
        assert bridge_node._bridge_teleop_nonzero is False
        assert ws not in bs.active_ws

        # Simulate a WS client that sends non-zero cmd_vel and stalls silently (> 0.45s)
        published_vel.clear()
        calls = {"n": 0}

        class _StallWS:
            async def accept(self):
                return None

            async def receive_text(self):
                calls["n"] += 1
                if calls["n"] == 1:
                    return json.dumps({"type": "cmd_vel", "linear": 0.15, "angular": 0.3})
                if calls["n"] <= 3:
                    await asyncio.sleep(0.30)  # triggers 0.25s receive_text timeout -> > 0.45s watchdog
                    return ""
                raise bs.WebSocketDisconnect(code=1001)

            async def close(self, code=1000):
                return None

        asyncio.run(bs.ws_telemetry(_StallWS()))
        assert published_vel[0] == pytest.approx((0.15, 0.3))
        assert (0.0, 0.0) in published_vel
        assert published_vel[-1] == pytest.approx((0.0, 0.0))
    finally:
        bs.active_ws.clear()
        bridge_node._tf_listener = None
        bridge_node._tf_buffer = None
        bridge_node.destroy_node()


def test_cleanup_all_managed_processes_zeroes_cmd_vel_and_asserts_estop(monkeypatch):
    """Bridge shutdown cleanup publishes zero cmd_vel and E-STOP before setting _SHUTDOWN_FLAG or tearing down."""
    bs = _import_bridge()
    calls = []
    bs._SHUTDOWN_FLAG.clear()
    fake_node = SimpleNamespace(
        _bridge_teleop_nonzero=True,
        publish_cmd_vel=lambda l, a: calls.append(("cmd_vel", l, a, bs._SHUTDOWN_FLAG.is_set())) or True,
        publish_estop=lambda active: calls.append(("estop", active, bs._SHUTDOWN_FLAG.is_set())),
    )
    monkeypatch.setattr(bs, "node", fake_node)
    monkeypatch.setattr(bs, "_CLEANUP_DONE", False)
    monkeypatch.setattr(bs, "system_mgr", SimpleNamespace(nav_proc=None, runner_proc=None, bt_proc=None, graph_proc=None, state="STOPPED"))
    monkeypatch.setattr(bs, "mapping_mgr", SimpleNamespace(proc=None, explore_proc=None, state="READY"))
    monkeypatch.setattr(bs, "pi_remote_mgr", SimpleNamespace(_local_proc=None, remote_running=False))

    bs._cleanup_all_managed_processes()
    assert ("cmd_vel", 0.0, 0.0, False) in calls
    assert ("estop", True, False) in calls
    assert calls.index(("cmd_vel", 0.0, 0.0, False)) < calls.index(("estop", True, False))
    assert bs._SHUTDOWN_FLAG.is_set() is True
    bs._SHUTDOWN_FLAG.clear()
    bs._CLEANUP_DONE = False


def test_nonfinite_cmd_vel_sanitized_to_zero_not_max_speed(monkeypatch):
    """Non-finite cmd_vel (NaN/Inf) must zero motors rather than clamping to max_linear (+0.45 m/s)."""
    bs = _import_bridge()
    bridge_node = bs.AmrBridgeNode(use_sim_time=False)
    try:
        sent_twists = []
        monkeypatch.setattr(bridge_node, "cmd_pub", SimpleNamespace(publish=lambda t: sent_twists.append((t.linear.x, t.angular.z))))
        monkeypatch.setattr(bridge_node, "teleop_mux_pub", SimpleNamespace(publish=lambda t: sent_twists.append((t.linear.x, t.angular.z))))
        monkeypatch.setattr(bs, "node", bridge_node)
        monkeypatch.setattr(bs, "AMR_MODE", "hardware")
        monkeypatch.setattr(bs, "mapping_mgr", SimpleNamespace(run_explore=False, explore_paused=False, is_explore_stack_running=lambda: False, is_external_mapping_running=lambda: False))

        assert bridge_node.publish_cmd_vel(float("nan"), float("inf")) is True
        assert sent_twists[-1] == (0.0, 0.0)

        ok, err = bs._handle_teleop_cmd(float("nan"), 0.0)
        assert ok is False
        assert "Non-finite" in err
        assert bridge_node._bridge_teleop_nonzero is False
        assert sent_twists[-1] == (0.0, 0.0)
    finally:
        bridge_node._tf_listener = None
        bridge_node._tf_buffer = None
        bridge_node.destroy_node()


def test_frontend_stop_immediacy_disconnect_zeroing_and_fault_locks():
    """Verify web dashboard JS/JSX enforces immediate Stop, zero-lag release, no WS-drop HTTP fallback, and ESTOP/MOTOR_STALL-only locks."""
    bridge_js = open(os.path.join(WEB_DIR, "services", "amrBridge.js")).read()
    mapping_jsx = open(os.path.join(WEB_DIR, "components", "MappingScreen.jsx")).read()
    interlock_jsx = open(os.path.join(WEB_DIR, "components", "ControlInterlock.jsx")).read()
    statusbar_jsx = open(os.path.join(WEB_DIR, "components", "StatusBar.jsx")).read()

    # Stop button in MappingScreen must pass immediate: true
    assert "sendDrive(0, 0, { immediate: true })" in mapping_jsx

    # No non-zero HTTP fallback when WS is closed; pagehide/beforeunload zeroing present
    assert "if (!isZero)" in bridge_js
    assert "pagehide" in bridge_js and "beforeunload" in bridge_js
    assert "ws.onclose" in bridge_js and "this._resetTeleopRamp()" in bridge_js

    # ControlInterlock & MappingScreen lock teleop ONLY on ESTOP and MOTOR_STALL
    assert "isTeleopFaultLocked = isEstopActive || isMotorStall" in interlock_jsx
    assert "isTeleopFaultLocked = isEstopActive || isMotorStall" in mapping_jsx
    assert "nonLockingFaultLabel" in interlock_jsx
    assert "'SCAN_STALE'" in bridge_js and "'TF_STALE'" in bridge_js
    assert "SCAN_STALE" in interlock_jsx and "TF_STALE" in interlock_jsx
    assert "isMapMismatch" in statusbar_jsx
    index_css = open(os.path.join(WEB_DIR, "index.css")).read()
    assert ".nav-state--SCAN_STALE" in index_css and ".nav-state--TF_STALE" in index_css

    # Execute actual Node.js runtime verification against amrBridge behavior if node is installed
    node_bin = subprocess.run(["which", "node"], capture_output=True, text=True)
    if node_bin.returncode == 0:
        js_probe = r"""
import assert from 'assert';
global.window = {
  location: { protocol: 'http:', hostname: 'localhost', port: '8000' },
  addEventListener: () => {},
};
global.WebSocket = class FakeWS {
  static OPEN = 1;
  static CLOSED = 3;
  constructor(url) { this.url = url; this.readyState = 1; this.sent = []; }
  send(msg) { this.sent.push(JSON.parse(msg)); }
  close() { this.readyState = 3; if (this.onclose) this.onclose(); }
};
const posts = [];
global.fetch = async (url, opts) => {
  posts.push({ url, body: JSON.parse(opts.body) });
  return { ok: true, json: async () => ({ ok: true }) };
};
import('file://' + process.argv[1]).then(async ({ default: bridge }) => {
  bridge.connect('127.0.0.1', '8000');
  const ws = bridge._ws;
  ws.onopen();

  // 1. Non-zero ramp starts, then immediate zero stops without ramp-down delay
  bridge.setTeleopTarget(0.2, 0.0);
  assert(bridge._teleopTimer !== null);
  await bridge.sendCmdVel(0, 0, { immediate: true });
  assert.strictEqual(bridge._teleopTimer, null);
  assert.deepStrictEqual(ws.sent[ws.sent.length - 1], { type: 'cmd_vel', linear: 0, angular: 0 });

  // 2. Release-to-zero via setTeleopTarget(0, 0) immediately zeroes without ramp-down lag
  bridge.setTeleopTarget(0.2, 0.0);
  bridge.setTeleopTarget(0, 0);
  assert.strictEqual(bridge._teleopTimer, null);
  assert.deepStrictEqual(ws.sent[ws.sent.length - 1], { type: 'cmd_vel', linear: 0, angular: 0 });

  // 3. WS disconnect resets ramp and blocks delayed HTTP POST fallback for non-zero commands
  bridge.setTeleopTarget(0.25, 0.4);
  assert(bridge._teleopTimer !== null);
  ws.readyState = 3;
  ws.onclose();
  clearTimeout(bridge._reconnectTimer);
  assert.strictEqual(bridge._teleopTimer, null);
  const okNonZero = await bridge.sendCmdVel(0.2, 0.0);
  assert.strictEqual(okNonZero, false);
  assert.strictEqual(posts.length, 0);

  // 4. Explicit zero still permitted over REST if WS is closed
  await bridge.sendCmdVel(0, 0, { immediate: true });
  assert.strictEqual(posts.length, 1);
  assert.deepStrictEqual(posts[0].body, { linear: 0, angular: 0 });
  console.log('NODE_BRIDGE_OK');
}).catch((e) => { console.error(e); process.exit(1); });
"""
        res = subprocess.run(
            ["node", "--input-type=module", "-e", js_probe, os.path.join(WEB_DIR, "services", "amrBridge.js")],
            capture_output=True,
            text=True,
            timeout=10,
        )
        assert res.returncode == 0, f"Node check failed: {res.stderr}\n{res.stdout}"
        assert "NODE_BRIDGE_OK" in res.stdout


# ── 2. Fault Lockout Alignment & Fault-Clear Synchronization ──────────────────


def test_fault_lockout_only_estop_and_motor_stall_and_dispatch_blocked(monkeypatch):
    """Manual teleop allowed on MAP_MISMATCH/OBSTACLE_BLOCKED, locked on ESTOP/MOTOR_STALL; auto dispatch blocked on all."""
    import amr_hardware_drive_node as hdn
    bs = _import_bridge()

    drive_node = hdn.AMRHardwareDriveNode()
    bridge_node = bs.AmrBridgeNode(use_sim_time=False)
    try:
        # Drive node allows manual /cmd_vel after MAP_MISMATCH and OBSTACLE_BLOCKED halt transition
        for fault in ("MAP_MISMATCH", "OBSTACLE_BLOCKED"):
            drive_node.agv_state_callback(String(data="NAVIGATING"))
            drive_node.agv_state_callback(String(data=fault))
            assert drive_node.target_vx == 0.0 and drive_node.target_wz == 0.0
            t = Twist()
            t.linear.x = 0.14
            t.angular.z = 0.20
            drive_node.cmd_vel_callback(t)
            assert drive_node.target_vx == pytest.approx(0.14)
            assert drive_node.target_wz == pytest.approx(0.20)

        # Drive node hard-locks manual /cmd_vel on ESTOP and MOTOR_STALL
        drive_node.agv_state_callback(String(data="MOTOR_STALL"))
        t = Twist()
        t.linear.x = 0.14
        drive_node.cmd_vel_callback(t)
        assert drive_node.target_vx == 0.0

        drive_node.estop_callback(Bool(data=False))
        drive_node.agv_state_callback(String(data="ESTOP"))
        drive_node.cmd_vel_callback(t)
        assert drive_node.target_vx == 0.0

        # Bridge allows teleop on MAP_MISMATCH/OBSTACLE_BLOCKED while blocking autonomous goals
        monkeypatch.setattr(bs, "node", bridge_node)
        monkeypatch.setattr(bs, "mapping_mgr", SimpleNamespace(run_explore=False, explore_paused=False))
        monkeypatch.setattr(bridge_node, "publish_cmd_vel", lambda l, a: True)

        for non_locking in ("MAP_MISMATCH", "OBSTACLE_BLOCKED"):
            bridge_node.nav_state = non_locking
            bridge_node._estop_latched = False
            bridge_node.motor_fault = None
            ok, err = bs._handle_teleop_cmd(0.12, 0.0)
            assert ok is True and err is None
            assert bridge_node.get_dispatch_block_error() is not None

        # Bridge blocks teleop on MOTOR_STALL and ESTOP
        bridge_node.nav_state = "MOTOR_STALL"
        ok, err = bs._handle_teleop_cmd(0.12, 0.0)
        assert ok is False and "MOTOR_STALL" in err

        bridge_node.nav_state = "IDLE"
        bridge_node.publish_estop(True)
        ok, err = bs._handle_teleop_cmd(0.12, 0.0)
        assert ok is False and "E-STOP" in err
    finally:
        drive_node.destroy_node()
        bridge_node._tf_listener = None
        bridge_node._tf_buffer = None
        bridge_node.destroy_node()


def test_fault_clear_and_initial_pose_sync_across_bridge_runner_and_localizer(monkeypatch):
    """Clear Fault (/agv_estop False) and manual /initialpose clear MAP_MISMATCH across all nodes."""
    bs = _import_bridge()
    from agv_navigation import amr_auto_localizer as al_mod
    from agv_navigation import route_runner as rr_mod

    monkeypatch.setenv("AMR_WS", WS_ROOT)
    bridge_node = bs.AmrBridgeNode(use_sim_time=False)
    rr_node = rr_mod.RouteRunner()
    al_node = al_mod.AMRAutoLocalizer()
    try:
        # 1. Bridge publish_estop(False) clears unverified localization_status & MAP_MISMATCH
        bridge_node.nav_state = "MAP_MISMATCH"
        bridge_node.localization_status = {"verified": False, "status": "MAP_MISMATCH", "message": "bad map"}
        assert bridge_node.get_dispatch_block_error() is not None
        bridge_node.publish_estop(False)
        assert bridge_node.localization_status is None
        assert bridge_node.nav_state == "IDLE"
        assert bridge_node.get_dispatch_block_error() is None

        # 2. Bridge post_initial_pose clears MAP_MISMATCH localization_status
        monkeypatch.setattr(bs, "node", bridge_node)
        bridge_node.nav_state = "MAP_MISMATCH"
        bridge_node.localization_status = {"verified": False, "status": "MAP_MISMATCH", "message": "bad map"}
        asyncio.run(bs.post_initial_pose(bs.InitialPoseRequest(x=1.0, y=2.0, theta=0.0)))
        assert bridge_node.localization_status is None
        assert bridge_node.nav_state == "IDLE"

        # 3. RouteRunner _estop_callback(False) clears _loc_status MAP_MISMATCH
        rr_node._loc_status = {"verified": False, "status": "MAP_MISMATCH", "message": "mismatch"}
        assert rr_node._is_localization_blocked()[0] is True
        rr_node._estop_callback(Bool(data=False))
        assert rr_node._loc_status is None
        assert rr_node._is_localization_blocked()[0] is False

        # 4. AutoLocalizer clears MAP_MISMATCH on /agv_estop False and external /initialpose
        loc_msgs = []
        al_node.loc_status_pub = SimpleNamespace(publish=lambda m: loc_msgs.append(json.loads(m.data)))
        al_node._last_loc_status = {"verified": False, "status": "MAP_MISMATCH"}
        al_node._estop_cb(Bool(data=False))
        assert loc_msgs[-1]["status"] == "PENDING"
        assert al_node.has_localized is True

        ext_pose = PoseWithCovarianceStamped()
        ext_pose.pose.pose.position.x = 1.5
        ext_pose.pose.pose.position.y = -0.5
        al_node._external_initial_pose_cb(ext_pose)
        assert loc_msgs[-1]["status"] == "VERIFIED"
        assert loc_msgs[-1]["verified"] is True
    finally:
        al_node.destroy_node()
        rr_node.destroy_node()
        bridge_node._tf_listener = None
        bridge_node._tf_buffer = None
        bridge_node.destroy_node()


# ── 3. Smooth Drive Dynamics & Wrong-Map Fail-Fast ────────────────────────────


def test_sub_breakaway_pwm_floor_and_wz_integrator_reset(monkeypatch):
    """Verify minimum PWM floor prevents 0% dropout at low speeds and _wz_integ resets on transitions/source switch."""
    import amr_hardware_drive_node as hdn

    node = hdn.AMRHardwareDriveNode()
    try:
        # 1. Even with negative MLP residual or negative PID error, non-deadband wheel target stays >= duty_floor
        assert node.ml_ff_active is True
        node.target_vx = 0.05
        node._wheel_pi["left"]["v_filt"] = 0.0  # stationary -> stiction floor = max(breakaway, min_pwm=18.0)
        node._wheel_pi["left"]["integ"] = -0.20
        duty_rest = node._compute_wheel_duty("left", 0.05, 0.02)
        assert duty_rest >= 18.0 - 1e-6

        # Pure pivot uses min_pivot_pwm (16.0%) from rest
        node.target_vx = 0.0
        node.target_wz = 0.5
        node._wheel_pi["right"]["v_filt"] = 0.0
        node._wheel_pi["right"]["integ"] = -0.20
        duty_pivot = node._compute_wheel_duty("right", 0.06, 0.02)
        assert duty_pivot >= 16.0 - 1e-6

        # Moving above stiction uses kinetic floor (6.0%) without dropping to 0%
        node.target_vx = 0.06
        node._wheel_pi["left"]["v_filt"] = 0.08
        node._wheel_pi["left"]["integ"] = -0.15
        duty_move = node._compute_wheel_duty("left", 0.04, 0.02)
        assert duty_move >= 6.0 - 1e-6

        # 2. _compute_wz_trim resets _wz_integ on straight-to-turn and IMU<->ENC source switch
        node._imu_wz_active = True
        node._last_imu_time = 100.0
        node._imu_wz_filt = 0.0
        node._prev_ramped_wz = 0.0
        node._wz_integ = 0.18
        node._compute_wz_trim(0.25, 0.02, 100.05)  # straight (0.0) -> turn (0.25)
        assert node._wz_integ == 0.0

        node._prev_ramped_wz = 0.0
        node._wz_integ = 0.18
        node._compute_wz_trim(0.004, 0.02, 100.06)
        node._prev_ramped_wz = 0.004
        node._compute_wz_trim(0.008, 0.02, 100.08)  # crosses 0.005 smooth S-curve threshold
        assert node._wz_integ == 0.0

        node._prev_ramped_wz = 0.25
        node._wz_integ = 0.18
        node._compute_wz_trim(0.25, 0.02, 100.50)  # IMU timed out (>0.25s) -> ENC switch
        assert node._imu_wz_active is False
        assert node._wz_integ == 0.0
    finally:
        node.destroy_node()


def test_wrong_map_fail_fast_in_launch_and_auto_localizer(monkeypatch):
    """Requesting a missing or empty map fails fast without silent fallback, and MAP_MISSING stays blocked on clear."""
    import importlib.util
    from agv_navigation import amr_auto_localizer as al_mod
    bs = _import_bridge()

    launch_path = os.path.join(WS_ROOT, "src", "agv_description", "launch", "hardware_navigation.launch.py")
    spec = importlib.util.spec_from_file_location("hw_nav_launch", launch_path)
    hw_nav_mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(hw_nav_mod)

    class _Ctx:
        def __init__(self, map_val):
            self._vals = {
                "map": map_val,
                "use_rviz": "false",
                "use_bt": "false",
                "auto_localize": "false",
                "enable_ml_perception": "false",
                "enable_ml_drift": "false",
                "enable_rl_mppi_tuner": "false",
                "enable_congestion_aware_routing": "false",
                "initial_pose_x": "0.0",
                "initial_pose_y": "0.0",
                "initial_pose_yaw": "0.0",
                "max_linear_speed": "0.28",
                "max_angular_speed": "0.45",
                "cruise_linear_speed": "0.20",
                "speed_cap_ratio": "0.70",
                "lookahead_dist": "0.25",
            }

        def perform_substitution(self, subs):
            # LaunchConfiguration stores variable_name[0].perform(ctx)
            return self._vals.get(subs[0].text, "")

    monkeypatch.setattr(hw_nav_mod, "get_package_share_directory", lambda pkg: os.path.join(WS_ROOT, "src", pkg))
    monkeypatch.setattr(hw_nav_mod, "LaunchConfiguration", lambda name: SimpleNamespace(perform=lambda ctx: ctx._vals.get(name, "")))
    for bad_map in ("", "nonexistent_floorplan_xyz_999"):
        with pytest.raises(FileNotFoundError, match="silent fallback"):
            hw_nav_mod.launch_setup(_Ctx(bad_map))

    orig_declare = al_mod.AMRAutoLocalizer.declare_parameter

    def _declare_missing_map(self, name, value=None, *a, **kw):
        if name == "map_name":
            value = "nonexistent_floorplan_xyz_999"
        return orig_declare(self, name, value, *a, **kw)

    monkeypatch.setattr(al_mod.AMRAutoLocalizer, "declare_parameter", _declare_missing_map)
    al_node = al_mod.AMRAutoLocalizer()
    bridge_node = bs.AmrBridgeNode(use_sim_time=False)
    try:
        assert al_node.map_loaded is False
        assert al_node._last_loc_status["status"] == "MAP_MISSING"
        assert al_node._last_loc_status["verified"] is False

        # /agv_estop False must NOT clear MAP_MISSING (YAML is still missing on disk)
        al_node._estop_cb(Bool(data=False))
        assert al_node._last_loc_status["status"] == "MAP_MISSING"
        bridge_node.localization_status = {"verified": False, "status": "MAP_MISSING", "message": "missing"}
        bridge_node.publish_estop(False)
        assert bridge_node.localization_status["status"] == "MAP_MISSING"
        assert bridge_node.get_dispatch_block_error() is not None
    finally:
        al_node.destroy_node()
        bridge_node._tf_listener = None
        bridge_node._tf_buffer = None
        bridge_node.destroy_node()


# ── 4. Sensor & TF Staleness Halts, Non-Blocking IMU, & Startup Readiness ─────


def test_route_runner_scan_and_tf_staleness_safety_halts(monkeypatch):
    """RouteRunner halts motors immediately on stale /scan or stale map->base_link TF during navigation."""
    from agv_navigation import route_runner as rr_mod

    monkeypatch.setenv("AMR_WS", WS_ROOT)
    node = rr_mod.RouteRunner()
    try:
        states = []
        cmds = []
        node.agv_state_pub = SimpleNamespace(publish=lambda m: states.append(m.data))
        node.mission_pub = SimpleNamespace(publish=lambda m: None)
        node.path_pub = SimpleNamespace(publish=lambda m: None)
        node.cmd_pub = SimpleNamespace(publish=lambda m: cmds.append((m.linear.x, m.angular.z)))

        # Case A: Stale /scan (> scan_stale_timeout_sec) halts with SCAN_STALE
        monkeypatch.setattr(node, "update_robot_pose", lambda: True)
        node.state = "NAVIGATING"
        node.odom_ready = True
        node.scan_stale_timeout_sec = 0.5
        node._last_scan_rx_wall = time.monotonic() - 0.7
        node.control_loop()
        assert node.state == "IDLE"
        assert states[-1] == "SCAN_STALE"
        assert cmds[-1] == (0.0, 0.0)

        # Case B: Stale map->base_link TF (> tf_stale_timeout_sec) halts with TF_STALE
        monkeypatch.undo()
        monkeypatch.setenv("AMR_WS", WS_ROOT)
        node.using_map_tf = True
        node.odom_ready = True
        node.tf_stale_timeout_sec = 0.5
        node._last_map_tf_wall = time.monotonic() - 0.7
        node._last_scan_rx_wall = time.monotonic()
        monkeypatch.setattr(
            node.tf_buffer,
            "lookup_transform",
            lambda *a, **kw: (_ for _ in ()).throw(TransformException("TF lost")),
        )
        node.state = "NAVIGATING"
        node.control_loop()
        assert node.state == "IDLE"
        assert states[-1] == "TF_STALE"
        assert cmds[-1] == (0.0, 0.0)
    finally:
        node.destroy_node()


def test_imu_nonblocking_recovery_and_sensor_fault_publishing(monkeypatch):
    """IMU recovery calibration never blocks 50 Hz timer and publishes /sensor_fault on error & recovery."""
    import amr_imu_node as imu_mod
    import amr_lidar_node as lidar_mod

    imu_node = imu_mod.AMRIMUNode()
    try:
        faults = []
        imu_msgs = []
        imu_node.fault_pub = SimpleNamespace(publish=lambda m: faults.append(json.loads(m.data)))
        imu_node.imu_pub = SimpleNamespace(publish=lambda m: imu_msgs.append(m))
        imu_node.pose_pub = SimpleNamespace(publish=lambda m: None)
        imu_node.accel_pub = SimpleNamespace(publish=lambda m: None)

        imu_node.allow_mock = False
        imu_node.mock_mode = False
        imu_node.do_calib = True
        imu_node._calibrated = False

        monkeypatch.setattr(imu_node, "_open_and_init_bus", lambda: setattr(imu_node, "bus", SimpleNamespace(close=lambda: None)))
        t0 = time.monotonic()
        assert imu_node._reopen_i2c(calibrate=True) is True
        elapsed = time.monotonic() - t0
        assert elapsed < 0.05  # strictly non-blocking (no 2.0s sleep!)
        assert imu_node._calib_pending is True

        # Feed incremental 50 Hz samples non-blockingly
        imu_node._read_raw_16 = lambda reg, count=3: [0, 0, int(imu_mod.ACCEL_SCALE_2G)]
        imu_node._read_raw_gyro = lambda: (0.0, 0.0, 0.02)
        imu_node._calib_target_samples = 5
        for _ in range(5):
            imu_node.last_time = rclpy.time.Time(
                nanoseconds=imu_node.get_clock().now().nanoseconds - 20_000_000,
                clock_type=imu_node.get_clock().clock_type,
            )
            imu_node.read_and_publish()
        assert imu_node._calib_pending is False
        assert imu_node._calibrated is True
        assert imu_node.bias_gz == pytest.approx(0.02)

        # Sustained OSError streak (>=3) emits IMU_I2C_ERROR fault, then recovery emits ok=True
        def _err_read(*a, **kw):
            raise OSError("I2C NACK")

        imu_node._read_raw_16 = _err_read
        for _ in range(3):
            imu_node.last_time = rclpy.time.Time(
                nanoseconds=imu_node.get_clock().now().nanoseconds - 20_000_000,
                clock_type=imu_node.get_clock().clock_type,
            )
            imu_node.read_and_publish()
        assert any(f["sensor"] == "imu" and f["fault"] == "IMU_I2C_ERROR" and f["ok"] is False for f in faults)
    finally:
        imu_node.destroy_node()

    monkeypatch.setattr(lidar_mod.AMRLidarNode, "_lidar_worker_thread", lambda self: None)
    lidar_node = lidar_mod.AMRLidarNode()
    try:
        l_faults = []
        lidar_node.fault_pub = SimpleNamespace(publish=lambda m: l_faults.append(json.loads(m.data)))
        lidar_node._publish_fault("LIDAR_DISCONNECTED", False, "port missing", force=True)
        lidar_node._publish_fault(None, True, "reconnected", force=True)
        assert l_faults[0]["sensor"] == "lidar" and l_faults[0]["ok"] is False
        assert l_faults[1]["sensor"] == "lidar" and l_faults[1]["ok"] is True

        # Serial read exception inside _serial_parse_loop must emit LIDAR_DISCONNECTED immediately
        l_faults.clear()
        lidar_node.running = True
        lidar_node.ser = SimpleNamespace(read=lambda n: (_ for _ in ()).throw(OSError("USB unplugged")))
        monkeypatch.setattr(lidar_node, "_reopen_serial", lambda: False)
        lidar_node._serial_parse_loop()
        assert any(f["sensor"] == "lidar" and f["fault"] == "LIDAR_DISCONNECTED" and f["ok"] is False for f in l_faults)
    finally:
        lidar_node.destroy_node()


def test_ensure_pi_sensors_ready_requires_imu_data_liveness(monkeypatch):
    """_ensure_pi_sensors_ready fails when /imu/data is missing even if /scan and /odometry/filtered are live."""
    bs = _import_bridge()
    bridge_node = bs.AmrBridgeNode(use_sim_time=False)
    try:
        monkeypatch.setattr(bs, "node", bridge_node)
        monkeypatch.setattr(bs, "AMR_PI_IP", "127.0.0.1")
        monkeypatch.setattr(bs.time, "sleep", lambda _: None)

        now = time.time()
        bridge_node._last_scan_rx_time = now
        bridge_node._last_odom_rx_time = now
        bridge_node._last_imu_rx_time = 0.0
        bridge_node.sensor_faults = {"imu": {"sensor": "imu", "fault": "IMU_DISCONNECTED", "ok": False, "message": "I2C error"}}

        ok, err = bs._ensure_pi_sensors_ready(auto_start_pi=False)
        assert ok is False
        assert "/imu/data" in err
        assert "I2C error" in err

        # When /imu/data arrives, readiness passes
        bridge_node._last_imu_rx_time = time.time()
        ok2, err2 = bs._ensure_pi_sensors_ready(auto_start_pi=False)
        assert ok2 is True and err2 is None
    finally:
        bridge_node._tf_listener = None
        bridge_node._tf_buffer = None
        bridge_node.destroy_node()


def test_broadcast_loop_dead_teleop_owner_zeroes_even_with_other_clients(monkeypatch):
    """If teleop-owning WS client fails during broadcast while another client stays live, zero cmd_vel immediately."""
    bs = _import_bridge()
    bridge_node = bs.AmrBridgeNode(use_sim_time=False)
    try:
        published_vel = []
        monkeypatch.setattr(
            bridge_node,
            "publish_cmd_vel",
            lambda l, a: published_vel.append((float(l), float(a))) or True,
        )
        monkeypatch.setattr(bs, "node", bridge_node)
        monkeypatch.setattr(bridge_node, "telemetry_snapshot", lambda: {"ok": True})
        bs._SHUTDOWN_FLAG.clear()
        bs.active_ws.clear()

        class _DeadOwnerWS:
            async def send_text(self, payload):
                raise RuntimeError("broken pipe")

        class _LiveViewerWS:
            def __init__(self):
                self.msgs = []

            async def send_text(self, payload):
                self.msgs.append(payload)
                bs._SHUTDOWN_FLAG.set()

        dead_ws = _DeadOwnerWS()
        live_ws = _LiveViewerWS()
        bs.active_ws.extend([dead_ws, live_ws])
        bridge_node._teleop_ws_owner = dead_ws
        bridge_node._bridge_teleop_nonzero = True
        bridge_node._last_bridge_teleop_nonzero_ts = time.monotonic()

        asyncio.run(bs._broadcast_loop())
        assert dead_ws not in bs.active_ws
        assert live_ws in bs.active_ws
        assert bridge_node._teleop_ws_owner is None
        assert bridge_node._bridge_teleop_nonzero is False
        assert (0.0, 0.0) in published_vel
    finally:
        bs._SHUTDOWN_FLAG.clear()
        bs.active_ws.clear()
        bridge_node._tf_listener = None
        bridge_node._tf_buffer = None
        bridge_node.destroy_node()
