"""Unit tests for dynamic /cmd_vel timeout switching and 50 Hz per-wheel motor-stall / encoder-disconnect watchdogs."""

import json
import math
import os
import re
import sys
from types import SimpleNamespace

import pytest

PKG_SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
WS_ROOT = os.path.abspath(os.path.join(PKG_SRC, "..", ".."))
HW_DRIVE_DIR = os.path.join(WS_ROOT, "src", "agv_description", "scripts")
HW_BRINGUP_LAUNCH = os.path.join(WS_ROOT, "src", "agv_description", "launch", "hardware_bringup.launch.py")

for _p in (PKG_SRC, HW_DRIVE_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, String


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


class _FakeClock:
    """Deterministic ROS clock for repeatable 50 Hz watchdog & stall stepping."""

    def __init__(self, start_sec: float, clock_type):
        self._ns = int(start_sec * 1e9)
        self.clock_type = clock_type

    def now(self):
        return rclpy.time.Time(nanoseconds=self._ns, clock_type=self.clock_type)

    def advance(self, dt_sec: float):
        self._ns += int(round(dt_sec * 1e9))


def _make_node_with_fake_clock(monkeypatch, start_sec: float = 1000.0):
    hdn = _load_hw_drive_module()
    node = hdn.AMRHardwareDriveNode()
    fake_clock = _FakeClock(start_sec, node.get_clock().clock_type)
    monkeypatch.setattr(node, "get_clock", lambda: fake_clock)
    node.last_odom_time = fake_clock.now()
    node.last_cmd_time = fake_clock.now()

    fault_msgs = []
    tel_msgs = []
    node.motor_fault_pub = SimpleNamespace(publish=lambda m: fault_msgs.append(json.loads(m.data)))
    node.motor_telemetry_pub = SimpleNamespace(publish=lambda m: tel_msgs.append(json.loads(m.data)))
    return node, fake_clock, fault_msgs, tel_msgs


def _send_cmd(node, vx: float, wz: float = 0.0):
    msg = Twist()
    msg.linear.x = float(vx)
    msg.angular.z = float(wz)
    node.cmd_vel_callback(msg)


def _send_state(node, state_str: str):
    msg = String()
    msg.data = state_str
    node.agv_state_callback(msg)


def _send_estop(node, active: bool):
    msg = Bool()
    msg.data = bool(active)
    node.estop_callback(msg)


def test_hardware_bringup_launch_declares_safety_watchdog_params():
    """Verify hardware_bringup.launch.py configures nav_cmd_vel_timeout, stall_duty_threshold, and stall_timeout."""
    with open(HW_BRINGUP_LAUNCH, "r") as f:
        src = f.read()

    assert re.search(r"'cmd_vel_timeout'\s*:\s*0\.5\b", src)
    assert re.search(r"'nav_cmd_vel_timeout'\s*:\s*0\.45\b", src)
    assert re.search(r"'stall_duty_threshold'\s*:\s*20\.0\b", src)
    assert re.search(r"'stall_timeout'\s*:\s*0\.6\b", src)


def test_dynamic_cmd_vel_timeout_switching_on_agv_state(monkeypatch):
    """Verify /agv_state switches watchdog between <=0.5s (teleop/idle) and 0.45s (active nav) and stays tight on fault."""
    node, clock, _, _ = _make_node_with_fake_clock(monkeypatch)
    try:
        assert node.cmd_timeout <= 0.5
        assert math.isclose(node.cmd_timeout, 0.5, abs_tol=1e-9)
        assert math.isclose(node.nav_cmd_vel_timeout, 0.45, abs_tol=1e-9)
        assert node._nav_active is False

        # 1. Idle / manual teleop: 0.40 s silence must NOT time out (< 0.5 s)
        _send_cmd(node, 0.15, 0.0)
        for _ in range(6):
            clock.advance(0.02)
            node.update_odometry()
        assert node.active_duty_l > 0.0 and node.active_duty_r > 0.0

        clock.advance(0.28)  # total silence = 0.40 s
        node.update_odometry()
        assert node._watchdog_stopped is False
        assert node.active_duty_l > 0.0

        # 0.52 s silence in idle/teleop DOES time out (> 0.5 s)
        clock.advance(0.12)  # total silence = 0.52 s
        node.update_odometry()
        assert node._watchdog_stopped is True
        assert node.active_duty_l == 0.0 and node.active_duty_r == 0.0

        # 2. Active nav states tighten timeout to 0.45 s
        for nav_state in ("PLANNING", "navigating", "YIELDING", "DETOURING", "RE_ROUTING", "RECOVERY", "RECOVERING"):
            _send_state(node, nav_state)
            assert node._nav_active is True

        _send_state(node, "NAVIGATING")
        _send_cmd(node, 0.15, 0.0)
        clock.advance(0.30)
        node.update_odometry()
        assert node._watchdog_stopped is False
        assert node.active_duty_l > 0.0

        clock.advance(0.18)  # total silence = 0.48 s (> 0.45 s)
        node.update_odometry()
        assert node._watchdog_stopped is True
        assert node.active_duty_l == 0.0 and node.active_duty_r == 0.0

        # 3. Fault state mid-nav keeps tighter 0.45 s timeout until explicit IDLE/finish state
        _send_state(node, "NAVIGATING")
        _send_state(node, "OBSTACLE_BLOCKED")
        assert node._nav_active is True
        _send_cmd(node, 0.15, 0.0)
        clock.advance(0.48)
        node.update_odometry()
        assert node._watchdog_stopped is True

        # 4. Finished/idle states restore 0.5 s teleop timeout
        for idle_state in ("ARRIVED", "CANCELLED", "PREEMPTED", "IDLE"):
            _send_state(node, "NAVIGATING")
            assert node._nav_active is True
            _send_state(node, idle_state)
            assert node._nav_active is False

        _send_cmd(node, 0.15, 0.0)
        clock.advance(0.47)  # > 0.45 s, < 0.5 s
        node.update_odometry()
        assert node._watchdog_stopped is False
        assert node.active_duty_l > 0.0
        clock.advance(0.05)  # total 0.52 s > 0.5 s
        node.update_odometry()
        assert node._watchdog_stopped is True
    finally:
        node.destroy_node()


def test_mock_mode_stall_detection_disabled_by_default(monkeypatch):
    """Verify enable_stall_detection_in_mock defaults False so mock-mode PI tests without ticks do not trip."""
    node, clock, fault_msgs, _ = _make_node_with_fake_clock(monkeypatch)
    try:
        assert node.mock_mode is True
        assert node.enable_stall_detection_in_mock is False

        _send_cmd(node, 0.25, 0.0)
        for _ in range(45):  # 0.90 s with delta == 0 and duty > 20%
            clock.advance(0.02)
            node.last_cmd_time = clock.now()
            node.update_odometry()

        assert node.motor_stall_latched is False
        assert fault_msgs == []
    finally:
        node.destroy_node()


@pytest.mark.parametrize(
    "fault_state",
    ("YIELDING", "ESTOP", "OBSTACLE_BLOCKED", "WHEEL_SLIP", "MAP_MISMATCH", "MOTOR_STALL"),
)
def test_agv_state_fault_halt_states_call_stop_motors_and_lockout(monkeypatch, fault_state):
    """Verify all fault/halt /agv_state transitions stop motors immediately and hard faults enforce lockout."""
    node, clock, _, _ = _make_node_with_fake_clock(monkeypatch)
    try:
        node.use_ml_feedforward = False
        node._load_ff_model()

        _send_state(node, "NAVIGATING")
        _send_cmd(node, 0.15, 0.0)
        for _ in range(6):
            clock.advance(0.02)
            node.last_cmd_time = clock.now()
            node.update_odometry()
        assert node.active_duty_l > 0.0 and node.active_duty_r > 0.0

        stop_calls = []
        orig_stop = node.stop_motors

        def _spy_stop():
            stop_calls.append(1)
            return orig_stop()

        monkeypatch.setattr(node, "stop_motors", _spy_stop)

        _send_state(node, fault_state)
        assert len(stop_calls) >= 1
        assert node.active_duty_l == 0.0 and node.active_duty_r == 0.0
        assert node.target_vx == 0.0 and node.target_wz == 0.0

        # Hard safety faults (ONLY ESTOP and MOTOR_STALL) block manual /cmd_vel while latched;
        # MAP_MISMATCH, OBSTACLE_BLOCKED, and WHEEL_SLIP stop active motion on transition but permit manual repositioning.
        if fault_state in ("ESTOP", "MOTOR_STALL"):
            _send_cmd(node, 0.18, 0.25)
            clock.advance(0.02)
            node.update_odometry()
            assert node.target_vx == 0.0 and node.target_wz == 0.0
            assert node.active_duty_l == 0.0 and node.active_duty_r == 0.0
        elif fault_state in ("MAP_MISMATCH", "OBSTACLE_BLOCKED", "WHEEL_SLIP"):
            _send_cmd(node, 0.15, 0.0)
            for _ in range(6):
                clock.advance(0.02)
                node.last_cmd_time = clock.now()
                node.update_odometry()
            assert node.active_duty_l > 0.0 and node.active_duty_r > 0.0

        # Severe latched faults (MOTOR_STALL) preserve lockout even across subsequent non-estop /agv_state
        if fault_state == "MOTOR_STALL":
            _send_state(node, "IDLE")
            _send_cmd(node, 0.18, 0.0)
            clock.advance(0.02)
            node.update_odometry()
            assert node.target_vx == 0.0 and node.target_wz == 0.0
            assert node.active_duty_l == 0.0 and node.active_duty_r == 0.0

        # /agv_estop False clears fault lockout and allows driving again
        _send_estop(node, False)
        _send_state(node, "IDLE")
        _send_cmd(node, 0.15, 0.0)
        for _ in range(6):
            clock.advance(0.02)
            node.last_cmd_time = clock.now()
            node.update_odometry()
        assert node.active_duty_l > 0.0 and node.active_duty_r > 0.0
    finally:
        node.destroy_node()


def test_motor_fault_publisher_transient_local_qos():
    """Verify /motor_fault uses TRANSIENT_LOCAL depth=1 RELIABLE QoS so late subscribers receive latched faults."""
    from rclpy.qos import QoSDurabilityPolicy, QoSReliabilityPolicy

    hdn = _load_hw_drive_module()
    node = hdn.AMRHardwareDriveNode()
    try:
        qos = node.motor_fault_pub.qos_profile
        assert qos.durability == QoSDurabilityPolicy.TRANSIENT_LOCAL
        assert qos.reliability == QoSReliabilityPolicy.RELIABLE
        assert qos.depth == 1
    finally:
        node.destroy_node()


@pytest.mark.parametrize("stalled_side", ["left", "right"])
def test_per_wheel_stall_detection_latches_fault_and_clears_on_estop_false(monkeypatch, stalled_side):
    """Verify independent left/right stall detection latches fault, stops motors, blocks /cmd_vel, and clears."""
    node, clock, fault_msgs, tel_msgs = _make_node_with_fake_clock(monkeypatch)
    try:
        node.enable_stall_detection_in_mock = True
        node.use_ml_feedforward = False
        node._load_ff_model()

        _send_cmd(node, 0.25, 0.0)
        # Step enough to ramp PWM above 20%
        for _ in range(25):
            clock.advance(0.02)
            node.last_cmd_time = clock.now()
            with node._enc_lock:
                node.left_ticks += 10
                node.right_ticks += 10
            node.update_odometry()

        assert node.active_duty_l > node.stall_duty_threshold
        assert node.active_duty_r > node.stall_duty_threshold
        assert node.motor_stall_latched is False

        # Freeze ONLY the stalled_side encoder while the opposite wheel keeps ticking
        for step in range(29):  # 29 * 0.02 = 0.58 s (< 0.60 s)
            clock.advance(0.02)
            node.last_cmd_time = clock.now()
            with node._enc_lock:
                if stalled_side == "left":
                    node.right_ticks += 10
                else:
                    node.left_ticks += 10
            node.update_odometry()
            assert node.motor_stall_latched is False, f"Tripped early at step {step}"

        # Advance past 0.60 s -> immediate latch + stop_motors + /motor_fault JSON
        for _ in range(2):
            if node.motor_stall_latched:
                break
            clock.advance(0.02)
            node.last_cmd_time = clock.now()
            with node._enc_lock:
                if stalled_side == "left":
                    node.right_ticks += 10
                else:
                    node.left_ticks += 10
            node.update_odometry()

        assert node.motor_stall_latched is True
        assert node.motor_stall_side == stalled_side
        assert node.active_duty_l == 0.0
        assert node.active_duty_r == 0.0
        assert node.target_vx == 0.0
        assert node.target_wz == 0.0

        assert len(fault_msgs) == 1
        fault = fault_msgs[0]
        assert fault["fault"] == "MOTOR_STALL"
        assert fault["side"] == stalled_side
        assert fault["duty_pct"] > node.stall_duty_threshold
        assert fault["delta_ticks"] == 0
        assert fault["stall_sec"] >= node.stall_timeout
        assert fault["timestamp"] > 0.0

        assert len(tel_msgs) >= 1
        assert tel_msgs[-1]["stall_latched"] is True
        assert tel_msgs[-1]["stall_side"] == stalled_side

        # Subsequent /cmd_vel must be rejected while stall is latched
        _send_cmd(node, 0.20, 0.30)
        assert node.target_vx == 0.0 and node.target_wz == 0.0
        clock.advance(0.02)
        node.update_odometry()
        assert node.active_duty_l == 0.0 and node.active_duty_r == 0.0
        assert len(fault_msgs) == 1  # no duplicate fault spam

        # /agv_estop False clears latched stall and unlocks /cmd_vel
        _send_estop(node, False)
        assert node.motor_stall_latched is False
        assert node.motor_stall_side is None
        assert node._stall_elapsed == {"left": 0.0, "right": 0.0}

        _send_cmd(node, 0.15, 0.0)
        for _ in range(6):  # 0.12 s ramps 50 Hz S-curve past 0.005 m/s and triggers telemetry publish
            clock.advance(0.02)
            node.last_cmd_time = clock.now()
            with node._enc_lock:
                node.left_ticks += 10
                node.right_ticks += 10
            node.update_odometry()
        assert node.active_duty_l > 0.0 and node.active_duty_r > 0.0
        assert tel_msgs[-1]["stall_latched"] is False
        assert tel_msgs[-1]["stall_side"] is None
    finally:
        node.destroy_node()


def test_stall_detection_no_false_trip_below_duty_or_when_ticks_resume(monkeypatch):
    """Verify no stall trips when duty <= 20% or when encoder ticks resume before stall_timeout."""
    node, clock, fault_msgs, _ = _make_node_with_fake_clock(monkeypatch)
    try:
        node.enable_stall_detection_in_mock = True
        node.use_ml_feedforward = False
        node._load_ff_model()

        # Case A: Duty <= 20% (e.g. gentle start with max_pwm_cap=19.0, hurdle boost disabled) for 1.0 s with delta == 0 -> NO trip
        node.enable_hurdle_boost = False
        node.max_pwm_cap = 19.0
        _send_cmd(node, 0.10, 0.0)
        for _ in range(50):
            clock.advance(0.02)
            node.last_cmd_time = clock.now()
            node.update_odometry()
            assert node.active_duty_l <= 20.0 and node.active_duty_r <= 20.0

        assert node.motor_stall_latched is False
        assert fault_msgs == []

        # Case B: Duty > 20%, delta == 0 for 0.50 s, then 1 tick resets timer, then 0.50 s again -> NO trip
        node.enable_hurdle_boost = True
        node.max_pwm_cap = 35.0
        _send_cmd(node, 0.25, 0.0)
        for _ in range(25):
            clock.advance(0.02)
            node.last_cmd_time = clock.now()
            with node._enc_lock:
                node.left_ticks += 10
                node.right_ticks += 10
            node.update_odometry()

        assert node.active_duty_l > 20.0

        for _ in range(25):  # 0.50 s with left wheel frozen
            clock.advance(0.02)
            node.last_cmd_time = clock.now()
            with node._enc_lock:
                node.right_ticks += 10
            node.update_odometry()
        assert node._stall_elapsed["left"] > 0.45
        assert node.motor_stall_latched is False

        # One tick on left wheel resets left stall timer
        clock.advance(0.02)
        node.last_cmd_time = clock.now()
        with node._enc_lock:
            node.left_ticks += 1
            node.right_ticks += 10
        node.update_odometry()
        assert node._stall_elapsed["left"] == 0.0

        for _ in range(25):  # another 0.50 s frozen -> still < 0.60 s
            clock.advance(0.02)
            node.last_cmd_time = clock.now()
            with node._enc_lock:
                node.right_ticks += 10
            node.update_odometry()

        assert node.motor_stall_latched is False
        assert fault_msgs == []
    finally:
        node.destroy_node()


@pytest.mark.parametrize(
    "fault_state",
    ("YIELDING", "ESTOP", "OBSTACLE_BLOCKED", "WHEEL_SLIP", "MAP_MISMATCH", "MOTOR_STALL"),
)
def test_agv_state_fault_halt_states_call_stop_motors_and_lockout(monkeypatch, fault_state):
    """Verify all fault/halt /agv_state transitions stop motors immediately and hard faults enforce lockout."""
    node, clock, _, _ = _make_node_with_fake_clock(monkeypatch)
    try:
        node.use_ml_feedforward = False
        node._load_ff_model()

        _send_state(node, "NAVIGATING")
        _send_cmd(node, 0.15, 0.0)
        for _ in range(6):
            clock.advance(0.02)
            node.last_cmd_time = clock.now()
            node.update_odometry()
        assert node.active_duty_l > 0.0 and node.active_duty_r > 0.0

        stop_calls = []
        orig_stop = node.stop_motors

        def _spy_stop():
            stop_calls.append(1)
            return orig_stop()

        monkeypatch.setattr(node, "stop_motors", _spy_stop)

        _send_state(node, fault_state)
        assert len(stop_calls) >= 1
        assert node.active_duty_l == 0.0 and node.active_duty_r == 0.0
        assert node.target_vx == 0.0 and node.target_wz == 0.0

        # Hard safety faults (ONLY ESTOP and MOTOR_STALL) block manual /cmd_vel while latched;
        # MAP_MISMATCH, OBSTACLE_BLOCKED, and WHEEL_SLIP stop active motion on transition but permit manual repositioning.
        if fault_state in ("ESTOP", "MOTOR_STALL"):
            _send_cmd(node, 0.18, 0.25)
            clock.advance(0.02)
            node.update_odometry()
            assert node.target_vx == 0.0 and node.target_wz == 0.0
            assert node.active_duty_l == 0.0 and node.active_duty_r == 0.0
        elif fault_state in ("MAP_MISMATCH", "OBSTACLE_BLOCKED", "WHEEL_SLIP"):
            _send_cmd(node, 0.15, 0.0)
            for _ in range(6):
                clock.advance(0.02)
                node.last_cmd_time = clock.now()
                node.update_odometry()
            assert node.active_duty_l > 0.0 and node.active_duty_r > 0.0

        # Severe latched faults (MOTOR_STALL) preserve lockout even across subsequent non-estop /agv_state
        if fault_state == "MOTOR_STALL":
            _send_state(node, "IDLE")
            _send_cmd(node, 0.18, 0.0)
            clock.advance(0.02)
            node.update_odometry()
            assert node.target_vx == 0.0 and node.target_wz == 0.0
            assert node.active_duty_l == 0.0 and node.active_duty_r == 0.0

        # /agv_estop False clears fault lockout and allows driving again
        _send_estop(node, False)
        _send_state(node, "IDLE")
        _send_cmd(node, 0.15, 0.0)
        for _ in range(6):
            clock.advance(0.02)
            node.last_cmd_time = clock.now()
            node.update_odometry()
        assert node.active_duty_l > 0.0 and node.active_duty_r > 0.0
    finally:
        node.destroy_node()


def test_motor_fault_publisher_transient_local_qos():
    """Verify /motor_fault uses TRANSIENT_LOCAL depth=1 RELIABLE QoS so late subscribers receive latched faults."""
    from rclpy.qos import QoSDurabilityPolicy, QoSReliabilityPolicy

    hdn = _load_hw_drive_module()
    node = hdn.AMRHardwareDriveNode()
    try:
        qos = node.motor_fault_pub.qos_profile
        assert qos.durability == QoSDurabilityPolicy.TRANSIENT_LOCAL
        assert qos.reliability == QoSReliabilityPolicy.RELIABLE
        assert qos.depth == 1
    finally:
        node.destroy_node()
