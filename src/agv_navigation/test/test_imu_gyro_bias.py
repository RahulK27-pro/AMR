"""Unit tests for Online Stationary Gyro Bias Tracking in amr_imu_node.py."""

import math
import os
import sys

import pytest

PKG_SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
WS_ROOT = os.path.abspath(os.path.join(PKG_SRC, "..", ".."))
SCRIPTS_DIR = os.path.join(WS_ROOT, "src", "agv_description", "scripts")

for _p in (PKG_SRC, SCRIPTS_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import rclpy
from nav_msgs.msg import Odometry
from rclpy.time import Time

import amr_imu_node as imu_mod


@pytest.fixture(scope="module", autouse=True)
def _ros_context():
    inited_here = False
    if not rclpy.ok():
        rclpy.init()
        inited_here = True
    yield
    if inited_here and rclpy.ok():
        rclpy.shutdown()


class _FakeClock:
    def __init__(self, t_sec: float = 100.0):
        self.t_sec = t_sec

    def advance(self, dt_sec: float):
        self.t_sec += dt_sec

    def now(self) -> Time:
        return Time(nanoseconds=int(round(self.t_sec * 1e9)))


class _CapturePub:
    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


def _make_odom(vx: float = 0.0, wz: float = 0.0) -> Odometry:
    msg = Odometry()
    msg.twist.twist.linear.x = float(vx)
    msg.twist.twist.angular.z = float(wz)
    return msg


def _make_node_with_fake_clock(start_sec: float = 100.0):
    node = imu_mod.AMRIMUNode()
    clock = _FakeClock(start_sec)
    node.get_clock = lambda: clock
    node.last_time = clock.now()
    node.mock_mode = False

    imu_cap = _CapturePub()
    pose_cap = _CapturePub()
    accel_cap = _CapturePub()
    node.imu_pub = imu_cap
    node.pose_pub = pose_cap
    node.accel_pub = accel_cap

    # Default raw accel to stationary upright, raw gyro controllable by test
    node._read_raw_16 = lambda reg, count=3: [0, 0, int(imu_mod.ACCEL_SCALE_2G)]
    return node, clock, imu_cap


def test_parameters_and_subscription_defaults():
    """Verify required ROS 2 parameters and /odom subscription are initialized."""
    node = imu_mod.AMRIMUNode()
    try:
        assert node.odom_topic == "/odom"
        assert node.enable_online_bias_tracking is True
        assert node.stationary_vel_thresh == pytest.approx(0.005)
        assert node.stationary_dwell_sec == pytest.approx(1.5)
        assert node.bias_ema_alpha == pytest.approx(0.005)
        assert node.max_bias_update_delta == pytest.approx(0.03)
        assert node.odom_stale_sec == pytest.approx(0.5)
        assert node.odom_sub.topic_name == "/odom"
    finally:
        node.destroy_node()


def test_stationary_dwell_updates_bias_ema_and_zeros_published_angular_velocity():
    """Stationary /odom > 1.5s with thermal drift <= 0.03 rad/s tracks bias via EMA and zeroes /imu/data wz."""
    node, clock, imu_cap = _make_node_with_fake_clock(100.0)
    try:
        # Simulate thermal drift above gyro_deadband (0.005) but within max_bias_update_delta (0.03)
        drift_gx, drift_gy, drift_gz = 0.008, -0.010, 0.015
        node._read_raw_gyro = lambda: (drift_gx, drift_gy, drift_gz)

        # Before dwell completes, published wz reflects uncorrected drift (-0.015 due to invert_gyro_z=True)
        node.odom_callback(_make_odom(0.0, 0.0))
        clock.advance(0.02)
        node.read_and_publish()
        assert node.bias_gz == pytest.approx(0.0)
        assert imu_cap.messages[-1].angular_velocity.z == pytest.approx(-drift_gz)

        # Keep publishing stationary odom and reading IMU for > 1.5 s (dwell) + convergence steps
        # At 50 Hz (dt=0.02s), after 1.5s dwell finishes, ~600 steps (12s) with alpha=0.005 brings
        # residual |drift_gz - bias_gz| = 0.015 * (0.995)^600 ~= 0.00074 < 0.005 deadband.
        for _ in range(700):
            clock.advance(0.02)
            node.odom_callback(_make_odom(0.001, -0.001))
            node.read_and_publish()

        assert node.bias_gx == pytest.approx(drift_gx, abs=1e-3)
        assert node.bias_gy == pytest.approx(drift_gy, abs=1e-3)
        assert node.bias_gz == pytest.approx(drift_gz, abs=1e-3)
        assert imu_cap.messages[-1].angular_velocity.z == pytest.approx(0.0)
        assert imu_cap.messages[-1].angular_velocity.x == pytest.approx(0.0)
        assert imu_cap.messages[-1].angular_velocity.y == pytest.approx(0.0)
    finally:
        node.destroy_node()


def test_no_update_when_odom_missing_nonfinite_or_stale():
    """No bias update when /odom has never arrived, has non-finite values, or is stale (> 0.5s)."""
    node, clock, _ = _make_node_with_fake_clock(200.0)
    try:
        # 1. Missing /odom
        assert node._update_online_gyro_bias(0.01, 0.01, 0.01, clock.t_sec) is False
        assert node.bias_gz == 0.0

        # 2. Non-finite /odom values are ignored
        node.odom_callback(_make_odom(float("nan"), 0.0))
        assert node._last_odom_time is None
        node.odom_callback(_make_odom(0.0, float("inf")))
        assert node._last_odom_time is None

        # 3. Valid /odom starts dwell, then becomes stale (> 0.5 s)
        node.odom_callback(_make_odom(0.0, 0.0))
        assert node._update_online_gyro_bias(0.01, 0.01, 0.01, clock.t_sec) is False
        assert node._stationary_since == pytest.approx(clock.t_sec)

        # Advance 0.51s without new odom -> stale
        clock.advance(0.51)
        assert node._update_online_gyro_bias(0.01, 0.01, 0.01, clock.t_sec) is False
        assert node.bias_gx == 0.0
        assert node.bias_gy == 0.0
        assert node.bias_gz == 0.0

        # Verify disabled flag prevents updates even with fresh stationary odom
        node.enable_online_bias_tracking = False
        node.odom_callback(_make_odom(0.0, 0.0))
        assert node._update_online_gyro_bias(0.01, 0.01, 0.01, clock.t_sec) is False
        clock.advance(2.0)
        node.odom_callback(_make_odom(0.0, 0.0))
        assert node._update_online_gyro_bias(0.01, 0.01, 0.01, clock.t_sec) is False
        assert node.bias_gz == 0.0
    finally:
        node.destroy_node()


def test_no_update_when_moving_or_dwell_insufficient():
    """No update when |vx| >= 0.005 or |wz| >= 0.005, or when stationary dwell < 1.5s."""
    node, clock, _ = _make_node_with_fake_clock(300.0)
    try:
        # Stationary for < 1.5 s (1.49 s) -> no update
        node.odom_callback(_make_odom(0.0, 0.0))
        assert node._update_online_gyro_bias(0.01, 0.01, 0.01, clock.t_sec) is False
        assert node._stationary_since == pytest.approx(300.0)

        for _ in range(3):
            clock.advance(0.4)
            node.odom_callback(_make_odom(0.0, 0.0))
            assert node._update_online_gyro_bias(0.01, 0.01, 0.01, clock.t_sec) is False

        # At t = 301.49 s (dwell = 1.49 s < 1.5 s) -> still False
        clock.advance(0.29)
        node.odom_callback(_make_odom(0.0, 0.0))
        assert node._update_online_gyro_bias(0.01, 0.01, 0.01, clock.t_sec) is False
        assert node.bias_gz == 0.0

        # Moving linearly at threshold |vx| == 0.005 -> resets dwell and returns False
        clock.advance(0.1)
        node.odom_callback(_make_odom(0.005, 0.0))
        assert node._update_online_gyro_bias(0.01, 0.01, 0.01, clock.t_sec) is False
        assert node._stationary_since is None
        assert node.bias_gz == 0.0

        # Re-establish stationary dwell, then test angular motion |wz| == 0.005
        node.odom_callback(_make_odom(0.0, 0.0))
        assert node._update_online_gyro_bias(0.01, 0.01, 0.01, clock.t_sec) is False
        assert node._stationary_since is not None
        clock.advance(0.2)
        node.odom_callback(_make_odom(0.0, -0.005))
        assert node._update_online_gyro_bias(0.01, 0.01, 0.01, clock.t_sec) is False
        assert node._stationary_since is None
        assert node.bias_gz == 0.0
    finally:
        node.destroy_node()


def test_hand_pickup_protection_rejects_large_gyro_delta_and_resets_dwell():
    """Raw gyro differing by >= 0.03 rad/s from current bias does not update bias and resets dwell."""
    node, clock, _ = _make_node_with_fake_clock(400.0)
    try:
        # Complete initial 1.5s stationary dwell
        node.odom_callback(_make_odom(0.0, 0.0))
        assert node._update_online_gyro_bias(0.01, 0.0, 0.0, clock.t_sec) is False
        for _ in range(4):
            clock.advance(0.4)
            node.odom_callback(_make_odom(0.0, 0.0))

        # Now dwell is 1.6s >= 1.5s, but robot is picked up / rotated by >= 0.03 rad/s
        assert node._update_online_gyro_bias(0.0, 0.0, 0.03, clock.t_sec) is False
        assert node.bias_gx == 0.0
        assert node.bias_gy == 0.0
        assert node.bias_gz == 0.0
        # Dwell timer was reset to current timestamp
        assert node._stationary_since == pytest.approx(clock.t_sec)

        # Immediately returning to small drift (0.01) must wait a fresh 1.5s dwell
        clock.advance(0.4)
        node.odom_callback(_make_odom(0.0, 0.0))
        assert node._update_online_gyro_bias(0.01, 0.01, 0.01, clock.t_sec) is False
        assert node.bias_gz == 0.0

        # Also check negative spike on X or Y axis
        for _ in range(4):
            clock.advance(0.4)
            node.odom_callback(_make_odom(0.0, 0.0))
        assert node._update_online_gyro_bias(-0.031, 0.0, 0.0, clock.t_sec) is False
        assert node._stationary_since == pytest.approx(clock.t_sec)
        assert node.bias_gx == 0.0

        # After a full fresh 1.5s quiet dwell, EMA update succeeds
        for _ in range(4):
            clock.advance(0.4)
            node.odom_callback(_make_odom(0.0, 0.0))
        assert node._update_online_gyro_bias(0.01, 0.01, 0.01, clock.t_sec) is True
        assert node.bias_gx == pytest.approx(0.005 * 0.01)
        assert node.bias_gy == pytest.approx(0.005 * 0.01)
        assert node.bias_gz == pytest.approx(0.005 * 0.01)
    finally:
        node.destroy_node()
