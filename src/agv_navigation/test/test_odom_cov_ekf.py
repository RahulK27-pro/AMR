"""Unit tests for dynamic /odom yaw-rate covariance scaling and ekf_hardware.yaml tuning."""

import math
import os
import sys
from types import SimpleNamespace

import pytest
import yaml

PKG_SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
WS_ROOT = os.path.abspath(os.path.join(PKG_SRC, "..", ".."))
HW_DRIVE_DIR = os.path.join(WS_ROOT, "src", "agv_description", "scripts")
EKF_HW_YAML = os.path.join(WS_ROOT, "src", "agv_description", "config", "ekf_hardware.yaml")

for _p in (PKG_SRC, HW_DRIVE_DIR):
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


class _FakeClock:
    """Deterministic ROS clock for repeatable update_odometry() stepping."""

    def __init__(self, start_sec: float, clock_type):
        self._ns = int(start_sec * 1e9)
        self.clock_type = clock_type

    def now(self):
        return rclpy.time.Time(nanoseconds=self._ns, clock_type=self.clock_type)

    def advance(self, dt_sec: float):
        self._ns += int(round(dt_sec * 1e9))


def _make_drive_node(monkeypatch):
    import amr_hardware_drive_node as hdn

    node = hdn.AMRHardwareDriveNode()
    fake_clock = _FakeClock(1000.0, node.get_clock().clock_type)
    monkeypatch.setattr(node, "get_clock", lambda: fake_clock)
    node.last_odom_time = fake_clock.now()
    node.last_cmd_time = fake_clock.now()
    node.invert_odom_yaw = False

    odom_msgs = []
    node.odom_pub = SimpleNamespace(publish=lambda msg: odom_msgs.append(msg))
    return node, fake_clock, odom_msgs


def _step_for_target_wz(node, fake_clock, odom_msgs, target_wz: float, half_tick_diff: int = 20):
    """Apply symmetric wheel tick deltas and advance clock so update_odometry() computes target_wz."""
    if abs(target_wz) < 1e-12:
        fake_clock.advance(0.02)
    else:
        sign = 1 if target_wz > 0 else -1
        delta_l = -sign * half_tick_diff
        delta_r = sign * half_tick_diff
        delta_theta = ((delta_r - delta_l) * node.meters_per_tick) / node.L
        dt = delta_theta / target_wz
        assert 0.0 < dt < 0.25
        with node._enc_lock:
            node.left_ticks += delta_l
            node.right_ticks += delta_r
        fake_clock.advance(dt)

    node.update_odometry()
    return odom_msgs[-1]


def test_odom_vyaw_covariance_scales_quadratically_and_caps(monkeypatch):
    """Verify odom.twist.covariance[35] scales as base + turn_gain * wz^2 and caps at max."""
    node, fake_clock, odom_msgs = _make_drive_node(monkeypatch)
    try:
        assert math.isclose(node.odom_vyaw_cov_base, 0.06, abs_tol=1e-9)
        assert math.isclose(node.odom_vyaw_cov_turn_gain, 1.5, abs_tol=1e-9)
        assert math.isclose(node.odom_vyaw_cov_max, 2.0, abs_tol=1e-9)

        # At rest (wz == 0): covariance[35] == 0.06
        odom_rest = _step_for_target_wz(node, fake_clock, odom_msgs, 0.0)
        assert math.isclose(odom_rest.twist.twist.angular.z, 0.0, abs_tol=1e-9)
        assert math.isclose(odom_rest.twist.covariance[35], 0.06, abs_tol=1e-9)

        # Moderate turn (wz == 0.4 rad/s): 0.06 + 1.5 * 0.16 == 0.30
        odom_04 = _step_for_target_wz(node, fake_clock, odom_msgs, 0.4, half_tick_diff=20)
        assert math.isclose(odom_04.twist.twist.angular.z, 0.4, rel_tol=1e-5)
        assert math.isclose(odom_04.twist.covariance[35], 0.30, abs_tol=1e-5)

        # Faster turn (wz == 0.8 rad/s): 0.06 + 1.5 * 0.64 == 1.02
        odom_08 = _step_for_target_wz(node, fake_clock, odom_msgs, 0.8, half_tick_diff=40)
        assert math.isclose(odom_08.twist.twist.angular.z, 0.8, rel_tol=1e-5)
        assert math.isclose(odom_08.twist.covariance[35], 1.02, abs_tol=1e-5)

        # Negative turn rate scales symmetrically (wz == -0.8 rad/s -> 1.02)
        odom_neg08 = _step_for_target_wz(node, fake_clock, odom_msgs, -0.8, half_tick_diff=40)
        assert math.isclose(odom_neg08.twist.twist.angular.z, -0.8, rel_tol=1e-5)
        assert math.isclose(odom_neg08.twist.covariance[35], 1.02, abs_tol=1e-5)

        # Large scrub rate (wz == 1.5 rad/s): 0.06 + 1.5 * 2.25 == 3.435 -> capped at 2.0
        odom_15 = _step_for_target_wz(node, fake_clock, odom_msgs, 1.5, half_tick_diff=60)
        assert math.isclose(odom_15.twist.twist.angular.z, 1.5, rel_tol=1e-5)
        assert math.isclose(odom_15.twist.covariance[35], 2.0, abs_tol=1e-9)

        # Other diagonal covariance entries remain unchanged
        for msg in (odom_rest, odom_04, odom_08, odom_15):
            cov = list(msg.twist.covariance)
            assert len(cov) == 36
            assert math.isclose(cov[0], 0.001, abs_tol=1e-12)
            assert math.isclose(cov[7], 0.001, abs_tol=1e-12)
            assert math.isclose(cov[14], 1e6, abs_tol=1e-6)
            assert math.isclose(cov[21], 1e6, abs_tol=1e-6)
            assert math.isclose(cov[28], 1e6, abs_tol=1e-6)
    finally:
        node.destroy_node()


def test_ekf_hardware_yaml_valid_and_tuned():
    """Verify ekf_hardware.yaml parses cleanly and has nodelay flags + 15x15 process noise matrix."""
    assert os.path.isfile(EKF_HW_YAML)
    with open(EKF_HW_YAML, "r") as f:
        cfg = yaml.safe_load(f)

    params = cfg["ekf_filter_node"]["ros__parameters"]
    assert math.isclose(float(params["frequency"]), 50.0, abs_tol=1e-9)
    assert params["two_d_mode"] is True
    assert params["publish_tf"] is True
    assert params["odom0"] == "/odom"
    assert params["odom0_nodelay"] is True
    assert params["imu0"] == "/imu/data"
    assert params["imu0_nodelay"] is True

    expected_odom0_cfg = [
        False, False, False,
        False, False, False,
        True,  False, False,
        False, False, True,
        False, False, False,
    ]
    expected_imu0_cfg = [
        False, False, False,
        False, False, False,
        False, False, False,
        False, False, True,
        False, False, False,
    ]
    assert params["odom0_config"] == expected_odom0_cfg
    assert params["imu0_config"] == expected_imu0_cfg

    q = params["process_noise_covariance"]
    assert isinstance(q, list)
    assert len(q) == 225
    assert all(isinstance(v, float) for v in q)

    for r in range(15):
        for c in range(15):
            val = q[r * 15 + c]
            if r == c:
                assert val > 0.0
            else:
                assert val == 0.0

    diag = [q[i * 15 + i] for i in range(15)]
    # x (0), y (1), yaw (5) small 2D pose process noise ~0.02-0.05
    for idx in (0, 1, 5):
        assert 0.02 <= diag[idx] <= 0.05
    # vx (6) == 0.025, vyaw (11) == 0.02
    assert math.isclose(diag[6], 0.025, abs_tol=1e-9)
    assert math.isclose(diag[11], 0.02, abs_tol=1e-9)
    # Unused 3D axes: z (2), roll (3), pitch (4), vz (8), vroll (9), vpitch (10), ax (12), ay (13), az (14)
    for idx in (2, 3, 4, 8, 9, 10, 12, 13, 14):
        assert diag[idx] >= 100.0
