"""Unit tests for per-ray motion de-skewing in AMRLidarNode."""

import math
import os
import struct
import sys

import pytest

PKG_SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
WS_ROOT = os.path.abspath(os.path.join(PKG_SRC, "..", ".."))
LIDAR_DIR = os.path.join(WS_ROOT, "src", "agv_description", "scripts")

for _p in (PKG_SRC, LIDAR_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import rclpy
from nav_msgs.msg import Odometry

import amr_lidar_node as aln


@pytest.fixture(scope="module", autouse=True)
def _ros_context():
    inited_here = False
    if not rclpy.ok():
        rclpy.init()
        inited_here = True
    yield
    if inited_here and rclpy.ok():
        rclpy.shutdown()


@pytest.fixture
def lidar_node(monkeypatch):
    """Instantiate AMRLidarNode with worker thread disabled for deterministic unit tests."""
    monkeypatch.setattr(aln.AMRLidarNode, "_lidar_worker_thread", lambda self: None)
    node = aln.AMRLidarNode()
    try:
        yield node
    finally:
        node.destroy_node()


def _make_odom_msg(wz: float) -> Odometry:
    msg = Odometry()
    msg.twist.twist.angular.z = wz
    return msg


def test_deskew_parameters_and_odom_callback(lidar_node):
    """Verify default parameters, finite check, and max_deskew_wz clamping in _odom_callback."""
    assert lidar_node.odom_topic == "/odometry/filtered"
    assert lidar_node.enable_motion_deskew is True
    assert lidar_node.deskew_odom_timeout == pytest.approx(0.5)
    assert lidar_node.max_deskew_wz == pytest.approx(2.5)
    assert lidar_node.odom_sub.topic_name == "/odometry/filtered"

    lidar_node._odom_callback(_make_odom_msg(1.25))
    assert lidar_node._ekf_wz == pytest.approx(1.25)
    assert lidar_node._last_ekf_mono is not None
    saved_mono = lidar_node._last_ekf_mono

    # Non-finite values must be ignored without overwriting prior valid state
    lidar_node._odom_callback(_make_odom_msg(float("nan")))
    lidar_node._odom_callback(_make_odom_msg(float("inf")))
    assert lidar_node._ekf_wz == pytest.approx(1.25)
    assert lidar_node._last_ekf_mono == saved_mono

    # Clamping to [-max_deskew_wz, +max_deskew_wz]
    lidar_node._odom_callback(_make_odom_msg(5.0))
    assert lidar_node._ekf_wz == pytest.approx(2.5)
    lidar_node._odom_callback(_make_odom_msg(-4.2))
    assert lidar_node._ekf_wz == pytest.approx(-2.5)


def test_bin_deskewed_samples_midpoint_shifts(lidar_node):
    """Verify exact midpoint rotational de-skewing with ekf_wz = +1.0 rad/s over 0.10 s."""
    lidar_node._ekf_wz = 1.0
    lidar_node._last_ekf_mono = 10.1

    t_start = 10.0
    t_end = 10.1
    t_mid = 10.05
    shift_deg = math.degrees(1.0 * 0.05)  # ~2.864789 deg
    assert shift_deg == pytest.approx(2.865, abs=1e-3)

    samples = [
        # t = 10.0 -> dt = -0.05 s -> shifts by -2.865 deg: 90.0 -> 87.135 -> bin 87
        (90.0, 2.0, t_start),
        # t = 10.0 -> wrap-around across 0/360: 1.0 - 2.865 = 358.135 -> bin 358
        (1.0, 2.1, t_start),
        # t = 10.1 -> dt = +0.05 s -> shifts by +2.865 deg: 180.0 -> 182.865 -> bin 182
        (180.0, 3.0, t_end),
        # t = 10.05 -> dt = 0.0 s -> zero shift: 270.0 -> bin 270
        (270.0, 4.0, t_mid),
        # Closer ray landing in bin 270 should win min-distance update
        (270.2, 3.5, t_mid),
    ]

    ranges = lidar_node._bin_deskewed_samples(samples, t_start, t_end, now_mono=10.1)
    assert len(ranges) == 360

    expected_bin_start = int(((90.0 - shift_deg) % 360.0))
    expected_bin_wrap = int(((1.0 - shift_deg) % 360.0))
    expected_bin_end = int(((180.0 + shift_deg) % 360.0))
    assert expected_bin_start == 87
    assert expected_bin_wrap == 358
    assert expected_bin_end == 182

    assert ranges[87] == pytest.approx(2.0)
    assert math.isinf(ranges[90])
    assert ranges[358] == pytest.approx(2.1)
    assert math.isinf(ranges[1])
    assert ranges[182] == pytest.approx(3.0)
    assert math.isinf(ranges[180])
    assert ranges[270] == pytest.approx(3.5)


def test_bin_deskewed_samples_fallback_when_stale_or_disabled(lidar_node):
    """Stale /odometry/filtered (> 0.5 s) or enable_motion_deskew=False falls back to wz = 0.0."""
    samples = [
        (90.0, 2.0, 10.0),
        (180.0, 3.0, 10.1),
        (270.0, 4.0, 10.05),
    ]

    # Case 1: No odom received yet (_last_ekf_mono is None)
    lidar_node._ekf_wz = 1.0
    lidar_node._last_ekf_mono = None
    ranges_none = lidar_node._bin_deskewed_samples(samples, 10.0, 10.1, now_mono=10.1)
    assert ranges_none[90] == pytest.approx(2.0)
    assert ranges_none[180] == pytest.approx(3.0)
    assert ranges_none[270] == pytest.approx(4.0)

    # Case 2: Stale odom (now_mono - last_ekf_mono = 0.6 s > 0.5 s)
    lidar_node._ekf_wz = 1.0
    lidar_node._last_ekf_mono = 9.5
    ranges_stale = lidar_node._bin_deskewed_samples(samples, 10.0, 10.1, now_mono=10.1)
    assert ranges_stale[90] == pytest.approx(2.0)
    assert ranges_stale[180] == pytest.approx(3.0)
    assert ranges_stale[270] == pytest.approx(4.0)

    # Case 3: Fresh odom, but enable_motion_deskew = False
    lidar_node._ekf_wz = 1.0
    lidar_node._last_ekf_mono = 10.1
    lidar_node.enable_motion_deskew = False
    ranges_disabled = lidar_node._bin_deskewed_samples(samples, 10.0, 10.1, now_mono=10.1)
    assert ranges_disabled[90] == pytest.approx(2.0)
    assert ranges_disabled[180] == pytest.approx(3.0)
    assert ranges_disabled[270] == pytest.approx(4.0)


def test_create_scan_msg_on_deskewed_ranges_preserves_contract(lidar_node):
    """Verify _create_scan_msg preserves 360 bins, midpoint stamp backdating, speckle filter, and half-shift."""
    lidar_node._ekf_wz = 1.0
    lidar_node._last_ekf_mono = 10.1

    # Clustered rays (< 1.5 m with neighbor within 0.45 m) vs isolated close-range speckle (< 1.5 m)
    # 0 deg -> shifted bin 180; 90 deg -> shifted bin 270; 180 deg -> shifted bin 0; 270 deg -> shifted bin 90
    samples = [
        # Cluster at t_mid around 90 deg -> deskewed bins 90 and 91 (kept)
        (90.0, 1.00, 10.05),
        (91.0, 1.05, 10.05),
        # Isolated close-range speckle at 200 deg -> deskewed bin 200 (filtered to inf)
        (200.0, 0.80, 10.05),
        # Far ray at t_start=10.0 around 0 deg -> shifts to 357.135 -> bin 357 (kept, >= 1.5 m)
        (0.0, 2.50, 10.0),
        # Far ray at t_end=10.1 around 180 deg -> shifts to 182.865 -> bin 182 (kept, >= 1.5 m)
        (180.0, 3.20, 10.1),
    ]
    deskewed = lidar_node._bin_deskewed_samples(samples, 10.0, 10.1, now_mono=10.1)

    t_before_ns = lidar_node.get_clock().now().nanoseconds
    scan_msg = lidar_node._create_scan_msg(deskewed, scan_duration=0.10)
    t_after_ns = lidar_node.get_clock().now().nanoseconds

    assert len(scan_msg.ranges) == 360
    assert scan_msg.angle_min == pytest.approx(-math.pi)
    assert scan_msg.angle_max == pytest.approx(math.pi - (2.0 * math.pi / 360.0))
    assert scan_msg.angle_increment == pytest.approx((2.0 * math.pi) / 360.0)
    assert scan_msg.scan_time == pytest.approx(0.10)

    # Midpoint backdating: stamp = now - 0.05 s
    stamp_ns = scan_msg.header.stamp.sec * 1_000_000_000 + scan_msg.header.stamp.nanosec
    expected_offset_ns = int(0.5 * 0.10 * 1e9)
    assert (t_before_ns - expected_offset_ns) <= stamp_ns <= (t_after_ns - expected_offset_ns)

    # Half-shift [0, 360) -> [-pi, +pi): shifted[i] == filtered[(i + 180) % 360]
    # Unshifted bin 90, 91 -> shifted indices 270, 271
    assert scan_msg.ranges[270] == pytest.approx(1.00)
    assert scan_msg.ranges[271] == pytest.approx(1.05)
    # Isolated speckle at unshifted bin 200 -> shifted index 20 must be filtered to inf
    assert math.isinf(scan_msg.ranges[20])
    # Unshifted bin 357 -> shifted index (357 - 180) = 177
    assert scan_msg.ranges[177] == pytest.approx(2.50)
    # Unshifted bin 182 -> shifted index (182 - 180) = 2
    assert scan_msg.ranges[2] == pytest.approx(3.20)


def _build_ydlidar_packet(pkt_type: int, start_deg: float, end_deg: float, distances_m) -> bytes:
    sample_count = len(distances_m)
    raw_fsa = int(round(start_deg * 64.0)) << 1
    raw_lsa = int(round(end_deg * 64.0)) << 1
    data_bytes = b"".join(struct.pack("<H", int(round(d * 1000.0 * 4.0))) for d in distances_m)
    cs = 0x55AA ^ ((sample_count << 8) | pkt_type) ^ raw_fsa ^ raw_lsa
    for idx in range(sample_count):
        cs ^= struct.unpack_from("<H", data_bytes, idx * 2)[0]
    hdr = struct.pack("<BBHHH", pkt_type, sample_count, raw_fsa, raw_lsa, cs & 0xFFFF)
    return b"\xaa\x55" + hdr + data_bytes


def test_serial_parse_loop_buffers_and_publishes_deskewed_scan(lidar_node, monkeypatch):
    """Verify _serial_parse_loop buffers per-ray timestamps and flushes through _bin_deskewed_samples."""
    # Packet 1 (CT=0): 90 deg, Packet 2 (CT=0): 180 deg, Packet 3 (CT=1): triggers scan flush
    pkt1 = _build_ydlidar_packet(0x00, 90.0, 90.0, [2.0])
    pkt2 = _build_ydlidar_packet(0x00, 180.0, 180.0, [3.0])
    pkt3 = _build_ydlidar_packet(0x01, 0.0, 0.0, [2.5])
    stream = bytearray(pkt1 + pkt2 + pkt3)

    published = []
    monkeypatch.setattr(lidar_node.scan_pub, "publish", lambda msg: published.append(msg))

    # Controlled monotonic clock: pkt1 @ 10.0, pkt2 @ 10.1, pkt3 @ 10.1 (triggers flush)
    mono_times = iter([
        10.0,  # initial last_pkt_time
        10.0, 10.0,  # pkt1 stall check + now_mono
        10.1, 10.1,  # pkt2 stall check + now_mono
        10.1, 10.1,  # pkt3 stall check + now_mono
        10.1,  # next iteration stall check -> stops loop
    ])

    class _FakeSerial:
        def read(self, n: int) -> bytes:
            if not stream:
                lidar_node.running = False
                return b""
            chunk = bytes(stream[:n])
            del stream[:n]
            return chunk

        def close(self):
            pass

    def _fake_monotonic():
        try:
            return next(mono_times)
        except StopIteration:
            lidar_node.running = False
            return 10.1

    lidar_node.ser = _FakeSerial()
    lidar_node.inverted = False
    lidar_node.angle_offset = 0.0
    lidar_node._last_scan_pub_time = 10.0
    monkeypatch.setattr(aln.time, "monotonic", _fake_monotonic)

    lidar_node._ekf_wz = 1.0
    lidar_node._last_ekf_mono = 10.1

    lidar_node._serial_parse_loop()

    assert len(published) == 1
    scan_msg = published[0]
    shift_deg = math.degrees(1.0 * 0.05)
    # pkt1 (90.0 @ t=10.0) -> 90 - 2.865 = 87.135 -> bin 87 -> shifted index (87 + 180) = 267
    # pkt2 (180.0 @ t=10.1) -> 180 + 2.865 = 182.865 -> bin 182 -> shifted index (182 - 180) = 2
    assert expected_idx(87, 360) == 267
    assert expected_idx(182, 360) == 2
    assert scan_msg.ranges[267] == pytest.approx(2.0)
    assert scan_msg.ranges[2] == pytest.approx(3.0)
    # pkt3 sample remains buffered for the next scan
    assert len(lidar_node._scan_samples) == 1
    assert lidar_node._scan_start_mono == pytest.approx(10.1)


def expected_idx(raw_bin: int, num_bins: int) -> int:
    return (raw_bin - num_bins // 2) % num_bins
