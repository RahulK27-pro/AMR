#!/usr/bin/env python3
"""
AMR Native YDLIDAR X2 ROS 2 Driver Node
=======================================
Reads serial data directly from YDLIDAR X2 without external SDK or C++ dependencies.
Publishes standard sensor_msgs/LaserScan to /scan at ~10 Hz.

Hardware:
  - Port: /dev/ttyUSB0
  - Baudrate: 115200
  - Frame ID: laser_frame
"""

import json
import math
import os
import time
import struct
import threading
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSHistoryPolicy, QoSReliabilityPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


def _resolve_serial_port(preferred_port: str) -> str:
    """Resolve persistent /dev/amr_lidar udev symlink with automatic /dev/ttyUSB0 fallback."""
    cand = (preferred_port or "/dev/amr_lidar").strip()
    if cand in ("/dev/amr_lidar", "/dev/ttyUSB0"):
        for path in ("/dev/amr_lidar", "/dev/ttyUSB0", "/dev/ttyUSB1"):
            if os.path.exists(path):
                return path
    return cand


class AMRLidarNode(Node):
    def __init__(self):
        super().__init__('amr_lidar_node')

        self.declare_parameter('port', '/dev/amr_lidar')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('frame_id', 'laser_frame')
        self.declare_parameter('range_min', 0.15)
        self.declare_parameter('range_max', 8.0)
        self.declare_parameter('num_bins', 360)
        self.declare_parameter('inverted', True)
        self.declare_parameter('angle_offset', 180.0)
        self.declare_parameter('allow_mock', False)
        self.declare_parameter('odom_topic', '/odometry/filtered')
        self.declare_parameter('enable_motion_deskew', True)
        self.declare_parameter('deskew_odom_timeout', 0.5)
        self.declare_parameter('max_deskew_wz', 2.5)

        self.configured_port = str(self.get_parameter('port').value)
        self.port = _resolve_serial_port(self.configured_port)
        self.baudrate = self.get_parameter('baudrate').value
        self.frame_id = self.get_parameter('frame_id').value
        self.range_min = self.get_parameter('range_min').value
        self.range_max = self.get_parameter('range_max').value
        self.num_bins = self.get_parameter('num_bins').value
        self.inverted = self.get_parameter('inverted').value
        self.angle_offset = float(self.get_parameter('angle_offset').value)
        self.allow_mock = bool(self.get_parameter('allow_mock').value)
        self.odom_topic = str(self.get_parameter('odom_topic').value)
        self.enable_motion_deskew = bool(self.get_parameter('enable_motion_deskew').value)
        self.deskew_odom_timeout = float(self.get_parameter('deskew_odom_timeout').value)
        self.max_deskew_wz = float(self.get_parameter('max_deskew_wz').value)

        scan_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        self.scan_pub = self.create_publisher(LaserScan, '/scan', scan_qos)
        self.fault_pub = self.create_publisher(String, '/sensor_fault', 10)
        self._fault_active = False
        self._last_fault_pub_mono = 0.0

        self.running = True
        self.mock_mode = False
        self.ser = None

        # 360-degree range bin accumulator (default to inf)
        self.current_ranges = [float('inf')] * self.num_bins
        self._scan_samples = []
        self._scan_start_mono = None
        self._ekf_lock = threading.Lock()
        self._ekf_wz = 0.0
        self._last_ekf_mono = None
        self.last_start_angle = 0.0
        self._seen_ct_marker = False
        self._scan_pkt_count = 0
        self._last_scan_pub_time = time.monotonic()
        self._last_scan_duration = 1.0 / 10.0
        self._cs_verified_count = 0
        self._cs_fail_streak = 0
        self._cs_disabled = False

        self.odom_sub = self.create_subscription(
            Odometry,
            self.odom_topic,
            self._odom_callback,
            10,
        )

        self.thread = threading.Thread(target=self._lidar_worker_thread, daemon=True)
        self.thread.start()

        self.get_logger().info(
            f"AMR Native YDLIDAR X2 Node started on {self.port} @ {self.baudrate} baud (publishing /scan)"
        )

    def _publish_fault(self, fault, ok: bool, message: str, force: bool = False):
        if not hasattr(self, 'fault_pub') or self.fault_pub is None:
            return
        now_mono = time.monotonic()
        if not force and ok and not self._fault_active:
            return
        if not force and not ok and self._fault_active and (now_mono - self._last_fault_pub_mono) < 2.0:
            return
        self._fault_active = not ok
        self._last_fault_pub_mono = now_mono
        msg = String()
        msg.data = json.dumps({
            'sensor': 'lidar',
            'fault': fault,
            'ok': bool(ok),
            'message': str(message),
            'ts': round(time.time(), 3),
        })
        self.fault_pub.publish(msg)

    def _lidar_worker_thread(self):
        try:
            import serial
            self.ser = serial.Serial(
                port=self.port,
                baudrate=self.baudrate,
                timeout=1.0,
                bytesize=8,
                parity='N',
                stopbits=1
            )
            self.ser.reset_input_buffer()
            self.get_logger().info(f"Connected to LiDAR serial port: {self.port}")
        except Exception as e:
            if self.allow_mock:
                self.get_logger().warn(f"Failed to open LiDAR serial port {self.port}: {e}. Running in MOCK mode (allow_mock=True).")
                self.mock_mode = True
            else:
                self.get_logger().error(f"Failed to open LiDAR serial port {self.port}: {e}. Retrying real hardware connection (allow_mock=False)...")
                self._publish_fault('LIDAR_DISCONNECTED', False, f"Failed to open LiDAR port {self.port}: {e}", force=True)
                if not self._reopen_serial():
                    return

        if self.mock_mode:
            self._mock_loop()
        else:
            self._serial_parse_loop()

    def _odom_callback(self, msg: Odometry):
        """Record latest EKF angular velocity for per-ray scan motion de-skewing."""
        wz = float(msg.twist.twist.angular.z)
        if not math.isfinite(wz):
            return
        max_wz = max(0.0, float(self.max_deskew_wz))
        wz = max(-max_wz, min(max_wz, wz))
        with self._ekf_lock:
            self._ekf_wz = wz
            self._last_ekf_mono = time.monotonic()

    def _bin_deskewed_samples(
        self,
        samples,
        t_start_mono: float,
        t_end_mono: float,
        now_mono: float,
    ):
        """Project each buffered ray onto the scan midpoint using latest EKF wz and bin ranges."""
        t_mid = 0.5 * (t_start_mono + t_end_mono)
        with self._ekf_lock:
            ekf_wz = self._ekf_wz
            last_ekf_mono = self._last_ekf_mono

        if (
            self.enable_motion_deskew
            and last_ekf_mono is not None
            and (now_mono - last_ekf_mono) <= self.deskew_odom_timeout
        ):
            wz = ekf_wz
        else:
            wz = 0.0

        ranges = [float('inf')] * self.num_bins
        for cur_ang_deg, dist_m, t_pkt in samples:
            dt_ray = t_pkt - t_mid
            deskewed_ang = (cur_ang_deg + math.degrees(wz * dt_ray)) % 360.0
            bin_idx = int((deskewed_ang / 360.0) * self.num_bins) % self.num_bins
            if dist_m < ranges[bin_idx]:
                ranges[bin_idx] = dist_m
        return ranges

    def _mock_loop(self):
        rate = 10.0
        while self.running and rclpy.ok():
            scan = self._create_scan_msg([2.5] * self.num_bins)
            self.scan_pub.publish(scan)
            time.sleep(1.0 / rate)

    def _verify_packet_checksum(self, pkt_type, sample_count, raw_fsa, raw_lsa, cs, data_bytes):
        """Verify YDLIDAR X2 16-bit XOR checksum; auto-bypass if hardware omits standard CS."""
        if self._cs_disabled:
            return True
        calc = 0x55AA ^ ((sample_count << 8) | pkt_type) ^ raw_fsa ^ raw_lsa
        for idx in range(sample_count):
            calc ^= struct.unpack_from('<H', data_bytes, idx * 2)[0]
        if (calc & 0xFFFF) == cs:
            self._cs_verified_count += 1
            self._cs_fail_streak = 0
            return True
        self._cs_fail_streak += 1
        if self._cs_verified_count == 0 and self._cs_fail_streak >= 25:
            self._cs_disabled = True
            self.get_logger().warn(
                "YDLIDAR checksum format mismatch over 25 consecutive packets; disabling CS gate."
            )
            return True
        return False

    def _should_flush_scan(self, pkt_type, start_angle, now_mono):
        """Determine scan revolution boundary without double-flushing near 0/360 deg."""
        is_ct_start = (pkt_type & 0x01) != 0
        dt_pub = now_mono - self._last_scan_pub_time
        if is_ct_start:
            self._seen_ct_marker = True
            return self._scan_pkt_count >= 2 or dt_pub >= 0.05

        angle_wrapped = (start_angle < self.last_start_angle and self.last_start_angle > 300.0)
        if not angle_wrapped:
            return False
        # Only flush on angle wrap if CT markers are absent or a CT=1 packet dropped
        if not self._seen_ct_marker:
            return self._scan_pkt_count >= 2
        return self._scan_pkt_count >= 4 and dt_pub >= 0.08

    def _reopen_serial(self):
        """Close and reopen the LiDAR serial port after a serial/USB error."""
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
        while self.running and rclpy.ok():
            try:
                import serial
                self.port = _resolve_serial_port(self.configured_port)
                self.ser = serial.Serial(
                    port=self.port,
                    baudrate=self.baudrate,
                    timeout=1.0,
                    bytesize=8,
                    parity='N',
                    stopbits=1
                )
                self.ser.reset_input_buffer()
                self.current_ranges = [float('inf')] * self.num_bins
                self._scan_samples = []
                self._scan_start_mono = None
                self._scan_pkt_count = 0
                self.get_logger().info(f"Reconnected to LiDAR serial port: {self.port}")
                self._publish_fault(None, True, f"LiDAR reconnected on {self.port}", force=True)
                return True
            except Exception as e:
                self.get_logger().warn(f"Waiting to reconnect LiDAR port {self.port}: {e}")
                self._publish_fault('LIDAR_DISCONNECTED', False, f"Waiting for LiDAR port {self.port}: {e}")
                time.sleep(1.0)
        return False

    def _serial_parse_loop(self):
        last_pkt_time = time.monotonic()
        while self.running and rclpy.ok():
            try:
                if (time.monotonic() - last_pkt_time) > 2.5:
                    self.get_logger().warn(
                        f"LiDAR stream stalled >2.5s on {self.port}; reopening serial connection..."
                    )
                    self._publish_fault('LIDAR_STREAM_STALL', False, f"LiDAR stream stalled >2.5s on {self.port}", force=True)
                    if not self._reopen_serial():
                        return
                    last_pkt_time = time.monotonic()
                    continue

                # Sync header: 0xAA 0x55 (preserve back-to-back 0xAA bytes during resync)
                b1 = self.ser.read(1)
                if not b1 or b1[0] != 0xAA:
                    continue
                b2 = self.ser.read(1)
                while b2 and b2[0] == 0xAA:
                    b2 = self.ser.read(1)
                if not b2 or b2[0] != 0x55:
                    continue

                # Read 8 header bytes: CT(1), LSN(1), FSA(2), LSA(2), CS(2)
                hdr = self.ser.read(8)
                if len(hdr) < 8:
                    continue

                pkt_type = hdr[0]
                sample_count = hdr[1]
                raw_fsa = struct.unpack_from('<H', hdr, 2)[0]
                raw_lsa = struct.unpack_from('<H', hdr, 4)[0]
                cs = struct.unpack_from('<H', hdr, 6)[0]

                start_angle = (raw_fsa >> 1) / 64.0
                end_angle = (raw_lsa >> 1) / 64.0

                if sample_count == 0 or sample_count > 80 or start_angle >= 360.0 or end_angle >= 360.0:
                    continue

                # Read distance samples (2 bytes each)
                data_bytes = self.ser.read(sample_count * 2)
                if len(data_bytes) < sample_count * 2:
                    continue

                if not self._verify_packet_checksum(pkt_type, sample_count, raw_fsa, raw_lsa, cs, data_bytes):
                    continue

                now_mono = time.monotonic()
                last_pkt_time = now_mono
                if self._should_flush_scan(pkt_type, start_angle, now_mono):
                    dt_scan = now_mono - self._last_scan_pub_time
                    if 0.04 <= dt_scan <= 0.30:
                        self._last_scan_duration = dt_scan
                    t_start = (
                        self._scan_start_mono
                        if self._scan_start_mono is not None
                        else self._last_scan_pub_time
                    )
                    ranges = self._bin_deskewed_samples(
                        self._scan_samples, t_start, now_mono, now_mono
                    )
                    scan_msg = self._create_scan_msg(ranges, self._last_scan_duration)
                    self.scan_pub.publish(scan_msg)
                    if self._fault_active:
                        self._publish_fault(None, True, "LiDAR scan stream healthy", force=True)
                    self.current_ranges = [float('inf')] * self.num_bins
                    self._scan_samples = []
                    self._scan_start_mono = now_mono
                    self._scan_pkt_count = 0
                    self._last_scan_pub_time = now_mono

                self.last_start_angle = start_angle
                self._scan_pkt_count += 1

                # Interpolate sample angles and populate bins
                angle_diff = end_angle - start_angle
                if angle_diff < 0.0:
                    angle_diff += 360.0

                step = angle_diff / (sample_count - 1) if sample_count > 1 else 0.0

                for i in range(sample_count):
                    raw_dist = struct.unpack_from('<H', data_bytes, i * 2)[0]
                    dist_meters = (raw_dist / 4.0) / 1000.0  # mm to meters

                    if self.range_min <= dist_meters <= self.range_max:
                        raw_ang = (start_angle + step * i) % 360.0
                        if self.inverted:
                            # Invert Clockwise laser sweep to Counter-Clockwise (ROS REP-103 convention)
                            cur_ang = (360.0 - raw_ang + self.angle_offset) % 360.0
                        else:
                            cur_ang = (raw_ang + self.angle_offset) % 360.0

                        if self._scan_start_mono is None:
                            self._scan_start_mono = now_mono
                        self._scan_samples.append((cur_ang, dist_meters, now_mono))

                        bin_idx = int((cur_ang / 360.0) * self.num_bins) % self.num_bins
                        if dist_meters < self.current_ranges[bin_idx]:
                            self.current_ranges[bin_idx] = dist_meters

            except Exception as e:
                self.get_logger().warn(f"LiDAR serial read error ({e}); attempting port reconnect...")
                self._publish_fault('LIDAR_DISCONNECTED', False, f"LiDAR serial read error on {self.port}: {e}", force=True)
                if not self._reopen_serial():
                    return
                last_pkt_time = time.monotonic()

    def _create_scan_msg(self, ranges, scan_duration=0.1) -> LaserScan:
        scan = LaserScan()
        clamped_dur = max(0.04, min(0.25, float(scan_duration)))
        mid_offset = Duration(nanoseconds=int(0.5 * clamped_dur * 1e9))
        scan.header.stamp = (self.get_clock().now() - mid_offset).to_msg()
        scan.header.frame_id = self.frame_id

        scan.angle_min = -math.pi
        scan.angle_max = math.pi - (2.0 * math.pi / self.num_bins)
        scan.angle_increment = (2.0 * math.pi) / self.num_bins
        scan.scan_time = float(scan_duration)
        scan.time_increment = float(scan_duration) / self.num_bins
        scan.range_min = float(self.range_min)
        scan.range_max = float(self.range_max)

        # Sparsity-safe 4-neighbor close-range phantom speckle filter
        n = len(ranges)
        filtered = list(ranges)
        for i in range(n):
            r = ranges[i]
            if not math.isfinite(r) or r >= 1.5:
                continue
            isolated = True
            for off in (-2, -1, 1, 2):
                rn = ranges[(i + off) % n]
                if math.isfinite(rn) and abs(rn - r) <= 0.45:
                    isolated = False
                    break
            if isolated:
                filtered[i] = float('inf')

        # Shift [0, 360) degrees to [-pi, +pi) for ROS standard laser scan
        half = self.num_bins // 2
        shifted_ranges = filtered[half:] + filtered[:half]
        scan.ranges = [float(r) for r in shifted_ranges]
        return scan

    def destroy_node(self):
        self.running = False
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
        if getattr(self, 'thread', None) is not None and self.thread.is_alive():
            if threading.current_thread() is not self.thread:
                self.thread.join(timeout=2.0)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = AMRLidarNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Shutting down AMR Lidar Node...")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

