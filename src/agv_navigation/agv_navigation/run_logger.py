#!/usr/bin/env python3
"""
run_logger.py
=============
Dedicated Real-Time Navigation & Localization Telemetry Logger for AMR:
  1. Subscribes to:
     - /tf (map -> base_link robot pose)
     - /amcl_pose (AMCL localization estimate & covariance)
     - /cmd_vel (Motor velocity commands)
     - /odom & /odometry/filtered (Wheel encoder and EKF odometry)
     - /scan (LiDAR obstacle proximity)
     - /planned_path (Active roadmap path)
     - /agv_state (Navigation FSM state: IDLE, PLANNING, NAVIGATING, YIELDING, DETOURING, ARRIVED)
  2. Logs real-time 10 Hz telemetry to:
     - CSV file: logs/navigation_run_<timestamp>.csv
     - Human-readable milestone log: logs/navigation_run_<timestamp>.log
     - Symlinks: logs/latest_run.csv and logs/latest_run.log
"""

import os
import signal
import sys
import time
import math
import csv
import json
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy
from tf2_ros import Buffer, TransformListener, TransformException
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


def get_yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class AMRRunLogger(Node):
    def __init__(self):
        super().__init__('amr_run_logger')

        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', False)

        # Prepare log directory (honor AMR_WS, else fall back across ~/AMR/AMR-main and ~/AMR)
        env_ws = os.environ.get('AMR_WS', '').strip()
        if env_ws:
            workspace_root = env_ws
        else:
            ws_candidates = [
                os.path.expanduser('~/AMR/AMR-main'),
                os.path.expanduser('~/AMR'),
            ]
            workspace_root = next(
                (
                    cand for cand in ws_candidates
                    if os.path.exists(os.path.join(cand, 'src', 'agv_description'))
                    or os.path.exists(os.path.join(cand, 'maps'))
                    or os.path.exists(os.path.join(cand, 'logs'))
                ),
                ws_candidates[0],
            )
        self.log_dir = os.path.join(workspace_root, 'logs')
        self._logging_disabled = False
        self._disk_error_logged = False
        self._last_idle_csv_mono = None
        try:
            os.makedirs(self.log_dir, exist_ok=True)
        except OSError as exc:
            self._logging_disabled = True
            self._disk_error_logged = True
            self.get_logger().warn(f"[RUN_LOGGER] Disabling disk logging (makedirs failed): {exc}")

        timestamp_str = datetime.now().strftime('%Y%m%d_%H%M%S')
        base_stem = f'navigation_run_{timestamp_str}'
        self.csv_path = os.path.join(self.log_dir, f'{base_stem}.csv')
        self.log_path = os.path.join(self.log_dir, f'{base_stem}.log')
        suffix = 1
        while os.path.exists(self.csv_path) or os.path.exists(self.log_path):
            self.csv_path = os.path.join(self.log_dir, f'{base_stem}_{suffix}.csv')
            self.log_path = os.path.join(self.log_dir, f'{base_stem}_{suffix}.log')
            suffix += 1

        # Telemetry Localization Readiness & Monotonic Clock Reference
        self._mono_start = time.monotonic()
        self.has_map_tf = False
        self.has_amcl_pose = False

        # CSV Writer & Text logger setup
        self.csv_file = None
        self.csv_writer = None
        self.text_file = None
        if not self._logging_disabled:
            try:
                self.csv_file = open(self.csv_path, 'w', newline='', buffering=1)
                self.csv_writer = csv.writer(self.csv_file)
                self.csv_writer.writerow([
                    'ros_time_sec', 'state',
                    'map_x', 'map_y', 'map_yaw_deg',
                    'amcl_x', 'amcl_y', 'amcl_yaw_deg', 'amcl_cov_xx', 'amcl_cov_yy', 'amcl_cov_yaw',
                    'ekf_x', 'ekf_y', 'ekf_vx', 'ekf_wz',
                    'cmd_v', 'cmd_w',
                    'path_len', 'current_target_idx', 'dist_to_goal',
                    'min_scan_dist_m', 'num_valid_beams',
                    'ml_person_count', 'ml_clutter_count', 'ml_wall_count', 'ml_infer_ms',
                    'v_tgt_l', 'v_tgt_r', 'v_meas_l', 'v_meas_r',
                    'duty_l', 'duty_r', 'ff_l', 'ff_r', 'integ_l', 'integ_r',
                    'drift_score', 'drift_level'
                ])

                # Text logger
                self.text_file = open(self.log_path, 'w', buffering=1)
                self._write_milestone("SESSION_START", f"AMR Navigation Run Logging Started | Target CSV: {self.csv_path}")

                # Symlinks to latest
                self._update_latest_symlinks()
            except OSError as exc:
                self._handle_disk_error(exc)

        # TF Buffer
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Telemetry State Variables
        self.current_state = "IDLE"
        self.map_x = 0.0
        self.map_y = 0.0
        self.map_yaw = 0.0

        self.amcl_x = 0.0
        self.amcl_y = 0.0
        self.amcl_yaw = 0.0
        self.amcl_cov_xx = 0.0
        self.amcl_cov_yy = 0.0
        self.amcl_cov_yaw = 0.0

        self.ekf_x = 0.0
        self.ekf_y = 0.0
        self.ekf_vx = 0.0
        self.ekf_wz = 0.0

        self.cmd_v = 0.0
        self.cmd_w = 0.0

        self.path_points = []
        self.current_target_idx = 0
        self.dist_to_goal = 0.0

        self.min_scan_dist = 99.0
        self.valid_beams = 0

        self.ml_person_count = 0
        self.ml_clutter_count = 0
        self.ml_wall_count = 0
        self.ml_infer_ms = 0.0

        self.v_tgt_l = 0.0
        self.v_tgt_r = 0.0
        self.v_meas_l = 0.0
        self.v_meas_r = 0.0
        self.duty_l = 0.0
        self.duty_r = 0.0
        self.ff_l = 0.0
        self.ff_r = 0.0
        self.integ_l = 0.0
        self.integ_r = 0.0
        self.drift_score = 0.0
        self.drift_level = 'OK'
        self._has_dense_path = False
        self._last_dense_path_time = 0.0

        # Subscriptions
        self.create_subscription(String, '/agv_state', self.state_cb, 10)
        self.create_subscription(String, '/agv_obstacles_ml', self.ml_obs_cb, 10)
        self.create_subscription(String, '/motor_telemetry', self.motor_telemetry_cb, 10)
        self.create_subscription(String, '/agv_health_ml', self.health_ml_cb, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.amcl_cb, 10)
        self.create_subscription(Odometry, '/odometry/filtered', self.ekf_cb, 10)
        self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_cb, 10)
        self.create_subscription(Path, '/agv_dense_path', self.dense_path_cb, 10)
        self.create_subscription(Path, '/planned_path', self.path_cb, 10)

        scan_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5
        )
        self.create_subscription(LaserScan, '/scan', self.scan_cb, scan_qos)

        # Logging Timer at 10 Hz
        self.log_timer = self.create_timer(0.10, self.timer_tick)
        self.get_logger().info(f"[RUN_LOGGER] Telemetry active. Logging to {self.csv_path}")

    def _update_latest_symlinks(self):
        try:
            latest_csv = os.path.join(self.log_dir, 'latest_run.csv')
            latest_log = os.path.join(self.log_dir, 'latest_run.log')
            if os.path.islink(latest_csv) or os.path.exists(latest_csv):
                os.remove(latest_csv)
            if os.path.islink(latest_log) or os.path.exists(latest_log):
                os.remove(latest_log)
            os.symlink(self.csv_path, latest_csv)
            os.symlink(self.log_path, latest_log)
        except Exception:
            pass

    def _handle_disk_error(self, exc: OSError):
        self._logging_disabled = True
        if not self._disk_error_logged:
            self._disk_error_logged = True
            self.get_logger().warn(f"[RUN_LOGGER] Disk I/O error — disabling telemetry writes: {exc}")
        for fh in (self.csv_file, self.text_file):
            if fh is not None:
                try:
                    fh.close()
                except Exception:
                    pass
        self.csv_file = None
        self.csv_writer = None
        self.text_file = None

    def _write_milestone(self, event_name: str, message: str):
        if self._logging_disabled or self.text_file is None:
            return
        now_str = datetime.now().strftime('%H:%M:%S.%f')[:-3]
        mono_s = time.monotonic() - self._mono_start
        line = (
            f"[{now_str}] [mono={mono_s:.3f}s] "
            f"[has_map_tf={self.has_map_tf} has_amcl_pose={self.has_amcl_pose}] "
            f"[{event_name:18s}] {message}\n"
        )
        try:
            self.text_file.write(line)
            self.text_file.flush()
        except OSError as exc:
            self._handle_disk_error(exc)

    def state_cb(self, msg: String):
        prev_state = self.current_state
        self.current_state = msg.data.strip()
        if self.current_state != prev_state:
            self._last_idle_csv_mono = None
            pose_str = (
                f"Pose=({self.map_x:.2f}, {self.map_y:.2f}, {math.degrees(self.map_yaw):.1f}°)"
                if self.has_map_tf
                else "Pose=UNLOCALIZED"
            )
            self._write_milestone(
                "STATE_CHANGE",
                f"{prev_state} -> {self.current_state} | {pose_str}"
            )

    def amcl_cb(self, msg: PoseWithCovarianceStamped):
        self.has_amcl_pose = True
        self.amcl_x = msg.pose.pose.position.x
        self.amcl_y = msg.pose.pose.position.y
        self.amcl_yaw = get_yaw_from_quaternion(msg.pose.pose.orientation)
        cov = msg.pose.covariance
        self.amcl_cov_xx = cov[0]
        self.amcl_cov_yy = cov[7]
        self.amcl_cov_yaw = cov[35]

    def ekf_cb(self, msg: Odometry):
        self.ekf_x = msg.pose.pose.position.x
        self.ekf_y = msg.pose.pose.position.y
        self.ekf_vx = msg.twist.twist.linear.x
        self.ekf_wz = msg.twist.twist.angular.z

    def cmd_vel_cb(self, msg: Twist):
        self.cmd_v = msg.linear.x
        self.cmd_w = msg.angular.z

    def _update_path(self, msg: Path):
        self.path_points = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        if len(self.path_points) > 0:
            target_pt = self.path_points[-1]
            self._write_milestone(
                "PATH_RECEIVED",
                f"New path with {len(self.path_points)} waypoints -> Final Goal=({target_pt[0]:.2f}, {target_pt[1]:.2f})"
            )

    def dense_path_cb(self, msg: Path):
        self._has_dense_path = True
        self._last_dense_path_time = time.monotonic()
        self._update_path(msg)

    def path_cb(self, msg: Path):
        if not self._has_dense_path or (time.monotonic() - self._last_dense_path_time) > 2.0:
            self._update_path(msg)

    def scan_cb(self, msg: LaserScan):
        ext_ranges = []
        angle_min = float(msg.angle_min)
        angle_inc = float(msg.angle_increment)
        r_min = float(msg.range_min)
        r_max = float(msg.range_max)
        for i, r in enumerate(msg.ranges):
            if not (r_min < r < r_max and math.isfinite(r)):
                continue
            theta = angle_min + i * angle_inc
            ox = r * math.cos(theta)
            oy = r * math.sin(theta)
            # Apply physical chassis self-mask (0.115m radius + wheel boxes, matching lidar_clustering.py)
            if math.hypot(ox, oy) < 0.115:
                continue
            if 0.110 <= abs(oy) <= 0.165 and abs(ox) <= 0.080:
                continue
            ext_ranges.append(r)
        self.valid_beams = len(ext_ranges)
        self.min_scan_dist = min(ext_ranges) if self.valid_beams > 0 else 99.0

    def ml_obs_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            counts = data.get('counts', {})
            self.ml_person_count = int(counts.get('PERSON', 0))
            self.ml_clutter_count = int(counts.get('CLUTTER', 0))
            self.ml_wall_count = int(counts.get('WALL', 0))
            self.ml_infer_ms = float(data.get('infer_ms', 0.0))
        except Exception:
            pass

    def motor_telemetry_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            self.v_tgt_l = float(data.get('v_tgt_l', 0.0))
            self.v_tgt_r = float(data.get('v_tgt_r', 0.0))
            self.v_meas_l = float(data.get('v_meas_l', 0.0))
            self.v_meas_r = float(data.get('v_meas_r', 0.0))
            self.duty_l = float(data.get('duty_l', 0.0))
            self.duty_r = float(data.get('duty_r', 0.0))
            self.ff_l = float(data.get('ff_l', 0.0))
            self.ff_r = float(data.get('ff_r', 0.0))
            self.integ_l = float(data.get('integ_l', 0.0))
            self.integ_r = float(data.get('integ_r', 0.0))
        except Exception:
            pass

    def health_ml_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            prev_level = self.drift_level
            self.drift_score = float(data.get('score', 0.0))
            self.drift_level = str(data.get('level', 'OK'))
            if self.drift_level != prev_level and (self.drift_level != 'OK' or prev_level in ('WARN', 'FAULT')):
                self._write_milestone(
                    "ML_DRIFT",
                    f"{prev_level} -> {self.drift_level} (score={self.drift_score:.3f}, cause={data.get('cause', 'NONE')})"
                )
        except Exception:
            pass

    def timer_tick(self):
        # 1. Update Map Frame Pose from TF (non-blocking lookup for latest transform)
        try:
            t = self.tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.0)
            )
            self.map_x = t.transform.translation.x
            self.map_y = t.transform.translation.y
            self.map_yaw = get_yaw_from_quaternion(t.transform.rotation)
            if not self.has_map_tf:
                self.has_map_tf = True
                self._write_milestone(
                    "TF_LOCALIZATION_OK",
                    f"Acquired map -> base_link transform at ({self.map_x:.2f}, {self.map_y:.2f}, {math.degrees(self.map_yaw):.1f}°)"
                )
        except TransformException:
            pass

        # 2. Compute Distance to Goal & Active Waypoint Index
        if len(self.path_points) > 0 and self.has_map_tf:
            goal_x, goal_y = self.path_points[-1]
            self.dist_to_goal = math.hypot(goal_x - self.map_x, goal_y - self.map_y)
            best_i = 0
            best_d2 = float('inf')
            for idx_p, (px, py) in enumerate(self.path_points):
                d2 = (px - self.map_x) ** 2 + (py - self.map_y) ** 2
                if d2 < best_d2:
                    best_d2 = d2
                    best_i = idx_p
            self.current_target_idx = best_i
        else:
            self.dist_to_goal = 0.0
            self.current_target_idx = 0

        # 3. Write CSV row (skip rapid duplicate stationary IDLE writes at > 1 Hz to reduce SD wear)
        if self._logging_disabled or self.csv_writer is None:
            return
        now_mono = time.monotonic()
        is_stationary_idle = (
            self.current_state == "IDLE"
            and abs(self.cmd_v) < 1e-4
            and abs(self.cmd_w) < 1e-4
            and abs(self.ekf_vx) < 1e-4
            and abs(self.ekf_wz) < 1e-4
        )
        if is_stationary_idle:
            if self._last_idle_csv_mono is not None and (now_mono - self._last_idle_csv_mono) < 1.0:
                return
            self._last_idle_csv_mono = now_mono
        else:
            self._last_idle_csv_mono = None

        ros_time_sec = self.get_clock().now().nanoseconds / 1e9
        try:
            self.csv_writer.writerow([
                f"{ros_time_sec:.3f}",
                self.current_state,
                f"{self.map_x:.3f}", f"{self.map_y:.3f}", f"{math.degrees(self.map_yaw):.1f}",
                f"{self.amcl_x:.3f}", f"{self.amcl_y:.3f}", f"{math.degrees(self.amcl_yaw):.1f}",
                f"{self.amcl_cov_xx:.4f}", f"{self.amcl_cov_yy:.4f}", f"{self.amcl_cov_yaw:.4f}",
                f"{self.ekf_x:.3f}", f"{self.ekf_y:.3f}", f"{self.ekf_vx:.3f}", f"{self.ekf_wz:.3f}",
                f"{self.cmd_v:.3f}", f"{self.cmd_w:.3f}",
                len(self.path_points), self.current_target_idx, f"{self.dist_to_goal:.3f}",
                f"{self.min_scan_dist:.3f}", self.valid_beams,
                self.ml_person_count, self.ml_clutter_count, self.ml_wall_count, f"{self.ml_infer_ms:.3f}",
                f"{self.v_tgt_l:.4f}", f"{self.v_tgt_r:.4f}",
                f"{self.v_meas_l:.4f}", f"{self.v_meas_r:.4f}",
                f"{self.duty_l:.3f}", f"{self.duty_r:.3f}",
                f"{self.ff_l:.3f}", f"{self.ff_r:.3f}",
                f"{self.integ_l:.5f}", f"{self.integ_r:.5f}",
                f"{self.drift_score:.4f}", self.drift_level
            ])
            self._flush_count = getattr(self, '_flush_count', 0) + 1
            if self._flush_count % 10 == 0:
                if self.csv_file is not None:
                    self.csv_file.flush()
                if self.text_file is not None:
                    self.text_file.flush()
        except OSError as exc:
            self._handle_disk_error(exc)

    def destroy_node(self):
        try:
            self._write_milestone("SESSION_END", "Navigation Run Ended. Closing log files.")
            if self.csv_file is not None:
                self.csv_file.close()
            if self.text_file is not None:
                self.text_file.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    signal.signal(signal.SIGTERM, lambda _s, _f: sys.exit(0))
    rclpy.init(args=args)
    node = AMRRunLogger()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
