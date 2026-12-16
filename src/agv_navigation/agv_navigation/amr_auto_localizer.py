#!/usr/bin/env python3
"""
amr_auto_localizer.py
=====================
Zero-Prior Global Scan-Matching Auto-Localizer for Physical AMR.

Solves the Kidnapped Robot / Arbitrary Initial Starting Pose Problem:
  1. Computes Likelihood Field / Distance Transform over all traversable map free space.
  2. Subscribes to physical LiDAR (/scan).
  3. Waits for Nav2 AMCL to reach ACTIVE state before attempting handoff.
  4. Executes vectorized 2D Correlative Scan Matching (< 100ms) to identify global (x, y, yaw).
  5. Automatically publishes /initialpose with TRANSIENT_LOCAL + RELIABLE QoS (depth=1).
  6. Directly calls /set_initial_pose (nav2_msgs/srv/SetInitialPose) and /request_nomotion_update.
  7. Runs an active handshake verification loop to confirm AMCL has accepted the pose (via map->base_link TF or /amcl_pose).
  8. Once AMCL confirms lock-on, CANCELS all timers and terminates startup loop (prevents pose jumping).
  9. Provides '/trigger_auto_relocalization' (std_srvs/Trigger) service for dynamic repositioning anytime.
"""

import os
import sys
import math
import time
import json
import yaml
import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy, QoSHistoryPolicy
from rclpy.time import Time
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger, Empty
from nav2_msgs.srv import SetInitialPose
from tf2_ros import Buffer, TransformListener

from agv_navigation.map_paths import resolve_map_image_from_yaml, resolve_map_yaml


def euler_to_quaternion(yaw: float):
    return [0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)]


class AMRAutoLocalizer(Node):
    def __init__(self):
        super().__init__('amr_auto_localizer')

        self.declare_parameter('map_name', '')
        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', False)
        self.declare_parameter('auto_on_startup', True)
        self.declare_parameter('sigma_hit', 0.15)
        self.declare_parameter('min_clearance', 0.25)
        self.declare_parameter('min_match_score', 0.74)
        self.declare_parameter('min_net_score', 0.70)
        self.declare_parameter('min_hit_ratio', 0.55)
        self.declare_parameter('max_pass_through_ratio', 0.14)
        self.declare_parameter('max_oob_ratio', 0.15)
        self.declare_parameter('hit_tolerance_m', 0.16)

        self.map_name = self.get_parameter('map_name').value.strip()
        self.auto_on_startup = self.get_parameter('auto_on_startup').value
        self.sigma = float(self.get_parameter('sigma_hit').value)
        self.min_clearance = float(self.get_parameter('min_clearance').value)
        self.min_match_score = float(self.get_parameter('min_match_score').value)
        self.min_net_score = float(self.get_parameter('min_net_score').value)
        self.min_hit_ratio = float(self.get_parameter('min_hit_ratio').value)
        self.max_pass_through_ratio = float(self.get_parameter('max_pass_through_ratio').value)
        self.max_oob_ratio = float(self.get_parameter('max_oob_ratio').value)
        self.hit_tolerance_m = float(self.get_parameter('hit_tolerance_m').value)

        # Map representation
        self.map_loaded = False
        self.map_res = 0.05
        self.map_origin_x = 0.0
        self.map_origin_y = 0.0
        self.map_w = 0
        self.map_h = 0
        self.dist_map = None
        self.occ_grid = None
        self.likelihood_map = None
        self.cand_x = None
        self.cand_y = None
        self.cand_yaws = np.linspace(0, 2 * np.pi, 72, endpoint=False)  # 5 deg steps (72 orientations)

        # TF Buffer and Listener on its own dedicated node/spin thread to avoid executor contention
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, None, spin_thread=True)

        # Publishers & Services
        # Nav2 AMCL requires TRANSIENT_LOCAL durability with depth=1
        pose_qos = QoSProfile(
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1
        )
        self.initial_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', pose_qos
        )
        self.loc_status_pub = self.create_publisher(
            String, '/localization_status', pose_qos
        )
        self.reloc_srv = self.create_service(
            Trigger, '/trigger_auto_relocalization', self.relocalize_service_cb
        )
        self.nomotion_client = self.create_client(Empty, '/request_nomotion_update')
        self.set_initial_pose_client = self.create_client(SetInitialPose, '/set_initial_pose')

        # Map subscription (latched)
        map_qos = QoSProfile(
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE
        )
        self.map_sub = self.create_subscription(
            OccupancyGrid, '/map', self.map_callback, map_qos
        )

        # Sensor data QoS for LiDAR
        sensor_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5
        )
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, sensor_qos
        )

        # Monitor AMCL Pose topic
        self.amcl_pose_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self.amcl_pose_cb, 10
        )
        # Synchronize fault-clear (/agv_estop False) and manual /initialpose overrides
        self.estop_sub = self.create_subscription(
            Bool, '/agv_estop', self._estop_cb, 10
        )
        self.external_init_pose_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/initialpose', self._external_initial_pose_cb, pose_qos
        )
        self._self_publishing_initial_pose = False

        self.latest_scan = None
        self.has_localized = False
        self.amcl_confirmed = False
        self.last_solved_msg = None
        self.startup_timer = None
        self.verification_timer = None
        self.verification_attempts = 0
        self._startup_scan_waits = 0
        self._startup_mismatch_count = 0
        self._last_loc_status = None

        # Attempt to load static map file directly from disk for instant readiness
        self._load_static_map_file()
        if self._last_loc_status is None:
            self._publish_loc_status(
                verified=False,
                status='PENDING',
                message='Waiting for map and LiDAR scan verification...'
            )

        self.get_logger().info(
            "AMR Zero-Prior Global Auto-Localizer Active! "
            "Listening for LiDAR scan to auto-estimate arbitrary starting pose..."
        )

    def _load_static_map_file(self):
        """Loads static map YAML and constructs initial likelihood field before /map topic arrives."""
        if not self.map_name:
            return

        yaml_path = resolve_map_yaml(
            self.map_name,
            fallbacks=(),
        )

        if not yaml_path:
            err_msg = (
                f"MAP_MISSING: Requested map YAML '{self.map_name}' not found; "
                "refusing silent wrong-map fallback."
            )
            self.get_logger().error(f"[AUTO_LOCALIZE] ❌ {err_msg}")
            self._publish_loc_status(
                verified=False,
                status='MAP_MISSING',
                message=err_msg,
            )
            return

        try:
            with open(yaml_path, 'r') as f:
                meta = yaml.safe_load(f)
            pgm_file = resolve_map_image_from_yaml(yaml_path, meta)

            if not pgm_file or not os.path.exists(pgm_file):
                return

            img = Image.open(pgm_file)
            arr = np.array(img)
            arr = np.flipud(arr)  # ROS origin bottom-left

            self.map_res = float(meta.get('resolution', 0.05))
            orig = meta.get('origin', [0.0, 0.0, 0.0])
            self.map_origin_x = float(orig[0])
            self.map_origin_y = float(orig[1])
            self.map_h, self.map_w = arr.shape

            self._build_likelihood_field(arr)
            self.get_logger().info(
                f"[AUTO_LOCALIZE] Initialized likelihood field from {os.path.basename(pgm_file)} "
                f"({self.map_w}x{self.map_h}, res={self.map_res}m, {len(self.cand_x)} candidate poses)."
            )
        except Exception as e:
            self.get_logger().warn(f"[AUTO_LOCALIZE] Could not preload map YAML: {e}")

    def map_callback(self, msg: OccupancyGrid):
        """Update map and likelihood field dynamically if received via topic."""
        try:
            w = msg.info.width
            h = msg.info.height
            grid = np.array(msg.data, dtype=np.int8).reshape((h, w))
            # ROS OccupancyGrid: -1=unknown, 0=free, 100=occupied
            arr = np.full((h, w), 205, dtype=np.uint8)
            arr[grid == 0] = 254
            arr[grid > 50] = 0

            self.map_res = float(msg.info.resolution)
            self.map_origin_x = float(msg.info.origin.position.x)
            self.map_origin_y = float(msg.info.origin.position.y)
            self.map_w = w
            self.map_h = h

            self._build_likelihood_field(arr)
            self.get_logger().info(f"[AUTO_LOCALIZE] Updated likelihood field from /map topic ({w}x{h}).")
            self._schedule_startup_localizer()
        except Exception as e:
            self.get_logger().warn(f"[AUTO_LOCALIZE] Error processing /map: {e}")

    def _build_likelihood_field(self, arr: np.ndarray):
        """Constructs distance transform and candidate poses in free space."""
        # Strictly free space (white pixels >= 240)
        is_free = (arr >= 240).astype(np.uint8)
        # Wall obstacles (black pixels < 50)
        occ = (arr < 50).astype(np.uint8)
        self.occ_grid = (occ == 1)

        # Distance transform: distance in meters to nearest wall (float32 for Pi 5 memory efficiency)
        self.dist_map = (distance_transform_edt(occ == 0) * self.map_res).astype(np.float32)
        self.likelihood_map = np.exp(-0.5 * (self.dist_map / np.float32(self.sigma)) ** 2).astype(np.float32)
        # Wall cells have peak likelihood 1.0
        self.likelihood_map[occ == 1] = np.float32(1.0)

        # Candidate free-space poses with sufficient physical clearance from walls (true 2D 2x2 grid decimation)
        free_mask = (is_free == 1) & (self.dist_map >= self.min_clearance)
        decimated_mask = np.zeros_like(free_mask, dtype=bool)
        decimated_mask[::2, ::2] = free_mask[::2, ::2]
        valid_y, valid_x = np.where(decimated_mask)
        # Fallback if a very tiny map had zero cells on even (::2, ::2) coordinates
        if len(valid_x) == 0:
            valid_y, valid_x = np.where(free_mask)
        res_f32 = np.float32(self.map_res)
        self.cand_x = valid_x.astype(np.float32) * res_f32 + np.float32(self.map_origin_x)
        self.cand_y = valid_y.astype(np.float32) * res_f32 + np.float32(self.map_origin_y)
        self.map_loaded = True

    def _publish_loc_status(
        self,
        verified: bool,
        status: str,
        message: str,
        score: float = 0.0,
        net_score: float = 0.0,
        hit_ratio: float = 0.0,
        pass_through_ratio: float = 0.0,
        oob_ratio: float = 0.0,
        pose: tuple = None,
    ):
        payload = {
            'verified': bool(verified),
            'status': status,
            'map_name': self.map_name or '',
            'score': round(float(score), 3),
            'net_score': round(float(net_score), 3),
            'hit_ratio': round(float(hit_ratio), 3),
            'pass_through_ratio': round(float(pass_through_ratio), 3),
            'oob_ratio': round(float(oob_ratio), 3),
            'message': str(message),
            'ts': round(time.time(), 3),
        }
        if pose is not None:
            payload['pose'] = {
                'x': round(float(pose[0]), 3),
                'y': round(float(pose[1]), 3),
                'yaw_deg': round(math.degrees(float(pose[2])) % 360.0, 1),
            }
        self._last_loc_status = payload
        msg = String()
        msg.data = json.dumps(payload)
        self.loc_status_pub.publish(msg)

    def scan_callback(self, msg: LaserScan):
        self.latest_scan = msg
        self._schedule_startup_localizer()

    def _schedule_startup_localizer(self):
        """Schedules a one-shot startup localization once map and scan are ready."""
        if self.auto_on_startup and self.map_loaded and self.latest_scan is not None and not self.has_localized:
            if self.startup_timer is None:
                self.startup_timer = self.create_timer(0.5, self._run_startup_localizer)

    def _run_startup_localizer(self):
        """Executes one-shot startup localization with AMCL readiness check."""
        if self.startup_timer is not None:
            self.startup_timer.cancel()
            self.startup_timer = None

        if self.has_localized:
            return

        # Check if AMCL services are available (indicates AMCL lifecycle transition to ACTIVE)
        if not self.nomotion_client.service_is_ready():
            if not self.nomotion_client.wait_for_service(timeout_sec=0.2):
                self.get_logger().info("[AUTO_LOCALIZE] Waiting for Nav2 AMCL lifecycle activation...")
                # Reschedule retry in 0.5s
                self.startup_timer = self.create_timer(0.5, self._run_startup_localizer)
                return

        # Briefly prefer a full 360 scan (>=60 valid beams) before settling on minimum threshold
        if self.latest_scan is not None and self._startup_scan_waits < 4:
            ranges = np.array(self.latest_scan.ranges)
            valid_cnt = int(np.sum((ranges > max(0.16, self.latest_scan.range_min)) & (ranges < min(6.5, self.latest_scan.range_max)) & np.isfinite(ranges)))
            if valid_cnt < 60:
                self._startup_scan_waits += 1
                self.startup_timer = self.create_timer(0.25, self._run_startup_localizer)
                return

        success, log_msg = self.find_and_publish_global_pose()
        if success:
            self.has_localized = True
            self._startup_mismatch_count = 0
            # Start verification handshake to ensure AMCL locked on
            self.verification_attempts = 0
            self.verification_timer = self.create_timer(0.8, self._verify_amcl_lock)
        else:
            self._startup_mismatch_count += 1
            if self._startup_mismatch_count <= 2 or (self._startup_mismatch_count % 5 == 0):
                self.get_logger().warn(f"[AUTO_LOCALIZE] Localization blocked ({log_msg}); retrying in 2.0s...")
            retry_sec = 2.0 if (self._last_loc_status and self._last_loc_status.get('status') == 'MAP_MISMATCH') else 0.5
            self.startup_timer = self.create_timer(retry_sec, self._run_startup_localizer)

    def _verify_amcl_lock(self):
        """Verification handshake: confirms AMCL accepted pose and published TF."""
        if self.amcl_confirmed:
            if self.verification_timer is not None:
                self.verification_timer.cancel()
                self.verification_timer = None
            return

        self.verification_attempts += 1
        has_tf = False
        try:
            has_tf = self.tf_buffer.can_transform(
                'map', 'base_link', rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.08)
            )
        except Exception:
            pass

        if has_tf or self.amcl_confirmed:
            self.amcl_confirmed = True
            self.get_logger().info("=" * 72)
            self.get_logger().info("🎉 [AUTO_LOCALIZE] AMCL LOCKED ONTO PHYSICAL POSE!")
            self.get_logger().info("   Robot pose is stable and locked. Navigation ready.")
            self.get_logger().info("=" * 72)
            if self.verification_timer is not None:
                self.verification_timer.cancel()
                self.verification_timer = None
            return

        if self.verification_attempts in (2, 3) and not self.amcl_confirmed:
            # Re-send initial pose service if needed and prompt AMCL nomotion update
            if self.last_solved_msg is not None:
                self._send_set_initial_pose_srv(self.last_solved_msg)
            self._trigger_amcl_nomotion_update()
        elif self.verification_attempts >= 5:
            # Stand down verification loop after 4 seconds
            if self.verification_timer is not None:
                self.verification_timer.cancel()
                self.verification_timer = None

    def amcl_pose_cb(self, msg: PoseWithCovarianceStamped):
        if not self.amcl_confirmed:
            self.amcl_confirmed = True
            self.get_logger().info(
                f"[AUTO_LOCALIZE] 🎉 AMCL active pose confirmed: "
                f"X={msg.pose.pose.position.x:.2f}m, Y={msg.pose.pose.position.y:.2f}m"
            )
            if self.verification_timer is not None:
                self.verification_timer.cancel()
                self.verification_timer = None

    def relocalize_service_cb(self, request, response):
        """Service callback to manually or programmatically trigger global relocalization anytime."""
        self.amcl_confirmed = False
        success, msg = self.find_and_publish_global_pose()
        if success:
            self.has_localized = True
            self.verification_attempts = 0
            if self.verification_timer is not None:
                self.verification_timer.cancel()
            self.verification_timer = self.create_timer(0.8, self._verify_amcl_lock)
        response.success = success
        response.message = msg
        return response

    def _evaluate_scan_fit(self, px: float, py: float, yaw: float, local_x: np.ndarray, local_y: np.ndarray, ranges: np.ndarray, beam_weights: np.ndarray):
        """Evaluates endpoint wall likelihood, wall hit ratio, raycast pass-through violations, and out-of-bounds ratio."""
        cy = math.cos(yaw)
        sy = math.sin(yaw)
        rx = cy * local_x - sy * local_y
        ry = sy * local_x + cy * local_y

        gx = ((px + rx - self.map_origin_x) / self.map_res).astype(np.int32)
        gy = ((py + ry - self.map_origin_y) / self.map_res).astype(np.int32)
        in_b = (gx >= 0) & (gx < self.map_w) & (gy >= 0) & (gy < self.map_h)
        gx_c = np.clip(gx, 0, self.map_w - 1)
        gy_c = np.clip(gy, 0, self.map_h - 1)

        lk = self.likelihood_map[gy_c, gx_c].copy()
        lk[~in_b] = 0.0
        score = float(np.average(lk, weights=beam_weights))

        ep_dist = np.full(len(ranges), 99.0, dtype=np.float32)
        ep_dist[in_b] = self.dist_map[gy[in_b], gx[in_b]]
        hit_ratio = float(np.mean(ep_dist <= self.hit_tolerance_m))
        oob_ratio = float(np.mean(~in_b))

        # Vectorized raycast pass-through check: step long beams (>0.36m) at <= map_res (<=0.05m) so thin walls aren't skipped
        long_mask = ranges > 0.36
        if self.occ_grid is not None and np.any(long_mask):
            long_idx = np.where(long_mask)[0]
            long_ranges = ranges[long_idx]
            r_stop = np.maximum(0.20, long_ranges - 0.18)
            span = np.maximum(0.0, r_stop - 0.18)
            max_span = float(np.max(span))
            step_m = min(0.05, max(0.01, float(self.map_res)))
            n_steps = max(16, int(math.ceil(max_span / step_m)) + 1)
            ts = np.linspace(0.0, 1.0, n_steps, dtype=np.float32)[None, :]
            r_samples = np.float32(0.18) + ts * span[:, None]
            ux = (rx[long_idx] / np.maximum(long_ranges, 1e-6))[:, None]
            uy = (ry[long_idx] / np.maximum(long_ranges, 1e-6))[:, None]
            sx = ((px + r_samples * ux - self.map_origin_x) / self.map_res).astype(np.int32)
            sy_idx = ((py + r_samples * uy - self.map_origin_y) / self.map_res).astype(np.int32)
            sin_b = (sx >= 0) & (sx < self.map_w) & (sy_idx >= 0) & (sy_idx < self.map_h)
            hit_wall_along = self.occ_grid[np.clip(sy_idx, 0, self.map_h - 1), np.clip(sx, 0, self.map_w - 1)] & sin_b
            beam_viol = np.any(hit_wall_along, axis=1)
            pass_through_ratio = float(np.sum(beam_viol) / max(1, len(long_idx)))
        else:
            pass_through_ratio = 0.0

        net_score = score * max(0.0, 1.0 - pass_through_ratio)
        return score, hit_ratio, pass_through_ratio, oob_ratio, net_score

    def find_and_publish_global_pose(self):
        """Executes vectorized correlative scan matching, verifies map consistency, and publishes /initialpose."""
        if not self.map_loaded or self.dist_map is None:
            self.get_logger().warn("[AUTO_LOCALIZE] Cannot localize: Map not loaded yet.")
            self._publish_loc_status(verified=False, status='MAP_MISSING', message='Map not loaded yet.')
            return False, "Map not loaded yet."

        if self.latest_scan is None:
            self.get_logger().warn("[AUTO_LOCALIZE] Cannot localize: No LiDAR scan received yet.")
            self._publish_loc_status(verified=False, status='SCAN_MISSING', message='No LiDAR scan received yet.')
            return False, "No LiDAR scan received yet."

        if self.cand_x is None or len(self.cand_x) == 0:
            self.get_logger().error("[AUTO_LOCALIZE] Loaded map has zero valid free-space candidate poses.")
            self._publish_loc_status(verified=False, status='MAP_MISMATCH', message='Map has no navigable free space.')
            return False, "Map has no valid free space."

        scan = self.latest_scan
        ranges = np.array(scan.ranges)
        angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment

        # Filter valid physical range returns (exclude chassis self-reflections < 0.16m)
        valid = (ranges > max(0.16, scan.range_min)) & (ranges < min(6.5, scan.range_max)) & np.isfinite(ranges)
        ranges = ranges[valid]
        angles = angles[valid]

        if len(ranges) < 30:
            self.get_logger().warn("[AUTO_LOCALIZE] Scan has too few valid beams (<30) to localize.")
            self._publish_loc_status(verified=False, status='SCAN_MISSING', message='Scan has too few valid beams (<30).')
            return False, "Scan has too few valid beams."

        # Subsample to 120 points for high speed (<100ms) with dense coverage
        step = max(1, len(ranges) // 120)
        ranges = ranges[::step]
        angles = angles[::step]

        local_x = (ranges * np.cos(angles)).astype(np.float32)
        local_y = (ranges * np.sin(angles)).astype(np.float32)
        ranges = ranges.astype(np.float32)
        beam_weights = np.clip(ranges / np.float32(1.5), np.float32(0.6), np.float32(1.4)).astype(np.float32)
        beam_weights_norm = (beam_weights / np.sum(beam_weights)).astype(np.float32)

        t0 = time.time()

        # Vectorized Coarse Scan Matching across all candidate locations and 72 yaws (chunked float32/int32)
        cand_yaws_f32 = self.cand_yaws.astype(np.float32)
        c_y = np.cos(cand_yaws_f32)[:, None]
        s_y = np.sin(cand_yaws_f32)[:, None]
        rot_x = c_y * local_x[None, :] - s_y * local_y[None, :]
        rot_y = s_y * local_x[None, :] + c_y * local_y[None, :]

        cand_x_f32 = np.asarray(self.cand_x, dtype=np.float32)
        cand_y_f32 = np.asarray(self.cand_y, dtype=np.float32)
        n_cands = len(cand_x_f32)
        inv_res = np.float32(1.0 / self.map_res)
        ox_f32 = np.float32(self.map_origin_x)
        oy_f32 = np.float32(self.map_origin_y)
        chunk_sz = 4096
        scores_buf = np.empty(n_cands, dtype=np.float32)
        top_k_per_yaw = 4
        min_peak_sep_sq = 0.25  # 0.50m spatial separation between retained peaks per yaw
        pool_size = min(n_cands, 64)

        coarse_peaks = []
        for yi in range(len(cand_yaws_f32)):
            rx = rot_x[yi]
            ry = rot_y[yi]
            for s0 in range(0, n_cands, chunk_sz):
                s1 = min(n_cands, s0 + chunk_sz)
                cx_c = cand_x_f32[s0:s1]
                cy_c = cand_y_f32[s0:s1]
                gx = ((cx_c[:, None] + rx[None, :] - ox_f32) * inv_res).astype(np.int32)
                gy = ((cy_c[:, None] + ry[None, :] - oy_f32) * inv_res).astype(np.int32)

                in_b = (gx >= 0) & (gx < self.map_w) & (gy >= 0) & (gy < self.map_h)
                np.clip(gx, 0, self.map_w - 1, out=gx)
                np.clip(gy, 0, self.map_h - 1, out=gy)

                lk = self.likelihood_map[gy, gx].astype(np.float32, copy=True)
                lk *= in_b
                scores_buf[s0:s1] = lk @ beam_weights_norm

            if pool_size < n_cands:
                top_pool = np.argpartition(scores_buf, -pool_size)[-pool_size:]
            else:
                top_pool = np.arange(n_cands)
            top_sorted = top_pool[np.argsort(scores_buf[top_pool])[::-1]]

            picked = []
            yaw_val = float(cand_yaws_f32[yi])
            for idx_cand in top_sorted:
                px_val = float(cand_x_f32[idx_cand])
                py_val = float(cand_y_f32[idx_cand])
                if all(((px_val - px0) ** 2 + (py_val - py0) ** 2) >= min_peak_sep_sq for px0, py0 in picked):
                    picked.append((px_val, py_val))
                    coarse_peaks.append((float(scores_buf[idx_cand]), px_val, py_val, yaw_val))
                    if len(picked) >= top_k_per_yaw:
                        break

        if not coarse_peaks:
            self.get_logger().error("[AUTO_LOCALIZE] Global localization failed to converge.")
            self._publish_loc_status(verified=False, status='MAP_MISMATCH', message='Global search failed.')
            return False, "Global search failed."

        # Rank top coarse hypotheses using raycast-consistent net score so symmetric openings don't fool selection
        coarse_peaks.sort(key=lambda item: item[0], reverse=True)
        best_coarse_net = -1.0
        best_pose = None
        best_score = -1.0
        best_coarse_pt = 1.0
        best_valid_net = -1.0
        best_valid_pose = None
        best_valid_score = -1.0
        for _raw_sc, cx, cy, cyaw in coarse_peaks[:24]:
            sc, _, pt, _, nsc = self._evaluate_scan_fit(cx, cy, cyaw, local_x, local_y, ranges, beam_weights)
            if pt <= self.max_pass_through_ratio and nsc > best_valid_net:
                best_valid_net = nsc
                best_valid_score = sc
                best_valid_pose = (cx, cy, cyaw)
            if nsc > best_coarse_net:
                best_coarse_net = nsc
                best_score = sc
                best_pose = (cx, cy, cyaw)
                best_coarse_pt = pt

        if best_valid_pose is not None:
            best_coarse_net = best_valid_net
            best_score = best_valid_score
            best_pose = best_valid_pose
            best_coarse_pt = 0.0  # guaranteed <= self.max_pass_through_ratio

        # Fine Grid Refinement (0.02m spatial step over +-0.10m, 1.5 deg angular step over +-10.5 deg)
        bx, by, byaw = best_pose
        fine_x = np.linspace(bx - 0.10, bx + 0.10, 11)
        fine_y = np.linspace(by - 0.10, by + 0.10, 11)
        fine_yaws = np.linspace(byaw - np.radians(10.5), byaw + np.radians(10.5), 15)

        px_grid, py_grid = np.meshgrid(fine_x, fine_y, indexing='ij')
        px_flat = px_grid.ravel().astype(np.float32)
        py_flat = py_grid.ravel().astype(np.float32)
        test_gx = ((px_flat - ox_f32) * inv_res).astype(np.int32)
        test_gy = ((py_flat - oy_f32) * inv_res).astype(np.int32)
        in_grid = (test_gx >= 0) & (test_gx < self.map_w) & (test_gy >= 0) & (test_gy < self.map_h)
        clear_ok = np.zeros(len(px_flat), dtype=bool)
        if np.any(in_grid):
            # Enforce strict clearance during fine refinement (never drift into walls)
            clear_ok[in_grid] = self.dist_map[test_gy[in_grid], test_gx[in_grid]] >= 0.20
        px_cand = px_flat[clear_ok]
        py_cand = py_flat[clear_ok]

        fine_candidates = []
        if len(px_cand) > 0:
            for yaw in fine_yaws:
                c_y_f = np.float32(math.cos(float(yaw)))
                s_y_f = np.float32(math.sin(float(yaw)))
                rot_x_f = local_x * c_y_f - local_y * s_y_f
                rot_y_f = local_x * s_y_f + local_y * c_y_f

                gx = ((px_cand[:, None] + rot_x_f[None, :] - ox_f32) * inv_res).astype(np.int32)
                gy = ((py_cand[:, None] + rot_y_f[None, :] - oy_f32) * inv_res).astype(np.int32)
                in_b = (gx >= 0) & (gx < self.map_w) & (gy >= 0) & (gy < self.map_h)
                np.clip(gx, 0, self.map_w - 1, out=gx)
                np.clip(gy, 0, self.map_h - 1, out=gy)
                lk = self.likelihood_map[gy, gx].astype(np.float32, copy=True)
                lk *= in_b
                scores = lk @ beam_weights_norm
                for idx_c, sc_val in enumerate(scores):
                    fine_candidates.append((float(sc_val), float(px_cand[idx_c]), float(py_cand[idx_c]), float(yaw)))

        fine_candidates.sort(key=lambda item: item[0], reverse=True)

        has_valid_pose = (best_coarse_pt <= self.max_pass_through_ratio)
        refined_best_net = best_coarse_net if has_valid_pose else -1.0
        refined_pose = best_pose
        fallback_best_net = best_coarse_net
        fallback_pose = best_pose

        for idx_f, (raw_sc, px, py, yaw) in enumerate(fine_candidates):
            if has_valid_pose and raw_sc <= refined_best_net:
                break
            if not has_valid_pose and idx_f >= 24:
                break
            _sc, _hr, pt, _oob, nsc = self._evaluate_scan_fit(
                px, py, yaw, local_x, local_y, ranges, beam_weights
            )
            if pt <= self.max_pass_through_ratio:
                if not has_valid_pose or nsc > refined_best_net:
                    has_valid_pose = True
                    refined_best_net = nsc
                    refined_pose = (px, py, yaw)
            elif not has_valid_pose and nsc > fallback_best_net:
                fallback_best_net = nsc
                fallback_pose = (px, py, yaw)

        if not has_valid_pose:
            refined_pose = fallback_pose

        elapsed_ms = (time.time() - t0) * 1000.0
        final_x, final_y, final_yaw = refined_pose
        yaw_deg = math.degrees(final_yaw) % 360.0

        # Authoritative map-consistency verification gate
        final_score, hit_ratio, pass_through_ratio, oob_ratio, net_score = self._evaluate_scan_fit(
            final_x, final_y, final_yaw, local_x, local_y, ranges, beam_weights
        )

        reject_reasons = []
        if final_score < self.min_match_score:
            reject_reasons.append(f"score {final_score:.3f} < {self.min_match_score:.2f}")
        if net_score < self.min_net_score:
            reject_reasons.append(f"net_score {net_score:.3f} < {self.min_net_score:.2f}")
        if hit_ratio < self.min_hit_ratio:
            reject_reasons.append(f"hit_ratio {hit_ratio:.2f} < {self.min_hit_ratio:.2f}")
        if pass_through_ratio > self.max_pass_through_ratio:
            reject_reasons.append(f"wall_pass_through {pass_through_ratio:.2f} > {self.max_pass_through_ratio:.2f}")
        if oob_ratio > self.max_oob_ratio:
            reject_reasons.append(f"out_of_bounds {oob_ratio:.2f} > {self.max_oob_ratio:.2f}")

        if reject_reasons:
            reason_summary = ", ".join(reject_reasons)
            err_msg = (
                f"MAP_MISMATCH: Live LiDAR scan does not match active map '{self.map_name or 'unknown'}' "
                f"({reason_summary}). Load the correct map before navigating."
            )
            self._publish_loc_status(
                verified=False,
                status='MAP_MISMATCH',
                message=err_msg,
                score=final_score,
                net_score=net_score,
                hit_ratio=hit_ratio,
                pass_through_ratio=pass_through_ratio,
                oob_ratio=oob_ratio,
                pose=refined_pose,
            )
            if self._startup_mismatch_count <= 2 or (self._startup_mismatch_count % 5 == 0):
                self.get_logger().error("=" * 72)
                self.get_logger().error(f"[AUTO_LOCALIZE] ❌ {err_msg}")
                self.get_logger().error(f"  Best rejected candidate: X={final_x:.3f}m, Y={final_y:.3f}m, Yaw={yaw_deg:.1f}° ({elapsed_ms:.1f}ms)")
                self.get_logger().error("=" * 72)
            return False, err_msg

        # Construct PoseWithCovarianceStamped aligned with Pi sensor clock (avoids Laptop->Pi future TF extrapolation)
        msg = PoseWithCovarianceStamped()
        pose_stamp = None
        try:
            odom_tf = self.tf_buffer.lookup_transform(
                'odom', 'base_link', Time(), timeout=Duration(seconds=0.05)
            )
            pose_stamp = odom_tf.header.stamp
        except Exception:
            pose_stamp = Time().to_msg()
        msg.header.stamp = pose_stamp
        msg.header.frame_id = 'map'

        msg.pose.pose.position.x = float(final_x)
        msg.pose.pose.position.y = float(final_y)
        msg.pose.pose.position.z = 0.0

        q = euler_to_quaternion(final_yaw)
        msg.pose.pose.orientation.x = q[0]
        msg.pose.pose.orientation.y = q[1]
        msg.pose.pose.orientation.z = q[2]
        msg.pose.pose.orientation.w = q[3]

        # Tightly bound confident covariance
        cov = [0.0] * 36
        cov[0] = 0.04    # X variance (0.2m std dev)
        cov[7] = 0.04    # Y variance (0.2m std dev)
        cov[35] = 0.03   # Yaw variance (~10 deg std dev)
        msg.pose.covariance = cov

        self.last_solved_msg = msg
        # Dispatch via /set_initial_pose service OR /initialpose topic (never duplicate both)
        if self._send_set_initial_pose_srv(msg):
            dispatch_note = "Initial pose dispatched via /set_initial_pose service. AMCL filter active."
        else:
            self._self_publishing_initial_pose = True
            try:
                self.initial_pose_pub.publish(msg)
            finally:
                self._self_publishing_initial_pose = False
            dispatch_note = "Initial pose published to /initialpose (TRANSIENT_LOCAL latched). AMCL filter active."

        # Trigger AMCL no-motion update so particle filter updates weights immediately
        self._trigger_amcl_nomotion_update()

        log_str = (
            f"[AUTO_LOCALIZE] ✅ GLOBAL LOCALIZATION SOLVED! "
            f"Physical Pose: X={final_x:.3f}m, Y={final_y:.3f}m, Yaw={yaw_deg:.1f}° | "
            f"Score={final_score:.3f} Net={net_score:.3f} Hit={hit_ratio:.2f} PassViol={pass_through_ratio:.2f} | "
            f"Solved in {elapsed_ms:.1f}ms"
        )
        self._publish_loc_status(
            verified=True,
            status='VERIFIED',
            message=log_str,
            score=final_score,
            net_score=net_score,
            hit_ratio=hit_ratio,
            pass_through_ratio=pass_through_ratio,
            oob_ratio=oob_ratio,
            pose=refined_pose,
        )
        self.get_logger().info("=" * 72)
        self.get_logger().info(log_str)
        self.get_logger().info(f"  {dispatch_note}")
        self.get_logger().info("=" * 72)

        return True, log_str

    def _send_set_initial_pose_srv(self, pose_msg: PoseWithCovarianceStamped) -> bool:
        """Calls /set_initial_pose service if AMCL provides it. Returns True if dispatched."""
        try:
            if self.set_initial_pose_client.service_is_ready():
                req = SetInitialPose.Request()
                req.pose = pose_msg
                self.set_initial_pose_client.call_async(req)
                return True
        except Exception:
            pass
        return False

    def _estop_cb(self, msg: Bool):
        """Clear latched MAP_MISMATCH startup retry loop when operator explicitly clears fault."""
        if msg.data:
            return
        if (
            self._last_loc_status
            and self._last_loc_status.get('status') in ('MAP_MISMATCH', 'SCAN_MISSING')
        ):
            if self.startup_timer is not None:
                self.startup_timer.cancel()
                self.startup_timer = None
            self._startup_mismatch_count = 0
            self.has_localized = True
            self._publish_loc_status(
                verified=False,
                status='PENDING',
                message='Fault cleared; manual repositioning enabled. Click Re-Localize or set initial pose when ready.',
            )

    def _external_initial_pose_cb(self, msg: PoseWithCovarianceStamped):
        """Pause startup auto-localizer and clear MAP_MISMATCH when operator sets manual /initialpose."""
        if self._self_publishing_initial_pose:
            return
        if self.last_solved_msg is not None:
            dx = abs(msg.pose.pose.position.x - self.last_solved_msg.pose.pose.position.x)
            dy = abs(msg.pose.pose.position.y - self.last_solved_msg.pose.pose.position.y)
            if (
                msg.header.stamp.sec == self.last_solved_msg.header.stamp.sec
                and msg.header.stamp.nanosec == self.last_solved_msg.header.stamp.nanosec
                and dx < 1e-4
                and dy < 1e-4
            ):
                return
        if self.startup_timer is not None:
            self.startup_timer.cancel()
            self.startup_timer = None
        self.has_localized = True
        self.amcl_confirmed = True
        self._startup_mismatch_count = 0
        self._publish_loc_status(
            verified=True,
            status='VERIFIED',
            message='Manual initial pose applied; auto-localizer startup loop paused.',
        )

    def _trigger_amcl_nomotion_update(self):
        """Calls AMCL's /request_nomotion_update service to converge particles immediately."""
        try:
            if self.nomotion_client.service_is_ready():
                req = Empty.Request()
                self.nomotion_client.call_async(req)
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = AMRAutoLocalizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
