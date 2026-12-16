import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, QoSDurabilityPolicy, QoSHistoryPolicy, QoSReliabilityPolicy
from rclpy.time import Time
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry, Path, OccupancyGrid
from geometry_msgs.msg import Twist, PoseStamped, Point, PoseWithCovarianceStamped
from std_msgs.msg import String, Bool
from std_srvs.srv import Trigger
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker, MarkerArray
import tf2_ros
from tf2_ros import Buffer, TransformListener, TransformException
import math
import json
import os
import time
import heapq
from typing import Optional
import yaml

import numpy as np
from scipy.spatial import KDTree
from scipy.ndimage import binary_dilation, distance_transform_edt
from PIL import Image

from agv_navigation.map_paths import (
    resolve_graph_json,
    resolve_map_image_from_yaml,
    resolve_map_yaml,
)
from agv_navigation.ml_control import (
    MPPITunerRuntime,
    build_tuner_observation,
)
from agv_navigation.ml_perception import (
    CLASS_CLUTTER,
    CLASS_NAMES,
    CLASS_PERSON,
    CLASS_WALL,
    DriftDetectorRuntime,
    PerceptionPipeline,
)
from agv_navigation.ml_perception.edge_cost_runtime import EdgeCostRuntime
try:
    from agv_navigation.scurve_profiler import DifferentialSCurveFilter, SCurveLimits
except ImportError:
    from .scurve_profiler import DifferentialSCurveFilter, SCurveLimits


class RouteRunner(Node):
    def __init__(self):
        super().__init__('route_runner')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.path_pub = self.create_publisher(Path, '/agv_dense_path', 10)  # Publish dense path for RViz
        # Mission progress publisher: JSON string of {current, total, goal_node, state}
        self.mission_pub = self.create_publisher(String, '/mission_progress', 10)
        # App bridge: publish nav state so the Flutter / web dashboard can display it
        self.agv_state_pub = self.create_publisher(String, '/agv_state', 10)
        # ML obstacle visualization, telemetry, and bridge alert publishers
        self.obs_marker_pub = self.create_publisher(MarkerArray, '/agv_obstacle_markers', 10)
        self.obs_alert_pub = self.create_publisher(String, '/obstacle_alert', 10)
        self.ml_obs_pub = self.create_publisher(String, '/agv_obstacles_ml', 10)
        self.health_ml_pub = self.create_publisher(String, '/agv_health_ml', 10)
        self.mppi_tuner_pub = self.create_publisher(String, '/agv_mppi_tuner', 10)
        self._last_tuner_pub_time = 0.0

        # Subscribers
        self.odom_sub = self.create_subscription(Odometry, '/odometry/filtered', self.odom_callback, 10)
        self.amcl_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self._amcl_pose_callback, 10
        )
        self.goal_sub = self.create_subscription(PoseStamped, '/goal_pose', self.goal_callback, 10)
        self.goal_sub_alt = self.create_subscription(PoseStamped, '/goal', self.goal_callback, 10)
        self.goal_sub_mb = self.create_subscription(PoseStamped, '/move_base_simple/goal', self.goal_callback, 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data)
        # Multi-goal sequence subscriber: expects JSON array of node IDs e.g. '["N5","N12","N40"]'
        self.seq_sub = self.create_subscription(String, '/goal_sequence', self.sequence_callback, 10)
        # App bridge: emergency-stop command from Flutter / web dashboard
        self.estop_sub = self.create_subscription(
            Bool, '/agv_estop', self._estop_callback, 10)
        # 50 Hz drive watchdog stall/encoder-disconnect latch
        self.motor_fault_sub = self.create_subscription(
            String, '/motor_fault', self._motor_fault_callback, 10)
        # Live ML model hot-reload hook (triggered after dataset_trainer_agent exports better weights)
        self.reload_ml_sub = self.create_subscription(
            String, '/ml_pipeline/reload_models', self._reload_ml_models_cb, 10)
        # Deterministic AMCL covariance guard auto-relocalization client
        self._relocalize_client = self.create_client(Trigger, '/trigger_auto_relocalization')

        # TF Buffer and Listener on its own dedicated node/spin thread so heavy control loops never starve /tf
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, None, spin_thread=True)
        self.using_map_tf = False

        # Load the graph — check active map, warehouse_graph, or map candidates
        self.declare_parameter('map_name', '')
        map_name_param = self.get_parameter('map_name').get_parameter_value().string_value.strip()

        # Static map occupancy grid for filtering ghost dynamic obstacles
        self.static_map_data = None
        self._static_occ_grid = None
        self.static_map_resolution = 0.05
        self.static_map_origin_x = 0.0
        self.static_map_origin_y = 0.0
        self.static_map_width = 0
        self.static_map_height = 0
        self.static_wall_mask = None
        self._static_wall_edt = None
        self._load_static_map_file(map_name_param)

        latched_map_qos = QoSProfile(
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE
        )
        self.map_sub = self.create_subscription(OccupancyGrid, '/map', self.map_callback, latched_map_qos)
        self.loc_status_sub = self.create_subscription(String, '/localization_status', self._localization_status_callback, latched_map_qos)

        self.map_path = resolve_graph_json(
            map_name_param,
            fallbacks=('warehouse_graph', 'warehouse_map_graph', 'warehouse_01_graph'),
        )

        if not self.map_path:
            raise FileNotFoundError(f"Could not find valid graph file for '{map_name_param}'")

        raw_loaded_name = map_name_param or os.path.splitext(os.path.basename(self.map_path))[0]
        norm_loaded = raw_loaded_name.strip().lower()
        for suf in ('_graph.json', '.json', '.yaml', '.yml', '_graph'):
            if norm_loaded.endswith(suf):
                norm_loaded = norm_loaded[: -len(suf)]
                break
        if norm_loaded in ('warehouse', 'warehouse_graph'):
            norm_loaded = 'warehouse_map'
        self._loaded_map_name = norm_loaded or raw_loaded_name

        with open(self.map_path, 'r') as f:
            raw_data = json.load(f)

        self.map_data = {}
        for node in raw_data.get("nodes", []):
            node_entry = {
                "x": node["x"],
                "y": node["y"],
                "edges": []
            }
            if "clearance" in node:
                node_entry["clearance"] = float(node["clearance"])
            self.map_data[node["id"]] = node_entry

        for edge in raw_data.get("edges", []):
            from_node = edge["from"]
            to_node = edge["to"]
            base_cost = float(edge.get("base_cost", edge.get("cost", 1.0)))
            raw_mult = edge.get("congestion_multiplier", None)
            cong_mult = float(raw_mult) if raw_mult is not None else None
            if from_node in self.map_data:
                self.map_data[from_node]["edges"].append({
                    "to_node": to_node,
                    "base_cost": base_cost,
                    "distance_m": base_cost,
                    "congestion_multiplier": cong_mult,
                })

        # Fix Graph Connectivity: Ensure all edges are bidirectional!
        for node_id, data in list(self.map_data.items()):
            for edge in list(data["edges"]):
                target_id = edge["to_node"]
                base_cost = edge["base_cost"]
                cong_mult = edge.get("congestion_multiplier", None)
                if target_id in self.map_data:
                    target_edges = self.map_data[target_id]["edges"]
                    if not any(e["to_node"] == node_id for e in target_edges):
                        target_edges.append({
                            "to_node": node_id,
                            "base_cost": base_cost,
                            "distance_m": base_cost,
                            "congestion_multiplier": cong_mult,
                        })

        # Build KD-Tree for O(log N) fast node snapping
        self.node_ids = list(self.map_data.keys())
        self.node_coords = np.array([[self.map_data[nid]["x"], self.map_data[nid]["y"]] for nid in self.node_ids])
        self.node_kdtree = KDTree(self.node_coords) if len(self.node_coords) > 0 else None

        # Navigation state machine: IDLE, PLANNING, NAVIGATING, YIELDING, RECOVERY
        self.state = "IDLE"
        self._estop_active = False
        self._motor_stall_active = False
        self._motor_stall_reason = ""
        self.actual_w = 0.0
        self._is_pivoting = False
        self.last_pub_v = 0.0
        self.last_pub_w = 0.0

        # Diagnostic rate-limiters & tracking
        self._last_block_log_time = 0.0
        self._last_turn_log_time = 0.0
        self._last_dyn_log_time = 0.0
        self._last_mppi_evade_log_time = 0.0
        self._last_pose_log_time = 0.0
        self.last_snapped_node = None

        # Path storage
        self.path_plan = []            # Dense (x, y, theta) waypoints
        self.current_target_index = 0
        self.node_path = []            # Dijkstra node sequence (may be LoS string-pulled)
        self._unpruned_node_path = []  # Full unpruned topological Dijkstra node sequence
        self.target_node = None        # Final goal node

        # Multi-goal mission queue
        self.goal_queue = []           # List of (goal_x, goal_y) tuples to visit in order
        self.mission_total = 0         # Total goals in the current mission
        self.mission_current = 0       # Index of the goal currently being executed (1-based)
        self._internal_seq_dispatch = False

        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0
        self.odom_ready = False

        # Obstacles & ML Perception State
        self.obstacles = np.array([])  # Static and dynamic points in map frame
        self.prev_obstacle_clusters = []
        self.dynamic_obstacles = []    # List of dicts for PERSON / moving obstacles with pred_traj & pred_std
        self.clutter_obstacles = []    # List of dicts for stationary CLUTTER obstacles
        self.ml_obstacles = []         # Full TrackedObstacle list from PerceptionPipeline
        self.last_scan_time = None
        self._last_ml_infer_ms = 0.0
        self._last_obs_alert_text = ""
        self._last_obs_alert_pub_time = 0.0
        self._obs_age_map = {}
        self._obs_start_pos_map = {}
        self._obs_vel_map = {}

        # Traffic & Re-routing parameters
        self.yield_timeout = 4.0       # Seconds to wait for transient dynamic obstacles before re-routing
        self.yield_timeout_static = 1.0  # Fast reroute timeout (1.0s) for stationary unmapped blockages
        self.yield_timeout_dynamic = 4.0 # Timeout (4.0s) for dynamic moving obstacles
        self.yield_start_time = None
        self._yield_clear_ticks = 0
        self._yield_dwell_ticks = 5    # Rescaled below by control_rate_hz (~0.5s)
        self._yield_resume_time = None
        self._yield_resume_pos = None
        self._obstacle_blocking_path = False
        self.blocked_edges = {}        # {(u, v): (original_cost, restore_timestamp)}

        # Physical dimensions & Safe navigation clearances (22cm robot diameter)
        self.robot_radius = 0.11       # Cylinder radius 0.11m (diameter 0.22m)
        self.collision_radius = 0.145  # Hard safety clearance (0.135m wheel lateral reach + 0.01m margin)
        self.min_passable_gap = 0.35   # Minimum passage width for 22cm robot (0.22m + 0.13m corridor margin)

        # Declare configurable navigation parameters (auto-adapts for Physical Hardware vs Simulation)
        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', False)
        self.use_sim_time = self.get_parameter('use_sim_time').value

        # Canonical unscaled defaults: HW (0.28/0.20/0.45 -> 70% cap 0.196/0.140) vs Sim (0.75/0.45/1.80 -> 70% cap 0.525/0.315)
        default_v_max = 0.75 if self.use_sim_time else 0.28
        default_cruise_v = 0.45 if self.use_sim_time else 0.20
        default_min_v = 0.08 if self.use_sim_time else 0.04
        default_w_max = 1.80 if self.use_sim_time else 0.45
        default_lookahead = 0.75 if self.use_sim_time else 0.25
        default_accel_v = 0.60 if self.use_sim_time else 0.25
        default_decel_v = 0.90 if self.use_sim_time else 0.38
        default_accel_w = 1.60 if self.use_sim_time else 0.90
        default_jerk_v = 1.5 if self.use_sim_time else 0.55
        default_jerk_w = 4.0 if self.use_sim_time else 1.8
        default_preview_min = 0.50 if self.use_sim_time else 0.35
        default_preview_max = 1.20 if self.use_sim_time else 0.95
        default_lat_accel = 0.45 if self.use_sim_time else 0.16
        default_w_vel = 6.0 if self.use_sim_time else 18.0
        default_kp_h = 1.40 if self.use_sim_time else 0.90
        default_standoff = 0.50 if self.use_sim_time else 0.30
        default_crit_prox = 0.20 if self.use_sim_time else 0.18
        default_noise_v = 0.30 if self.use_sim_time else 0.04
        default_noise_w = 0.50 if self.use_sim_time else 0.24
        default_dyn_rep = 0.65 if self.use_sim_time else 0.42
        default_evasion_r = 1.20 if self.use_sim_time else 0.80
        default_swerve_str = 0.35 if self.use_sim_time else 0.15

        self.declare_parameter('speed_cap_ratio', 0.70)
        self.declare_parameter('control_rate_hz', 10.0)
        self.declare_parameter('enable_scurve', True)
        self.declare_parameter('max_linear_speed', default_v_max)
        self.declare_parameter('cruise_linear_speed', default_cruise_v)
        self.declare_parameter('min_linear_speed', default_min_v)
        self.declare_parameter('max_angular_speed', default_w_max)
        self.declare_parameter('lookahead_dist', default_lookahead)
        self.declare_parameter('accel_lim_v', default_accel_v)
        self.declare_parameter('decel_lim_v', default_decel_v)
        self.declare_parameter('accel_lim_w', default_accel_w)
        self.declare_parameter('jerk_lim_v', default_jerk_v)
        self.declare_parameter('jerk_lim_w', default_jerk_w)
        self.declare_parameter('preview_min_m', default_preview_min)
        self.declare_parameter('preview_max_m', default_preview_max)
        self.declare_parameter('lat_accel_max', default_lat_accel)
        self.declare_parameter('open_front_clear_m', 0.90)
        self.declare_parameter('open_lat_clear_m', 0.35)
        self.declare_parameter('open_curv_max', 1.50)
        self.declare_parameter('pivot_enter_open_deg', 52.0)
        self.declare_parameter('pivot_enter_tight_deg', 28.0)
        self.declare_parameter('pivot_exit_open_deg', 18.0)
        self.declare_parameter('pivot_exit_tight_deg', 14.0)
        self.declare_parameter('w_vel', default_w_vel)
        self.declare_parameter('w_vel_overshoot', 12.0)
        self.declare_parameter('kp_heading', default_kp_h)
        self.declare_parameter('safe_standoff', default_standoff)
        self.declare_parameter('critical_proximity', default_crit_prox)
        self.declare_parameter('goal_arrival_tolerance', 0.08)

        self.speed_cap_ratio = max(0.0, min(1.0, float(self.get_parameter('speed_cap_ratio').value)))
        self.control_rate_hz = max(10.0, min(20.0, float(self.get_parameter('control_rate_hz').value)))
        self.enable_scurve = bool(self.get_parameter('enable_scurve').value)
        self._raw_v_max = max(0.0, float(self.get_parameter('max_linear_speed').value))
        self._raw_cruise_v = max(0.0, float(self.get_parameter('cruise_linear_speed').value))
        self.min_linear_speed = float(self.get_parameter('min_linear_speed').value)
        self.v_min = 0.0
        self.w_max = float(self.get_parameter('max_angular_speed').value)
        self.lookahead_dist = float(self.get_parameter('lookahead_dist').value)
        self.accel_lim_v = float(self.get_parameter('accel_lim_v').value)
        self.decel_lim_v = float(self.get_parameter('decel_lim_v').value)
        self.accel_lim_w = float(self.get_parameter('accel_lim_w').value)
        self.jerk_lim_v = max(0.0, float(self.get_parameter('jerk_lim_v').value))
        self.jerk_lim_w = max(0.0, float(self.get_parameter('jerk_lim_w').value))
        self.preview_min_m = max(0.10, float(self.get_parameter('preview_min_m').value))
        self.preview_max_m = max(self.preview_min_m, float(self.get_parameter('preview_max_m').value))
        self.lat_accel_max = max(0.01, float(self.get_parameter('lat_accel_max').value))
        self.open_front_clear_m = max(0.20, float(self.get_parameter('open_front_clear_m').value))
        self.open_lat_clear_m = max(0.15, float(self.get_parameter('open_lat_clear_m').value))
        self.open_curv_max = max(0.05, float(self.get_parameter('open_curv_max').value))
        self.pivot_enter_open_deg = float(self.get_parameter('pivot_enter_open_deg').value)
        self.pivot_enter_tight_deg = float(self.get_parameter('pivot_enter_tight_deg').value)
        self.pivot_exit_open_deg = float(self.get_parameter('pivot_exit_open_deg').value)
        self.pivot_exit_tight_deg = float(self.get_parameter('pivot_exit_tight_deg').value)
        self.w_vel = max(0.0, float(self.get_parameter('w_vel').value))
        self.w_vel_overshoot = max(0.0, float(self.get_parameter('w_vel_overshoot').value))
        self.kp_heading = float(self.get_parameter('kp_heading').value)
        self.safe_standoff = float(self.get_parameter('safe_standoff').value)
        self.critical_proximity = float(self.get_parameter('critical_proximity').value)
        self.goal_arrival_tolerance = float(self.get_parameter('goal_arrival_tolerance').value)

        # Immutable nominal speed & lookahead ceilings with canonical 70% cap
        self._base_v_max = self.speed_cap_ratio * self._raw_v_max
        self._base_cruise_v = min(self._base_v_max, self.speed_cap_ratio * self._raw_cruise_v)
        self._base_lookahead_dist = self.lookahead_dist
        self.v_max = self._base_v_max
        self.cruise_linear_speed = self._base_cruise_v

        # Final Goal Coordinates for precise lead-out navigation
        self.final_goal_x = None
        self.final_goal_y = None

        # Smooth Early Detour (Circumnavigation) state
        self.active_detour = None      # Stores {rejoin_idx, created_time, side} when circumnavigating
        self._corridor_obs_persist_ticks = 0
        self._detour_cooldown_time = 0.0
        self._reroute_cooldown_time = 0.0
        self._last_reroute_time = 0.0
        self._last_detour_log_time = 0.0
        self._yield_reroute_attempts = 0
        self._yield_recovery_cycles = 0

        # Stuck detector & Active Reverse Recovery
        self._stuck_counter = 0
        self._last_stuck_check_pos = None
        self._prev_heading_err = None  # Tracks heading error delta for kinematic stuck detection
        self._stuck_threshold_ticks = max(1, int(round(4.5 * self.control_rate_hz)))  # ~4.5s allows calm in-place pivot without false triggers
        self._yield_dwell_ticks = max(1, int(round(0.5 * self.control_rate_hz)))      # Require ~0.5s consecutive clear ticks before exiting YIELDING
        self._recovery_phase = None        # None, 'BACKUP', or 'REROUTE'
        self._recovery_start_time = None
        self._recovery_backup_dur = 2.2   # Max seconds to reverse if standoff not yet achieved
        self._backup_ref_yaw = None
        self._backup_yaw_integ = 0.0
        self._backup_prev_time = None
        self._last_recovery_log_time = 0.0
        self._last_recovery_end_time = 0.0
        self._last_recovery_hazard = None
        self._proximity_escape_times = []
        self._proximity_escape_anchor = None
        self.hazard_zones = []         # Persistent anti-loop hazard memory: [{'pos': (x,y), 'radius': r, 'expire_time': timestamp}]
        self._obstacle_memory = []     # Persistent clutter/obstacle memory for soft edge penalties: [{'pos': (x,y), 'radius': r, 'expire_time': ts}]

        # MPPI Parameters (control_rate_hz decoupled from fixed 10 Hz mppi_dt)
        self.dt = 1.0 / self.control_rate_hz
        self.mppi_dt = 0.1
        default_horizon = 20
        self.declare_parameter('use_bt_coordinator', False)
        self.declare_parameter('enable_ml_perception', True)
        self.declare_parameter('enable_ml_drift', True)
        self.declare_parameter('enable_rl_mppi_tuner', True)
        self.declare_parameter('enable_congestion_aware_routing', True)
        self.declare_parameter('congestion_weight', 1.0)
        self.declare_parameter('edge_cost_model_path', '')
        self.declare_parameter('congestion_priors_path', '')
        self.declare_parameter('online_yield_penalty', 0.75)
        self.declare_parameter('online_penalty_tau_sec', 120.0)
        self.declare_parameter('prediction_horizon_steps', default_horizon)
        self.declare_parameter('classifier_model_path', '')
        self.declare_parameter('predictor_model_path', '')
        self.declare_parameter('drift_model_path', '')
        self.declare_parameter('mppi_tuner_model_path', '')
        self.declare_parameter('person_social_margin', 0.16 if self.use_sim_time else 0.12)
        self.declare_parameter('amcl_cov_warn_pos_std', 0.22)
        self.declare_parameter('amcl_cov_warn_yaw_var', 0.12)
        self.declare_parameter('amcl_cov_crit_pos_std', 0.35)
        self.declare_parameter('amcl_cov_crit_yaw_var', 0.30)
        self.declare_parameter('amcl_cov_relocalize_cooldown', 15.0)

        self.use_bt_coordinator = bool(self.get_parameter('use_bt_coordinator').value)
        self.enable_ml_perception = bool(self.get_parameter('enable_ml_perception').value)
        self.enable_ml_drift = bool(self.get_parameter('enable_ml_drift').value)
        self.enable_rl_mppi_tuner = bool(self.get_parameter('enable_rl_mppi_tuner').value)
        self.enable_congestion_aware_routing = bool(self.get_parameter('enable_congestion_aware_routing').value)
        self.congestion_weight = float(self.get_parameter('congestion_weight').value)
        self.online_yield_penalty = float(self.get_parameter('online_yield_penalty').value)
        self.online_penalty_tau_sec = float(self.get_parameter('online_penalty_tau_sec').value)
        self.horizon = max(10, int(self.get_parameter('prediction_horizon_steps').value))
        self.person_social_margin = float(self.get_parameter('person_social_margin').value)
        self.amcl_cov_warn_pos_std = float(self.get_parameter('amcl_cov_warn_pos_std').value)
        self.amcl_cov_warn_yaw_var = float(self.get_parameter('amcl_cov_warn_yaw_var').value)
        self.amcl_cov_crit_pos_std = float(self.get_parameter('amcl_cov_crit_pos_std').value)
        self.amcl_cov_crit_yaw_var = float(self.get_parameter('amcl_cov_crit_yaw_var').value)
        self.amcl_cov_relocalize_cooldown = float(self.get_parameter('amcl_cov_relocalize_cooldown').value)
        self.num_samples = 80

        clf_path = self._resolve_ml_model_path('classifier_model_path', 'obstacle_classifier.npz')
        pred_path = self._resolve_ml_model_path('predictor_model_path', 'trajectory_predictor.npz')
        drift_path = (
            self._resolve_ml_model_path('drift_model_path', 'drift_detector.npz')
            if self.enable_ml_drift
            else None
        )
        tuner_path = (
            self._resolve_ml_model_path('mppi_tuner_model_path', 'mppi_tuner_policy.npz')
            if self.enable_rl_mppi_tuner
            else None
        )
        edge_model_path = (
            self._resolve_ml_model_path('edge_cost_model_path', 'edge_cost_model.npz')
            if self.enable_congestion_aware_routing
            else None
        )
        priors_path = (
            self._resolve_ml_model_path('congestion_priors_path', 'congestion_priors.json')
            if self.enable_congestion_aware_routing
            else None
        )
        self.perception = PerceptionPipeline(
            classifier_path=clf_path,
            predictor_path=pred_path,
            prediction_steps=self.horizon,
            dt=self.mppi_dt,
            enable_ml=self.enable_ml_perception,
        )
        self.drift_detector = DriftDetectorRuntime(drift_path)
        self.mppi_tuner = MPPITunerRuntime(tuner_path)
        self.edge_cost_runtime = (
            EdgeCostRuntime(edge_model_path, priors_path)
            if self.enable_congestion_aware_routing
            else None
        )
        self._online_edge_penalties = {}  # {(min(u, v), max(u, v)): (penalty_accum, last_ts)}
        if self._static_occ_grid is not None:
            self.perception.update_map(
                self._static_occ_grid,
                self.static_map_resolution,
                self.static_map_origin_x,
                self.static_map_origin_y,
            )
        if self.edge_cost_runtime is not None:
            self._score_edge_multipliers(only_missing=True)
        self.get_logger().info(
            f"[ML_PERCEPTION] Enabled={self.enable_ml_perception} | Horizon={self.horizon * self.mppi_dt:.1f}s ({self.horizon} steps) | "
            f"Classifier={'LOADED' if self.perception.classifier.loaded else 'FALLBACK'} | "
            f"Predictor={'LOADED' if self.perception.predictor.loaded else 'KF_FALLBACK'} | "
            f"Drift={'LOADED:' + self.drift_detector.model_type if self.drift_detector.loaded else 'HEURISTIC'}"
        )
        self.get_logger().info(
            f"[ML_CONTROL] Enabled={self.enable_rl_mppi_tuner} | "
            f"Tuner={'LOADED' if self.mppi_tuner.loaded else ('NOMINAL_FALLBACK' if self.enable_rl_mppi_tuner else 'DISABLED')}"
        )
        self.get_logger().info(
            f"[ML_ROUTING] CongestionAware={self.enable_congestion_aware_routing} | "
            f"Weight={self.congestion_weight:.2f} | "
            f"EdgeCost={'LOADED:' + self.edge_cost_runtime.model_type if (self.edge_cost_runtime and self.edge_cost_runtime.loaded) else ('HEURISTIC' if self.edge_cost_runtime else 'DISABLED')} | "
            f"PriorsMaps={len(self.edge_cost_runtime.priors) if self.edge_cost_runtime else 0}"
        )

        # MPPI Noise covariance
        self.noise_v = default_noise_v
        self.noise_w = default_noise_w
        self.lambda_weight = 0.5

        # MPPI Cost Weights
        self.w_dist = 4.0
        self.w_heading = 4.5
        self.w_collision = 5000.0
        
        # Repulsion fields (tuned for physical indoor environments and 22cm robot)
        self.dynamic_repulsive_dist = default_dyn_rep  # Proactive evasion bubble for moving obstacles (m)
        self.dynamic_w_repulsive = 45.0     # Smooth proactive repulsion from dynamic obstacles
        self.static_repulsive_dist = 0.24   # Wall repulsion activation distance (m) (nudges clear before 0.18m proximity)
        self.static_w_repulsive = 85.0      # Quadratic wall repulsion (gentle nudge near corners, symmetric in doorways)

        self.w_cross_track_nominal = 3.5
        self.w_cross_track_evasion = 1.2   # Soften centerline tracking during active evasion to glide smoothly past obstacles
        self.w_cross_track = self.w_cross_track_nominal

        # Immutable nominal MPPI cost & repulsion weights for safe adaptive tuning restoration
        self._base_w_heading = self.w_heading
        self._base_w_cross_track = self.w_cross_track_nominal
        self._base_static_repulsive_dist = self.static_repulsive_dist
        self._base_static_w_repulsive = self.static_w_repulsive

        # Distance-gated evasion: only relax w_cross_track for obstacles within this range
        self.evasion_range = default_evasion_r       # metres

        # Swerve side commitment: commit to one side briefly to avoid L/R oscillation
        self._swerve_bias = 0.0           # Current angular bias added to MPPI w_seq mean (rad/s)
        self._swerve_lock_ticks = 0       # Ticks remaining on current committed swerve direction
        self.swerve_lock_duration = max(1, int(round(0.8 * self.control_rate_hz)))  # ~0.8s to hold swerve commitment
        self.swerve_bias_strength = default_swerve_str  # Angular bias magnitude (rad/s)

        self.last_cmd_v = 0.0          # Last published linear velocity
        self.last_cmd_w = 0.0          # Last published angular velocity
        self.last_target_v = 0.0       # EMA smoothed target v
        self.last_target_w = 0.0       # EMA smoothed target w
        self.ema_alpha_v = 0.70        # EMA smoothing factor for linear velocity
        self.ema_alpha_w = 0.65        # EMA smoothing factor for angular velocity

        self._scurve_filter = DifferentialSCurveFilter(
            v_limits=SCurveLimits(
                v_min=self.v_min,
                v_max=self.v_max,
                accel_max=self.accel_lim_v,
                decel_max=self.decel_lim_v,
                jerk_max=self.jerk_lim_v,
            ),
            w_limits=SCurveLimits(
                v_min=-self.w_max,
                v_max=self.w_max,
                accel_max=self.accel_lim_w,
                decel_max=self.accel_lim_w,
                jerk_max=self.jerk_lim_w,
            ),
        )
        self._scurve_synced_v = 0.0
        self._scurve_synced_w = 0.0
        self._last_eff_lookahead = self.lookahead_dist
        self._last_preview_curvature = 0.0
        self._last_open_space_alpha = 0.0
        self._last_v_env = 0.0

        # Persistent Dynamic Obstacle Tracking state
        self._tracked_obstacles = {}   # track_id -> dict
        self._next_track_id = 1
        self._visited_plan_nodes = set()
        self._next_plan_node_idx = 0
        self._last_dev_alert_time = 0.0

        # Localization Verification & LiDAR-vs-Odom Wheel-Slip Safety Guards
        self._loc_status = None
        self._odom_pose = None
        self._ekf_vx = 0.0
        self._ekf_wz = 0.0
        self._amcl_cov_xx = 0.0
        self._amcl_cov_yy = 0.0
        self._amcl_cov_yaw = 0.0
        self._has_amcl_pose = False
        self._latest_min_scan = 99.0
        self._latest_valid_beams = 0
        self._latest_scan_local = None
        self._latest_scan_stamp_wall = 0.0
        self._last_scan_rx_wall = 0.0
        self._last_map_tf_wall = 0.0
        self.declare_parameter('scan_stale_timeout_sec', 0.8)
        self.declare_parameter('tf_stale_timeout_sec', 0.8)
        self.scan_stale_timeout_sec = max(0.1, float(self.get_parameter('scan_stale_timeout_sec').value))
        self.tf_stale_timeout_sec = max(0.1, float(self.get_parameter('tf_stale_timeout_sec').value))
        self._scan_seq = 0
        self._slip_anchor_odom = None
        self._slip_anchor_scan = None
        self._slip_anchor_scan_seq = 0
        self._slip_anchor_time = None
        self._slip_strikes = 0
        self._map_mismatch_strikes = 0
        self._last_map_check_time = 0.0

        # ML Drift & Slip runtime state
        self._drift_warn_ticks = 0
        self._drift_fault_ticks = 0
        self._drift_ok_since = None
        self._drift_derated = False
        self._last_drift_warn_log_time = 0.0
        self._active_drift_alert_msg = ""
        self._health_reset_published = True

        # Deterministic AMCL Covariance Guard runtime state
        self._amcl_cov_warn_ticks = 0
        self._amcl_cov_crit_ticks = 0
        self._amcl_cov_ok_since = None
        self._amcl_cov_derated = False
        self._amcl_cov_reloc_pending = False
        self._amcl_cov_reloc_future = None
        self._amcl_cov_reloc_start_time = 0.0
        self._last_amcl_reloc_time = -1e9
        self._amcl_reloc_attempts_goal = 0
        self._last_amcl_cov_warn_log_time = 0.0

        # Control timer
        self.control_timer = self.create_timer(self.dt, self.control_loop)
        self.get_logger().info(f"Route Runner Active with KD-Tree ({len(self.node_ids)} nodes), Proactive Detour & Active Reverse Escape.")

    # ------------------------------------------------------------------
    # Static Map Mask, ML Model Path & App Bridge helpers
    # ------------------------------------------------------------------

    def _resolve_ml_model_path(self, param_name: str, default_filename: str):
        """Resolve ML model .npz path from ROS parameter, package share, or workspace."""
        param_val = self.get_parameter(param_name).get_parameter_value().string_value.strip()
        if param_val and os.path.exists(param_val):
            return param_val
        candidates = []
        try:
            candidates.append(os.path.join(get_package_share_directory('agv_navigation'), 'models', default_filename))
        except Exception:
            pass
        ws_root = os.path.join(os.environ.get('HOME', ''), 'AMR', 'AMR-main')
        candidates.append(os.path.join(ws_root, 'src', 'agv_navigation', 'models', default_filename))
        candidates.append(os.path.join(os.path.dirname(os.path.dirname(__file__)), 'models', default_filename))
        for c in candidates:
            if os.path.exists(c):
                return c
        return None

    def _update_scurve_limits(self):
        """Sync DifferentialSCurveFilter bounds with active velocity/accel/jerk limits."""
        sc_filter = getattr(self, '_scurve_filter', None)
        if sc_filter is None:
            return
        sc_filter.update_limits(
            v_limits=SCurveLimits(
                v_min=self.v_min,
                v_max=self.v_max,
                accel_max=self.accel_lim_v,
                decel_max=self.decel_lim_v,
                jerk_max=self.jerk_lim_v,
            ),
            w_limits=SCurveLimits(
                v_min=-self.w_max,
                v_max=self.w_max,
                accel_max=self.accel_lim_w,
                decel_max=self.accel_lim_w,
                jerk_max=self.jerk_lim_w,
            ),
        )

    def _sync_speed_derate(self):
        """Synchronize speed and lookahead limits across ML drift and AMCL covariance derate flags."""
        if self._drift_derated or self._amcl_cov_derated:
            self.v_max = self._base_v_max * 0.65
            self.cruise_linear_speed = self._base_cruise_v * 0.65
            self.lookahead_dist = min(self._base_lookahead_dist, max(0.18, self._base_lookahead_dist * 0.80))
        else:
            self.v_max = self._base_v_max
            self.cruise_linear_speed = self._base_cruise_v
            self.lookahead_dist = self._base_lookahead_dist
        self._update_scurve_limits()

    def _reset_amcl_cov_guard_state(self, restore_limits: bool = True, reset_attempts: bool = False):
        """Reset AMCL covariance guard ticks/pending state and optionally clear derate & retry count."""
        self._amcl_cov_warn_ticks = 0
        self._amcl_cov_crit_ticks = 0
        self._amcl_cov_ok_since = None
        self._amcl_cov_reloc_pending = False
        self._amcl_cov_reloc_future = None
        if restore_limits and self._amcl_cov_derated:
            self._amcl_cov_derated = False
            self._sync_speed_derate()
        if reset_attempts:
            self._amcl_reloc_attempts_goal = 0

    def _restore_nominal_mppi_params(self, restore_cross_track: bool = True):
        """Restore nominal MPPI parameters, preserving drift/covariance-derated speed/lookahead caps if active."""
        self.w_heading = self._base_w_heading
        if restore_cross_track:
            self.w_cross_track = self._base_w_cross_track
        self.static_repulsive_dist = self._base_static_repulsive_dist
        self.static_w_repulsive = self._base_static_w_repulsive
        self._sync_speed_derate()

    def _score_edge_multipliers(self, only_missing: bool = True):
        """Score graph edges via EdgeCostRuntime (using static EDT if available, else node clearances)."""
        if getattr(self, 'edge_cost_runtime', None) is None or not getattr(self, 'map_data', None):
            return
        edges_to_score = []
        for u, data in self.map_data.items():
            for edge in data.get("edges", []):
                if only_missing and edge.get("congestion_multiplier") is not None:
                    continue
                edges_to_score.append((u, edge["to_node"]))
        if not edges_to_score:
            return

        dist_transform_m = None
        if getattr(self, 'perception', None) is not None and self.perception.map_ctx.edt_grid is not None:
            # MapContext stores bottom-up ROS rows; EdgeCostRuntime indexes top-down image rows.
            dist_transform_m = np.flipud(self.perception.map_ctx.edt_grid)
        elif getattr(self, '_static_occ_grid', None) is not None:
            dist_transform_m = np.flipud(
                distance_transform_edt(~self._static_occ_grid).astype(np.float32)
                * np.float32(self.static_map_resolution)
            )

        res = float(getattr(self, 'static_map_resolution', 0.05))
        origin = (
            float(getattr(self, 'static_map_origin_x', 0.0)),
            float(getattr(self, 'static_map_origin_y', 0.0)),
        )
        width = int(getattr(self, 'static_map_width', 0))
        height = int(getattr(self, 'static_map_height', 0))
        map_name = getattr(self, '_loaded_map_name', '')
        if str(map_name).strip().lower() in ('warehouse', 'warehouse_graph'):
            map_name = 'warehouse_map'

        mults = self.edge_cost_runtime.score_graph_edges(
            nodes=self.map_data,
            edges=edges_to_score,
            dist_transform_m=dist_transform_m,
            resolution=res,
            origin=origin,
            width=width,
            height=height,
            seg_probs=None,
            map_name=map_name,
        )
        for u, data in self.map_data.items():
            for edge in data.get("edges", []):
                if only_missing and edge.get("congestion_multiplier") is not None:
                    continue
                v = edge["to_node"]
                if (u, v) in mults:
                    edge["congestion_multiplier"] = float(mults[(u, v)])
                elif (v, u) in mults:
                    edge["congestion_multiplier"] = float(mults[(v, u)])

    def _reload_ml_models_cb(self, msg: String):
        """Hot-reload newly trained ML classifier, trajectory predictor, drift, MPPI tuner & edge cost weights."""
        try:
            clf_path = self._resolve_ml_model_path('classifier_model_path', 'obstacle_classifier.npz')
            pred_path = self._resolve_ml_model_path('predictor_model_path', 'trajectory_predictor.npz')
            drift_path = self._resolve_ml_model_path('drift_model_path', 'drift_detector.npz')
            tuner_path = (
            self._resolve_ml_model_path('mppi_tuner_model_path', 'mppi_tuner_policy.npz')
            if self.enable_rl_mppi_tuner
            else None
        )
            edge_model_path = self._resolve_ml_model_path('edge_cost_model_path', 'edge_cost_model.npz')
            priors_path = self._resolve_ml_model_path('congestion_priors_path', 'congestion_priors.json')
            if clf_path and self.enable_ml_perception:
                self.perception.classifier.load(clf_path)
            if pred_path and self.enable_ml_perception:
                self.perception.predictor.load(pred_path)
            if drift_path and self.enable_ml_drift:
                self.drift_detector.load(drift_path)
            if self.enable_rl_mppi_tuner:
                self.mppi_tuner.reload(tuner_path)
            else:
                self.mppi_tuner.reload(None)
            if getattr(self, 'enable_congestion_aware_routing', False):
                if getattr(self, 'edge_cost_runtime', None) is None:
                    self.edge_cost_runtime = EdgeCostRuntime(edge_model_path, priors_path)
                else:
                    if edge_model_path:
                        self.edge_cost_runtime.load(edge_model_path)
                    if priors_path:
                        self.edge_cost_runtime.load_priors(priors_path)
                if edge_model_path or priors_path:
                    self._score_edge_multipliers(only_missing=False)
            edge_status = (
                f"LOADED:{self.edge_cost_runtime.model_type}"
                if getattr(self, 'edge_cost_runtime', None) is not None and self.edge_cost_runtime.loaded
                else ('HEURISTIC' if getattr(self, 'edge_cost_runtime', None) is not None else 'DISABLED')
            )
            tuner_status = (
                'LOADED'
                if self.mppi_tuner.loaded
                else ('NOMINAL_FALLBACK' if self.enable_rl_mppi_tuner else 'DISABLED')
            )
            self.get_logger().info(
                f"[ML_PERCEPTION] Hot-reloaded models ({msg.data}) | "
                f"Classifier={self.perception.classifier.model_type if self.perception.classifier.loaded else 'FALLBACK'} | "
                f"Predictor={'LOADED' if self.perception.predictor.loaded else 'KF_FALLBACK'} | "
                f"Drift={'LOADED:' + self.drift_detector.model_type if self.drift_detector.loaded else 'HEURISTIC'} | "
                f"Tuner={tuner_status} | "
                f"EdgeCost={edge_status}"
            )
        except Exception as e:
            self.get_logger().warn(f"[ML_PERCEPTION] Hot-reload failed: {e}")

    def _compute_lateral_corridor_clearances(self, target_heading: float):
        """Estimate open left vs right lateral clearance (m) around the robot using live obstacles."""
        left_clear = 2.0
        right_clear = 2.0
        if len(self.obstacles) == 0:
            return left_clear, right_clear
        dx = self.obstacles[:, 0] - self.current_x
        dy = self.obstacles[:, 1] - self.current_y
        ch = math.cos(target_heading)
        sh = math.sin(target_heading)
        fwd = dx * ch + dy * sh
        lat = -dx * sh + dy * ch
        corridor = (fwd > -0.15) & (fwd < 1.80)
        if np.any(corridor):
            l_pts = lat[corridor & (lat > 0.12)]
            r_pts = -lat[corridor & (lat < -0.12)]
            if len(l_pts) > 0:
                left_clear = float(np.min(l_pts))
            if len(r_pts) > 0:
                right_clear = float(np.min(r_pts))
        return left_clear, right_clear

    def _load_static_map_file(self, map_name_param):
        """Loads static map YAML and PGM file to construct a binary wall mask."""
        yaml_path = resolve_map_yaml(
            map_name_param,
            fallbacks=('hospital_map', 'warehouse_map'),
        )

        if not yaml_path:
            self.get_logger().warn("[MAP_MASK] No static map YAML found, waiting for /map topic...")
            return

        try:
            with open(yaml_path, 'r') as f:
                meta = yaml.safe_load(f)
            pgm_file = resolve_map_image_from_yaml(yaml_path, meta)

            if not pgm_file or not os.path.exists(pgm_file):
                self.get_logger().warn(f"[MAP_MASK] PGM file not found for {yaml_path}")
                return

            img = Image.open(pgm_file)
            arr = np.array(img)
            # Flip vertically because ROS map origin is bottom-left (y_min)
            arr = np.flipud(arr)
            # In ROS map standard: pixel value < 50 indicates occupied cell
            occ = (arr < 50)
            self._static_occ_grid = occ
            res = float(meta.get('resolution', 0.05))
            # Dilate occupied walls by ~0.28m to absorb normal sensor spread
            iterations = max(2, int(0.28 / res))
            self.static_wall_mask = binary_dilation(occ, iterations=iterations)
            self._static_wall_edt = distance_transform_edt(~occ).astype(np.float32) * np.float32(res)
            self.static_map_resolution = res
            orig = meta.get('origin', [0.0, 0.0, 0.0])
            self.static_map_origin_x = float(orig[0])
            self.static_map_origin_y = float(orig[1])
            self.static_map_height, self.static_map_width = arr.shape
            if getattr(self, 'perception', None) is not None:
                self.perception.update_map(
                    occ,
                    self.static_map_resolution,
                    self.static_map_origin_x,
                    self.static_map_origin_y,
                )
            self.get_logger().info(
                f"[MAP_MASK] Loaded static environment mask from {os.path.basename(pgm_file)} "
                f"({self.static_map_width}x{self.static_map_height}, res={self.static_map_resolution}m, origin=({self.static_map_origin_x:.2f}, {self.static_map_origin_y:.2f}))."
            )
        except Exception as e:
            self.get_logger().warn(f"[MAP_MASK] Failed to load static map image: {e}")

    def map_callback(self, msg: OccupancyGrid):
        """Dynamic map subscription update from map_server / SLAM."""
        try:
            w = msg.info.width
            h = msg.info.height
            grid = np.array(msg.data, dtype=np.int8).reshape((h, w))
            occ = (grid > 50)
            self._static_occ_grid = occ
            res = float(msg.info.resolution)
            iterations = max(2, int(0.28 / res))
            self.static_wall_mask = binary_dilation(occ, iterations=iterations)
            self._static_wall_edt = distance_transform_edt(~occ).astype(np.float32) * np.float32(res)
            self.static_map_resolution = res
            self.static_map_origin_x = float(msg.info.origin.position.x)
            self.static_map_origin_y = float(msg.info.origin.position.y)
            self.static_map_width = w
            self.static_map_height = h
            if getattr(self, 'perception', None) is not None:
                self.perception.update_map(
                    occ,
                    self.static_map_resolution,
                    self.static_map_origin_x,
                    self.static_map_origin_y,
                )
            if getattr(self, 'edge_cost_runtime', None) is not None:
                self._score_edge_multipliers(only_missing=True)
            self.get_logger().info(f"[MAP_MASK] Updated static wall mask from /map topic ({w}x{h}).")
        except Exception as e:
            self.get_logger().warn(f"[MAP_MASK] Error parsing /map: {e}")

    def is_near_static_wall(self, x, y, margin_m=0.25):
        """Returns True if world coordinate (x, y) lies on or within margin_m of static environment geometry."""
        if self._static_wall_edt is not None:
            gx = int((x - self.static_map_origin_x) / self.static_map_resolution)
            gy = int((y - self.static_map_origin_y) / self.static_map_resolution)
            if 0 <= gx < self.static_map_width and 0 <= gy < self.static_map_height:
                return bool(self._static_wall_edt[gy, gx] <= float(margin_m))
            return True  # Outside map bounds is treated as non-traversable
        if self.static_wall_mask is None:
            return False
        gx = int((x - self.static_map_origin_x) / self.static_map_resolution)
        gy = int((y - self.static_map_origin_y) / self.static_map_resolution)
        if 0 <= gx < self.static_map_width and 0 <= gy < self.static_map_height:
            return bool(self.static_wall_mask[gy, gx])
        return True  # Outside map bounds is treated as non-traversable

    def _unmapped_mask(self, pts: np.ndarray, margin_m: float = 0.25) -> np.ndarray:
        """Vectorized boolean mask: True for world points outside static wall margin."""
        if len(pts) == 0:
            return np.zeros(0, dtype=bool)
        if self._static_wall_edt is not None:
            gxs = np.floor((pts[:, 0] - self.static_map_origin_x) / self.static_map_resolution).astype(int)
            gys = np.floor((pts[:, 1] - self.static_map_origin_y) / self.static_map_resolution).astype(int)
            in_b = (gxs >= 0) & (gxs < self.static_map_width) & (gys >= 0) & (gys < self.static_map_height)
            out = np.zeros(len(pts), dtype=bool)
            if np.any(in_b):
                out[in_b] = self._static_wall_edt[gys[in_b], gxs[in_b]] > float(margin_m)
            return out
        if self.static_wall_mask is None:
            return np.ones(len(pts), dtype=bool)
        gxs = np.floor((pts[:, 0] - self.static_map_origin_x) / self.static_map_resolution).astype(int)
        gys = np.floor((pts[:, 1] - self.static_map_origin_y) / self.static_map_resolution).astype(int)
        in_b = (gxs >= 0) & (gxs < self.static_map_width) & (gys >= 0) & (gys < self.static_map_height)
        out = np.zeros(len(pts), dtype=bool)
        if np.any(in_b):
            out[in_b] = ~self.static_wall_mask[gys[in_b], gxs[in_b]]
        return out

    def _is_on_mapped_wall(self, x, y):
        """Strict check: True only if (x, y) is inside map bounds AND within <= 0.14m of a mapped wall cell."""
        if isinstance(x, np.ndarray) or isinstance(y, np.ndarray):
            xs = np.asarray(x, dtype=np.float32)
            ys = np.asarray(y, dtype=np.float32)
            if len(xs) == 0:
                return np.zeros(0, dtype=bool)
            if self._static_wall_edt is None and self.static_wall_mask is None:
                return np.zeros(len(xs), dtype=bool)
            gxs = np.floor((xs - self.static_map_origin_x) / self.static_map_resolution).astype(np.int32)
            gys = np.floor((ys - self.static_map_origin_y) / self.static_map_resolution).astype(np.int32)
            in_b = (
                (gxs >= 0) & (gxs < self.static_map_width)
                & (gys >= 0) & (gys < self.static_map_height)
            )
            out = np.zeros(len(xs), dtype=bool)
            if np.any(in_b):
                if self._static_wall_edt is not None:
                    out[in_b] = self._static_wall_edt[gys[in_b], gxs[in_b]] <= 0.14
                else:
                    out[in_b] = self.static_wall_mask[gys[in_b], gxs[in_b]]
            return out
        if self._static_wall_edt is not None:
            gx = int((x - self.static_map_origin_x) / self.static_map_resolution)
            gy = int((y - self.static_map_origin_y) / self.static_map_resolution)
            if 0 <= gx < self.static_map_width and 0 <= gy < self.static_map_height:
                return bool(self._static_wall_edt[gy, gx] <= 0.14)
            return False
        if self.static_wall_mask is None:
            return False
        gx = int((x - self.static_map_origin_x) / self.static_map_resolution)
        gy = int((y - self.static_map_origin_y) / self.static_map_resolution)
        if 0 <= gx < self.static_map_width and 0 <= gy < self.static_map_height:
            return bool(self.static_wall_mask[gy, gx])
        return False

    def _localization_status_callback(self, msg: String):
        """Receives latched verification status from auto_localizer (/localization_status)."""
        try:
            data = json.loads(msg.data)
            self._loc_status = data
            st = data.get('status')
            if st == 'VERIFIED':
                self._map_mismatch_strikes = 0
            elif st == 'MAP_MISMATCH' and self.state in ('PLANNING', 'NAVIGATING', 'YIELDING', 'RECOVERY'):
                self._halt_with_fault('MAP_MISMATCH', data.get('message', 'Map mismatch detected by auto_localizer.'))
        except Exception:
            pass

    def _motor_fault_callback(self, msg: String):
        """Immediately halts navigation when the 50 Hz drive watchdog latches MOTOR_STALL."""
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        if not isinstance(data, dict):
            return
        if data.get('fault') == 'MOTOR_STALL':
            self._motor_stall_active = True
            self._motor_stall_reason = (
                f"50Hz drive watchdog halted motors on {data.get('side', 'unknown')} wheel "
                f"(duty={data.get('duty_pct', 0)}% for {data.get('stall_sec', 0)}s)."
            )
            self._halt_with_fault('MOTOR_STALL', self._motor_stall_reason)

    def _is_localization_blocked(self):
        """Returns (blocked: bool, reason: str) if hardware localization is explicitly rejected."""
        if not self._loc_status:
            return False, ''
        st = self._loc_status.get('status', '')
        if not self._loc_status.get('verified', True) and st in ('MAP_MISMATCH', 'MAP_MISSING', 'SCAN_MISSING'):
            return True, self._loc_status.get('message', f'Localization status is {st}')
        return False, ''

    def _halt_with_fault(self, fault_state: str, reason: str):
        """Immediately halts robot, clears active mission/path, and broadcasts fault state."""
        self.goal_queue = []
        self.path_plan = []
        self.node_path = []
        self.active_detour = None
        self._corridor_obs_persist_ticks = 0
        self._recovery_phase = None
        self._backup_ref_yaw = None
        self._backup_yaw_integ = 0.0
        self._backup_prev_time = None
        self._slip_anchor_odom = None
        self._slip_anchor_scan = None
        self._slip_strikes = 0
        self._corridor_obs_persist_ticks = 0
        self._reset_ml_drift_state(restore_limits=True, clear_alert=False)
        self._reset_amcl_cov_guard_state(restore_limits=True, reset_attempts=False)
        self._restore_nominal_mppi_params()
        self.mppi_tuner.reset()
        self.state = "IDLE"
        self._stop_robot()
        self.publish_active_path()
        self._publish_agv_state(fault_state)
        self._publish_mission_progress(fault_state)
        self.get_logger().error(f"[SAFETY: {fault_state}] {reason}")

    def _abort_obstacle_blocked(self, reason: str):
        """Cleanly abort active mission/goal when blocked at/around the target or after exhausting recovery."""
        self.get_logger().error(f"[BRAIN: OBSTACLE_BLOCKED] {reason}")
        self._stop_robot()
        self.goal_queue = []
        self.path_plan = []
        self.node_path = []
        self._unpruned_node_path = []
        self.final_goal_x = None
        self.final_goal_y = None
        self.active_detour = None
        self._corridor_obs_persist_ticks = 0
        self._recovery_phase = None
        self.yield_start_time = None
        self._yield_clear_ticks = 0
        self._yield_resume_time = None
        self._yield_resume_pos = None
        self._yield_reroute_attempts = 0
        self._yield_recovery_cycles = 0
        self._obstacle_blocking_path = False
        self._corridor_obs_persist_ticks = 0
        self._stuck_counter = 0
        self._last_stuck_check_pos = None
        self._prev_heading_err = None
        self._next_plan_node_idx = 0
        self._reset_ml_drift_state(restore_limits=True, clear_alert=False)
        self._reset_amcl_cov_guard_state(restore_limits=True, reset_attempts=False)
        self._restore_nominal_mppi_params()
        self.mppi_tuner.reset()
        self.state = "IDLE"
        self.publish_active_path()
        self._publish_agv_state("OBSTACLE_BLOCKED")
        self._publish_mission_progress("OBSTACLE_BLOCKED")

    def _publish_agv_state(self, state_str: str):
        """Publish the current nav state string to /agv_state for the app bridge."""
        msg = String()
        msg.data = state_str
        self.agv_state_pub.publish(msg)

    def _estop_callback(self, msg):
        """Handle emergency-stop command from Flutter / web dashboard."""
        if msg.data:
            self._estop_active = True
            self.state = "IDLE"
            self.path_plan = []
            self.goal_queue = []
            self._corridor_obs_persist_ticks = 0
            self._reset_ml_drift_state(restore_limits=True, clear_alert=True)
            self._reset_amcl_cov_guard_state(restore_limits=True, reset_attempts=True)
            self._restore_nominal_mppi_params()
            self.mppi_tuner.reset()
            if hasattr(self, '_scurve_filter') and self._scurve_filter is not None:
                self._scurve_filter.reset(0.0, 0.0)
            self._stop_robot()
            self._publish_agv_state("ESTOP")
            self.get_logger().warn("[APP_BRIDGE] E-STOP received — navigation halted.")
        else:
            self._estop_active = False
            self._motor_stall_active = False
            self._motor_stall_reason = ""
            if (
                isinstance(self._loc_status, dict)
                and self._loc_status.get('status') in ('MAP_MISMATCH', 'SCAN_MISSING', 'SCAN_STALE', 'TF_STALE')
            ):
                self._loc_status = None
            self._map_mismatch_strikes = 0
            self._reset_ml_drift_state(restore_limits=True, clear_alert=True)
            self._reset_amcl_cov_guard_state(restore_limits=True, reset_attempts=True)
            self._sync_speed_derate()
            self._restore_nominal_mppi_params()
            self.mppi_tuner.reset()
            self._publish_agv_state("IDLE")
            self.get_logger().info("[APP_BRIDGE] E-STOP cleared.")

    def _stop_robot(self):
        """Crisp immediate stop resetting command slew rates."""
        self.last_cmd_v = 0.0
        self.last_cmd_w = 0.0
        self.last_pub_v = 0.0
        self.last_pub_w = 0.0
        self.last_target_v = 0.0
        self.last_target_w = 0.0
        self._scurve_synced_v = 0.0
        self._scurve_synced_w = 0.0
        if hasattr(self, '_scurve_filter') and self._scurve_filter is not None:
            self._scurve_filter.reset(0.0, 0.0)
        self._is_pivoting = False
        self._backup_ref_yaw = None
        self._backup_yaw_integ = 0.0
        self._backup_prev_time = None
        self.cmd_pub.publish(Twist())

    def destroy_node(self):
        try:
            self._stop_robot()
        except Exception:
            pass
        try:
            tfl = getattr(self, "tf_listener", None)
            if tfl is not None:
                if hasattr(tfl, "executor"):
                    tfl.executor.shutdown()
                if hasattr(tfl, "dedicated_listener_thread"):
                    tfl.dedicated_listener_thread.join(timeout=1.0)
                if getattr(tfl, "node", None) is not None and tfl.node is not self:
                    tfl.node.destroy_node()
        except Exception:
            pass
        super().destroy_node()

    def _now_sec(self):
        """Return current ROS time as float seconds (sim-time aware)."""
        return self.get_clock().now().nanoseconds / 1e9

    def get_yaw_from_quaternion(self, q):
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def find_closest_node(self, x, y):
        if self.node_kdtree is None or len(self.node_ids) == 0:
            return None
        _, idx = self.node_kdtree.query([x, y])
        return self.node_ids[idx]

    def _effective_edge_weight(self, u: str, edge: dict, now: Optional[float] = None) -> float:
        """Compute congestion-aware effective traversal cost for directed edge u -> edge['to_node']."""
        if float(edge.get("distance_m", 0.0)) >= 999.0:
            return float(edge["distance_m"])
        base = float(edge.get("base_cost", edge.get("distance_m", 1.0)))
        if not getattr(self, "enable_congestion_aware_routing", False):
            return base
        if now is None:
            now = self._now_sec()
        mult = float(edge.get("congestion_multiplier") or 1.0)
        pen_decayed = 0.0
        penalties = getattr(self, "_online_edge_penalties", None)
        if penalties:
            v = str(edge.get("to_node", ""))
            key = (min(u, v), max(u, v))
            entry = penalties.get(key)
            if entry is not None:
                pen, ts = entry
                tau = max(1.0, float(getattr(self, "online_penalty_tau_sec", 120.0)))
                decayed = float(pen) * math.exp(-max(0.0, float(now) - float(ts)) / tau)
                if decayed < 1e-3:
                    penalties.pop(key, None)
                else:
                    pen_decayed = decayed
        c_weight = max(0.0, float(getattr(self, "congestion_weight", 1.0)))
        return base * (1.0 + c_weight * max(0.0, mult - 1.0) + pen_decayed)

    def _record_online_edge_congestion(self, penalty: Optional[float] = None):
        """Record an online yield/reroute congestion penalty on the active edge nearest the robot."""
        if not getattr(self, "map_data", None):
            return None
        if not hasattr(self, "_online_edge_penalties") or self._online_edge_penalties is None:
            self._online_edge_penalties = {}

        rx = float(getattr(self, "current_x", 0.0))
        ry = float(getattr(self, "current_y", 0.0))
        ryaw = float(getattr(self, "current_yaw", 0.0))
        cyaw = math.cos(ryaw)
        syaw = math.sin(ryaw)

        best_pair = None
        best_score = (float("inf"), float("inf"))

        node_path = getattr(self, "node_path", None) or []
        if len(node_path) >= 2:
            for u, v in zip(node_path[:-1], node_path[1:]):
                if u not in self.map_data or v not in self.map_data:
                    continue
                ux, uy = self.map_data[u]["x"], self.map_data[u]["y"]
                vx, vy = self.map_data[v]["x"], self.map_data[v]["y"]
                d = self._dist_point_to_segment(rx, ry, ux, uy, vx, vy)
                fwd = (vx - ux) * cyaw + (vy - uy) * syaw
                score = (round(d, 4), -fwd)
                if score < best_score:
                    best_score = score
                    best_pair = (u, v)

        if best_pair is None:
            closest = self.find_closest_node(rx, ry)
            if closest is not None and closest in self.map_data:
                ux, uy = self.map_data[closest]["x"], self.map_data[closest]["y"]
                for edge in self.map_data[closest].get("edges", []):
                    v = edge["to_node"]
                    if v not in self.map_data:
                        continue
                    vx, vy = self.map_data[v]["x"], self.map_data[v]["y"]
                    d = self._dist_point_to_segment(rx, ry, ux, uy, vx, vy)
                    fwd = (vx - ux) * cyaw + (vy - uy) * syaw
                    score = (round(d, 4), -fwd)
                    if score < best_score:
                        best_score = score
                        best_pair = (closest, v)

        if best_pair is None:
            return None

        add_pen = float(getattr(self, "online_yield_penalty", 0.75) if penalty is None else penalty)
        if add_pen <= 0.0:
            return None

        now = self._now_sec()
        key = (min(best_pair[0], best_pair[1]), max(best_pair[0], best_pair[1]))
        tau = max(1.0, float(getattr(self, "online_penalty_tau_sec", 120.0)))
        prev_decayed = 0.0
        prev_entry = self._online_edge_penalties.get(key)
        if prev_entry is not None:
            prev_pen, prev_ts = prev_entry
            prev_decayed = float(prev_pen) * math.exp(-max(0.0, float(now) - float(prev_ts)) / tau)
        new_pen = min(3.0, prev_decayed + add_pen)
        self._online_edge_penalties[key] = (new_pen, now)
        return key

    def _prune_obstacle_memory(self, now: Optional[float] = None):
        if now is None:
            now = self._now_sec()
        mem = getattr(self, "_obstacle_memory", None)
        if mem:
            self._obstacle_memory = [m for m in mem if now < float(m.get("expire_time", 0.0))]

    def _record_obstacle_memory(
        self, ox: float, oy: float, radius: float, ttl: float = 30.0, now: Optional[float] = None
    ):
        if now is None:
            now = self._now_sec()
        if not hasattr(self, "_obstacle_memory") or self._obstacle_memory is None:
            self._obstacle_memory = []
        self._prune_obstacle_memory(now)
        ox_f = float(ox)
        oy_f = float(oy)
        rad_f = max(0.24, min(0.55, float(radius)))
        exp_t = float(now) + float(ttl)
        for entry in self._obstacle_memory:
            if math.hypot(entry["pos"][0] - ox_f, entry["pos"][1] - oy_f) < 0.35:
                entry["pos"] = (ox_f, oy_f)
                entry["radius"] = max(float(entry["radius"]), rad_f)
                entry["expire_time"] = max(float(entry["expire_time"]), exp_t)
                return
        self._obstacle_memory.append({"pos": (ox_f, oy_f), "radius": rad_f, "expire_time": exp_t})
        if len(self._obstacle_memory) > 24:
            self._obstacle_memory.sort(key=lambda m: float(m.get("expire_time", 0.0)))
            self._obstacle_memory = self._obstacle_memory[-24:]

    def _active_obstacle_centers(self, obstacle_centers=None, now: Optional[float] = None):
        if now is None:
            now = self._now_sec()
        self._prune_obstacle_memory(now)
        centers = []

        def _add_center(cx: float, cy: float, cr: float):
            for idx, (ex, ey, er) in enumerate(centers):
                if math.hypot(ex - cx, ey - cy) < 0.08:
                    centers[idx] = (ex, ey, max(er, cr))
                    return
            centers.append((cx, cy, cr))

        for m in getattr(self, "_obstacle_memory", []) or []:
            _add_center(float(m["pos"][0]), float(m["pos"][1]), float(m["radius"]))
        for h in getattr(self, "hazard_zones", []) or []:
            if now < float(h.get("expire_time", 0.0)):
                _add_center(float(h["pos"][0]), float(h["pos"][1]), float(h["radius"]))
        if obstacle_centers:
            for c in obstacle_centers:
                _add_center(float(c[0]), float(c[1]), float(c[2]))
        return centers

    def _compute_obstacle_edge_penalty(
        self, x1: float, y1: float, x2: float, y2: float, centers=None
    ) -> float:
        if not centers:
            return 0.0
        dx = x2 - x1
        dy = y2 - y1
        seg_len = math.hypot(dx, dy)
        half_len = 0.5 * seg_len
        mx = 0.5 * (x1 + x2)
        my = 0.5 * (y1 + y2)
        total_pen = 0.0
        core_r = 0.22

        if seg_len < 1e-6:
            for cx, cy, cr in centers:
                halo = max(cr + 0.14, 0.42)
                d = math.hypot(cx - x1, cy - y1)
                if d >= halo:
                    continue
                if d < core_r:
                    pen = (20.0 + 15.0 * (1.0 - d / core_r)) * 0.50
                elif d < cr:
                    pen = (8.0 + 12.0 * ((cr - d) / max(0.05, cr - core_r))) * 0.25
                else:
                    pen = (2.8 * ((halo - d) / max(0.05, halo - cr)) ** 2) * 0.25
                total_pen += pen
                if total_pen >= 60.0:
                    return 60.0
            return total_pen

        ux = dx / seg_len
        uy = dy / seg_len
        len_scale_core = min(2.0, max(0.50, seg_len / 0.50))
        for cx, cy, cr in centers:
            halo = max(cr + 0.14, 0.42)
            if abs(mx - cx) > (half_len + halo) or abs(my - cy) > (half_len + halo):
                continue
            d_seg = self._dist_point_to_segment(cx, cy, x1, y1, x2, y2)
            if d_seg >= halo:
                continue
            proj = (cx - x1) * ux + (cy - y1) * uy
            s_lo = max(0.0, proj - halo)
            s_hi = min(seg_len, proj + halo)
            if s_hi <= s_lo:
                continue
            sub_len = s_hi - s_lo
            n_steps = max(1, int(math.ceil(sub_len / 0.05)))
            ds = sub_len / n_steps
            w_ds = ds / 0.50
            seg_pen = 0.0
            for k in range(n_steps):
                s = s_lo + (k + 0.5) * ds
                px = x1 + s * ux
                py = y1 + s * uy
                d = math.hypot(cx - px, cy - py)
                if d >= halo:
                    continue
                if d < core_r:
                    seg_pen += (20.0 + 15.0 * (1.0 - d / core_r)) * w_ds
                elif d < cr:
                    seg_pen += (8.0 + 12.0 * ((cr - d) / max(0.05, cr - core_r))) * w_ds
                else:
                    seg_pen += (2.8 * ((halo - d) / max(0.05, halo - cr)) ** 2) * w_ds
            if d_seg < core_r:
                # Preserve a strong >= 10.0 collision barrier even for short edges touching < core_r.
                floor_pen = (20.0 + 15.0 * (1.0 - d_seg / core_r)) * len_scale_core
                if seg_pen < floor_pen:
                    seg_pen = floor_pen
            total_pen += seg_pen
            if total_pen >= 60.0:
                return 60.0
        return total_pen

    def _segment_clears_disc(
        self, cx: float, cy: float, r: float, x1: float, y1: float, x2: float, y2: float
    ) -> bool:
        d_robot = math.hypot(cx - x1, cy - y1)
        d_seg = self._dist_point_to_segment(cx, cy, x1, y1, x2, y2)
        if d_robot >= r:
            return d_seg >= r
        return d_seg >= max(0.04, d_robot - 0.02) and math.hypot(x2 - cx, y2 - cy) >= (d_robot + 0.05)

    def calculate_dijkstra(self, start_node, target_node):
        if start_node not in self.map_data or target_node not in self.map_data:
            self.get_logger().error(f"NO VALID PATH FOUND FROM {start_node} TO {target_node}!")
            return []
        now = self._now_sec()
        obs_centers = self._active_obstacle_centers(now=now)
        distances = {node: float('infinity') for node in self.map_data}
        distances[start_node] = 0
        previous_nodes = {node: None for node in self.map_data}

        pq = [(0, start_node)]

        while pq:
            current_distance, current_node = heapq.heappop(pq)
            if current_node == target_node:
                break
            if current_distance > distances[current_node]:
                continue
            u_x = self.map_data[current_node]["x"]
            u_y = self.map_data[current_node]["y"]
            for edge in self.map_data[current_node]["edges"]:
                neighbor = edge["to_node"]
                weight = self._effective_edge_weight(current_node, edge, now)
                weight += self._static_clearance_penalty(current_node, neighbor)
                if obs_centers and neighbor in self.map_data:
                    weight += self._compute_obstacle_edge_penalty(
                        u_x, u_y, self.map_data[neighbor]["x"], self.map_data[neighbor]["y"], centers=obs_centers
                    )
                distance = current_distance + weight
                if distance < distances[neighbor]:
                    distances[neighbor] = distance
                    previous_nodes[neighbor] = current_node
                    heapq.heappush(pq, (distance, neighbor))

        path = []
        current = target_node
        while current is not None:
            path.append(current)
            current = previous_nodes[current]

        path.reverse()
        if not path or path[0] != start_node:
            self.get_logger().error(f"NO VALID PATH FOUND FROM {start_node} TO {target_node}!")
            return []
        return path

    def update_robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.0)
            )
            self.current_x = t.transform.translation.x
            self.current_y = t.transform.translation.y
            self.current_yaw = self.get_yaw_from_quaternion(t.transform.rotation)
            if not self.using_map_tf:
                self.get_logger().info("Localization Active! Received map -> base_link TF transform.")
                self.using_map_tf = True
            self._last_map_tf_wall = time.monotonic()
            self.odom_ready = True
            return True
        except TransformException:
            # If map TF was already acquired, enforce staleness bound instead of returning stale pose forever.
            if (
                self.using_map_tf
                and self._last_map_tf_wall > 0.0
                and (time.monotonic() - self._last_map_tf_wall) > self.tf_stale_timeout_sec
            ):
                return False
            # NEVER fall back to raw odom coordinates which have an arbitrary origin!
            return self.odom_ready

    def _amcl_pose_callback(self, msg: PoseWithCovarianceStamped):
        """Capture AMCL localization pose covariance for ML drift & slip detection."""
        cov = msg.pose.covariance
        self._amcl_cov_xx = float(cov[0])
        self._amcl_cov_yy = float(cov[7])
        self._amcl_cov_yaw = float(cov[35])
        self._has_amcl_pose = True

    def odom_callback(self, msg):
        # Always capture physical linear & angular velocity for scan filtering and drift detection
        self.actual_w = float(msg.twist.twist.angular.z)
        self._ekf_vx = float(msg.twist.twist.linear.x)
        self._ekf_wz = float(msg.twist.twist.angular.z)
        self._odom_pose = (
            float(msg.pose.pose.position.x),
            float(msg.pose.pose.position.y),
            self.get_yaw_from_quaternion(msg.pose.pose.orientation),
        )
        # On physical hardware with a static map, robot pose MUST strictly come from map -> base_link TF.
        # Raw /odometry/filtered is in the 'odom' frame and must NEVER overwrite map coordinates!
        if not self.using_map_tf and self.use_sim_time:
            self.current_x = msg.pose.pose.position.x
            self.current_y = msg.pose.pose.position.y
            self.current_yaw = self.get_yaw_from_quaternion(msg.pose.pose.orientation)
            self.odom_ready = True


    def scan_callback(self, msg):
        self._last_scan_rx_wall = time.monotonic()
        self.update_robot_pose()
        now = self._now_sec()
        ranges = np.asarray(msg.ranges, dtype=np.float32)
        angles = (msg.angle_min + np.arange(len(ranges)) * msg.angle_increment).astype(np.float32)

        valid_scan_mask = (ranges > float(msg.range_min)) & (ranges < float(msg.range_max)) & np.isfinite(ranges)
        self._latest_valid_beams = int(np.count_nonzero(valid_scan_mask))
        self._latest_min_scan = float(np.min(ranges[valid_scan_mask])) if self._latest_valid_beams > 0 else 99.0

        # Basic check before perception
        valid_any = np.any((ranges > max(0.08, msg.range_min)) & (ranges < msg.range_max) & np.isfinite(ranges))
        if not valid_any:
            self.obstacles = np.array([])
            self.dynamic_obstacles = []
            self.clutter_obstacles = []
            self.ml_obstacles = []
            self._latest_prox_local = None
            self._latest_scan_local = None
            return

        self._scan_seq += 1
        self._latest_scan_stamp_wall = time.monotonic()

        # Use laser scan timestamp for map transformation to prevent rotational skew artifacts
        frame_id = msg.header.frame_id if msg.header.frame_id else 'base_link'
        try:
            t = self.tf_buffer.lookup_transform(
                'map',
                frame_id,
                msg.header.stamp,
                timeout=Duration(seconds=0.030),
            )
            pose_x = t.transform.translation.x
            pose_y = t.transform.translation.y
            pose_yaw = self.get_yaw_from_quaternion(t.transform.rotation)
        except TransformException:
            try:
                t = self.tf_buffer.lookup_transform(
                    'map',
                    frame_id,
                    Time(),
                    timeout=Duration(seconds=0.0),
                )
                pose_x = t.transform.translation.x
                pose_y = t.transform.translation.y
                pose_yaw = self.get_yaw_from_quaternion(t.transform.rotation)
            except TransformException:
                pose_x = self.current_x
                pose_y = self.current_y
                pose_yaw = self.current_yaw

        dt_scan = max(0.04, min(0.35, now - self.last_scan_time)) if self.last_scan_time is not None else self.mppi_dt

        # Full-360-beam polar segmentation, Kalman tracking, ML classification & 1-2s GRU trajectory prediction
        t_ml0 = time.perf_counter()
        tracks, ext_local, ext_map = self.perception.process_scan(
            ranges=ranges,
            angles=angles,
            pose_x=pose_x,
            pose_y=pose_y,
            pose_yaw=pose_yaw,
            dt=dt_scan,
            range_min=float(msg.range_min),
            range_max=float(msg.range_max),
            robot_ang_vel=self.actual_w,
            prediction_steps=self.horizon,
        )
        self._last_ml_infer_ms = (time.perf_counter() - t_ml0) * 1000.0

        if len(ext_local) == 0:
            self.obstacles = np.array([])
            self.dynamic_obstacles = []
            self.clutter_obstacles = []
            self.ml_obstacles = []
            self._latest_prox_local = None
            self._latest_scan_local = None
            self.last_scan_time = now
            return

        # Keep full external local scan (>= 0.115m) for frame-desync-free proximity checks,
        # and bounded local points (0.18m..6.0m) for wheel-slip / stationary-chassis cross-checks.
        self._latest_prox_local = ext_local
        r_ext = np.hypot(ext_local[:, 0], ext_local[:, 1])
        valid_local = (r_ext > 0.18) & (r_ext < 6.0)
        self._latest_scan_local = ext_local[valid_local] if np.any(valid_local) else None

        # Keep high-density external points for MPPI static cost (downsample only if > 450 points)
        self.obstacles = ext_map[::2] if len(ext_map) > 450 else ext_map

        if not self.enable_ml_perception:
            self.ml_obstacles = []
            self.dynamic_obstacles = []
            self.clutter_obstacles = []
            self.last_scan_time = now
            if self._active_drift_alert_msg or self._last_obs_alert_text:
                self._publish_ml_obstacle_outputs(now)
            return

        # Separate ML-classified tracks by semantic role
        new_dynamic_obs = []
        new_clutter_obs = []
        for tr in tracks:
            if tr.age < 2:
                continue
            if (
                tr.class_id == CLASS_PERSON
                and tr.speed >= 0.06
                and (tr.speed >= 0.08 or float(tr.class_probs[CLASS_PERSON]) >= 0.58)
            ):
                new_dynamic_obs.append({
                    'id': tr.track_id,
                    'pos': tr.pos,
                    'vel': tr.vel,
                    'speed': tr.speed,
                    'radius': max(0.22, min(0.42, tr.radius)),
                    'age': tr.age,
                    'class_name': tr.class_name,
                    'class_probs': tr.class_probs,
                    'pred_traj': tr.pred_traj,
                    'pred_std': tr.pred_std,
                    'is_leg_pair': tr.is_leg_pair,
                })
            elif tr.class_id in (CLASS_CLUTTER, CLASS_PERSON):
                new_clutter_obs.append({
                    'id': tr.track_id,
                    'pos': tr.pos,
                    'radius': max(0.18, min(0.45, tr.radius)),
                    'age': tr.age,
                    'class_name': tr.class_name,
                    'class_probs': tr.class_probs,
                })

        self.ml_obstacles = tracks
        self.dynamic_obstacles = new_dynamic_obs
        self.clutter_obstacles = new_clutter_obs
        self.last_scan_time = now

        # Publish RViz visualization markers, bridge alerts, and ML telemetry
        self._publish_ml_obstacle_outputs(now)

        # Real-time LiDAR dynamic obstacle detection logging (rate-limited to 1 Hz)
        if len(self.dynamic_obstacles) > 0 and (now - self._last_dyn_log_time) > 1.0:
            self._last_dyn_log_time = now
            for i, dob in enumerate(self.dynamic_obstacles):
                d_robot = math.hypot(dob['pos'][0] - self.current_x, dob['pos'][1] - self.current_y)
                p_person = float(dob['class_probs'][CLASS_PERSON])
                self.get_logger().info(
                    f"[LIDAR_SCAN: DYNAMIC_OBSTACLE] Tracked Obs #{dob.get('id', i+1)} [{dob['class_name']} p={p_person:.2f}] "
                    f"at map({dob['pos'][0]:.2f}, {dob['pos'][1]:.2f}) | "
                    f"Vel=({dob['vel'][0]:.2f}, {dob['vel'][1]:.2f}) Speed={dob['speed']:.2f}m/s | "
                    f"DistToRobot={d_robot:.2f}m | Infer={self._last_ml_infer_ms:.2f}ms | RobotPose=({self.current_x:.2f}, {self.current_y:.2f})"
                )

    def _publish_ml_obstacle_outputs(self, now: float):
        """Publish RViz MarkerArray, bridge /obstacle_alert, and /agv_obstacles_ml JSON."""
        sub_fn = getattr(self.obs_marker_pub, 'count_subscribers', None)
        has_marker_subs = (sub_fn() > 0) if callable(sub_fn) else True
        publish_markers = (self.state != 'IDLE') and has_marker_subs

        markers = None
        stamp = None
        if publish_markers:
            stamp = self.get_clock().now().to_msg()
            markers = MarkerArray()

            clear_m = Marker()
            clear_m.header.frame_id = "map"
            clear_m.header.stamp = stamp
            clear_m.action = Marker.DELETEALL
            markers.markers.append(clear_m)

        counts = {"WALL": 0, "CLUTTER": 0, "PERSON": 0}
        nearest_alert = None
        nearest_alert_dist = 2.4

        for tr in self.ml_obstacles:
            if tr.age < 2:
                continue
            counts[tr.class_name] = counts.get(tr.class_name, 0) + 1
            d_robot = math.hypot(float(tr.pos[0]) - self.current_x, float(tr.pos[1]) - self.current_y)

            if tr.class_id in (CLASS_PERSON, CLASS_CLUTTER) and d_robot < nearest_alert_dist:
                nearest_alert_dist = d_robot
                nearest_alert = tr

            if not publish_markers:
                continue

            # Bounding cylinder marker
            m = Marker()
            m.header.frame_id = "map"
            m.header.stamp = stamp
            m.ns = "ml_obstacles"
            m.id = int(tr.track_id)
            m.type = Marker.CYLINDER
            m.action = Marker.ADD
            m.pose.position.x = float(tr.pos[0])
            m.pose.position.y = float(tr.pos[1])
            m.pose.position.z = 0.45 if tr.class_id == CLASS_PERSON else 0.25
            m.pose.orientation.w = 1.0
            diam = float(max(0.20, 2.0 * tr.radius))
            m.scale.x = diam
            m.scale.y = diam
            m.scale.z = 0.90 if tr.class_id == CLASS_PERSON else 0.45
            if tr.class_id == CLASS_PERSON:
                m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.22, 0.12, 0.72
            elif tr.class_id == CLASS_CLUTTER:
                m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.78, 0.10, 0.68
            else:
                m.color.r, m.color.g, m.color.b, m.color.a = 0.55, 0.62, 0.70, 0.35
            markers.markers.append(m)

            # Text label for PERSON and CLUTTER
            if tr.class_id in (CLASS_PERSON, CLASS_CLUTTER):
                txt = Marker()
                txt.header.frame_id = "map"
                txt.header.stamp = stamp
                txt.ns = "ml_labels"
                txt.id = 10000 + int(tr.track_id)
                txt.type = Marker.TEXT_VIEW_FACING
                txt.action = Marker.ADD
                txt.pose.position.x = float(tr.pos[0])
                txt.pose.position.y = float(tr.pos[1])
                txt.pose.position.z = 1.05 if tr.class_id == CLASS_PERSON else 0.65
                txt.scale.z = 0.18
                txt.color.r, txt.color.g, txt.color.b, txt.color.a = 1.0, 1.0, 1.0, 0.95
                p_cls = float(tr.class_probs[tr.class_id])
                txt.text = f"#{tr.track_id} {tr.class_name} ({p_cls:.2f}) {tr.speed:.2f}m/s"
                markers.markers.append(txt)

            # Predicted 1-2s trajectory ribbon & uncertainty ellipses for PERSON
            if tr.class_id == CLASS_PERSON and tr.pred_traj is not None and len(tr.pred_traj) > 0:
                rib = Marker()
                rib.header.frame_id = "map"
                rib.header.stamp = stamp
                rib.ns = "ml_predictions"
                rib.id = 20000 + int(tr.track_id)
                rib.type = Marker.LINE_STRIP
                rib.action = Marker.ADD
                rib.scale.x = 0.045
                rib.color.r, rib.color.g, rib.color.b, rib.color.a = 0.0, 0.92, 1.0, 0.90
                p0 = Point(x=float(tr.pos[0]), y=float(tr.pos[1]), z=0.12)
                rib.points.append(p0)
                for pt in tr.pred_traj:
                    rib.points.append(Point(x=float(pt[0]), y=float(pt[1]), z=0.12))
                markers.markers.append(rib)

                # Uncertainty ellipses at 1.0s (idx 9) and horizon end
                if tr.pred_std is not None:
                    for k_idx in (min(9, len(tr.pred_traj) - 1), len(tr.pred_traj) - 1):
                        unc = Marker()
                        unc.header.frame_id = "map"
                        unc.header.stamp = stamp
                        unc.ns = "ml_uncertainty"
                        unc.id = 30000 + int(tr.track_id) * 10 + k_idx
                        unc.type = Marker.SPHERE
                        unc.action = Marker.ADD
                        unc.pose.position.x = float(tr.pred_traj[k_idx, 0])
                        unc.pose.position.y = float(tr.pred_traj[k_idx, 1])
                        unc.pose.position.z = 0.06
                        unc.pose.orientation.w = 1.0
                        unc.scale.x = float(max(0.15, 2.0 * tr.pred_std[k_idx, 0]))
                        unc.scale.y = float(max(0.15, 2.0 * tr.pred_std[k_idx, 1]))
                        unc.scale.z = 0.05
                        unc.color.r, unc.color.g, unc.color.b, unc.color.a = 0.1, 0.85, 1.0, 0.28
                        markers.markers.append(unc)

        if publish_markers and markers is not None:
            self.obs_marker_pub.publish(markers)

        # Publish /obstacle_alert for bridge_server.py (Flutter & Web UI)
        if nearest_alert is not None:
            obs_alert = f"{nearest_alert.class_name} detected at {nearest_alert_dist:.2f}m ({nearest_alert.speed:.2f} m/s)"
        else:
            obs_alert = ""

        if self._active_drift_alert_msg and obs_alert:
            alert_text = f"{self._active_drift_alert_msg} | {obs_alert}"
        elif self._active_drift_alert_msg:
            alert_text = self._active_drift_alert_msg
        else:
            alert_text = obs_alert

        if alert_text != self._last_obs_alert_text or (now - self._last_obs_alert_pub_time) > 1.0:
            self._last_obs_alert_text = alert_text
            self._last_obs_alert_pub_time = now
            amsg = String()
            amsg.data = alert_text
            self.obs_alert_pub.publish(amsg)

        # Publish structured summary for run_logger & diagnostics
        summary = String()
        summary.data = json.dumps({
            "counts": counts,
            "infer_ms": round(self._last_ml_infer_ms, 3),
            "dynamic_count": len(self.dynamic_obstacles),
            "clutter_count": len(self.clutter_obstacles),
        })
        self.ml_obs_pub.publish(summary)

    def densify_path(self, node_path, step_m=0.30):
        """Interpolate dense (x, y, theta) waypoints every step_m meters."""
        dense = []
        for i in range(len(node_path)):
            nx = self.map_data[node_path[i]]["x"]
            ny = self.map_data[node_path[i]]["y"]
            if i == 0:
                if len(node_path) > 1:
                    nx2 = self.map_data[node_path[1]]["x"]
                    ny2 = self.map_data[node_path[1]]["y"]
                    theta0 = math.atan2(ny2 - ny, nx2 - nx)
                else:
                    theta0 = self.current_yaw
                dense.append((nx, ny, theta0))
                continue
            px = self.map_data[node_path[i-1]]["x"]
            py = self.map_data[node_path[i-1]]["y"]
            seg_theta = math.atan2(ny - py, nx - px)
            seg_len = math.sqrt((nx - px)**2 + (ny - py)**2)
            num_steps = max(1, int(seg_len / step_m))
            for k in range(1, num_steps + 1):
                t = k / num_steps
                ix = px + t * (nx - px)
                iy = py + t * (ny - py)
                dense.append((ix, iy, seg_theta))

        # Smooth theta: point each waypoint toward the next dense point
        for i in range(len(dense) - 1):
            x1, y1, _ = dense[i]
            x2, y2, _ = dense[i + 1]
            dense[i] = (x1, y1, math.atan2(y2 - y1, x2 - x1))
        return dense

    def sequence_callback(self, msg):
        """Receives a JSON array of node IDs and builds a goal queue.

        Example message payload: '["N5", "N12", "N40"]'
        Each node ID is snapped to that graph node's (x, y) world coordinates.
        An empty array '[]' cancels the active mission and halts the robot.
        """
        if getattr(self, 'use_bt_coordinator', False):
            return
        if self._estop_active:
            self._stop_robot()
            self._publish_agv_state("ESTOP")
            self.get_logger().warn("[APP_BRIDGE] Ignoring goal_sequence — E-STOP is latched.")
            return

        if self._motor_stall_active:
            self._halt_with_fault(
                'MOTOR_STALL',
                self._motor_stall_reason
                or "Refusing goal_sequence — MOTOR_STALL is latched until /agv_estop False.",
            )
            return

        try:
            node_ids = json.loads(msg.data)
            if not isinstance(node_ids, list):
                self.get_logger().error("goal_sequence: expected a JSON array of node IDs.")
                return

            if len(node_ids) == 0:
                self.goal_queue = []
                self.path_plan = []
                self.node_path = []
                self._unpruned_node_path = []
                self.final_goal_x = None
                self.final_goal_y = None
                self.active_detour = None
                self._recovery_phase = None
                self.yield_start_time = None
                self._yield_clear_ticks = 0
                self._yield_resume_time = None
                self._yield_resume_pos = None
                self._yield_reroute_attempts = 0
                self._yield_recovery_cycles = 0
                self._obstacle_blocking_path = False
                self._next_plan_node_idx = 0
                if hasattr(self, '_online_edge_penalties') and self._online_edge_penalties is not None:
                    self._online_edge_penalties.clear()
                if hasattr(self, '_obstacle_memory') and self._obstacle_memory is not None:
                    self._obstacle_memory.clear()
                self.state = "IDLE"
                self._reset_ml_drift_state(restore_limits=True, clear_alert=True)
                self._reset_amcl_cov_guard_state(restore_limits=True, reset_attempts=True)
                self._sync_speed_derate()
                self._restore_nominal_mppi_params()
                self.mppi_tuner.reset()
                self._stop_robot()
                self._publish_agv_state("IDLE")
                self._publish_mission_progress("CANCELLED")
                self.mission_total = 0
                self.mission_current = 0
                self.publish_active_path()
                self.get_logger().info("[APP_BRIDGE] Mission cancelled — robot halted and queue cleared.")
                return

            loc_blocked, loc_reason = self._is_localization_blocked()
            if loc_blocked:
                self._halt_with_fault('MAP_MISMATCH', f"Refusing goal_sequence: {loc_reason}")
                return

            # Validate every node exists in the graph
            unknown = [n for n in node_ids if n not in self.map_data]
            if unknown:
                self.get_logger().error(f"goal_sequence: unknown node IDs {unknown}")
                return

            # Build queue from node world positions
            self._reset_amcl_cov_guard_state(restore_limits=True, reset_attempts=True)
            self._sync_speed_derate()
            self.goal_queue = [
                (self.map_data[n]["x"], self.map_data[n]["y"]) for n in node_ids
            ]
            self.mission_total = len(self.goal_queue)
            self.mission_current = 0
            self.get_logger().info(
                f"Mission loaded: {self.mission_total} goals -> {node_ids}"
            )
            # Kick off first goal immediately
            self._dispatch_next_goal()
        except json.JSONDecodeError as e:
            self.get_logger().error(f"goal_sequence: JSON parse error — {e}")

    def _dispatch_next_goal(self):
        """Dequeue the next goal and begin planning toward it."""
        if not self.goal_queue:
            self.get_logger().info("All mission goals completed! Robot idle.")
            self._publish_mission_progress("MISSION_COMPLETE")
            self.mission_total = 0
            self.mission_current = 0
            return

        goal_x, goal_y = self.goal_queue.pop(0)
        self.mission_current += 1
        self.get_logger().info(
            f"Mission goal {self.mission_current}/{self.mission_total}: "
            f"({goal_x:.2f}, {goal_y:.2f})"
        )
        # Reuse existing planning logic via a synthetic PoseStamped
        synthetic = PoseStamped()
        synthetic.pose.position.x = goal_x
        synthetic.pose.position.y = goal_y
        self._internal_seq_dispatch = True
        try:
            self.goal_callback(synthetic)
        finally:
            self._internal_seq_dispatch = False

    def _publish_mission_progress(self, status_override=None):
        """Publish a JSON mission progress string to /mission_progress."""
        status = status_override if status_override else self.state
        payload = {
            "current": self.mission_current,
            "total": self.mission_total,
            "goal_node": self.target_node,
            "state": status,
        }
        msg = String()
        msg.data = json.dumps(payload)
        self.mission_pub.publish(msg)

    def _build_lead_in(self, start_node, next_node=None):
        """Builds smooth linear lead-in waypoints from current robot position to start node."""
        if start_node not in self.map_data:
            return []
        sx = self.map_data[start_node]["x"]
        sy = self.map_data[start_node]["y"]
        if next_node and next_node in self.map_data:
            nx = self.map_data[next_node]["x"]
            ny = self.map_data[next_node]["y"]
            dot = (sx - self.current_x) * (nx - self.current_x) + (sy - self.current_y) * (ny - self.current_y)
            seg_d = self._dist_point_to_segment(self.current_x, self.current_y, sx, sy, nx, ny)
            if dot < -0.01 and seg_d < 0.35:
                return []
        dist_to_start = math.hypot(sx - self.current_x, sy - self.current_y)
        lead_in = []
        if dist_to_start > 0.08:
            num_lead = max(2, int(dist_to_start / 0.10))
            lead_th = math.atan2(sy - self.current_y, sx - self.current_x)
            for k in range(num_lead):
                t = k / float(num_lead)
                lx = self.current_x + t * (sx - self.current_x)
                ly = self.current_y + t * (sy - self.current_y)
                lead_in.append((lx, ly, lead_th))
        return lead_in

    def _build_lead_out(self, target_node, goal_x, goal_y):
        """Builds smooth linear lead-out waypoints from target node to exact user-clicked goal."""
        if target_node not in self.map_data or goal_x is None or goal_y is None:
            return []
        tx = self.map_data[target_node]["x"]
        ty = self.map_data[target_node]["y"]
        dist_to_goal = math.hypot(goal_x - tx, goal_y - ty)
        lead_out = []
        if dist_to_goal > 0.005:
            num_lead_out = max(1, int(math.ceil(dist_to_goal / 0.10)))
            lead_out_th = math.atan2(goal_y - ty, goal_x - tx)
            for k in range(1, num_lead_out + 1):
                t = k / float(num_lead_out)
                lx = tx + t * (goal_x - tx)
                ly = ty + t * (goal_y - ty)
                lead_out.append((lx, ly, lead_out_th))
        return lead_out

    def _collect_avoid_zones(self, extra_avoid=None):
        """Collect active avoidance discs [(x, y, radius), ...] for static path pruning."""
        zones = [(float(h['pos'][0]), float(h['pos'][1]), float(h['radius'])) for h in self.hazard_zones]
        if extra_avoid:
            for item in extra_avoid:
                zones.append((float(item[0]), float(item[1]), float(item[2])))
        if len(self.obstacles) > 0:
            step = max(1, len(self.obstacles) // 180)
            pts = self.obstacles[::step]
            d_sq = (pts[:, 0] - self.current_x) ** 2 + (pts[:, 1] - self.current_y) ** 2
            pts = pts[d_sq < 9.0]
            if len(pts) > 0 and (self.static_wall_mask is not None or self._static_wall_edt is not None):
                pts = pts[self._unmapped_mask(pts)]
            for p in pts:
                zones.append((float(p[0]), float(p[1]), 0.24))
        return zones

    def _is_segment_clear_static(self, x1, y1, x2, y2, min_clearance_m=0.19, avoid_zones=None):
        """Check whether segment (x1, y1)->(x2, y2) stays >= min_clearance_m from mapped walls and avoids obstacles."""
        if self._static_wall_edt is not None:
            dist = math.hypot(x2 - x1, y2 - y1)
            n_steps = max(2, int(math.ceil(dist / 0.03)))
            ts = np.linspace(0.0, 1.0, n_steps + 1)
            xs = x1 + ts * (x2 - x1)
            ys = y1 + ts * (y2 - y1)
            gxs = ((xs - self.static_map_origin_x) / self.static_map_resolution).astype(int)
            gys = ((ys - self.static_map_origin_y) / self.static_map_resolution).astype(int)
            in_bounds = (
                (gxs >= 0) & (gxs < self.static_map_width)
                & (gys >= 0) & (gys < self.static_map_height)
            )
            if not np.all(in_bounds):
                return False
            if np.any(self._static_wall_edt[gys, gxs] < float(min_clearance_m)):
                return False

        if avoid_zones is not None and len(avoid_zones) > 0:
            if isinstance(avoid_zones, np.ndarray):
                az = avoid_zones
            else:
                cache = getattr(self, '_avoid_zones_arr_cache', None)
                if cache is not None and cache[0] is avoid_zones and cache[1] == len(avoid_zones):
                    az = cache[2]
                else:
                    az = np.asarray(avoid_zones, dtype=np.float64)
                    self._avoid_zones_arr_cache = (avoid_zones, len(avoid_zones), az)
            dx = x2 - x1
            dy = y2 - y1
            l2 = dx * dx + dy * dy
            if l2 == 0.0:
                d2 = (az[:, 0] - x1) ** 2 + (az[:, 1] - y1) ** 2
            else:
                t = np.clip(((az[:, 0] - x1) * dx + (az[:, 1] - y1) * dy) / l2, 0.0, 1.0)
                px = x1 + t * dx
                py = y1 + t * dy
                d2 = (az[:, 0] - px) ** 2 + (az[:, 1] - py) ** 2
            if np.any(d2 < (az[:, 2] * az[:, 2])):
                return False
        return True

    def _segment_min_clearance_static(self, x1, y1, x2, y2) -> Optional[float]:
        """Return minimum static wall EDT clearance (m) along segment (x1, y1)->(x2, y2), or None if unavailable."""
        if self._static_wall_edt is None:
            return None
        dist = math.hypot(x2 - x1, y2 - y1)
        n_steps = max(2, int(math.ceil(dist / 0.03)))
        ts = np.linspace(0.0, 1.0, n_steps + 1)
        xs = x1 + ts * (x2 - x1)
        ys = y1 + ts * (y2 - y1)
        gxs = ((xs - self.static_map_origin_x) / self.static_map_resolution).astype(int)
        gys = ((ys - self.static_map_origin_y) / self.static_map_resolution).astype(int)
        in_bounds = (
            (gxs >= 0) & (gxs < self.static_map_width)
            & (gys >= 0) & (gys < self.static_map_height)
        )
        if not np.all(in_bounds):
            return 0.0
        return float(np.min(self._static_wall_edt[gys, gxs]))

    def _approach_clearance_penalty(self, sx: float, sy: float) -> float:
        """Soft clearance penalty for tight (<0.24m) start-approach segments instead of hard candidate drop."""
        clr = self._segment_min_clearance_static(self.current_x, self.current_y, sx, sy)
        if clr is None or clr >= 0.24:
            return 0.0
        return 0.35 * (0.24 - clr) / 0.08

    def _edt_clearance_at(self, x: float, y: float) -> Optional[float]:
        """Look up static wall EDT clearance (m) at world (x, y), or None if no EDT is loaded."""
        if self._static_wall_edt is None:
            return None
        gx = int((x - self.static_map_origin_x) / self.static_map_resolution)
        gy = int((y - self.static_map_origin_y) / self.static_map_resolution)
        if 0 <= gx < self.static_map_width and 0 <= gy < self.static_map_height:
            return float(self._static_wall_edt[gy, gx])
        return 0.0

    def _static_clearance_penalty(self, u_id: str, v_id: str) -> float:
        """Penalize edges touching tight wall nodes (< 0.28 m) to prefer center-aisle paths."""
        u_data = self.map_data.get(u_id)
        v_data = self.map_data.get(v_id)
        if u_data is None or v_data is None:
            return 0.0
        samples = []
        has_u_clr = "clearance" in u_data
        has_v_clr = "clearance" in v_data
        if has_u_clr:
            samples.append(float(u_data["clearance"]))
        else:
            cu = self._edt_clearance_at(u_data["x"], u_data["y"])
            if cu is not None:
                samples.append(cu)
        if has_v_clr:
            samples.append(float(v_data["clearance"]))
        else:
            cv = self._edt_clearance_at(v_data["x"], v_data["y"])
            if cv is not None:
                samples.append(cv)
        if (not has_u_clr or not has_v_clr) and self._static_wall_edt is not None:
            cm = self._edt_clearance_at(
                0.5 * (u_data["x"] + v_data["x"]),
                0.5 * (u_data["y"] + v_data["y"]),
            )
            if cm is not None:
                samples.append(cm)
        if not samples:
            return 0.0
        c = min(samples)
        if c >= 0.28:
            return 0.0
        return 0.50 * (0.28 - c) / 0.08

    def _path_total_cost(self, node_path, obstacle_centers=None):
        """Sum effective edge weights (and soft obstacle penalties) along a topological node path."""
        if not node_path or len(node_path) <= 1:
            return 0.0
        now = self._now_sec()
        obs_centers = self._active_obstacle_centers(obstacle_centers=obstacle_centers, now=now)
        total = 0.0
        for u, v in zip(node_path[:-1], node_path[1:]):
            w_best = None
            if u in self.map_data:
                for edge in self.map_data[u]["edges"]:
                    if edge["to_node"] == v:
                        w = self._effective_edge_weight(u, edge, now)
                        if w_best is None or w < w_best:
                            w_best = w
            seg_cost = w_best if w_best is not None else math.hypot(
                self.map_data[v]["x"] - self.map_data[u]["x"],
                self.map_data[v]["y"] - self.map_data[u]["y"],
            )
            seg_cost += self._static_clearance_penalty(u, v)
            if obs_centers and u in self.map_data and v in self.map_data:
                seg_cost += self._compute_obstacle_edge_penalty(
                    self.map_data[u]["x"], self.map_data[u]["y"],
                    self.map_data[v]["x"], self.map_data[v]["y"],
                    centers=obs_centers,
                )
            total += seg_cost
        return total

    def _plan_best_node_path(
        self,
        target_node,
        blocked_nodes=None,
        blocked_edges=None,
        ox=None,
        oy=None,
        safe_radius=0.32,
        exclude_same_node=False,
        obstacle_centers=None,
        reject_core_collision=False,
        max_start_goal_dist=None,
    ):
        """Select optimal start node + Dijkstra path minimizing (approach + heading turn + graph cost)."""
        blocked_nodes = blocked_nodes or set()
        blocked_edges = blocked_edges or set()
        if not target_node or target_node not in self.map_data:
            return [], None

        now = self._now_sec()
        obs_centers = self._active_obstacle_centers(obstacle_centers=obstacle_centers, now=now)
        best_score = float('inf')
        best_path = []
        best_start = None
        tested_nodes = set()

        def _cand_priority(item):
            d_to_s, s_node = item
            sx = self.map_data[s_node]["x"]
            sy = self.map_data[s_node]["y"]
            ang = math.atan2(sy - self.current_y, sx - self.current_x)
            turn_rad = abs(math.atan2(math.sin(ang - self.current_yaw), math.cos(ang - self.current_yaw)))
            turn_weight = 0.25 if d_to_s < 0.40 else 0.65
            return d_to_s + turn_weight * turn_rad + self._approach_clearance_penalty(sx, sy)

        def _evaluate_candidates(cand_list, max_eval=None):
            nonlocal best_score, best_path, best_start
            if max_eval is None:
                max_eval = 4 if len(self.map_data) > 1000 else 16
            ordered = sorted(cand_list, key=_cand_priority)
            for idx, (d_to_s, s_node) in enumerate(ordered):
                if idx >= max_eval:
                    break
                tested_nodes.add(s_node)
                path = self.calculate_dijkstra_avoiding(
                    s_node,
                    target_node,
                    blocked_nodes,
                    blocked_edges,
                    obstacle_centers=obstacle_centers,
                    exclude_core_pos=(ox, oy) if (reject_core_collision and ox is not None and oy is not None) else None,
                )
                if not path or (exclude_same_node and len(path) <= 1):
                    continue
                if reject_core_collision and ox is not None and oy is not None and len(path) > 1:
                    hits_core = False
                    for u, v in zip(path[:-1], path[1:]):
                        if u not in self.map_data or v not in self.map_data:
                            continue
                        if target_node in (u, v):
                            continue
                        d_seg = self._dist_point_to_segment(
                            ox, oy,
                            self.map_data[u]["x"], self.map_data[u]["y"],
                            self.map_data[v]["x"], self.map_data[v]["y"],
                        )
                        if d_seg < 0.22:
                            hits_core = True
                            break
                    if hits_core:
                        continue
                ref_nid = s_node if (d_to_s > 0.10 or len(path) < 2) else path[1]
                ang = math.atan2(
                    self.map_data[ref_nid]["y"] - self.current_y,
                    self.map_data[ref_nid]["x"] - self.current_x,
                )
                turn_rad = abs(math.atan2(math.sin(ang - self.current_yaw), math.cos(ang - self.current_yaw)))
                turn_corner = 0.0
                if d_to_s > 0.10 and len(path) >= 2 and path[1] in self.map_data:
                    seg_ang = math.atan2(
                        self.map_data[path[1]]["y"] - self.map_data[s_node]["y"],
                        self.map_data[path[1]]["x"] - self.map_data[s_node]["x"],
                    )
                    turn_corner = abs(math.atan2(math.sin(seg_ang - ang), math.cos(seg_ang - ang)))
                turn_weight = (
                    0.25
                    if (d_to_s < 0.40 and turn_corner <= 0.5 * math.pi and turn_rad <= math.radians(40.0))
                    else 0.65
                )
                corner_weight = 0.80 if turn_corner > 0.5 * math.pi else 0.39
                turn_pen = turn_weight * turn_rad + corner_weight * turn_corner
                sharp_thresh = math.radians(85.0)
                if 0.03 < d_to_s <= 0.10 and len(path) >= 2 and path[1] in self.map_data:
                    dx_out = self.map_data[path[1]]["x"] - self.map_data[s_node]["x"]
                    dy_out = self.map_data[path[1]]["y"] - self.map_data[s_node]["y"]
                    if math.hypot(dx_out, dy_out) >= 0.03:
                        ang_in = math.atan2(
                            self.map_data[s_node]["y"] - self.current_y,
                            self.map_data[s_node]["x"] - self.current_x,
                        )
                        ang_out = math.atan2(dy_out, dx_out)
                        c_entry = abs(math.atan2(math.sin(ang_out - ang_in), math.cos(ang_out - ang_in)))
                        if c_entry > sharp_thresh:
                            turn_pen += 0.55 * (c_entry - sharp_thresh) + 0.35
                for k in range(1, len(path) - 1):
                    u_id, v_id, w_id = path[k - 1], path[k], path[k + 1]
                    if u_id not in self.map_data or v_id not in self.map_data or w_id not in self.map_data:
                        continue
                    dx1 = self.map_data[v_id]["x"] - self.map_data[u_id]["x"]
                    dy1 = self.map_data[v_id]["y"] - self.map_data[u_id]["y"]
                    dx2 = self.map_data[w_id]["x"] - self.map_data[v_id]["x"]
                    dy2 = self.map_data[w_id]["y"] - self.map_data[v_id]["y"]
                    if math.hypot(dx1, dy1) < 0.03 or math.hypot(dx2, dy2) < 0.03:
                        continue
                    ang_in = math.atan2(dy1, dx1)
                    ang_out = math.atan2(dy2, dx2)
                    c_rad = abs(math.atan2(math.sin(ang_out - ang_in), math.cos(ang_out - ang_in)))
                    if c_rad > sharp_thresh:
                        turn_pen += 0.55 * (c_rad - sharp_thresh) + 0.35
                if obs_centers:
                    app_centers = []
                    sx_cur = self.map_data[s_node]["x"]
                    sy_cur = self.map_data[s_node]["y"]
                    ux_s = sx_cur - self.current_x
                    uy_s = sy_cur - self.current_y
                    for cx, cy, cr in obs_centers:
                        d_rob_c = math.hypot(self.current_x - cx, self.current_y - cy)
                        d_end_c = math.hypot(sx_cur - cx, sy_cur - cy)
                        d_seg_c = self._dist_point_to_segment(
                            cx, cy, self.current_x, self.current_y, sx_cur, sy_cur
                        )
                        # Exclude close flank/rear obstacle when candidate clears monotonically past it without cutting closer
                        if (
                            d_rob_c < (cr + 0.05)
                            and d_seg_c >= max(0.04, d_rob_c - 0.02)
                            and d_end_c >= (d_rob_c + 0.05)
                        ):
                            continue
                        app_centers.append((cx, cy, cr))
                    approach_pen = (
                        self._compute_obstacle_edge_penalty(
                            self.current_x, self.current_y, sx_cur, sy_cur, centers=app_centers
                        )
                        if app_centers
                        else 0.0
                    )
                else:
                    approach_pen = 0.0
                approach_clr_pen = self._approach_clearance_penalty(
                    self.map_data[s_node]["x"], self.map_data[s_node]["y"]
                )
                detour_pen = 0.0
                if self.final_goal_x is not None and self.final_goal_y is not None:
                    goal_dist_now = math.hypot(self.final_goal_x - self.current_x, self.final_goal_y - self.current_y)
                    s_goal_dist = math.hypot(
                        self.final_goal_x - self.map_data[s_node]["x"],
                        self.final_goal_y - self.map_data[s_node]["y"],
                    )
                    backward_excess = max(0.0, s_goal_dist - (goal_dist_now + 0.25))
                    path_euclid = sum(
                        math.hypot(
                            self.map_data[v]["x"] - self.map_data[u]["x"],
                            self.map_data[v]["y"] - self.map_data[u]["y"],
                        )
                        for u, v in zip(path[:-1], path[1:])
                        if u in self.map_data and v in self.map_data
                    )
                    detour_stretch = max(0.0, (d_to_s + path_euclid) - max(1.20, 2.20 * goal_dist_now))
                    detour_pen = 0.85 * backward_excess + 0.90 * detour_stretch
                score = d_to_s + approach_pen + approach_clr_pen + turn_pen + detour_pen + self._path_total_cost(
                    path, obstacle_centers=obstacle_centers
                )
                if score < best_score:
                    best_score = score
                    best_path = path
                    best_start = s_node

        use_kdtree = (
            getattr(self, 'node_kdtree', None) is not None
            and len(getattr(self, 'node_ids', ())) == len(self.map_data)
        )
        for max_r in (1.0, 1.6):
            cands = []
            if use_kdtree:
                cand_nids = [
                    self.node_ids[idx_k]
                    for idx_k in self.node_kdtree.query_ball_point([self.current_x, self.current_y], max_r)
                ]
            else:
                cand_nids = list(self.map_data.keys())
            for nid in cand_nids:
                data = self.map_data[nid]
                if nid in tested_nodes or nid in blocked_nodes:
                    continue
                if exclude_same_node and nid == target_node:
                    continue
                if (
                    max_start_goal_dist is not None
                    and self.final_goal_x is not None
                    and self.final_goal_y is not None
                    and math.hypot(data["x"] - self.final_goal_x, data["y"] - self.final_goal_y) > max_start_goal_dist
                ):
                    continue
                dist = math.hypot(data["x"] - self.current_x, data["y"] - self.current_y)
                if dist > max_r:
                    continue
                if ox is not None and oy is not None:
                    if not self._segment_clears_disc(
                        ox, oy, safe_radius, self.current_x, self.current_y, data["x"], data["y"]
                    ):
                        continue
                if any(
                    not self._segment_clears_disc(
                        h['pos'][0], h['pos'][1], h['radius'],
                        self.current_x, self.current_y, data["x"], data["y"],
                    )
                    for h in self.hazard_zones
                ):
                    continue
                cands.append((dist, nid))

            if self._static_wall_edt is not None and len(cands) > 1:
                wall_clear = [
                    (d, nid) for (d, nid) in cands
                    if self._is_segment_clear_static(
                        self.current_x, self.current_y,
                        self.map_data[nid]["x"], self.map_data[nid]["y"],
                        min_clearance_m=0.16,
                    )
                ]
                if wall_clear:
                    cands = wall_clear

            if cands:
                _evaluate_candidates(cands)
            if best_path:
                break

        if not best_path:
            fb = self.find_best_reroute_start_node(self.current_x, self.current_y, self.current_yaw, blocked_nodes)
            if not fb:
                fb = self.find_closest_node(self.current_x, self.current_y)
            if fb and fb not in tested_nodes and fb not in blocked_nodes and (not exclude_same_node or fb != target_node):
                if (
                    max_start_goal_dist is None
                    or self.final_goal_x is None
                    or self.final_goal_y is None
                    or math.hypot(
                        self.map_data[fb]["x"] - self.final_goal_x,
                        self.map_data[fb]["y"] - self.final_goal_y,
                    ) <= max_start_goal_dist
                ):
                    d_fb = math.hypot(self.map_data[fb]["x"] - self.current_x, self.map_data[fb]["y"] - self.current_y)
                    _evaluate_candidates([(d_fb, fb)])

        return best_path, best_start

    def _smooth_polyline_chaikin_edt(self, pts, min_clearance_m=0.19, avoid_zones=None):
        """Apply EDT-verified 2-pass Chaikin corner filleting per corner, falling back on violation."""
        clean = []
        for p in pts:
            px, py = float(p[0]), float(p[1])
            if not clean or math.hypot(px - clean[-1][0], py - clean[-1][1]) >= 1e-4:
                clean.append((px, py))
        if len(clean) < 3:
            return clean

        def _chaikin_clamped(poly, passes=2):
            cur = list(poly)
            for _ in range(passes):
                if len(cur) < 2:
                    break
                nxt = [cur[0]]
                for idx in range(len(cur) - 1):
                    x0, y0 = cur[idx]
                    x1, y1 = cur[idx + 1]
                    nxt.append((0.75 * x0 + 0.25 * x1, 0.75 * y0 + 0.25 * y1))
                    nxt.append((0.25 * x0 + 0.75 * x1, 0.25 * y0 + 0.75 * y1))
                nxt.append(cur[-1])
                cur = nxt
            dedup = [cur[0]]
            for qx, qy in cur[1:-1]:
                if math.hypot(qx - dedup[-1][0], qy - dedup[-1][1]) >= 0.01:
                    dedup.append((qx, qy))
            if math.hypot(cur[-1][0] - dedup[-1][0], cur[-1][1] - dedup[-1][1]) >= 1e-4:
                dedup.append(cur[-1])
            return dedup

        smoothed = [clean[0]]
        for k in range(1, len(clean) - 1):
            p_prev = clean[k - 1]
            p_curr = clean[k]
            p_next = clean[k + 1]
            vx_in, vy_in = p_curr[0] - p_prev[0], p_curr[1] - p_prev[1]
            vx_out, vy_out = p_next[0] - p_curr[0], p_next[1] - p_curr[1]
            d_in = math.hypot(vx_in, vy_in)
            d_out = math.hypot(vx_out, vy_out)
            if d_in < 0.05 or d_out < 0.05:
                smoothed.append(p_curr)
                continue
            ux_in, uy_in = vx_in / d_in, vy_in / d_in
            ux_out, uy_out = vx_out / d_out, vy_out / d_out
            cos_ang = ux_in * ux_out + uy_in * uy_out
            if cos_ang > 0.996:
                smoothed.append(p_curr)
                continue

            accepted_fillet = None
            for r_fillet in (0.35, 0.18):
                s_in = min(0.45 * d_in, r_fillet)
                s_out = min(0.45 * d_out, r_fillet)
                if s_in < 0.04 or s_out < 0.04:
                    continue
                pt_a = (p_curr[0] - s_in * ux_in, p_curr[1] - s_in * uy_in)
                pt_b = (p_curr[0] + s_out * ux_out, p_curr[1] + s_out * uy_out)
                mid_in = (0.5 * (pt_a[0] + p_curr[0]), 0.5 * (pt_a[1] + p_curr[1]))
                mid_out = (0.5 * (p_curr[0] + pt_b[0]), 0.5 * (p_curr[1] + pt_b[1]))
                fillet = _chaikin_clamped([pt_a, mid_in, mid_out, pt_b], passes=2)
                if len(fillet) < 3:
                    continue
                if all(
                    self._is_segment_clear_static(
                        fillet[m][0], fillet[m][1],
                        fillet[m + 1][0], fillet[m + 1][1],
                        min_clearance_m=min_clearance_m,
                        avoid_zones=avoid_zones,
                    )
                    for m in range(len(fillet) - 1)
                ):
                    accepted_fillet = fillet
                    break

            if accepted_fillet is not None:
                for fx, fy in accepted_fillet:
                    if math.hypot(fx - smoothed[-1][0], fy - smoothed[-1][1]) >= 1e-4:
                        smoothed.append((fx, fy))
            else:
                if math.hypot(p_curr[0] - smoothed[-1][0], p_curr[1] - smoothed[-1][1]) >= 1e-4:
                    smoothed.append(p_curr)

        if math.hypot(clean[-1][0] - smoothed[-1][0], clean[-1][1] - smoothed[-1][1]) >= 1e-4:
            smoothed.append(clean[-1])
        return smoothed

    def _set_node_path_plan(self, node_path, start_node, goal_x, goal_y, extra_avoid=None):
        """Assemble densified trajectory with LoS string-pulling and EDT-verified Chaikin smoothing."""
        self._unpruned_node_path = list(node_path)
        if self._static_wall_edt is None or len(node_path) == 0:
            self.node_path = node_path
            base_plan = self.densify_path(self.node_path, step_m=0.15)
            next_node = node_path[1] if len(node_path) >= 2 else None
            lead_in = self._build_lead_in(start_node, next_node=next_node)
            end_node = node_path[-1] if node_path else self.target_node
            lead_out = self._build_lead_out(end_node, goal_x, goal_y) if goal_x is not None else []
            self.path_plan = lead_in + base_plan + lead_out

            if len(lead_in) == 0 and len(self.path_plan) > 1:
                search_end = min(len(self.path_plan), 10)
                dists = [math.hypot(self.path_plan[k][0] - self.current_x, self.path_plan[k][1] - self.current_y) for k in range(search_end)]
                self.current_target_index = int(np.argmin(dists))
            else:
                self.current_target_index = 0
            self._visited_plan_nodes = set()
            self._next_plan_node_idx = 0
            self._is_pivoting = False
            return

        anchors = [((self.current_x, self.current_y), None)]
        for nid in node_path:
            if nid in self.map_data:
                anchors.append(((self.map_data[nid]["x"], self.map_data[nid]["y"]), nid))
        if goal_x is not None and goal_y is not None:
            anchors.append(((goal_x, goal_y), None))

        avoid_zones = self._collect_avoid_zones(extra_avoid=extra_avoid)
        los_min_clr = 0.19 if not avoid_zones else 0.20

        if getattr(self, "enable_congestion_aware_routing", False):
            # Keep congestion-selected topological waypoints intact (do not collapse via LoS shortcuts)
            # while still dropping backward start_node if already passed and smoothing corners with Chaikin+EDT.
            pruned = list(anchors)
            if len(pruned) >= 3 and pruned[1][1] is not None:
                p0x, p0y = pruned[0][0]
                p1x, p1y = pruned[1][0]
                p2x, p2y = pruned[2][0]
                dot = (p1x - p0x) * (p2x - p0x) + (p1y - p0y) * (p2y - p0y)
                seg_d = self._dist_point_to_segment(p0x, p0y, p1x, p1y, p2x, p2y)
                if (
                    dot < -0.01
                    and seg_d < 0.35
                    and self._is_segment_clear_static(p0x, p0y, p2x, p2y, min_clearance_m=los_min_clr, avoid_zones=avoid_zones)
                ):
                    pruned = [pruned[0]] + pruned[2:]
            surviving_nodes = [nid for (_, nid) in pruned if nid is not None]
            self.node_path = surviving_nodes if surviving_nodes else [node_path[-1]]
        else:
            edge_clrs = [
                self._segment_min_clearance_static(
                    anchors[k][0][0], anchors[k][0][1],
                    anchors[k + 1][0][0], anchors[k + 1][0][1],
                )
                for k in range(len(anchors) - 1)
            ]
            pruned = [anchors[0]]
            i = 0
            while i < len(anchors) - 1:
                next_i = i + 1
                x1, y1 = anchors[i][0]
                for j in range(len(anchors) - 1, i + 1, -1):
                    x2, y2 = anchors[j][0]
                    is_goal_endpoint = (
                        j == len(anchors) - 1
                        and goal_x is not None
                        and goal_y is not None
                    )
                    # Exclude the terminal target_node->goal leg when evaluating whether the
                    # graph sub-chain has safe clearance (>= 0.22m), so a goal placed ~0.20m
                    # from a wall cannot downgrade multi-hop protection around earlier corners.
                    chain_end = (j - 1) if (is_goal_endpoint and j - 1 > i) else j
                    valid_clrs = [c for c in edge_clrs[i:chain_end] if c is not None]
                    subchain_clr = min(valid_clrs) if valid_clrs else None
                    if subchain_clr is not None and subchain_clr >= 0.22:
                        shortcut_req_clr = max(los_min_clr, 0.23)
                    elif subchain_clr is not None:
                        shortcut_req_clr = max(los_min_clr, subchain_clr - 1e-4)
                    else:
                        shortcut_req_clr = los_min_clr

                    if self._is_segment_clear_static(
                        x1, y1, x2, y2, min_clearance_m=shortcut_req_clr, avoid_zones=avoid_zones
                    ):
                        next_i = j
                        break
                    # If target_node sits closer to a static wall than the direct final leg,
                    # allow skipping only that single tight target_node (j == i + 2) whenever
                    # the direct final leg keeps >=0.19m wall clearance.
                    if (
                        is_goal_endpoint
                        and j == i + 2
                        and self._is_segment_clear_static(x1, y1, x2, y2, min_clearance_m=0.19, avoid_zones=avoid_zones)
                    ):
                        px_prev, py_prev = anchors[j - 1][0]
                        gx_p = int((px_prev - self.static_map_origin_x) / self.static_map_resolution)
                        gy_p = int((py_prev - self.static_map_origin_y) / self.static_map_resolution)
                        if (
                            0 <= gx_p < self.static_map_width
                            and 0 <= gy_p < self.static_map_height
                            and float(self._static_wall_edt[gy_p, gx_p]) < 0.22
                        ):
                            next_i = j
                            break
                pruned.append(anchors[next_i])
                i = next_i

            surviving_nodes = [nid for (_, nid) in pruned if nid is not None]
            self.node_path = surviving_nodes if surviving_nodes else [node_path[-1]]

        smoothed_pts = self._smooth_polyline_chaikin_edt(
            [pt for (pt, _) in pruned],
            min_clearance_m=los_min_clr,
            avoid_zones=avoid_zones,
        )

        dense = []
        for idx in range(len(smoothed_pts) - 1):
            x1, y1 = smoothed_pts[idx]
            x2, y2 = smoothed_pts[idx + 1]
            seg_len = math.hypot(x2 - x1, y2 - y1)
            if seg_len < 1e-4:
                continue
            seg_th = math.atan2(y2 - y1, x2 - x1)
            n_steps = max(1, int(math.ceil(seg_len / 0.10)))
            for k in range(1, n_steps + 1):
                t = k / float(n_steps)
                dense.append((x1 + t * (x2 - x1), y1 + t * (y2 - y1), seg_th))

        if not dense and goal_x is not None and goal_y is not None:
            th = math.atan2(goal_y - self.current_y, goal_x - self.current_x)
            dense = [(goal_x, goal_y, th)]

        for k in range(len(dense) - 1):
            x1, y1, _ = dense[k]
            x2, y2, _ = dense[k + 1]
            dense[k] = (x1, y1, math.atan2(y2 - y1, x2 - x1))

        self.path_plan = dense
        self.current_target_index = 0
        self._visited_plan_nodes = set()
        self._next_plan_node_idx = 0
        self._is_pivoting = False

    def goal_callback(self, msg):
        if self._estop_active:
            self._stop_robot()
            self._publish_agv_state("ESTOP")
            self.get_logger().warn("[APP_BRIDGE] Ignoring goal — E-STOP is latched.")
            return

        if self._motor_stall_active:
            self._halt_with_fault(
                'MOTOR_STALL',
                self._motor_stall_reason
                or "Refusing goal — MOTOR_STALL is latched until /agv_estop False.",
            )
            return

        loc_blocked, loc_reason = self._is_localization_blocked()
        if loc_blocked:
            self._halt_with_fault('MAP_MISMATCH', f"Refusing goal: {loc_reason}")
            return

        self.update_robot_pose()
        if not self.odom_ready:
            self.get_logger().warn("Waiting for localization/odometry before accepting goals.")
            return

        goal_x = msg.pose.position.x
        goal_y = msg.pose.position.y

        # Detect and announce preemption if overwriting an active navigation goal
        if self.state in ("PLANNING", "NAVIGATING", "YIELDING", "RECOVERY", "RECOVERING", "RE_ROUTING", "DETOURING"):
            prev_gx = self.final_goal_x
            prev_gy = self.final_goal_y
            if prev_gx is not None and prev_gy is not None:
                rem_dist = math.hypot(prev_gx - self.current_x, prev_gy - self.current_y)
                self.get_logger().warn(
                    f"[BRAIN: PREEMPTED] Active goal ({prev_gx:.2f}, {prev_gy:.2f}) in state={self.state} "
                    f"preempted by new goal ({goal_x:.2f}, {goal_y:.2f}) | remaining_dist={rem_dist:.2f}m"
                )
            else:
                self.get_logger().warn(
                    f"[BRAIN: PREEMPTED] Active navigation in state={self.state} "
                    f"preempted by new goal ({goal_x:.2f}, {goal_y:.2f})"
                )
            self._stop_robot()
            self.active_detour = None
            if not getattr(self, 'use_bt_coordinator', False) and not getattr(self, '_internal_seq_dispatch', False):
                self.goal_queue = []
                self.mission_total = 0
                self.mission_current = 0
            self._publish_agv_state("PREEMPTED")
        elif (
            self.goal_queue
            and not getattr(self, 'use_bt_coordinator', False)
            and not getattr(self, '_internal_seq_dispatch', False)
        ):
            self.goal_queue = []
            self.mission_total = 0
            self.mission_current = 0

        self.final_goal_x = goal_x
        self.final_goal_y = goal_y

        self.state = "PLANNING"
        self._publish_agv_state("PLANNING")
        self.get_logger().info(f"Received Goal: ({goal_x:.2f}, {goal_y:.2f})")

        # Reset active recovery and safety monitors while retaining unexpired hazard/edge memory within TTL
        now = self._now_sec()
        self._recovery_phase = None
        self._last_recovery_end_time = 0.0
        self._reroute_cooldown_time = 0.0
        self._yield_reroute_attempts = 0
        self._yield_recovery_cycles = 0
        self.yield_start_time = None
        self._yield_clear_ticks = 0
        self._yield_resume_time = None
        self._yield_resume_pos = None
        self._obstacle_blocking_path = False
        self._corridor_obs_persist_ticks = 0
        self._stuck_counter = 0
        self._prev_heading_err = None
        self._is_pivoting = False
        self._next_plan_node_idx = 0
        self._unpruned_node_path = []
        self._slip_anchor_odom = None
        self._slip_anchor_scan = None
        self._slip_anchor_scan_seq = 0
        self._slip_strikes = 0
        self._map_mismatch_strikes = 0
        self._reset_ml_drift_state(restore_limits=True, clear_alert=True)
        self._reset_amcl_cov_guard_state(restore_limits=True, reset_attempts=True)
        self._sync_speed_derate()
        self._restore_nominal_mppi_params()
        self.mppi_tuner.reset()
        self.restore_unblocked_edges()
        self.hazard_zones = [h for h in self.hazard_zones if now < float(h.get('expire_time', 0.0))]
        self._prune_obstacle_memory(now)

        start_node = self.find_closest_node(self.current_x, self.current_y)
        self.target_node = self.find_closest_node(goal_x, goal_y)

        self.get_logger().info(f"Snapping to nodes: Start={start_node}, Target={self.target_node}")

        dist_direct = math.hypot(goal_x - self.current_x, goal_y - self.current_y)
        if dist_direct < self.goal_arrival_tolerance:
            self.get_logger().info(f"[BRAIN] Already at target destination ({dist_direct:.3f}m < {self.goal_arrival_tolerance:.2f}m). Arrival complete.")
            self.state = "IDLE"
            self.path_plan = []
            self.node_path = []
            self._unpruned_node_path = []
            self.active_detour = None
            self._restore_nominal_mppi_params()
            self.mppi_tuner.reset()
            self._stop_robot()
            self.publish_active_path()
            self._publish_agv_state("ARRIVED")
            if self.goal_queue:
                self._dispatch_next_goal()
            elif self.mission_total > 0:
                self._publish_mission_progress("MISSION_COMPLETE")
                self.mission_total = 0
                self.mission_current = 0
            return

        if any(math.hypot(goal_x - h['pos'][0], goal_y - h['pos'][1]) < 0.28 for h in self.hazard_zones):
            self._abort_obstacle_blocked(
                f"New goal ({goal_x:.2f}, {goal_y:.2f}) / target {self.target_node} lies inside an active hazard zone."
            )
            return

        # Clear active corner proximity escape streak on navigation reset
        self._last_recovery_hazard = None
        self._proximity_escape_times = []
        self._proximity_escape_anchor = None

        avoid_zones = self._collect_avoid_zones()
        use_smart_planner = not getattr(self, "enable_congestion_aware_routing", False)
        direct_hazard_clear = all(
            self._dist_point_to_segment(h['pos'][0], h['pos'][1], self.current_x, self.current_y, goal_x, goal_y) >= h['radius']
            for h in self.hazard_zones
        )
        direct_min_clr = 0.19 if not avoid_zones else 0.20
        direct_clear = (
            use_smart_planner
            and self._static_wall_edt is not None
            and dist_direct <= 2.5
            and self._is_segment_clear_static(
                self.current_x,
                self.current_y,
                goal_x,
                goal_y,
                min_clearance_m=direct_min_clr,
                avoid_zones=avoid_zones,
            )
        )
        same_node_clear = (
            start_node == self.target_node
            and direct_hazard_clear
            and (
                self._static_wall_edt is None
                or self._is_segment_clear_static(
                    self.current_x, self.current_y, goal_x, goal_y,
                    min_clearance_m=0.16, avoid_zones=avoid_zones,
                )
            )
        )
        if direct_clear or same_node_clear:
            num_pts = max(3, int(math.ceil(dist_direct / 0.08)))
            direct_th = math.atan2(goal_y - self.current_y, goal_x - self.current_x)
            self.node_path = [self.target_node] if self.target_node else [start_node]
            self._unpruned_node_path = (
                [start_node, self.target_node]
                if (start_node and self.target_node and start_node != self.target_node)
                else list(self.node_path)
            )
            self.path_plan = [
                (self.current_x + (k / float(num_pts)) * (goal_x - self.current_x),
                 self.current_y + (k / float(num_pts)) * (goal_y - self.current_y),
                 direct_th)
                for k in range(1, num_pts + 1)
            ]
            self.current_target_index = 0
            self._visited_plan_nodes = set()
            self._next_plan_node_idx = 0
            self._is_pivoting = False
        else:
            blocked_nodes = set()
            use_kdtree_hz = (
                getattr(self, 'node_kdtree', None) is not None
                and len(getattr(self, 'node_ids', ())) == len(self.map_data)
            )
            for h in self.hazard_zones:
                hx, hy, hr = float(h['pos'][0]), float(h['pos'][1]), float(h['radius'])
                cand_nids = (
                    [self.node_ids[idx_k] for idx_k in self.node_kdtree.query_ball_point([hx, hy], hr)]
                    if use_kdtree_hz
                    else list(self.map_data.keys())
                )
                for nid in cand_nids:
                    data = self.map_data[nid]
                    if math.hypot(data["x"] - hx, data["y"] - hy) < hr:
                        if nid == self.target_node and math.hypot(goal_x - hx, goal_y - hy) >= 0.28:
                            continue
                        blocked_nodes.add(nid)
            blocked_edges = set(self.blocked_edges.keys())

            if use_smart_planner:
                node_path, chosen_start = self._plan_best_node_path(
                    self.target_node,
                    blocked_nodes=blocked_nodes,
                    blocked_edges=blocked_edges,
                    exclude_same_node=False,
                )
            else:
                start_wall_clear = (
                    start_node is not None
                    and start_node in self.map_data
                    and (
                        self._static_wall_edt is None
                        or self._is_segment_clear_static(
                            self.current_x, self.current_y,
                            self.map_data[start_node]["x"], self.map_data[start_node]["y"],
                            min_clearance_m=0.16,
                        )
                    )
                )
                if start_wall_clear and start_node not in blocked_nodes:
                    node_path = self.calculate_dijkstra_avoiding(
                        start_node, self.target_node, blocked_nodes, blocked_edges
                    )
                    chosen_start = start_node
                else:
                    node_path, chosen_start = self._plan_best_node_path(
                        self.target_node,
                        blocked_nodes=blocked_nodes,
                        blocked_edges=blocked_edges,
                        exclude_same_node=False,
                    )

            if not node_path and (
                self.target_node in blocked_nodes
                or any(math.hypot(goal_x - h['pos'][0], goal_y - h['pos'][1]) < 0.28 for h in self.hazard_zones)
            ):
                self._abort_obstacle_blocked(
                    f"New goal ({goal_x:.2f}, {goal_y:.2f}) / target {self.target_node} lies inside an active hazard zone."
                )
                return

            if not node_path:
                node_path, chosen_start = self._plan_best_node_path(
                    self.target_node,
                    blocked_nodes=blocked_nodes,
                    blocked_edges=blocked_edges,
                    exclude_same_node=False,
                )
            if not node_path:
                node_path = self.calculate_dijkstra(start_node, self.target_node)
                chosen_start = start_node

            if not node_path:
                self.state = "IDLE"
                self._publish_agv_state("IDLE")
                return

            self._set_node_path_plan(node_path, chosen_start or start_node, goal_x, goal_y)

        self.get_logger().info(
            f"Active Plan: {self.node_path} ({len(self.path_plan)} waypoints, "
            f"ending at destination ({self.path_plan[-1][0]:.2f}, {self.path_plan[-1][1]:.2f}))"
        )

        self.last_cmd_v = 0.0
        self.last_cmd_w = 0.0
        self.last_pub_v = 0.0
        self.last_pub_w = 0.0
        self.last_target_v = 0.0
        self.last_target_w = 0.0
        self.state = "NAVIGATING"
        self._publish_agv_state("NAVIGATING")
        self.publish_active_path()
        self._publish_mission_progress()

    def publish_active_path(self):
        ros_path = Path()
        ros_path.header.frame_id = "map"
        ros_path.header.stamp = self.get_clock().now().to_msg()
        for (px, py, ptheta) in self.path_plan:
            pose = PoseStamped()
            pose.header.frame_id = "map"
            pose.pose.position.x = px
            pose.pose.position.y = py
            pose.pose.orientation.z = math.sin(ptheta / 2.0)
            pose.pose.orientation.w = math.cos(ptheta / 2.0)
            ros_path.poses.append(pose)
        self.path_pub.publish(ros_path)

    def _compute_path_curvature_preview(self, start_idx: int, preview_dist: float):
        """Compute max Menger curvature (1/m) and cumulative heading change (rad) over preview_dist."""
        n_pts = len(self.path_plan)
        if n_pts < 2:
            return 0.0, 0.0

        idx0 = max(0, min(int(start_idx), n_pts - 1))
        target_arc = max(0.05, float(preview_dist))

        raw_pts = [(float(self.path_plan[idx0][0]), float(self.path_plan[idx0][1]))]
        arc = 0.0
        for i in range(idx0, n_pts - 1):
            x1, y1 = float(self.path_plan[i][0]), float(self.path_plan[i][1])
            x2, y2 = float(self.path_plan[i + 1][0]), float(self.path_plan[i + 1][1])
            seg = math.hypot(x2 - x1, y2 - y1)
            if seg >= 0.04 or i == n_pts - 2:
                if math.hypot(x2 - raw_pts[-1][0], y2 - raw_pts[-1][1]) >= 0.04:
                    raw_pts.append((x2, y2))
            arc += seg
            if arc >= target_arc and len(raw_pts) >= 3:
                break

        if len(raw_pts) < 2:
            return 0.0, 0.0

        # Resample/decimate preview polyline at >= 0.32 m chord spacing while keeping start & endpoint.
        chord_min = 0.32
        pts = [raw_pts[0]]
        for p in raw_pts[1:-1]:
            if math.hypot(p[0] - pts[-1][0], p[1] - pts[-1][1]) >= chord_min:
                pts.append(p)
        end_pt = raw_pts[-1]
        end_dist = math.hypot(end_pt[0] - pts[-1][0], end_pt[1] - pts[-1][1])
        if end_dist >= 0.16 or len(pts) == 1:
            if end_dist > 1e-4:
                pts.append(end_pt)
        elif len(pts) >= 3:
            pts[-1] = end_pt

        # Fallback to available endpoints if the preview window is shorter than two chords.
        if len(pts) < 3 and len(raw_pts) >= 3:
            pts = [raw_pts[0]]
            for p in raw_pts[1:-1]:
                if math.hypot(p[0] - pts[-1][0], p[1] - pts[-1][1]) >= 0.16:
                    pts.append(p)
            end_dist = math.hypot(end_pt[0] - pts[-1][0], end_pt[1] - pts[-1][1])
            if end_dist > 1e-4:
                pts.append(end_pt)
            if len(pts) < 3:
                pts = [raw_pts[0], raw_pts[len(raw_pts) // 2], raw_pts[-1]]

        if len(pts) < 2:
            return 0.0, 0.0

        dpsi_preview = 0.0
        prev_th = None
        for i in range(len(pts) - 1):
            dx = pts[i + 1][0] - pts[i][0]
            dy = pts[i + 1][1] - pts[i][1]
            if dx * dx + dy * dy <= 1e-8:
                continue
            th = math.atan2(dy, dx)
            if prev_th is not None:
                dpsi_preview += abs(math.atan2(math.sin(th - prev_th), math.cos(th - prev_th)))
            prev_th = th

        kappa_preview = 0.0
        if len(pts) >= 3:
            for i in range(1, len(pts) - 1):
                ax, ay = pts[i - 1]
                bx, by = pts[i]
                cx, cy = pts[i + 1]
                a = math.hypot(bx - ax, by - ay)
                b = math.hypot(cx - bx, cy - by)
                c = math.hypot(cx - ax, cy - ay)
                denom = a * b * c
                if a > 1e-3 and b > 1e-3 and c > 1e-3 and denom > 1e-9:
                    twice_area = abs((bx - ax) * (cy - ay) - (by - ay) * (cx - ax))
                    kappa = (2.0 * twice_area) / denom
                    if kappa > kappa_preview:
                        kappa_preview = kappa

        return float(kappa_preview), float(dpsi_preview)

    def get_lookahead_target(self, lookahead_dist=1.2):
        """Finds target point along path arc-length while guarding against skipping across a loop onto a return leg."""
        n_pts = len(self.path_plan)
        if n_pts == 0:
            return (self.current_x, self.current_y, self.current_yaw), 0

        min_dist = float('inf')
        # Advance monotonically along the active path (prevents in-place rotation jitter regressions)
        start_search = max(0, min(self.current_target_index, n_pts - 1))
        closest_idx = start_search

        now = self._now_sec()
        recently_rerouted = (now - getattr(self, '_last_reroute_time', 0.0)) < 1.5
        search_window = min(n_pts, start_search + (4 if recently_rerouted else 8))

        def _seg_dir(idx_a, idx_b):
            dx = self.path_plan[idx_b][0] - self.path_plan[idx_a][0]
            dy = self.path_plan[idx_b][1] - self.path_plan[idx_a][1]
            if dx * dx + dy * dy > 1e-8:
                return math.atan2(dy, dx)
            return float(self.path_plan[idx_a][2])

        ref_th = _seg_dir(start_search, start_search + 1) if (start_search + 1 < n_pts) else float(self.path_plan[start_search][2])
        prev_th = ref_th
        cum_turn = 0.0
        turn_guard_rad = math.radians(105.0)

        for i in range(start_search, search_window):
            if i > start_search:
                in_th = _seg_dir(i - 1, i)
                step_turn = abs(math.atan2(math.sin(in_th - prev_th), math.cos(in_th - prev_th)))
                cum_turn += step_turn
                prev_th = in_th
                rel_turn = abs(math.atan2(math.sin(in_th - ref_th), math.cos(in_th - ref_th)))
                if cum_turn > turn_guard_rad or rel_turn > turn_guard_rad:
                    break
            px, py, _ = self.path_plan[i]
            dist = math.sqrt((px - self.current_x)**2 + (py - self.current_y)**2)
            if dist < min_dist:
                min_dist = dist
                closest_idx = i

        self.current_target_index = closest_idx

        # Accumulate arc-length along the path curve; stop at turnaround apex before crossing onto a return leg
        arc_length = 0.0
        target_idx = closest_idx
        la_ref_th = _seg_dir(closest_idx, closest_idx + 1) if (closest_idx + 1 < n_pts) else float(self.path_plan[closest_idx][2])
        la_prev_th = la_ref_th
        la_cum_turn = 0.0
        for i in range(closest_idx, n_pts - 1):
            x1, y1, _ = self.path_plan[i]
            x2, y2, _ = self.path_plan[i + 1]
            seg_len = math.sqrt((x2 - x1)**2 + (y2 - y1)**2)
            if seg_len > 1e-4:
                seg_th = math.atan2(y2 - y1, x2 - x1)
                la_cum_turn += abs(math.atan2(math.sin(seg_th - la_prev_th), math.cos(seg_th - la_prev_th)))
                la_prev_th = seg_th
                la_rel_turn = abs(math.atan2(math.sin(seg_th - la_ref_th), math.cos(seg_th - la_ref_th)))
                if arc_length >= 0.08 and (la_cum_turn > turn_guard_rad or la_rel_turn > turn_guard_rad):
                    target_idx = i
                    break
            arc_length += seg_len
            if arc_length >= lookahead_dist:
                target_idx = i + 1
                break
        else:
            target_idx = n_pts - 1

        return self.path_plan[target_idx], target_idx

    def check_proximity_and_clearance(self):
        """Calculates minimum obstacle distance in front (with lateral chassis proximity) and rear body arcs."""
        local_pts = getattr(self, "_latest_prox_local", None)
        local_stamp = float(getattr(self, "_latest_scan_stamp_wall", 0.0) or 0.0)
        if local_pts is not None and len(local_pts) > 0 and (time.monotonic() - local_stamp) < 0.5:
            x_rel = local_pts[:, 0]
            y_rel = local_pts[:, 1]
        elif len(self.obstacles) > 0:
            c_yaw = math.cos(self.current_yaw)
            s_yaw = math.sin(self.current_yaw)
            dx = self.obstacles[:, 0] - self.current_x
            dy = self.obstacles[:, 1] - self.current_y
            x_rel = dx * c_yaw + dy * s_yaw
            y_rel = -dx * s_yaw + dy * c_yaw
        else:
            return 99.0, 99.0

        dist = np.sqrt(x_rel**2 + y_rel**2)

        # True URDF base_link radius is 0.11m (0.115m self-masking); check forward wedge & close lateral chassis shoulders
        not_chassis = dist >= 0.115
        front_lat_limit = np.maximum(0.165, x_rel * 0.577)
        front_corridor = (x_rel > 0.0) & (np.abs(y_rel) < front_lat_limit)
        front_lateral = (x_rel >= -0.115) & (x_rel <= 0.175) & (np.abs(y_rel) < 0.175)
        front_mask = not_chassis & (front_corridor | front_lateral) & (dist < 6.0)
        d_front = float(np.partition(dist[front_mask], 1)[1]) if np.count_nonzero(front_mask) >= 2 else 99.0

        # Rear swept body corridor: require >=2 points to reject single-beam spurious rear returns
        rear_lat_limit = np.maximum(0.165, -x_rel * 0.577)
        rear_mask = not_chassis & (x_rel < -0.115) & (np.abs(y_rel) < rear_lat_limit) & (dist < 6.0)
        d_rear = float(np.partition(dist[rear_mask], 1)[1]) if np.count_nonzero(rear_mask) >= 2 else 99.0

        return d_front, d_rear

    def _is_pure_pivot_clear_of_forward_pinch(self, d_front: float) -> bool:
        """Return True when close proximity is lateral/wall-pocket only and safe for pure in-place pivoting."""
        local_pts = getattr(self, "_latest_prox_local", None)
        local_stamp = float(getattr(self, "_latest_scan_stamp_wall", 0.0) or 0.0)
        c_yaw = math.cos(self.current_yaw)
        s_yaw = math.sin(self.current_yaw)
        if local_pts is not None and len(local_pts) > 0 and (time.monotonic() - local_stamp) < 0.5:
            x_rel = local_pts[:, 0]
            y_rel = local_pts[:, 1]
            wx = self.current_x + x_rel * c_yaw - y_rel * s_yaw
            wy = self.current_y + x_rel * s_yaw + y_rel * c_yaw
        elif len(self.obstacles) > 0:
            wx = self.obstacles[:, 0]
            wy = self.obstacles[:, 1]
            dx = wx - self.current_x
            dy = wy - self.current_y
            x_rel = dx * c_yaw + dy * s_yaw
            y_rel = -dx * s_yaw + dy * c_yaw
        else:
            return False

        dist = np.hypot(x_rel, y_rel)
        not_chassis = dist >= 0.115
        fwd_cone_mask = not_chassis & (x_rel > 0.02) & (np.abs(y_rel) < 0.155) & (dist < 6.0)
        d_fwd_cone = float(np.partition(dist[fwd_cone_mask], 1)[1]) if np.count_nonzero(fwd_cone_mask) >= 2 else 99.0
        # Reject pure pivot when unmapped points sit inside the wheel-corner sweep radius (0.165m)
        all_body_mask = not_chassis & (dist < 0.165)
        if np.any(all_body_mask):
            if self.static_wall_mask is not None or self._static_wall_edt is not None:
                if any(
                    not self.is_near_static_wall(float(px), float(py), margin_m=0.17)
                    for px, py in zip(wx[all_body_mask], wy[all_body_mask])
                ):
                    return False
            else:
                return False
        if d_fwd_cone >= 0.165:
            return True

        # Allow in-place pivot if the close forward-cone points are mapped static walls
        if self.static_wall_mask is not None or self._static_wall_edt is not None:
            close_fwd = fwd_cone_mask & (dist < 0.165)
            if np.any(close_fwd):
                if all(self.is_near_static_wall(float(px), float(py), margin_m=0.17) for px, py in zip(wx[close_fwd], wy[close_fwd])):
                    return True
        return False

    def get_corridor_obstacle_analysis(self, lookahead_horizon=2.8):
        """Proactively scans up to lookahead_horizon meters ahead along the planned path.
        Detects unmapped stationary and dynamic obstacles, computes aisle passability for
        a 22cm robot, and identifies the best bypass direction (LEFT/RIGHT).
        """
        if len(self.obstacles) == 0 or len(self.path_plan) < 3:
            return None

        # Only consider unmapped obstacles so known static room walls don't cause start-node reroute loops
        if self.static_wall_mask is not None or self._static_wall_edt is not None:
            unmapped_mask = self._unmapped_mask(self.obstacles, margin_m=0.17)
            cand_indices = np.where(unmapped_mask)[0]
            cand_obstacles = self.obstacles[cand_indices]
        else:
            cand_indices = np.arange(len(self.obstacles), dtype=int)
            cand_obstacles = self.obstacles

        if len(cand_obstacles) == 0:
            return None

        arc_dist = 0.0
        start_idx = max(0, min(self.current_target_index, len(self.path_plan) - 1))
        upcoming_indices = []

        for i in range(start_idx, len(self.path_plan) - 1):
            p1 = self.path_plan[i]
            p2 = self.path_plan[i + 1]
            seg_len = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
            arc_dist += seg_len
            # Ignore points < 0.14m along path unless path ends short, so points right under base_link don't false-trigger while catching post-backup blockages
            if arc_dist >= 0.14 or i == len(self.path_plan) - 2:
                upcoming_indices.append(i + 1)
            if arc_dist >= lookahead_horizon:
                break

        if not upcoming_indices:
            return None

        path_pts = np.array([[self.path_plan[i][0], self.path_plan[i][1]] for i in upcoming_indices])

        # Distance from each unmapped obstacle point to upcoming path waypoints
        dists_matrix = np.linalg.norm(cand_obstacles[:, np.newaxis, :] - path_pts[np.newaxis, :, :], axis=-1)

        # Swept corridor width for 22cm robot: points within corridor_thresh of path centerline
        corridor_thresh = min(0.18, self.collision_radius + 0.035)
        min_dists_to_path = np.min(dists_matrix, axis=0)
        blocked_wpts = np.where(min_dists_to_path < corridor_thresh)[0]
        if len(blocked_wpts) == 0 and self.hazard_zones:
            hz_wpts = [
                k for k, pt in enumerate(path_pts)
                if any(
                    math.hypot(h['pos'][0] - pt[0], h['pos'][1] - pt[1]) < (float(h.get('radius', 0.45)) + 0.25)
                    for h in self.hazard_zones
                )
            ]
            if hz_wpts:
                hz_arr = np.array(hz_wpts, dtype=int)
                blocked_wpts = hz_arr[min_dists_to_path[hz_arr] < 0.22]
        if len(blocked_wpts) == 0:
            return None

        earliest_local_idx = int(blocked_wpts[0])
        block_idx = upcoming_indices[earliest_local_idx]
        block_pt = self.path_plan[block_idx]

        # Ignore minor side clutter in the immediate arrival zone (< 0.40m) of the final goal,
        # UNLESS an active hazard zone or direct path/goal blockage sits on/around the goal itself.
        final_x, final_y, _ = self.path_plan[-1]
        if math.hypot(block_pt[0] - final_x, block_pt[1] - final_y) < 0.40:
            near_goal_hazard = any(
                math.hypot(h['pos'][0] - final_x, h['pos'][1] - final_y) < (float(h.get('radius', 0.45)) + 0.25)
                or math.hypot(h['pos'][0] - block_pt[0], h['pos'][1] - block_pt[1]) < float(h.get('radius', 0.45))
                for h in self.hazard_zones
            )
            goal_dists = np.linalg.norm(cand_obstacles - np.array([final_x, final_y]), axis=-1)
            obs_on_goal = int(np.count_nonzero(goal_dists < 0.30)) >= 3
            obs_blocking_direct = (
                bool(getattr(self, '_obstacle_blocking_path', False))
                or float(min_dists_to_path[earliest_local_idx]) < 0.16
            )
            if not (near_goal_hazard or obs_on_goal or obs_blocking_direct):
                return None

        # Calculate distance along path from robot to the obstacle
        d_along = 0.0
        for i in range(start_idx, block_idx):
            d_along += math.hypot(self.path_plan[i+1][0] - self.path_plan[i][0],
                                  self.path_plan[i+1][1] - self.path_plan[i][1])

        # Cluster contiguous unmapped points around the blocking point without absorbing separate side walls/furniture
        dists_to_block = np.linalg.norm(cand_obstacles - np.array([block_pt[0], block_pt[1]]), axis=-1)
        seed_mask = dists_to_block < 0.28
        if not np.any(seed_mask):
            seed_mask = np.zeros(len(cand_obstacles), dtype=bool)
            seed_mask[int(np.argmin(dists_to_block))] = True
        cluster_local_mask = seed_mask.copy()
        for _ in range(3):
            cur_pts = cand_obstacles[cluster_local_mask]
            d_to_cur = np.min(
                np.linalg.norm(cand_obstacles[:, np.newaxis, :] - cur_pts[np.newaxis, :, :], axis=-1),
                axis=1,
            )
            grown = cluster_local_mask | ((d_to_cur < 0.22) & (dists_to_block < 0.55))
            if np.array_equal(grown, cluster_local_mask):
                break
            cluster_local_mask = grown
        cluster_pts = cand_obstacles[cluster_local_mask]
        cluster_min_robot_d = (
            float(np.min(np.hypot(cluster_pts[:, 0] - self.current_x, cluster_pts[:, 1] - self.current_y)))
            if len(cluster_pts) > 0
            else 99.0
        )
        # Require >=2 points for close (<0.70m) slim targets (ankles/legs), >=4 at longer range
        min_pts_req = 2 if cluster_min_robot_d < 0.70 else 4
        if len(cluster_pts) < min_pts_req:
            return None

        ox = float(np.mean(cluster_pts[:, 0]))
        oy = float(np.mean(cluster_pts[:, 1]))
        if self.static_wall_mask is not None and self.is_near_static_wall(ox, oy, margin_m=0.16):
            return None
        min_dist_to_robot = math.hypot(ox - self.current_x, oy - self.current_y)

        # Estimate obstacle physical radius from cluster spread (clamped between 0.12m and 0.35m)
        obs_radii = np.linalg.norm(cluster_pts - np.array([ox, oy]), axis=-1)
        r_obs = float(np.percentile(obs_radii, 90)) if len(obs_radii) >= 3 else 0.25
        r_obs = max(0.12, min(0.35, r_obs))

        # Circular Safe Zone: obstacle radius + robot radius (0.11m) + clearance margin (0.10m)
        r_safe = r_obs + self.robot_radius + 0.10

        # Check if obstacle is ML-classified dynamic (PERSON) or static clutter (CLUTTER)
        is_dynamic = False
        obs_vel = (0.0, 0.0)
        obs_speed = 0.0
        obs_class = 'CLUTTER'
        for dob in self.dynamic_obstacles:
            if math.hypot(float(dob['pos'][0]) - ox, float(dob['pos'][1]) - oy) < 0.75:
                is_dynamic = True
                obs_vel = (float(dob['vel'][0]), float(dob['vel'][1]))
                obs_speed = float(dob['speed'])
                obs_class = dob.get('class_name', 'PERSON')
                r_obs = max(r_obs, float(dob.get('radius', r_obs)))
                r_safe = r_obs + self.robot_radius + 0.10
                break
        if not is_dynamic:
            for cob in self.clutter_obstacles:
                if math.hypot(float(cob['pos'][0]) - ox, float(cob['pos'][1]) - oy) < 0.65:
                    obs_class = cob.get('class_name', 'CLUTTER')
                    r_obs = max(r_obs, float(cob.get('radius', r_obs)))
                    r_safe = r_obs + self.robot_radius + 0.10
                    break

        # Coordinate frame along the path at obstacle
        theta_path = block_pt[2]
        tx_path = math.cos(theta_path)
        ty_path = math.sin(theta_path)
        nx_left = -math.sin(theta_path)
        ny_left = math.cos(theta_path)

        # Obstacle center's lateral offset relative to path centerline
        d_obs_lat = (ox - block_pt[0]) * nx_left + (oy - block_pt[1]) * ny_left
        cluster_lat = (cluster_pts[:, 0] - ox) * nx_left + (cluster_pts[:, 1] - oy) * ny_left
        r_obs_left = max(r_obs, float(np.max(cluster_lat)))
        r_obs_right = max(r_obs, float(-np.min(cluster_lat)))
        r_safe_left = r_obs_left + self.robot_radius + 0.10
        r_safe_right = r_obs_right + self.robot_radius + 0.10

        # Environmental clearance calculation:
        # Exclude only the obstacle cluster's own points and restrict to a local longitudinal window
        # so distant front/rear static room walls do not falsely collapse open aisle clearances to zero,
        # while nearby unmapped side walls/furniture are preserved.
        env_mask = np.ones(len(self.obstacles), dtype=bool)
        env_mask[cand_indices[cluster_local_mask]] = False
        dists_to_obs = np.linalg.norm(self.obstacles - np.array([ox, oy]), axis=-1)
        env_mask &= (dists_to_obs < 2.2)
        env_pts = self.obstacles[env_mask]

        clearance_left = 1.2
        clearance_right = 1.2

        if len(env_pts) > 0:
            dx_env = env_pts[:, 0] - ox
            dy_env = env_pts[:, 1] - oy
            along_disp = dx_env * tx_path + dy_env * ty_path
            long_half_window = max(0.45, r_safe + 0.12)
            local_band = np.abs(along_disp) <= long_half_window
            if np.any(local_band):
                lat_disp = dx_env[local_band] * nx_left + dy_env[local_band] * ny_left

                # Left environment points (outside the obstacle's left lateral span)
                left_env = lat_disp[lat_disp > 0.05]
                # Right environment points (outside the obstacle's right lateral span)
                right_env = -lat_disp[lat_disp < -0.05]

                # Clearance between the obstacle safe zone apex and any walls/furniture
                if len(left_env) > 0:
                    dist_wall_left = float(np.min(left_env))
                    clearance_left = max(0.0, dist_wall_left - r_safe_left)
                if len(right_env) > 0:
                    dist_wall_right = float(np.min(right_env))
                    clearance_right = max(0.0, dist_wall_right - r_safe_right)

        # Minimum opening needed: robot radius (0.11m) + 0.05m wall margin = 0.16m
        min_clearance_needed = self.robot_radius + 0.05
        passable_left = clearance_left >= min_clearance_needed
        passable_right = clearance_right >= min_clearance_needed

        # Deterministic decision with hysteresis (prevent left/right oscillation)
        best_side = None
        passable = False

        if self.active_detour is not None and self.active_detour.get('side') in ['LEFT', 'RIGHT']:
            locked_side = self.active_detour['side']
            if locked_side == 'LEFT' and passable_left:
                best_side = 'LEFT'
                passable = True
            elif locked_side == 'RIGHT' and passable_right:
                best_side = 'RIGHT'
                passable = True

        if best_side is None:
            if passable_left and passable_right:
                # Both open: prefer side opposite to obstacle center offset
                if d_obs_lat < -0.04:
                    best_side = 'LEFT'
                elif d_obs_lat > 0.04:
                    best_side = 'RIGHT'
                else:
                    best_side = 'LEFT' if clearance_left >= clearance_right else 'RIGHT'
                passable = True
            elif passable_left:
                best_side = 'LEFT'
                passable = True
            elif passable_right:
                best_side = 'RIGHT'
                passable = True

        # Calculate lateral offset from nominal path centerline to circular nudge/safe zone apex
        r_nudge = r_obs + self.robot_radius + 0.04
        lateral_offset = 0.0
        if best_side == 'LEFT':
            lateral_offset = min(0.65, max(0.14, d_obs_lat + r_nudge))
        elif best_side == 'RIGHT':
            lateral_offset = -min(0.65, max(0.14, -d_obs_lat + r_nudge))

        block_start_idx = max(start_idx, block_idx - 5)
        block_rejoin_idx = min(len(self.path_plan) - 1, block_idx + 5)

        return {
            'obstacle_pos': (ox, oy),
            'obstacle_radius': r_obs,
            'safe_radius': r_safe,
            'dist_along_path': d_along,
            'min_dist_to_robot': min_dist_to_robot,
            'is_dynamic': is_dynamic,
            'vel': obs_vel,
            'speed': obs_speed,
            'passable': passable,
            'best_side': best_side,
            'clearance_left': clearance_left,
            'clearance_right': clearance_right,
            'lateral_offset': lateral_offset,
            'd_obs_lat': d_obs_lat,
            'block_idx': block_idx,
            'block_start_idx': block_start_idx,
            'block_rejoin_idx': block_rejoin_idx,
        }

    def _try_local_detour(self, corridor_obs, now):
        """Apply a smooth lateral bypass arc around a locally passable obstacle without global edge banning."""
        if not corridor_obs.get('passable', False) or self.active_detour is not None:
            return False
        s_idx = max(self.current_target_index, int(corridor_obs.get('block_start_idx', 0)))
        r_idx = min(len(self.path_plan) - 2, int(corridor_obs.get('block_rejoin_idx', 0)) + 1)
        if r_idx - s_idx < 3 or s_idx >= r_idx:
            return False
        # Avoid initiating a lateral arc while still facing >38 deg away from the upcoming segment (e.g. post-pivot)
        head_idx = min(len(self.path_plan) - 1, max(s_idx, self.current_target_index + 2))
        hx, hy, _ = self.path_plan[head_idx]
        if math.hypot(hx - self.current_x, hy - self.current_y) > 0.12:
            h_seg = math.atan2(hy - self.current_y, hx - self.current_x)
            if abs(math.atan2(math.sin(h_seg - self.current_yaw), math.cos(h_seg - self.current_yaw))) > math.radians(38):
                return False

        x_s, y_s, _ = self.path_plan[s_idx]
        x_r, y_r, _ = self.path_plan[r_idx]
        dx = x_r - x_s
        dy = y_r - y_s
        seg_len = math.hypot(dx, dy)
        if seg_len < 0.25:
            return False

        nx_left = -dy / seg_len
        ny_left = dx / seg_len
        lat_off = max(-0.48, min(0.48, float(corridor_obs.get('lateral_offset', 0.0))))
        if abs(lat_off) < 0.12:
            return False

        ox, oy = corridor_obs['obstacle_pos']
        u_obs = max(0.25, min(0.75, ((ox - x_s) * dx + (oy - y_s) * dy) / (seg_len * seg_len)))
        r_obs = float(corridor_obs.get('obstacle_radius', 0.18))
        min_obs_clear = max(0.16, r_obs + self.robot_radius + 0.02)
        local_obs = None
        if len(self.obstacles) > 0:
            mid_x = 0.5 * (x_s + x_r)
            mid_y = 0.5 * (y_s + y_r)
            obs_d_sq = (self.obstacles[:, 0] - mid_x) ** 2 + (self.obstacles[:, 1] - mid_y) ** 2
            near_obs_mask = obs_d_sq <= (seg_len + 1.0) ** 2
            if np.any(near_obs_mask):
                local_obs = self.obstacles[near_obs_mask]

        min_side = self.robot_radius + 0.05
        primary_side = corridor_obs.get('best_side', 'LEFT')
        alt_side = 'RIGHT' if primary_side == 'LEFT' else 'LEFT'
        alt_clear = float(corridor_obs.get('clearance_right' if alt_side == 'RIGHT' else 'clearance_left', 0.0))
        d_obs_lat = float(corridor_obs.get('d_obs_lat', 0.0))
        r_safe = float(corridor_obs.get('safe_radius', 0.35))
        candidate_sides = [(primary_side, lat_off)]
        if alt_clear >= min_side:
            if alt_side == 'LEFT':
                alt_lat = min(0.48, max(0.14, d_obs_lat + r_safe))
            else:
                alt_lat = -min(0.48, max(0.14, -d_obs_lat + r_safe))
            candidate_sides.append((alt_side, alt_lat))

        span = r_idx - s_idx
        chosen_side = None
        chosen_lat = lat_off
        shifted = None
        for cand_side, base_lat in candidate_sides:
            for lat_scale in (1.0, 0.85, 0.72, 0.58, 0.45):
                cand_lat = base_lat * lat_scale
                if abs(cand_lat) < 0.12:
                    continue
                trial = []
                valid = True
                for k in range(span + 1):
                    u = k / float(span)
                    if u <= u_obs:
                        phase = 0.5 * (u / u_obs)
                    else:
                        phase = 0.5 + 0.5 * ((u - u_obs) / (1.0 - u_obs))
                    bell = math.sin(math.pi * phase)
                    bx, by, bth = self.path_plan[s_idx + k]
                    sx = bx + nx_left * cand_lat * bell
                    sy = by + ny_left * cand_lat * bell
                    if s_idx <= self.current_target_index + 2 and 1 <= k <= 2:
                        dot_fwd = (
                            (sx - self.current_x) * (x_r - self.current_x)
                            + (sy - self.current_y) * (y_r - self.current_y)
                        )
                        if dot_fwd < -0.05 * seg_len:
                            valid = False
                            break
                    if self._static_wall_edt is not None:
                        gx = int((sx - self.static_map_origin_x) / self.static_map_resolution)
                        gy = int((sy - self.static_map_origin_y) / self.static_map_resolution)
                        if not (0 <= gx < self.static_map_width and 0 <= gy < self.static_map_height):
                            valid = False
                            break
                        if self._static_wall_edt[gy, gx] < 0.16:
                            valid = False
                            break
                    if 0 < k < span and math.hypot(sx - ox, sy - oy) < min_obs_clear:
                        valid = False
                        break
                    if 0 < k < span and local_obs is not None:
                        if float(np.min(np.hypot(local_obs[:, 0] - sx, local_obs[:, 1] - sy))) < (self.collision_radius + 0.015):
                            valid = False
                            break
                    trial.append([sx, sy, bth])
                if valid:
                    chosen_side = cand_side
                    chosen_lat = cand_lat
                    shifted = trial
                    break
            if shifted is not None:
                break

        if shifted is None:
            return False

        for k in range(len(shifted) - 1):
            shifted[k][2] = math.atan2(shifted[k + 1][1] - shifted[k][1], shifted[k + 1][0] - shifted[k][0])
        for k, pt in enumerate(shifted):
            self.path_plan[s_idx + k] = (pt[0], pt[1], pt[2])

        mem_r = max(0.20, min(0.26, r_obs + 0.04))
        self._record_obstacle_memory(ox, oy, mem_r, ttl=4.5, now=now)

        self.active_detour = {
            'rejoin_idx': r_idx,
            'created_time': now,
            'side': chosen_side,
        }
        self._corridor_obs_persist_ticks = 0
        self._reroute_cooldown_time = now + 1.5
        self.publish_active_path()
        self.get_logger().info(
            f"[BRAIN: LOCAL_BYPASS] Applied {chosen_side} lateral bypass "
            f"(offset={chosen_lat:+.2f}m, idx {s_idx}->{r_idx}) around ({ox:.2f}, {oy:.2f}) without banning graph edges."
        )
        return True

    @staticmethod
    def _dist_point_to_segment(px, py, x1, y1, x2, y2):
        """Calculates perpendicular Euclidean distance from point (px, py) to segment (x1, y1)-(x2, y2)."""
        dx = x2 - x1
        dy = y2 - y1
        l2 = dx * dx + dy * dy
        if l2 == 0.0:
            return math.hypot(px - x1, py - y1)
        t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / l2))
        proj_x = x1 + t * dx
        proj_y = y1 + t * dy
        return math.hypot(px - proj_x, py - proj_y)

    def _get_edge_cost(self, u, v):
        """Gets effective congestion-aware edge cost between u and v."""
        if u in self.map_data:
            now = self._now_sec()
            for edge in self.map_data[u]["edges"]:
                if edge["to_node"] == v:
                    return self._effective_edge_weight(u, edge, now)
        return 1.0

    def find_best_reroute_start_node(self, rx, ry, ryaw, blocked_nodes):
        """Finds the best unblocked candidate start node near the robot,
        preferring nodes ahead of or alongside the robot heading to avoid 180 deg turnaround."""
        now = self._now_sec()
        self._prune_obstacle_memory(now)
        active_mem = list(getattr(self, "_obstacle_memory", []) or [])

        raw_candidates = []
        use_kdtree_rr = (
            getattr(self, 'node_kdtree', None) is not None
            and len(getattr(self, 'node_ids', ())) == len(self.map_data)
        )
        cand_nids_rr = (
            [self.node_ids[idx_k] for idx_k in self.node_kdtree.query_ball_point([rx, ry], 1.3)]
            if use_kdtree_rr
            else list(self.map_data.keys())
        )
        for nid in cand_nids_rr:
            data = self.map_data[nid]
            if nid in blocked_nodes:
                continue
            dist = math.hypot(data["x"] - rx, data["y"] - ry)
            if dist < 1.3:
                # Reject start nodes whose direct line-of-sight from robot crosses any active hazard zone
                if any(
                    not self._segment_clears_disc(
                        h['pos'][0], h['pos'][1], h['radius'], rx, ry, data["x"], data["y"]
                    )
                    for h in self.hazard_zones
                ):
                    continue
                # Forward projection along current heading vector
                fwd_proj = (data["x"] - rx) * math.cos(ryaw) + (data["y"] - ry) * math.sin(ryaw)
                raw_candidates.append((dist, fwd_proj, nid))

        candidates = raw_candidates
        if candidates and self._static_wall_edt is not None:
            static_clear = [
                c for c in candidates
                if self._is_segment_clear_static(
                    rx, ry, self.map_data[c[2]]["x"], self.map_data[c[2]]["y"],
                    min_clearance_m=0.16,
                )
            ]
            if static_clear:
                candidates = static_clear

        if candidates and active_mem:
            mem_clear = [
                c for c in candidates
                if all(
                    self._segment_clears_disc(
                        m['pos'][0], m['pos'][1], m['radius'],
                        rx, ry, self.map_data[c[2]]["x"], self.map_data[c[2]]["y"],
                    )
                    for m in active_mem
                )
            ]
            if mem_clear:
                candidates = mem_clear

        if not candidates:
            # Fallback to closest unblocked node in whole map
            best_nid = None
            min_dist = float('inf')
            for nid, data in self.map_data.items():
                if nid in blocked_nodes:
                    continue
                dist = math.hypot(data["x"] - rx, data["y"] - ry)
                if dist < min_dist:
                    min_dist = dist
                    best_nid = nid
            return best_nid

        # Sort: prefer nodes with forward_proj >= -0.15m (ahead or alongside), then by distance
        candidates.sort(key=lambda c: (0 if c[1] >= -0.15 else 1, c[0]))
        return candidates[0][2]

    def calculate_dijkstra_avoiding(
        self,
        start_node,
        target_node,
        blocked_nodes,
        blocked_edges,
        obstacle_centers=None,
        exclude_core_pos=None,
        core_r: float = 0.22,
    ):
        """Calculates shortest topological node path avoiding blocked nodes/edges with soft obstacle penalties."""
        if start_node in blocked_nodes or target_node in blocked_nodes:
            return []
        if start_node == target_node:
            return [start_node]
        if start_node not in self.map_data or target_node not in self.map_data:
            return []

        now = self._now_sec()
        obs_centers = self._active_obstacle_centers(obstacle_centers=obstacle_centers, now=now)
        distances = {node: float('infinity') for node in self.map_data}
        distances[start_node] = 0.0
        previous_nodes = {node: None for node in self.map_data}
        use_astar = len(self.map_data) > 50
        t_x = self.map_data[target_node]["x"]
        t_y = self.map_data[target_node]["y"]
        h0 = math.hypot(t_x - self.map_data[start_node]["x"], t_y - self.map_data[start_node]["y"]) if use_astar else 0.0
        pq = [(h0, 0.0, start_node)]
        has_blocked_edges = bool(blocked_edges)
        has_blocked_nodes = bool(blocked_nodes)

        while pq:
            _, current_distance, current_node = heapq.heappop(pq)
            if current_node == target_node:
                break
            if current_distance > distances[current_node]:
                continue
            u_data = self.map_data[current_node]
            u_x = u_data["x"]
            u_y = u_data["y"]
            for edge in u_data["edges"]:
                neighbor = edge["to_node"]
                if has_blocked_nodes and neighbor in blocked_nodes:
                    continue
                if has_blocked_edges:
                    e_pair = (current_node, neighbor) if current_node < neighbor else (neighbor, current_node)
                    if (
                        e_pair in blocked_edges
                        or (current_node, neighbor) in blocked_edges
                        or (neighbor, current_node) in blocked_edges
                    ):
                        continue
                weight = self._effective_edge_weight(current_node, edge, now)
                weight += self._static_clearance_penalty(current_node, neighbor)
                n_data = self.map_data.get(neighbor)
                if (
                    exclude_core_pos is not None
                    and n_data is not None
                    and target_node not in (current_node, neighbor)
                ):
                    if self._dist_point_to_segment(
                        exclude_core_pos[0], exclude_core_pos[1],
                        u_x, u_y, n_data["x"], n_data["y"],
                    ) < core_r:
                        continue
                if obs_centers and n_data is not None:
                    weight += self._compute_obstacle_edge_penalty(
                        u_x, u_y, n_data["x"], n_data["y"], centers=obs_centers
                    )
                distance = current_distance + weight
                if distance < distances[neighbor]:
                    distances[neighbor] = distance
                    previous_nodes[neighbor] = current_node
                    h = math.hypot(t_x - n_data["x"], t_y - n_data["y"]) if (use_astar and n_data is not None) else 0.0
                    heapq.heappush(pq, (distance + h, distance, neighbor))

        path = []
        current = target_node
        while current is not None:
            path.append(current)
            current = previous_nodes[current]
        path.reverse()
        if not path or path[0] != start_node:
            return []
        return path

    def _is_final_goal_obstructed(self, cx: float, cy: float, thresh: float = 0.28) -> bool:
        """Check whether the final goal coordinates themselves (or target_node if unset) are obstructed."""
        if self.final_goal_x is not None and self.final_goal_y is not None:
            return math.hypot(self.final_goal_x - cx, self.final_goal_y - cy) < thresh
        if self.target_node is not None and self.target_node in self.map_data:
            tn = self.map_data[self.target_node]
            return math.hypot(tn["x"] - cx, tn["y"] - cy) < thresh
        return False

    def replan_around_obstacle(self, ox, oy, r_safe=0.42):
        """Computes a connected topological node path around the obstacle using soft graduated edge penalties."""
        now = self._now_sec()

        # Clean expired hazard & obstacle memory
        self.hazard_zones = [h for h in self.hazard_zones if now < h.get('expire_time', 0.0)]
        self._prune_obstacle_memory(now)

        # Try bounded local safe radii suitable for room/corridor scale
        r_clamped = max(0.28, min(0.36, r_safe))
        self._record_obstacle_memory(ox, oy, r_clamped, ttl=30.0, now=now)

        unmapped_obs = (self.static_wall_mask is None) or (not self.is_near_static_wall(ox, oy))
        goal_obs_blocked = unmapped_obs and self._is_final_goal_obstructed(ox, oy, thresh=0.28)
        dist_to_goal = (
            math.hypot(self.final_goal_x - self.current_x, self.final_goal_y - self.current_y)
            if (self.final_goal_x is not None and self.final_goal_y is not None)
            else float('inf')
        )
        near_goal_unblocked = (
            dist_to_goal < 0.45
            and not goal_obs_blocked
            and self.final_goal_x is not None
            and self.final_goal_y is not None
        )
        max_sgd = (dist_to_goal + 0.15) if near_goal_unblocked else None

        def _reject_core_hits(path_cand):
            if not path_cand or len(path_cand) <= 1:
                return path_cand
            for u, v in zip(path_cand[:-1], path_cand[1:]):
                if u not in self.map_data or v not in self.map_data:
                    continue
                d_seg = self._dist_point_to_segment(
                    ox, oy,
                    self.map_data[u]["x"], self.map_data[u]["y"],
                    self.map_data[v]["x"], self.map_data[v]["y"],
                )
                if d_seg < 0.22 and self.target_node not in (u, v):
                    return []
            return path_cand

        for safe_radius in [r_clamped, 0.28]:
            # 1. Only hard-block target_node if the final goal coordinates themselves are obstructed,
            #    plus non-target nodes inside explicit recovery hazard_zones.
            blocked_nodes = set()
            if goal_obs_blocked and self.target_node is not None:
                blocked_nodes.add(self.target_node)

            for nid, data in self.map_data.items():
                for h in self.hazard_zones:
                    if nid == self.target_node:
                        if self._is_final_goal_obstructed(h['pos'][0], h['pos'][1], thresh=0.28):
                            blocked_nodes.add(nid)
                    elif math.hypot(data["x"] - h['pos'][0], data["y"] - h['pos'][1]) < h['radius']:
                        blocked_nodes.add(nid)

            # 2. Respect explicit blocked_edges from fallback, while using soft graduated penalties
            #    for edges near (ox, oy) and persistent obstacle memory instead of 8s multi-edge hard bans.
            blocked_edges = set(self.blocked_edges.keys())
            obs_centers = [(ox, oy, safe_radius)]

            # 3. Pick globally optimal candidate start node (approach + turn + graph cost)
            new_path, chosen_start = self._plan_best_node_path(
                self.target_node,
                blocked_nodes=blocked_nodes,
                blocked_edges=blocked_edges,
                ox=ox,
                oy=oy,
                safe_radius=safe_radius,
                exclude_same_node=(not near_goal_unblocked),
                obstacle_centers=obs_centers,
                reject_core_collision=True,
                max_start_goal_dist=max_sgd,
            )
            new_path = _reject_core_hits(new_path)

            used_direct_goal = False
            if not new_path and near_goal_unblocked:
                if self.target_node and self.target_node in self.map_data and self.target_node not in blocked_nodes:
                    tn = self.map_data[self.target_node]
                    d_tn_goal = math.hypot(tn["x"] - self.final_goal_x, tn["y"] - self.final_goal_y)
                    if (
                        d_tn_goal <= max_sgd
                        and self._segment_clears_disc(ox, oy, safe_radius, self.current_x, self.current_y, tn["x"], tn["y"])
                        and all(
                            self._segment_clears_disc(
                                h['pos'][0], h['pos'][1], h['radius'],
                                self.current_x, self.current_y, tn["x"], tn["y"],
                            )
                            for h in self.hazard_zones
                        )
                        and (
                            self._static_wall_edt is None
                            or self._is_segment_clear_static(self.current_x, self.current_y, tn["x"], tn["y"], min_clearance_m=0.16)
                        )
                    ):
                        new_path = [self.target_node]
                        chosen_start = self.target_node

                if not new_path:
                    direct_ok = (
                        self._segment_clears_disc(ox, oy, safe_radius, self.current_x, self.current_y, self.final_goal_x, self.final_goal_y)
                        and all(
                            self._segment_clears_disc(
                                h['pos'][0], h['pos'][1], h['radius'],
                                self.current_x, self.current_y, self.final_goal_x, self.final_goal_y,
                            )
                            for h in self.hazard_zones
                        )
                        and (
                            self._static_wall_edt is None
                            or self._is_segment_clear_static(
                                self.current_x, self.current_y,
                                self.final_goal_x, self.final_goal_y,
                                min_clearance_m=0.18,
                            )
                        )
                    )
                    if direct_ok:
                        used_direct_goal = True
                        num_pts = max(3, int(math.ceil(dist_to_goal / 0.08)))
                        direct_th = math.atan2(self.final_goal_y - self.current_y, self.final_goal_x - self.current_x)
                        self.node_path = [self.target_node] if self.target_node else []
                        self._unpruned_node_path = list(self.node_path)
                        self.path_plan = [
                            (
                                self.current_x + (k / float(num_pts)) * (self.final_goal_x - self.current_x),
                                self.current_y + (k / float(num_pts)) * (self.final_goal_y - self.current_y),
                                direct_th,
                            )
                            for k in range(1, num_pts + 1)
                        ]
                        self.current_target_index = 0
                        self._visited_plan_nodes = set()
                        self._next_plan_node_idx = 0
                        self._is_pivoting = False

                if not new_path and not used_direct_goal:
                    new_path, chosen_start = self._plan_best_node_path(
                        self.target_node,
                        blocked_nodes=blocked_nodes,
                        blocked_edges=blocked_edges,
                        ox=ox,
                        oy=oy,
                        safe_radius=safe_radius,
                        exclude_same_node=True,
                        obstacle_centers=obs_centers,
                        reject_core_collision=True,
                    )
                    new_path = _reject_core_hits(new_path)

            if used_direct_goal or (new_path and (len(new_path) > 1 or (near_goal_unblocked and len(new_path) == 1))):
                if not used_direct_goal:
                    self._set_node_path_plan(
                        new_path,
                        chosen_start,
                        self.final_goal_x,
                        self.final_goal_y,
                        extra_avoid=[(ox, oy, safe_radius)],
                    )
                self._reroute_cooldown_time = now + 3.5  # Lock path for 3.5s to prevent flip-flopping
                self._last_reroute_time = now
                self.active_detour = None
                self._corridor_obs_persist_ticks = 0
                self._swerve_bias = 0.0
                self._swerve_lock_ticks = 0
                self.publish_active_path()
                self.state = "NAVIGATING"
                self._publish_agv_state("NAVIGATING")
                self.yield_start_time = None
                self._yield_clear_ticks = 0
                self._yield_resume_time = now
                self._yield_resume_pos = (self.current_x, self.current_y)
                self.get_logger().info(
                    f"[BRAIN: TOPOLOGICAL_AVOIDANCE] Successfully planned CONNECTED NODE path around obstacle at "
                    f"({ox:.2f}, {oy:.2f}) [R_safe={safe_radius:.2f}m]: {self.node_path} "
                    f"({len(self.path_plan)} waypoints, ending at ({self.path_plan[-1][0]:.2f}, {self.path_plan[-1][1]:.2f})). Resuming navigation."
                )
                return True

        # Cool down ~1.0s on replan failure to eliminate 10 Hz failure spam
        self._reroute_cooldown_time = max(float(getattr(self, "_reroute_cooldown_time", 0.0)), now + 1.0)
        self.get_logger().warn(
            f"[BRAIN: TOPOLOGICAL_AVOIDANCE] No clear connected node path found around obstacle at ({ox:.2f}, {oy:.2f}) "
            f"to {self.target_node}!"
        )
        return False

    def _select_blocked_edge_near(self, ref_x: float, ref_y: float, has_obstacle: bool):
        """Select the graph edge near (ref_x, ref_y) from the unpruned path or full graph."""
        raw_path = getattr(self, "_unpruned_node_path", None) or self.node_path or []
        best_pair = None
        best_dist = float('inf')

        # 1. Prefer an actual graph edge along the unpruned topological path
        if len(raw_path) >= 2:
            for a, b in zip(raw_path[:-1], raw_path[1:]):
                if a not in self.map_data or b not in self.map_data:
                    continue
                if not any(e["to_node"] == b for e in self.map_data[a]["edges"]):
                    continue
                d_seg = self._dist_point_to_segment(
                    ref_x, ref_y,
                    self.map_data[a]["x"], self.map_data[a]["y"],
                    self.map_data[b]["x"], self.map_data[b]["y"],
                )
                if d_seg < best_dist:
                    best_dist = d_seg
                    best_pair = (a, b)

        # 2. Fallback to the full graph if unpruned path had no valid edge or was far from the obstacle
        if best_pair is None or (has_obstacle and best_dist > 0.85):
            graph_best = None
            graph_best_dist = float('inf')
            cyaw = math.cos(self.current_yaw)
            syaw = math.sin(self.current_yaw)
            use_kdtree_edge = (
                getattr(self, 'node_kdtree', None) is not None
                and len(getattr(self, 'node_ids', ())) == len(self.map_data)
            )
            cand_a_nids = (
                [self.node_ids[idx_k] for idx_k in self.node_kdtree.query_ball_point([ref_x, ref_y], 2.5)]
                if use_kdtree_edge
                else list(self.map_data.keys())
            )
            for a in cand_a_nids:
                data = self.map_data[a]
                ax, ay = data["x"], data["y"]
                if math.hypot(ax - ref_x, ay - ref_y) > 2.5:
                    continue
                for edge in data["edges"]:
                    b = edge["to_node"]
                    if b not in self.map_data:
                        continue
                    bx, by = self.map_data[b]["x"], self.map_data[b]["y"]
                    d_seg = self._dist_point_to_segment(ref_x, ref_y, ax, ay, bx, by)
                    score = d_seg
                    if not has_obstacle:
                        mid_fwd = ((0.5 * (ax + bx) - self.current_x) * cyaw +
                                   (0.5 * (ay + by) - self.current_y) * syaw)
                        if mid_fwd < -0.10:
                            score += 0.50
                    if score < graph_best_dist:
                        graph_best_dist = score
                        graph_best = (a, b)
            if graph_best is not None and (best_pair is None or graph_best_dist < best_dist):
                best_pair = graph_best

        return best_pair

    def trigger_reroute(self):
        """Dynamically penalizes the blockage and computes an alternate connected node path."""
        now = self._now_sec()
        self.active_detour = None
        self._corridor_obs_persist_ticks = 0
        self._record_online_edge_congestion()

        # Clean expired hazard memory
        self.hazard_zones = [h for h in self.hazard_zones if now < h.get('expire_time', 0.0)]

        # Abort cleanly if final_goal itself lies inside a persistent active hazard zone
        if (
            self.final_goal_x is not None
            and self.final_goal_y is not None
            and any(
                math.hypot(self.final_goal_x - h['pos'][0], self.final_goal_y - h['pos'][1]) < 0.28
                for h in self.hazard_zones
            )
        ):
            self._abort_obstacle_blocked(
                f"Final goal ({self.final_goal_x:.2f}, {self.final_goal_y:.2f}) lies inside an active hazard zone."
            )
            return

        # 1. Check fresh close recovery hazard before wide unmapped scans when no immediate (<0.45m) corridor blocker exists
        corridor_obs = self.get_corridor_obstacle_analysis(lookahead_horizon=2.8)
        rec_haz = getattr(self, '_last_recovery_hazard', None)
        rec_haz_xy = None
        if rec_haz is not None and (now - float(rec_haz.get('time', 0.0))) <= 5.0:
            hx, hy = float(rec_haz['pos'][0]), float(rec_haz['pos'][1])
            if math.hypot(hx - self.current_x, hy - self.current_y) < 0.65:
                rec_haz_xy = (hx, hy)

        prefer_rec_haz = (
            rec_haz_xy is not None
            and (corridor_obs is None or float(corridor_obs.get('min_dist_to_robot', 99.0)) > 0.45)
        )
        if not prefer_rec_haz and corridor_obs is not None:
            ox, oy = corridor_obs['obstacle_pos']
            r_safe = max(0.35, corridor_obs.get('safe_radius', 0.45))
            self.get_logger().warn(
                f"[BRAIN: DIJKSTRA_ROUTER] Triggering connected node avoidance from corridor scan around ({ox:.2f}, {oy:.2f})..."
            )
            if self.replan_around_obstacle(ox, oy, r_safe=r_safe):
                return

        # 2. Prefer close recovery/pinch anchor before falling back to distant unmapped front_mask points
        ox, oy = None, None
        self._last_recovery_hazard = None
        if rec_haz_xy is not None:
            ox, oy = rec_haz_xy

        if (ox is None or oy is None) and len(self.obstacles) > 0:
            c_yaw = math.cos(self.current_yaw)
            s_yaw = math.sin(self.current_yaw)
            dx = self.obstacles[:, 0] - self.current_x
            dy = self.obstacles[:, 1] - self.current_y
            x_rel = dx * c_yaw + dy * s_yaw
            y_rel = -dx * s_yaw + dy * c_yaw
            dists_all = np.hypot(x_rel, y_rel)

            # Check close pinch directly (including mapped corner/wall points) before distant unmapped front_mask
            close_pinch_mask = (dists_all >= 0.115) & (x_rel >= -0.02) & (dists_all < 0.28) & (np.abs(y_rel) < 0.30)
            if np.any(close_pinch_mask):
                pinch_pts = self.obstacles[close_pinch_mask]
                pinch_dists = dists_all[close_pinch_mask]
                p_idx = int(np.argmin(pinch_dists))
                ox = float(pinch_pts[p_idx, 0])
                oy = float(pinch_pts[p_idx, 1])

            if ox is None or oy is None:
                # Focus on front travel corridor: x in [0.05, 2.0], |y| < 0.40
                front_mask = (x_rel > 0.05) & (x_rel < 2.0) & (np.abs(y_rel) < 0.40)
                if np.any(front_mask):
                    cand_pts = self.obstacles[front_mask]
                    cand_dists = dists_all[front_mask]
                    if self.static_wall_mask is not None or self._static_wall_edt is not None:
                        near_cand = cand_dists < 0.65
                        unmapped = np.zeros(len(cand_pts), dtype=bool)
                        if np.any(near_cand):
                            unmapped[near_cand] = self._unmapped_mask(cand_pts[near_cand], margin_m=0.17)
                        if np.any(~near_cand):
                            unmapped[~near_cand] = self._unmapped_mask(cand_pts[~near_cand])
                        cand_pts = cand_pts[unmapped]
                        cand_dists = cand_dists[unmapped]
                    if len(cand_pts) > 0:
                        closest_idx = int(np.argmin(cand_dists))
                        ox = float(cand_pts[closest_idx, 0])
                        oy = float(cand_pts[closest_idx, 1])

        if ox is not None and oy is not None:
            self.get_logger().warn(
                f"[BRAIN: DIJKSTRA_ROUTER] Triggering connected node avoidance around obstacle at ({ox:.2f}, {oy:.2f})..."
            )
            if self.replan_around_obstacle(ox, oy, r_safe=0.34):
                return

        # Fallback if no specific obstacle cluster was found or replan_around_obstacle failed:
        ref_x, ref_y = (ox, oy) if (ox is not None and oy is not None) else (self.current_x, self.current_y)
        edge_pair = self._select_blocked_edge_near(ref_x, ref_y, has_obstacle=(ox is not None))
        edges_to_block = []
        if edge_pair is not None:
            edges_to_block.append(edge_pair)

        unmapped_obs_fb = (
            ox is not None
            and oy is not None
            and ((self.static_wall_mask is None) or (not self.is_near_static_wall(ox, oy)))
        )
        goal_obs_blocked_fb = unmapped_obs_fb and self._is_final_goal_obstructed(ox, oy, thresh=0.28)
        if ox is not None and oy is not None:
            use_kdtree_fb = (
                getattr(self, 'node_kdtree', None) is not None
                and len(getattr(self, 'node_ids', ())) == len(self.map_data)
            )
            cand_fb = (
                [self.node_ids[idx_k] for idx_k in self.node_kdtree.query_ball_point([ox, oy], 2.5)]
                if use_kdtree_fb
                else list(self.map_data.keys())
            )
            for a in cand_fb:
                data_a = self.map_data[a]
                ax, ay = data_a["x"], data_a["y"]
                for edge in data_a["edges"]:
                    b = edge["to_node"]
                    if b not in self.map_data:
                        continue
                    if (self.target_node in (a, b)) and not goal_obs_blocked_fb:
                        continue
                    bx, by = self.map_data[b]["x"], self.map_data[b]["y"]
                    if self._dist_point_to_segment(ox, oy, ax, ay, bx, by) < 0.34:
                        edges_to_block.append((a, b))

        blocked_now_pairs = []
        seen_block_pairs = set()
        for u, v in edges_to_block:
            key_uv = (min(u, v), max(u, v))
            if key_uv in seen_block_pairs or u not in self.map_data or v not in self.map_data:
                continue
            seen_block_pairs.add(key_uv)
            for edge in self.map_data[u]["edges"]:
                if edge["to_node"] == v:
                    orig_cost = float(edge.get("base_cost", edge.get("distance_m", 1.0)))
                    edge["distance_m"] = 999.0
                    self.blocked_edges[(u, v)] = (orig_cost, now + 8.0)

            for edge in self.map_data[v]["edges"]:
                if edge["to_node"] == u:
                    orig_cost = float(edge.get("base_cost", edge.get("distance_m", 1.0)))
                    edge["distance_m"] = 999.0
                    self.blocked_edges[(v, u)] = (orig_cost, now + 8.0)
            blocked_now_pairs.append(f"({u} <-> {v})")

        if blocked_now_pairs:
            self.get_logger().warn(
                f"[BRAIN: DIJKSTRA_ROUTER] Commanded ROUTE CHANGE to avoid blockage! "
                f"Blocked edge(s) {', '.join(blocked_now_pairs[:5])} temporarily penalized (+999.0 for 8s)."
            )

        blocked_nodes = set()
        for h in self.hazard_zones:
            keep_t = not self._is_final_goal_obstructed(h['pos'][0], h['pos'][1], thresh=0.28)
            for nid, data in self.map_data.items():
                if math.hypot(data["x"] - h['pos'][0], data["y"] - h['pos'][1]) < h['radius']:
                    if not (keep_t and nid == self.target_node):
                        blocked_nodes.add(nid)
        if ox is not None and oy is not None:
            self._record_obstacle_memory(ox, oy, 0.34, ttl=30.0, now=now)
            unmapped_obs = (self.static_wall_mask is None) or (not self.is_near_static_wall(ox, oy))
            goal_obs_blocked = unmapped_obs and self._is_final_goal_obstructed(ox, oy, thresh=0.28)
            for nid, data in self.map_data.items():
                if math.hypot(data["x"] - ox, data["y"] - oy) < 0.34:
                    if nid == self.target_node and not goal_obs_blocked:
                        continue
                    blocked_nodes.add(nid)
            if goal_obs_blocked and self.target_node is not None:
                blocked_nodes.add(self.target_node)

        obs_centers = [(ox, oy, 0.34)] if (ox is not None and oy is not None) else None
        new_path, chosen_start = self._plan_best_node_path(
            self.target_node,
            blocked_nodes=blocked_nodes,
            blocked_edges=set(self.blocked_edges.keys()),
            ox=ox,
            oy=oy,
            safe_radius=0.34,
            exclude_same_node=True,
            obstacle_centers=obs_centers,
        )

        if new_path and len(new_path) > 1:
            extra_avoid = [(ox, oy, 0.34)] if (ox is not None and oy is not None) else None
            self._set_node_path_plan(
                new_path, chosen_start, self.final_goal_x, self.final_goal_y, extra_avoid=extra_avoid
            )
            self._reroute_cooldown_time = now + 3.5
            self._last_reroute_time = now
            self._swerve_bias = 0.0
            self._swerve_lock_ticks = 0
            self.publish_active_path()
            self.state = "NAVIGATING"
            self._publish_agv_state("NAVIGATING")
            self.yield_start_time = None
            self._yield_clear_ticks = 0
            self._yield_resume_time = now
            self._yield_resume_pos = (self.current_x, self.current_y)
            self.get_logger().info(
                f"[BRAIN: DIJKSTRA_ROUTER] DYNAMIC REROUTE SUCCESSFUL! "
                f"New route: {self.node_path} ({len(self.path_plan)} waypoints, ending at ({self.path_plan[-1][0]:.2f}, {self.path_plan[-1][1]:.2f})). Resuming navigation."
            )
            return

        if (
            self.final_goal_x is not None
            and self.final_goal_y is not None
            and self._yield_reroute_attempts == 0
        ):
            dist_direct = math.hypot(self.final_goal_x - self.current_x, self.final_goal_y - self.current_y)
            unmapped_obs = (
                ox is not None
                and oy is not None
                and ((self.static_wall_mask is None) or (not self.is_near_static_wall(ox, oy)))
            )
            d_obs_direct = (
                self._dist_point_to_segment(ox, oy, self.current_x, self.current_y, self.final_goal_x, self.final_goal_y)
                if unmapped_obs else 99.0
            )
            haz_clear = all(
                self._dist_point_to_segment(h['pos'][0], h['pos'][1], self.current_x, self.current_y, self.final_goal_x, self.final_goal_y) >= h['radius']
                for h in self.hazard_zones
            )
            avoid_zones_direct = self._collect_avoid_zones()
            static_direct_clear = self._is_segment_clear_static(
                self.current_x,
                self.current_y,
                self.final_goal_x,
                self.final_goal_y,
                min_clearance_m=0.18,
                avoid_zones=avoid_zones_direct,
            )
            if dist_direct >= self.goal_arrival_tolerance and d_obs_direct >= 0.30 and haz_clear and static_direct_clear:
                num_pts = max(3, int(math.ceil(dist_direct / 0.08)))
                direct_th = math.atan2(self.final_goal_y - self.current_y, self.final_goal_x - self.current_x)
                self.node_path = [self.target_node] if self.target_node else []
                self._unpruned_node_path = list(self.node_path)
                self.path_plan = [
                    (self.current_x + (k / float(num_pts)) * (self.final_goal_x - self.current_x),
                     self.current_y + (k / float(num_pts)) * (self.final_goal_y - self.current_y),
                     direct_th)
                    for k in range(1, num_pts + 1)
                ]
                self.current_target_index = 0
                self._visited_plan_nodes = set()
                self._next_plan_node_idx = 0
                self._is_pivoting = False
                self._reroute_cooldown_time = now + 3.5
                self._last_reroute_time = now
                self._swerve_bias = 0.0
                self._swerve_lock_ticks = 0
                self._yield_reroute_attempts += 1
                self.publish_active_path()
                self.state = "NAVIGATING"
                self._publish_agv_state("NAVIGATING")
                self.yield_start_time = None
                self._yield_clear_ticks = 0
                self._yield_resume_time = now
                self._yield_resume_pos = (self.current_x, self.current_y)
                self.get_logger().info(
                    f"[BRAIN: DIJKSTRA_ROUTER] Direct goal corridor clear around ({self.target_node}); rebuilding {len(self.path_plan)} direct waypoints."
                )
                return

        self._yield_reroute_attempts += 1
        unmapped_near_goal = (
            ox is not None
            and oy is not None
            and ((self.static_wall_mask is None) or (not self.is_near_static_wall(ox, oy)))
        )
        near_goal_obs_blocked = (
            self.final_goal_x is not None
            and self.final_goal_y is not None
            and unmapped_near_goal
            and math.hypot(self.final_goal_x - ox, self.final_goal_y - oy) < 0.28
        )
        target_blocked = (self.target_node in blocked_nodes) or near_goal_obs_blocked
        if target_blocked and self._yield_reroute_attempts >= 1:
            self._abort_obstacle_blocked(
                f"Target node {self.target_node} / final goal blocked after near-goal reroute failure."
            )
            return

        if self._yield_reroute_attempts >= 2:
            if self._yield_recovery_cycles < 2:
                self._yield_recovery_cycles += 1
                self._yield_reroute_attempts = 0
                self.yield_start_time = None
                self._yield_clear_ticks = 0
                self.get_logger().warn(
                    f"[BRAIN: DIJKSTRA_ROUTER] Reroute exhausted ({self._yield_recovery_cycles}/2 recovery cycles) — initiating active reverse escape."
                )
                self._execute_recovery()
                return
            self._abort_obstacle_blocked(
                f"Path to {self.target_node} blocked after {self._yield_recovery_cycles} recovery cycles — aborting cleanly."
            )
            return

        cur_node = self.find_closest_node(self.current_x, self.current_y)
        self.get_logger().warn(
            f"[BRAIN: DIJKSTRA_ROUTER] No alternate route available around blockage from {cur_node} to {self.target_node}. "
            f"Robot remains YIELDING (attempt {self._yield_reroute_attempts}/2)."
        )
        self.state = "YIELDING"
        self._publish_agv_state("YIELDING")
        if self.yield_start_time is None:
            self.yield_start_time = now
        self._yield_clear_ticks = 0
        self._stop_robot()

    def restore_unblocked_edges(self):
        """Restores temporarily blocked edges once their cooldown has elapsed."""
        now = self._now_sec()
        restored = []
        for (u, v), (orig_cost, restore_time) in list(self.blocked_edges.items()):
            if now >= restore_time:
                if u in self.map_data:
                    for edge in self.map_data[u]["edges"]:
                        if edge["to_node"] == v:
                            edge["distance_m"] = float(edge.get("base_cost", orig_cost))
                restored.append((u, v))
                del self.blocked_edges[(u, v)]

        if restored:
            self.get_logger().info(f"Restored graph edges: {restored}")

    def _execute_recovery(self):
        """Active reverse escape: checks rear clearance from 360 LiDAR, reverses smoothly
        until reaching safe standoff (0.75m) or timeout, then initiates Dijkstra reroute."""
        now = self._now_sec()
        self._swerve_bias = 0.0
        self._swerve_lock_ticks = 0

        d_front, d_rear = self.check_proximity_and_clearance()

        if self._recovery_phase is None:
            # Anti-ping-pong oscillation tracking around stuck corners/obstacles
            esc_times = [t for t in getattr(self, '_proximity_escape_times', []) if (now - t) <= 15.0]
            anchor = getattr(self, '_proximity_escape_anchor', None)
            if anchor is None or math.hypot(self.current_x - anchor[0], self.current_y - anchor[1]) > 0.35:
                self._proximity_escape_anchor = (self.current_x, self.current_y)
                esc_times = [now]
            else:
                esc_times.append(now)
            self._proximity_escape_times = esc_times
            streak_cnt = len(esc_times)

            if streak_cnt >= 6:
                self._recovery_phase = None
                self._proximity_escape_times = []
                self._proximity_escape_anchor = None
                self._abort_obstacle_blocked(
                    f"Aborted after {streak_cnt} consecutive proximity escape loops near "
                    f"({self.current_x:.2f}, {self.current_y:.2f}) without clearance gain."
                )
                return

            self._recovery_phase = "BACKUP"
            self._recovery_start_time = now
            self.state = "RECOVERY"
            self._publish_agv_state("RECOVERY")
            self._backup_ref_yaw = self.current_yaw
            self._backup_yaw_integ = 0.0
            self._backup_prev_time = now
            self._stuck_counter = 0
            self._last_stuck_check_pos = None
            self._restore_nominal_mppi_params()
            self.mppi_tuner.reset()

            # Pinpoint the hazard location that triggered this recovery (including corner/near-wall points)
            hazard_pt = None
            pinch_pt = None
            pinch_dist = float('inf')
            has_static = (self.static_wall_mask is not None or self._static_wall_edt is not None)
            if len(self.obstacles) > 0:
                c_yaw = math.cos(self.current_yaw)
                s_yaw = math.sin(self.current_yaw)
                dx = self.obstacles[:, 0] - self.current_x
                dy = self.obstacles[:, 1] - self.current_y
                x_rel = dx * c_yaw + dy * s_yaw
                y_rel = -dx * s_yaw + dy * c_yaw
                dists_all = np.hypot(x_rel, y_rel)

                close_pinch_mask = (dists_all >= 0.115) & (x_rel >= -0.02) & (x_rel < 0.60) & (np.abs(y_rel) < 0.30)
                if np.any(close_pinch_mask):
                    pinch_pts = self.obstacles[close_pinch_mask]
                    pinch_dists = dists_all[close_pinch_mask]
                    p_idx = int(np.argmin(pinch_dists))
                    pinch_pt = (float(pinch_pts[p_idx, 0]), float(pinch_pts[p_idx, 1]))
                    pinch_dist = float(pinch_dists[p_idx])

                if pinch_pt is not None and pinch_dist < 0.32:
                    # Authoritative close pinch: never promote distant (>0.40m) background clutter into a 0.45m hazard_zone
                    pinch_is_wall = has_static and self.is_near_static_wall(pinch_pt[0], pinch_pt[1], margin_m=0.17)
                    if not pinch_is_wall:
                        close_hz_mask = (dists_all >= 0.115) & (dists_all < 0.38) & (x_rel >= -0.02) & (np.abs(y_rel) < 0.35)
                        if np.any(close_hz_mask):
                            cand_pts = self.obstacles[close_hz_mask]
                            cand_dists = dists_all[close_hz_mask]
                            if has_static:
                                unmapped = self._unmapped_mask(cand_pts, margin_m=0.17)
                                cand_pts = cand_pts[unmapped]
                                cand_dists = cand_dists[unmapped]
                            if len(cand_pts) >= 2:
                                closest_idx = int(np.argmin(cand_dists))
                                cand_hp = cand_pts[closest_idx]
                                if (
                                    int(np.count_nonzero(np.linalg.norm(cand_pts - cand_hp, axis=-1) < 0.25)) >= 2
                                    and (
                                        float(cand_dists[closest_idx]) < 0.38
                                        or math.hypot(float(cand_hp[0]) - pinch_pt[0], float(cand_hp[1]) - pinch_pt[1]) < 0.25
                                    )
                                ):
                                    hazard_pt = (float(cand_hp[0]), float(cand_hp[1]))
                else:
                    front_mask = (x_rel > 0.05) & (x_rel < 1.0) & (np.abs(y_rel) < 0.40)
                    if np.any(front_mask):
                        cand_pts = self.obstacles[front_mask]
                        cand_dists = dists_all[front_mask]
                        if has_static:
                            unmapped = self._unmapped_mask(cand_pts, margin_m=0.17)
                            cand_pts = cand_pts[unmapped]
                            cand_dists = cand_dists[unmapped]
                        if len(cand_pts) >= 2:
                            closest_idx = int(np.argmin(cand_dists))
                            cand_hp = cand_pts[closest_idx]
                            cand_dist = float(cand_dists[closest_idx])
                            if int(np.count_nonzero(np.linalg.norm(cand_pts - cand_hp, axis=-1) < 0.25)) >= 2:
                                if cand_dist <= 0.40 or streak_cnt >= 2:
                                    hazard_pt = (float(cand_hp[0]), float(cand_hp[1]))
                                if pinch_pt is None:
                                    pinch_pt = (float(cand_hp[0]), float(cand_hp[1]))

            if hazard_pt is not None:
                self.hazard_zones.append({
                    'pos': hazard_pt,
                    'radius': 0.45,
                    'expire_time': now + 30.0
                })
                self.get_logger().warn(
                    f"[BRAIN: HAZARD_ZONE] Registered hazard memory at ({hazard_pt[0]:.2f}, {hazard_pt[1]:.2f}) "
                    f"for 30s to prevent circular re-collision."
                )

            anchor_pt = pinch_pt if pinch_pt is not None else hazard_pt
            if anchor_pt is None:
                # Fallback projected point right in front of chassis so trigger_reroute avoids re-entering same pinch zone
                anchor_pt = (
                    float(self.current_x + 0.20 * math.cos(self.current_yaw)),
                    float(self.current_y + 0.20 * math.sin(self.current_yaw)),
                )
            self._last_recovery_hazard = {'pos': anchor_pt, 'time': now}
            is_single_mapped_pinch = (
                streak_cnt == 1
                and hazard_pt is None
                and pinch_pt is not None
                and has_static
                and self.is_near_static_wall(pinch_pt[0], pinch_pt[1], margin_m=0.17)
            )
            if is_single_mapped_pinch:
                mem_r = 0.28
                mem_ttl = 12.0
            else:
                mem_r = 0.45 if streak_cnt >= 2 else 0.34
                mem_ttl = 18.0
            self._record_obstacle_memory(anchor_pt[0], anchor_pt[1], radius=mem_r, ttl=mem_ttl, now=now)

            self.get_logger().warn(
                f"[BRAIN: RECOVERY] Active Reverse Escape initiated at ({self.current_x:.2f}, {self.current_y:.2f}). "
                f"Front proximity={d_front:.2f}m, Rear clearance={d_rear:.2f}m. "
                f"Reversing to safe standoff distance ({self.safe_standoff:.2f}m)..."
            )

        if self._recovery_phase == "BACKUP":
            if self.state != "RECOVERY":
                self.state = "RECOVERY"
                self._publish_agv_state("RECOVERY")
            elapsed = now - self._recovery_start_time
            exit_standoff = max(self.safe_standoff, 0.36)

            # Safety check: if rear obstacle is too close (< 0.22m), abort reverse to prevent collision
            if d_rear < 0.22:
                self.get_logger().warn(
                    f"[BRAIN: RECOVERY] Rear boundary detected ({d_rear:.2f}m < 0.22m)! "
                    f"Halting reverse immediately for safety."
                )
                self._stop_robot()
                self._recovery_phase = "REROUTE"
            # Standoff check: require min 0.50s dwell + widened standoff hysteresis to prevent 0.1s bounce loops
            elif (elapsed >= 0.50 and d_front >= exit_standoff) or elapsed >= self._recovery_backup_dur:
                self.get_logger().info(
                    f"[BRAIN: RECOVERY] Standoff distance achieved (front={d_front:.2f}m, elapsed={elapsed:.1f}s). "
                    f"Halting reverse."
                )
                self._stop_robot()
                self._recovery_phase = "REROUTE"
            else:
                # Command smooth, controlled minimum reverse with bounded yaw-hold PI
                # to prevent passive caster swivel from steering the chassis into walls.
                rev_speed = -max(self.min_linear_speed, min(0.08, self.cruise_linear_speed * 0.7))
                if self._backup_ref_yaw is None:
                    self._backup_ref_yaw = self.current_yaw
                    self._backup_yaw_integ = 0.0
                    self._backup_prev_time = now
                dt_b = max(0.02, min(0.25, now - (self._backup_prev_time if self._backup_prev_time is not None else now)))
                self._backup_prev_time = now
                yaw_err = math.atan2(
                    math.sin(self._backup_ref_yaw - self.current_yaw),
                    math.cos(self._backup_ref_yaw - self.current_yaw),
                )
                w_lim = min(0.25, max(0.10, self.w_max * 0.65))
                w_raw = 1.2 * yaw_err + 0.30 * self._backup_yaw_integ
                w_cmd = max(-w_lim, min(w_lim, w_raw))
                if not ((w_raw >= w_lim and yaw_err > 0.0) or (w_raw <= -w_lim and yaw_err < 0.0)):
                    self._backup_yaw_integ = max(-0.20, min(0.20, self._backup_yaw_integ + yaw_err * dt_b))
                self.last_cmd_v = rev_speed
                self.last_cmd_w = w_cmd
                self.last_pub_v = rev_speed
                self.last_pub_w = w_cmd
                cmd = Twist()
                cmd.linear.x = rev_speed
                cmd.angular.z = w_cmd
                self.cmd_pub.publish(cmd)
                return

        if self._recovery_phase == "REROUTE":
            self.get_logger().warn(
                f"[BRAIN: RECOVERY] Re-orienting & REROUTING via Dijkstra from "
                f"({self.current_x:.2f}, {self.current_y:.2f}) with safe standoff {d_front:.2f}m."
            )
            self._recovery_phase = None
            self._last_recovery_end_time = now
            self._stuck_counter = 0
            self._last_stuck_check_pos = None
            self.active_detour = None
            self.trigger_reroute()

    def _check_wheel_slip(self) -> bool:
        """Cross-check wheel/EKF odometry motion against physical LiDAR scan motion.

        Detects wheel spin on an elevated stand or severe floor slip where /odometry/filtered
        advances while consecutive LiDAR scans remain physically stationary.
        """
        is_actively_driving = (
            self.state == "NAVIGATING"
            and self._recovery_phase is None
            and (abs(self.last_cmd_v) >= 0.02 or abs(self.last_pub_w) >= 0.12)
        )
        scan_age = (time.monotonic() - self._latest_scan_stamp_wall) if self._latest_scan_stamp_wall > 0.0 else 99.0
        if (
            not is_actively_driving
            or self._odom_pose is None
            or self._latest_scan_local is None
            or len(self._latest_scan_local) < 25
            or scan_age > 0.35
        ):
            if self.state != "NAVIGATING" or self._recovery_phase is not None:
                self._slip_anchor_odom = None
                self._slip_anchor_scan = None
                self._slip_anchor_scan_seq = 0
                self._slip_strikes = 0
            return False

        if self._slip_anchor_odom is None or self._slip_anchor_scan is None:
            self._slip_anchor_odom = self._odom_pose
            self._slip_anchor_scan = self._latest_scan_local.copy()
            self._slip_anchor_scan_seq = self._scan_seq
            return False

        if self._scan_seq == self._slip_anchor_scan_seq:
            return False

        anc_ox, anc_oy, anc_oyaw = self._slip_anchor_odom
        cur_ox, cur_oy, cur_oyaw = self._odom_pose
        dx_w = cur_ox - anc_ox
        dy_w = cur_oy - anc_oy
        ds_odom = math.hypot(dx_w, dy_w)
        dyaw_odom = math.atan2(math.sin(cur_oyaw - anc_oyaw), math.cos(cur_oyaw - anc_oyaw))

        if ds_odom < 0.25 and abs(dyaw_odom) < 0.85:
            return False

        anc_pts = self._slip_anchor_scan
        cur_pts = self._latest_scan_local
        kd = KDTree(anc_pts)

        # 1. Static hypothesis: physical robot did NOT move
        static_dists, _ = kd.query(cur_pts)
        err_static = float(np.median(static_dists))

        # 2. Odom hypothesis: transform cur_pts into anchor frame using claimed EKF delta
        cos_a = math.cos(anc_oyaw)
        sin_a = math.sin(anc_oyaw)
        dx_loc = dx_w * cos_a + dy_w * sin_a
        dy_loc = -dx_w * sin_a + dy_w * cos_a
        c_d = math.cos(dyaw_odom)
        s_d = math.sin(dyaw_odom)
        pred_pts = np.column_stack((
            dx_loc + cur_pts[:, 0] * c_d - cur_pts[:, 1] * s_d,
            dy_loc + cur_pts[:, 0] * s_d + cur_pts[:, 1] * c_d,
        ))
        pred_dists, _ = kd.query(pred_pts)
        err_pred = float(np.median(pred_dists))

        if err_static < 0.045 and err_pred > max(0.11, err_static * 2.2):
            self._slip_strikes += 1
            self.get_logger().warn(
                f"[SAFETY: WHEEL_SLIP] Window strike {self._slip_strikes}/2: "
                f"odom delta=(ds={ds_odom:.2f}m, dyaw={math.degrees(dyaw_odom):.1f}°), "
                f"scan err_static={err_static:.3f}m vs err_pred={err_pred:.3f}m."
            )
            if self._slip_strikes >= 2 or (ds_odom >= 0.45 and err_static < 0.040):
                self._halt_with_fault(
                    'WHEEL_SLIP',
                    f"Wheels spun (odom ds={ds_odom:.2f}m, dyaw={math.degrees(dyaw_odom):.1f}°) "
                    f"with stationary LiDAR scan (err_static={err_static:.3f}m vs err_pred={err_pred:.3f}m). "
                    f"Check floor contact / wheel traction."
                )
                return True
        else:
            self._slip_strikes = 0

        # Re-anchor window for the next displacement interval
        self._slip_anchor_odom = self._odom_pose
        self._slip_anchor_scan = cur_pts.copy()
        self._slip_anchor_scan_seq = self._scan_seq
        return False

    def _check_runtime_map_consistency(self, now: float) -> bool:
        """Continuously checks whether live scan points in map frame agree with static map walls."""
        if (now - self._last_map_check_time) < 0.5:
            return False
        self._last_map_check_time = now

        if (
            self.state != "NAVIGATING"
            or (now - self._last_recovery_end_time) < 2.5
            or not self.using_map_tf
            or self.static_wall_mask is None
            or len(self.obstacles) < 30
        ):
            self._map_mismatch_strikes = 0
            return False

        d_sq = (self.obstacles[:, 0] - self.current_x) ** 2 + (self.obstacles[:, 1] - self.current_y) ** 2
        bounded = self.obstacles[d_sq <= 36.0]
        if len(bounded) < 25:
            self._map_mismatch_strikes = 0
            return False

        hits = int(np.count_nonzero(self._is_on_mapped_wall(bounded[:, 0], bounded[:, 1])))
        hit_frac = hits / float(len(bounded))
        if hit_frac < 0.16:
            self._map_mismatch_strikes += 1
            if self._map_mismatch_strikes >= 12:
                self._halt_with_fault(
                    'MAP_MISMATCH',
                    f"Runtime scan-to-map agreement dropped to {hit_frac:.2f} (<0.16 for 6.0s). Wrong map or localization lost."
                )
                return True
        elif hit_frac >= 0.22:
            self._map_mismatch_strikes = 0
        return False

    def _publish_health_ml(self, score: float, level: str, cause: str, ch: dict):
        """Publish structured ML drift/slip diagnostics on /agv_health_ml."""
        msg = String()
        msg.data = json.dumps({
            "score": round(float(score), 4),
            "level": level,
            "cause": cause,
            "model_type": self.drift_detector.model_type,
            "derated": self._drift_derated,
            "channels": ch,
        })
        self.health_ml_pub.publish(msg)

    def _reset_ml_drift_state(self, restore_limits: bool = True, clear_alert: bool = False):
        """Reset ML drift sliding buffer & counters, optionally restoring speed limits."""
        self.drift_detector.reset()
        self._drift_warn_ticks = 0
        self._drift_fault_ticks = 0
        self._drift_ok_since = None
        if restore_limits and self._drift_derated:
            self._drift_derated = False
            self._sync_speed_derate()
        if clear_alert:
            self._active_drift_alert_msg = ""
        if not self._health_reset_published:
            self._publish_health_ml(0.0, "OK", "NONE", {})
            self._health_reset_published = True

    def _check_ml_drift_and_slip(self, now: float) -> bool:
        """Evaluate rolling 1.0s ML drift/slip detector with two-tier mitigation."""
        is_actively_driving = (
            self.state == "NAVIGATING"
            and self._recovery_phase is None
            and (abs(self.last_pub_v) >= 0.02 or abs(self.last_pub_w) >= 0.10)
        )
        if not self.enable_ml_drift or not is_actively_driving or self._odom_pose is None:
            is_yielding = (self.state == "YIELDING")
            self._reset_ml_drift_state(
                restore_limits=is_yielding,
                clear_alert=is_yielding,
            )
            return False

        sample15 = np.array([
            now,
            self.last_pub_v,
            self.last_pub_w,
            self._ekf_vx,
            self._ekf_wz,
            self._odom_pose[0],
            self._odom_pose[1],
            self.current_x,
            self.current_y,
            self.current_yaw,
            self._amcl_cov_xx,
            self._amcl_cov_yy,
            self._amcl_cov_yaw,
            self._latest_min_scan,
            float(self._latest_valid_beams),
        ], dtype=np.float64)

        score, level, cause, ch = self.drift_detector.push_and_evaluate(sample15)
        self._health_reset_published = False

        if level in ("WARN", "FAULT"):
            self._drift_warn_ticks += 1
            self._drift_ok_since = None
        else:
            self._drift_warn_ticks = 0
            self._drift_fault_ticks = 0
            if self._drift_derated:
                if self._drift_ok_since is None:
                    self._drift_ok_since = now
                elif (now - self._drift_ok_since) >= 1.5:
                    self._drift_derated = False
                    self._sync_speed_derate()
                    self._active_drift_alert_msg = ""
                    self._drift_ok_since = None
                    self.get_logger().info(
                        "[ML_DRIFT] Drift/slip cleared for 1.5s — restored nominal speed & lookahead limits."
                    )

        if level == "FAULT":
            self._drift_fault_ticks += 1
        else:
            self._drift_fault_ticks = 0

        if self._drift_warn_ticks >= 5:
            self._drift_derated = True
            self._sync_speed_derate()
            self._active_drift_alert_msg = f"DRIFT_{level}: {cause} (score={score:.2f})"
            if (now - self._last_drift_warn_log_time) >= 1.5:
                self._last_drift_warn_log_time = now
                self.get_logger().warn(
                    f"[ML_DRIFT] {level} ({cause}, score={score:.2f}) — derating speed to 65% "
                    f"(v_max={self.v_max:.2f}m/s, lookahead={self.lookahead_dist:.2f}m) | {ch}"
                )

        self._publish_health_ml(score, level, cause, ch)

        if self._drift_fault_ticks >= 12 and ch:
            disp_ratio_corroborated = (
                abs(ch.get('disp_ratio_1s', 0.0)) > 0.45
                and ch.get('disp_diff_1s', 0.0) >= 0.045
            )
            phys_corroborated = (
                disp_ratio_corroborated
                or ch.get('disp_diff_1s', 0.0) > 0.08
                or ch.get('yaw_res_1s', 0.0) > 0.30
                or ch.get('amcl_cov_pos', 0.0) > 0.25
                or ch.get('amcl_cov_yaw', 0.0) > 0.45
            )
            if phys_corroborated:
                fault_code = 'WHEEL_SLIP' if cause == 'SLIP_SUSPECT' else 'MAP_MISMATCH'
                self._active_drift_alert_msg = f"FAULT_{fault_code}: {cause} (score={score:.2f})"
                self._halt_with_fault(
                    fault_code,
                    f"ML drift/slip fault ({cause}, score={score:.2f}, ticks={self._drift_fault_ticks}, ch={ch}).",
                )
                return True

        return False

    def _check_amcl_covariance_guard(self, now: float) -> bool:
        """Deterministic two-tier AMCL covariance guard with speed derating and auto-relocalization."""
        if self.state != "NAVIGATING" or self._recovery_phase is not None or not self._has_amcl_pose:
            restore_derate = self.state not in ("NAVIGATING", "YIELDING", "RECOVERY")
            self._reset_amcl_cov_guard_state(restore_limits=restore_derate, reset_attempts=False)
            return False

        if self._amcl_cov_reloc_pending:
            self._stop_robot()
            fut = self._amcl_cov_reloc_future
            if fut is not None and fut.done():
                self._amcl_cov_reloc_pending = False
                self._amcl_cov_reloc_future = None
                try:
                    res = fut.result()
                except Exception as exc:
                    self._halt_with_fault(
                        'MAP_MISMATCH',
                        f"AMCL auto-relocalization failed with exception: {exc}",
                    )
                    return True
                if res is None or not getattr(res, 'success', False):
                    msg = getattr(res, 'message', '') if res is not None else 'empty response'
                    self._halt_with_fault(
                        'MAP_MISMATCH',
                        f"AMCL auto-relocalization failed ({msg}).",
                    )
                    return True
                self._amcl_cov_crit_ticks = 0
                self.get_logger().info(
                    f"[SAFETY: AMCL_COV_RELOC_OK] Auto-relocalization succeeded ({getattr(res, 'message', '')}); resuming."
                )
                return False
            if (now - self._amcl_cov_reloc_start_time) > 3.0:
                self._amcl_cov_reloc_pending = False
                self._amcl_cov_reloc_future = None
                self._halt_with_fault(
                    'MAP_MISMATCH',
                    "AMCL auto-relocalization timed out (>3.0s).",
                )
                return True
            return True

        pos_std = math.sqrt(max(0.0, self._amcl_cov_xx) + max(0.0, self._amcl_cov_yy))
        yaw_var = max(0.0, self._amcl_cov_yaw)

        if pos_std > self.amcl_cov_warn_pos_std or yaw_var > self.amcl_cov_warn_yaw_var:
            self._amcl_cov_warn_ticks += 1
            self._amcl_cov_ok_since = None
            if self._amcl_cov_warn_ticks >= 5:
                self._amcl_cov_derated = True
                self._sync_speed_derate()
                if (now - self._last_amcl_cov_warn_log_time) >= 1.5:
                    self._last_amcl_cov_warn_log_time = now
                    self.get_logger().warn(
                        f"[SAFETY: AMCL_COV_WARN] pos_std={pos_std:.3f}m (thr={self.amcl_cov_warn_pos_std:.2f}), "
                        f"yaw_var={yaw_var:.3f} (thr={self.amcl_cov_warn_yaw_var:.2f}) — derating speed to 65% "
                        f"(v_max={self.v_max:.2f}m/s, lookahead={self.lookahead_dist:.2f}m)"
                    )
        elif pos_std <= (0.73 * self.amcl_cov_warn_pos_std) and yaw_var <= (0.5 * self.amcl_cov_warn_yaw_var):
            self._amcl_cov_warn_ticks = 0
            if self._amcl_cov_derated:
                if self._amcl_cov_ok_since is None:
                    self._amcl_cov_ok_since = now
                elif (now - self._amcl_cov_ok_since) >= 1.5:
                    self._amcl_cov_derated = False
                    self._amcl_cov_ok_since = None
                    self._sync_speed_derate()
                    self.get_logger().info(
                        "[SAFETY: AMCL_COV_OK] AMCL covariance cleared for 1.5s — restored speed & lookahead limits."
                    )
        else:
            self._amcl_cov_ok_since = None

        if pos_std > self.amcl_cov_crit_pos_std or yaw_var > self.amcl_cov_crit_yaw_var:
            self._amcl_cov_crit_ticks += 1
            if self._amcl_cov_crit_ticks >= 10:
                self._stop_robot()
                if (
                    self._relocalize_client.service_is_ready()
                    and (now - self._last_amcl_reloc_time) >= self.amcl_cov_relocalize_cooldown
                    and self._amcl_reloc_attempts_goal < 1
                ):
                    self._amcl_cov_reloc_future = self._relocalize_client.call_async(Trigger.Request())
                    self._amcl_cov_reloc_pending = True
                    self._amcl_reloc_attempts_goal += 1
                    self._last_amcl_reloc_time = now
                    self._amcl_cov_reloc_start_time = now
                    self.get_logger().warn(
                        f"[SAFETY: AMCL_COV_CRITICAL] pos_std={pos_std:.3f}m, yaw_var={yaw_var:.3f} "
                        f"for {self._amcl_cov_crit_ticks} ticks — triggering /trigger_auto_relocalization"
                    )
                    return True
                self._halt_with_fault(
                    'MAP_MISMATCH',
                    f"AMCL covariance critical (pos_std={pos_std:.3f}m, yaw_var={yaw_var:.3f}) "
                    f"and auto-relocalization unavailable/exhausted.",
                )
                return True
        else:
            self._amcl_cov_crit_ticks = 0

        return False

    def control_loop(self):
        if self._estop_active or self._motor_stall_active:
            self._stop_robot()
            return
        pose_ok = self.update_robot_pose()
        if self.state not in ["NAVIGATING", "YIELDING", "RECOVERY"]:
            self._slip_anchor_odom = None
            self._slip_anchor_scan = None
            self._slip_strikes = 0
            self._corridor_obs_persist_ticks = 0
            self._reset_ml_drift_state(restore_limits=True, clear_alert=False)
            self._reset_amcl_cov_guard_state(restore_limits=True, reset_attempts=False)
            self._restore_nominal_mppi_params()
            self.mppi_tuner.reset()
            return

        now_wall = time.monotonic()
        if (
            self._last_scan_rx_wall > 0.0
            and (now_wall - self._last_scan_rx_wall) > self.scan_stale_timeout_sec
        ):
            scan_age = now_wall - self._last_scan_rx_wall
            self._halt_with_fault(
                'SCAN_STALE',
                f"LiDAR /scan stream stale for {scan_age:.2f}s (> {self.scan_stale_timeout_sec:.2f}s); motors halted.",
            )
            return

        if (
            not pose_ok
            and self.using_map_tf
            and self._last_map_tf_wall > 0.0
            and (now_wall - self._last_map_tf_wall) > self.tf_stale_timeout_sec
        ):
            tf_age = now_wall - self._last_map_tf_wall
            self._halt_with_fault(
                'TF_STALE',
                f"Localization map->base_link TF stale for {tf_age:.2f}s (> {self.tf_stale_timeout_sec:.2f}s); motors halted.",
            )
            return

        now = self._now_sec()
        if (
            self._check_wheel_slip()
            or self._check_runtime_map_consistency(now)
            or self._check_amcl_covariance_guard(now)
            or self._check_ml_drift_and_slip(now)
        ):
            return
        self.restore_unblocked_edges()

        snapped_node = self.find_closest_node(self.current_x, self.current_y)
        self.last_snapped_node = snapped_node

        # Handle active recovery maneuver directly before standard control flow
        if self._recovery_phase is not None or self.state == "RECOVERY":
            self._stuck_counter = 0
            self._last_stuck_check_pos = None
            self._execute_recovery()
            return

        # Reset proximity-escape ping-pong tracking once robot progresses >= 0.25m away from escape anchor
        if getattr(self, '_proximity_escape_anchor', None) is not None:
            px_a, py_a = self._proximity_escape_anchor
            if math.hypot(self.current_x - px_a, self.current_y - py_a) >= 0.25:
                self._proximity_escape_times = []
                self._proximity_escape_anchor = None

        if not self.path_plan:
            d_front, d_rear = self.check_proximity_and_clearance()
            if d_front < self.critical_proximity:
                self.active_detour = None
                self._execute_recovery()
                return
            self._stop_robot()
            return

        # Check final destination BEFORE PROXIMITY_ESCAPE so an arrived robot stops cleanly
        final_x, final_y, _ = self.path_plan[-1]
        dist_to_final = math.sqrt((final_x - self.current_x)**2 + (final_y - self.current_y)**2)
        if dist_to_final < self.goal_arrival_tolerance:
            self._stop_robot()
            self.state = "IDLE"
            self.path_plan = []
            self.node_path = []
            self._unpruned_node_path = []
            self.active_detour = None
            self._corridor_obs_persist_ticks = 0
            self.yield_start_time = None
            self._yield_clear_ticks = 0
            self._yield_resume_time = None
            self._yield_resume_pos = None
            self._yield_reroute_attempts = 0
            self._yield_recovery_cycles = 0
            self._obstacle_blocking_path = False
            self._reset_ml_drift_state(restore_limits=True, clear_alert=True)
            self._reset_amcl_cov_guard_state(restore_limits=True, reset_attempts=True)
            self._restore_nominal_mppi_params()
            self.mppi_tuner.reset()
            self.publish_active_path()
            self._publish_agv_state("ARRIVED")
            if self.goal_queue:
                # More goals remain — dequeue and navigate to next waypoint
                self.get_logger().info(
                    f"[BRAIN: MISSION_EXEC] Reached Waypoint {self.mission_current}/{self.mission_total} "
                    f"at ({self.current_x:.2f}, {self.current_y:.2f}). "
                    f"Proceeding to next goal ({len(self.goal_queue)} remaining)."
                )
                self._dispatch_next_goal()
            else:
                # Final goal reached — mission complete
                total = self.mission_total if self.mission_total > 0 else 1
                self.get_logger().info(
                    f"[BRAIN: GOAL_ARRIVAL] FINAL DESTINATION REACHED at ({self.current_x:.2f}, {self.current_y:.2f})! "
                    f"Target was ({final_x:.2f}, {final_y:.2f}) [Arrival Error: {dist_to_final:.3f}m]. "
                    f"Brain commanded full stop (v=0, w=0). Mission complete ({total} goal(s) visited)."
                )
                self._publish_mission_progress("MISSION_COMPLETE")
                self.mission_total = 0
                self.mission_current = 0
            return

        # Check critical proximity immediately before path following
        d_front, d_rear = self.check_proximity_and_clearance()
        # Enforce full critical_proximity even during active detours so tight scrapes halt immediately.
        proximity_limit = self.critical_proximity
        if d_front < proximity_limit:
            allow_pure_pivot = False
            if self.last_pub_v <= 0.01:
                la_dist_chk = min(0.45, float(getattr(self, 'lookahead_dist', 0.45)))
                (chk_tx, chk_ty, chk_th), _ = self.get_lookahead_target(lookahead_dist=la_dist_chk)
                if math.hypot(chk_tx - self.current_x, chk_ty - self.current_y) > 1e-4:
                    chk_heading = math.atan2(chk_ty - self.current_y, chk_tx - self.current_x)
                else:
                    chk_heading = float(chk_th)
                chk_h_err = abs(math.atan2(
                    math.sin(chk_heading - self.current_yaw),
                    math.cos(chk_heading - self.current_yaw),
                ))
                if self._is_pivoting or chk_h_err > math.radians(self.pivot_enter_tight_deg):
                    allow_pure_pivot = self._is_pure_pivot_clear_of_forward_pinch(d_front)
            if allow_pure_pivot:
                self._is_pivoting = True
            else:
                self.get_logger().warn(
                    f"[BRAIN: PROXIMITY_ESCAPE] Critical front proximity ({d_front:.2f}m < {proximity_limit:.2f}m)! "
                    f"Halting forward motion and engaging Active Reverse Escape..."
                )
                self.active_detour = None
                self._corridor_obs_persist_ticks = 0
                self._execute_recovery()
                return

        # Detour status management
        if self.active_detour is not None:
            if self.current_target_index >= self.active_detour['rejoin_idx'] or (now - self.active_detour['created_time'] > 12.0):
                self.get_logger().info("[BRAIN: DETOUR] Circumnavigation complete. Rejoined global roadmap.")
                self.active_detour = None
                self._corridor_obs_persist_ticks = 0

        # Proactive ahead-of-path corridor scan: react faster (2 ticks) for close (<0.50m) hazards, 5 ticks otherwise
        corridor_obs = self.get_corridor_obstacle_analysis(lookahead_horizon=1.2)
        persist_thresh = max(4, int(round(0.5 * self.control_rate_hz)))
        is_close_corridor_obs = (
            corridor_obs is not None
            and corridor_obs.get('min_dist_to_robot', 99.0) < 0.50
        )
        eff_persist_thresh = 2 if is_close_corridor_obs else persist_thresh
        obs_within_detour_range = (
            corridor_obs is not None
            and corridor_obs.get('min_dist_to_robot', 99.0) <= 0.95
        )
        if (
            not self._is_pivoting
            and obs_within_detour_range
            and not corridor_obs.get('is_dynamic', False)
            and dist_to_final > 0.35
        ):
            self._corridor_obs_persist_ticks += 1
            last_reroute_t = float(getattr(self, '_last_reroute_time', 0.0) or 0.0)
            reroute_cooldown_clear = (
                (now > self._reroute_cooldown_time)
                or (corridor_obs.get('min_dist_to_robot', 99.0) < 0.45 and now > (last_reroute_t + 1.0))
            )
            if self._corridor_obs_persist_ticks >= eff_persist_thresh:
                if self.active_detour is None and self._try_local_detour(corridor_obs, now):
                    self._corridor_obs_persist_ticks = 0
                elif (
                    self.active_detour is None
                    and reroute_cooldown_clear
                    and corridor_obs.get('dist_along_path', 99.0) < 0.85
                    and (
                        (not corridor_obs.get('passable', False))
                        or bool(getattr(self, '_obstacle_blocking_path', False))
                    )
                ):
                    ox, oy = corridor_obs['obstacle_pos']
                    r_safe = max(0.28, min(0.36, corridor_obs.get('safe_radius', 0.34)))
                    self.get_logger().info(
                        f"[BRAIN: CORRIDOR_SCAN] Detected impassable stationary obstacle at ({ox:.2f}, {oy:.2f}) "
                        f"[dist_along={corridor_obs['dist_along_path']:.2f}m, dist_robot={corridor_obs['min_dist_to_robot']:.2f}m]. "
                        f"Re-planning route via connected roadmap nodes..."
                    )
                    self.replan_around_obstacle(ox, oy, r_safe=r_safe)
                    self._corridor_obs_persist_ticks = 0
        else:
            self._corridor_obs_persist_ticks = 0

        # Compute kinematic braking preview curvature and speed-scaled lookahead before target lookup
        v_kin = max(abs(self.last_pub_v), self.cruise_linear_speed)
        d_brake = (v_kin * v_kin) / (2.0 * max(0.05, self.decel_lim_v))
        L_preview = float(np.clip(
            self.preview_min_m + 1.5 * d_brake + 0.5 * v_kin * self.dt,
            self.preview_min_m,
            self.preview_max_m,
        ))
        kappa_preview, dpsi_preview = self._compute_path_curvature_preview(
            self.current_target_index, L_preview
        )
        la_min = 0.35 if self.use_sim_time else 0.18
        la_max = 1.05 if self.use_sim_time else 0.45
        v_norm = min(1.0, max(0.0, abs(self.last_pub_v)) / max(1e-3, self._base_v_max))
        la_scaled = la_min + (self.lookahead_dist - la_min) * (0.45 + 0.55 * v_norm)
        if self._drift_derated or self._amcl_cov_derated:
            la_scaled = min(la_scaled, self.lookahead_dist)
        la_curv_scale = max(0.70, 1.0 / (1.0 + 0.20 * kappa_preview))
        L_eff = float(np.clip(la_scaled * la_curv_scale, la_min, la_max))
        self._last_eff_lookahead = L_eff
        self._last_preview_curvature = kappa_preview

        # Get lookahead target
        (target_x, target_y, target_theta), target_idx = self.get_lookahead_target(lookahead_dist=L_eff)

        # Continuous Path Deviation Monitoring & Milestone Node Tracking
        cross_track_err = 0.0
        if len(self.path_plan) > 0:
            s_min = max(0, self.current_target_index - 5)
            s_max = min(len(self.path_plan), self.current_target_index + 12)
            local_pts = np.array([[self.path_plan[k][0], self.path_plan[k][1]] for k in range(s_min, s_max)])
            if len(local_pts) > 0:
                dists_sq = (local_pts[:, 0] - self.current_x)**2 + (local_pts[:, 1] - self.current_y)**2
                cross_track_err = math.sqrt(float(np.min(dists_sq)))
                if cross_track_err > 0.45 and (now - self._last_dev_alert_time) > 2.5:
                    self._last_dev_alert_time = now
                    self.get_logger().warn(
                        f"[DEVIATION ALERT] Robot off-path: cross-track error = {cross_track_err:.2f}m (> 0.45m) at "
                        f"({self.current_x:.2f}, {self.current_y:.2f})."
                    )

        # Milestone Node Progress Tracking (sequential window prevents jumping across a loop onto return leg)
        if self.node_path:
            start_ni = max(0, min(self._next_plan_node_idx, len(self.node_path)))
            end_ni = min(len(self.node_path), start_ni + 2)
            for ni in range(start_ni, end_ni):
                nid = self.node_path[ni]
                if nid not in self._visited_plan_nodes:
                    ndist = math.hypot(self.map_data[nid]["x"] - self.current_x,
                                      self.map_data[nid]["y"] - self.current_y)
                    if ndist < 0.35:
                        self._visited_plan_nodes.add(nid)
                        self._next_plan_node_idx = ni + 1
                        yaw_deg = math.degrees(self.current_yaw)
                        self.get_logger().info(
                            f"[NODE TRACK] Reached Node {nid} ({ni + 1}/{len(self.node_path)} in plan) "
                            f"at ({self.current_x:.2f}, {self.current_y:.2f}), yaw={yaw_deg:.1f}°"
                        )
                        break

        # Check if an obstacle is directly in front on the upcoming path (with hysteresis while YIELDING)
        is_yielding_hold = (self.state == "YIELDING")
        block_path_thresh = 0.24 if is_yielding_hold else 0.195
        block_robot_range = 1.15 if is_yielding_hold else 1.0
        block_min_pts = 2
        upcoming_slice = self.path_plan[self.current_target_index : min(len(self.path_plan), target_idx + 3)]
        obstacle_blocking_path = False
        _blocking_diag = None  # filled below for diagnostics
        if len(self.obstacles) > 0 and len(upcoming_slice) > 0:
            path_pts = np.array([(p[0], p[1]) for p in upcoming_slice])
            # Distance from each LiDAR point to nearest upcoming path point
            dists_to_path = np.min(np.linalg.norm(self.obstacles[:, np.newaxis, :] - path_pts[np.newaxis, :, :], axis=-1), axis=1)
            # Distance from each LiDAR point to robot
            dists_to_robot = np.linalg.norm(self.obstacles - np.array([self.current_x, self.current_y]), axis=-1)
            # Filter points strictly on mapped static walls (<=0.17m) while keeping near-wall legs/clutter visible
            if self.static_wall_mask is not None or self._static_wall_edt is not None:
                is_unmapped = self._unmapped_mask(self.obstacles, margin_m=0.17)
            else:
                is_unmapped = np.ones(len(self.obstacles), dtype=bool)
            block_mask = (dists_to_path < block_path_thresh) & is_unmapped & (dists_to_robot < block_robot_range)
            obstacle_blocking_path = int(np.sum(block_mask)) >= block_min_pts
            if obstacle_blocking_path:
                # Collect diagnostic: which point is closest to the path
                worst_idx = int(np.argmin(np.where(block_mask, dists_to_path, np.inf)))
                _blocking_diag = (
                    float(self.obstacles[worst_idx, 0]),
                    float(self.obstacles[worst_idx, 1]),
                    float(dists_to_path[worst_idx]),
                    float(dists_to_robot[worst_idx])
                )
        self._obstacle_blocking_path = obstacle_blocking_path

        # Dynamically soften cross-track error to allow swerving around obstacles
        # Fix 2 — Distance-gated evasion: only relax w_cross_track for obstacles within evasion_range
        is_evading = False
        evasion_causes = []
        close_dyn = [
            d for d in self.dynamic_obstacles
            if math.hypot(d['pos'][0] - self.current_x, d['pos'][1] - self.current_y) < self.evasion_range
        ]
        if len(close_dyn) > 0:
            is_evading = True
            evasion_causes.append(f"{len(close_dyn)} dynamic obstacle(s) within {self.evasion_range:.1f}m")
        if obstacle_blocking_path:
            is_evading = True
            evasion_causes.append("static obstacle near path")

        if is_evading:
            self.w_cross_track = self.w_cross_track_evasion
            if (now - self._last_mppi_evade_log_time) > 1.0:
                self._last_mppi_evade_log_time = now
                self.get_logger().info(
                    f"[BRAIN: MPPI_CONTROLLER] Tactical evasion active ({', '.join(evasion_causes)}). "
                    f"Brain tweaked controller: relaxed centerline weight w_cross_track {self.w_cross_track_nominal} -> {self.w_cross_track_evasion}. "
                    f"Robot pose=({self.current_x:.2f}, {self.current_y:.2f}, {math.degrees(self.current_yaw):.1f}°)."
                )
        else:
            self.w_cross_track = self.w_cross_track_nominal

        # Calculate vector heading from current robot pose to lookahead target
        target_heading = math.atan2(target_y - self.current_y, target_x - self.current_x)
        heading_error = math.atan2(math.sin(target_heading - self.current_yaw), math.cos(target_heading - self.current_yaw))

        # --- RL Adaptive MPPI Meta-Controller ---
        left_clear, right_clear = self._compute_lateral_corridor_clearances(target_heading)
        path_curvature = 0.0
        n_plan = len(self.path_plan)
        if n_plan > 1:
            curv_a = max(0, min(self.current_target_index, n_plan - 1))
            curv_b = min(n_plan - 1, curv_a + 8)
            if curv_b > curv_a:
                ya = float(self.path_plan[curv_a][2])
                yb = float(self.path_plan[curv_b][2])
                path_curvature = abs(math.atan2(math.sin(yb - ya), math.cos(yb - ya)))

        nearest_dyn_dist = 99.0
        min_cpa = 99.0
        if len(self.dynamic_obstacles) > 0:
            check_n = min(12, self.horizon)
            t_vec = np.arange(1, check_n + 1, dtype=np.float32) * self.mppi_dt
            nom_v = max(self.min_linear_speed, self._base_cruise_v * 0.7)
            ego_x = self.current_x + nom_v * math.cos(self.current_yaw) * t_vec
            ego_y = self.current_y + nom_v * math.sin(self.current_yaw) * t_vec
            for dob in self.dynamic_obstacles:
                d_obs = math.hypot(float(dob['pos'][0]) - self.current_x, float(dob['pos'][1]) - self.current_y)
                if d_obs < nearest_dyn_dist:
                    nearest_dyn_dist = d_obs
                pred_traj = dob.get('pred_traj')
                if pred_traj is not None and len(pred_traj) > 0:
                    n_p = min(check_n, len(pred_traj))
                    cpa = float(np.min(np.hypot(pred_traj[:n_p, 0] - ego_x[:n_p], pred_traj[:n_p, 1] - ego_y[:n_p])))
                else:
                    obs_vel = dob.get('vel', (0.0, 0.0))
                    px = float(dob['pos'][0]) + float(obs_vel[0]) * t_vec
                    py = float(dob['pos'][1]) + float(obs_vel[1]) * t_vec
                    cpa = float(np.min(np.hypot(px - ego_x, py - ego_y)))
                if cpa < min_cpa:
                    min_cpa = cpa

        derated_now = bool(self._drift_derated or self._amcl_cov_derated)
        self._sync_speed_derate()
        tuned_snapshot = None
        if (
            self.enable_rl_mppi_tuner
            and self.mppi_tuner.loaded
            and self.state == "NAVIGATING"
            and self._recovery_phase is None
        ):
            obs = build_tuner_observation(
                scan_local=self._latest_scan_local,
                left_clear=left_clear,
                right_clear=right_clear,
                heading_error=heading_error,
                path_curvature=path_curvature,
                dist_to_final=dist_to_final,
                cross_track_err=cross_track_err,
                last_pub_v=self.last_pub_v,
                last_pub_w=self.last_pub_w,
                base_v_max=self._base_v_max,
                base_w_max=self.w_max,
                nearest_dyn_dist=nearest_dyn_dist,
                min_cpa=min_cpa,
            )
            tuned = self.mppi_tuner.step(
                obs,
                base_cruise_v=self._base_cruise_v,
                base_v_max=self._base_v_max,
                base_lookahead=self._base_lookahead_dist,
                base_w_cross_track=self._base_w_cross_track,
                base_w_heading=self._base_w_heading,
                base_static_rep_dist=self._base_static_repulsive_dist,
                base_static_w_rep=self._base_static_w_repulsive,
                drift_derated=derated_now,
            )
            tuned_cruise = min(float(tuned['cruise_linear_speed']), self.v_max)
            if derated_now:
                tuned_cruise = min(tuned_cruise, self._base_cruise_v * 0.65, self._base_v_max * 0.65)
            self.cruise_linear_speed = max(0.0, tuned_cruise)
            self.lookahead_dist = (
                min(float(tuned['lookahead_dist']), max(0.18, self._base_lookahead_dist * 0.80))
                if derated_now
                else float(tuned['lookahead_dist'])
            )
            self.w_heading = tuned['w_heading']
            self.static_repulsive_dist = tuned['static_rep_dist']
            self.static_w_repulsive = tuned['static_w_rep']
            if is_evading:
                self.w_cross_track = min(self.w_cross_track_evasion, tuned['w_cross_track'])
            else:
                self.w_cross_track = tuned['w_cross_track']
            tuned_snapshot = tuned
        else:
            self._restore_nominal_mppi_params(restore_cross_track=False)

        # --- MPPI Controller with Predictive Dynamic Rollout ---
        # 1. Sample control sequences around continuous velocity envelope v_env
        if dist_to_final < 0.45:
            v_brake_goal = math.sqrt(2.0 * max(0.10, self.decel_lim_v * 0.8) * max(0.0, dist_to_final))
            s_goal = float(np.clip(min(dist_to_final / 0.45, v_brake_goal / max(1e-3, self._base_v_max)), 0.0, 1.0))
        else:
            s_goal = 1.0

        # Predictive dynamic obstacle slowdown: only decelerate when predicted trajectory actually crosses near our path
        dyn_slowdown = 1.0
        for dob in self.dynamic_obstacles:
            d_obs = math.hypot(float(dob['pos'][0]) - self.current_x, float(dob['pos'][1]) - self.current_y)
            if d_obs < 1.5:
                pred_traj = dob.get('pred_traj')
                if pred_traj is not None and len(pred_traj) > 0:
                    check_n = min(12, len(pred_traj))
                    t_vec = np.arange(1, check_n + 1, dtype=np.float32) * self.mppi_dt
                    nom_v = max(self.min_linear_speed, self.cruise_linear_speed * 0.7)
                    ego_x = self.current_x + nom_v * math.cos(self.current_yaw) * t_vec
                    ego_y = self.current_y + nom_v * math.sin(self.current_yaw) * t_vec
                    min_cpa = float(np.min(np.hypot(pred_traj[:check_n, 0] - ego_x, pred_traj[:check_n, 1] - ego_y)))
                    if min_cpa < 0.65:
                        dyn_slowdown = min(dyn_slowdown, max(0.35, min_cpa / 0.65))
                else:
                    angle_to_obs = math.atan2(float(dob['pos'][1]) - self.current_y, float(dob['pos'][0]) - self.current_x)
                    angle_diff = abs(math.atan2(math.sin(angle_to_obs - self.current_yaw), math.cos(angle_to_obs - self.current_yaw)))
                    if angle_diff < math.radians(55):
                        dyn_slowdown = min(dyn_slowdown, max(0.35, d_obs / 1.5))

        # Open-space boost: smoothly scale cruise toward v_cap_active in wide, straight, clear aisles
        v_cap_active = float(self.v_max)
        v_cruise_active = float(min(v_cap_active, self.cruise_linear_speed))
        min_lat_clear = min(left_clear, right_clear)
        alpha_front = float(np.clip(
            (d_front - 0.5 * self.open_front_clear_m) / max(1e-3, 0.5 * self.open_front_clear_m),
            0.0, 1.0,
        ))
        alpha_lat = float(np.clip(
            (min_lat_clear - 0.5 * self.open_lat_clear_m) / max(1e-3, 0.5 * self.open_lat_clear_m),
            0.0, 1.0,
        ))
        alpha_curv = float(np.clip(
            1.0 - max(0.0, kappa_preview - 0.30) / max(1e-3, self.open_curv_max - 0.30),
            0.0, 1.0,
        ))
        if is_evading or obstacle_blocking_path or derated_now or dist_to_final < 0.60:
            alpha_open = 0.0
        else:
            alpha_open = float(np.clip(alpha_front * alpha_lat * alpha_curv, 0.0, 1.0))

        v_open = v_cruise_active + alpha_open * max(0.0, v_cap_active - v_cruise_active)

        front_slow_start = max(self.critical_proximity + 0.35, 0.85 if self.use_sim_time else 0.55)
        if d_front < front_slow_start:
            s_front = float(np.clip(
                0.30 + 0.70 * (d_front - self.critical_proximity) / max(1e-3, front_slow_start - self.critical_proximity),
                0.30, 1.0,
            ))
        else:
            s_front = 1.0
        s_dyn = dyn_slowdown

        # Heading-Velocity Coupling with Hysteresis Pivot Alignment:
        # Pivot in place only for sharp/tight turns while taking moderate bends smoothly.
        abs_h_err = abs(heading_error)
        close_corner_or_obs = (d_front < 0.26) or obstacle_blocking_path
        tight_pivot = (dist_to_final < 0.40) or close_corner_or_obs
        pivot_enter = math.radians(self.pivot_enter_tight_deg if tight_pivot else self.pivot_enter_open_deg)
        pivot_exit = math.radians(self.pivot_exit_tight_deg if tight_pivot else self.pivot_exit_open_deg)
        if self._is_pivoting:
            if abs_h_err <= pivot_exit:
                self._is_pivoting = False
        elif abs_h_err > pivot_enter:
            self._is_pivoting = True

        if self._is_pivoting:
            corner_scale = 0.0
            f_turn = 0.0
            v_probe = 0.0
            v_env = 0.0
        else:
            turn_denom = max(math.radians(20.0), pivot_enter)
            frac = min(1.0, abs_h_err / turn_denom)
            f_turn = 0.35 + 0.65 * 0.5 * (1.0 + math.cos(math.pi * frac))
            corner_scale = f_turn
            v_kappa = min(
                math.sqrt(max(1e-4, self.lat_accel_max) / max(kappa_preview, 1e-3)),
                0.85 * self.w_max / max(kappa_preview, 1e-3),
            )
            v_probe = float(np.clip(min(v_open * f_turn * s_front * s_goal * s_dyn, v_kappa), 0.0, self.v_max))
            if (
                not is_yielding_hold
                and dist_to_final >= 0.12
                and v_open > 1e-6
                and self.v_max > 0.0
            ):
                v_probe = max(v_probe, min(self.min_linear_speed, self.v_max))
            v_env = 0.0 if is_yielding_hold else v_probe

        self._last_open_space_alpha = alpha_open
        self._last_v_env = v_env

        if tuned_snapshot is not None and (now - self._last_tuner_pub_time) >= 0.5:
            self._last_tuner_pub_time = now
            tuner_msg = String()
            tuner_msg.data = json.dumps({
                "active": bool(tuned_snapshot.get("active", True)),
                "model_type": self.mppi_tuner.model_type,
                "drift_derated": bool(derated_now),
                "is_evading": bool(is_evading),
                "cruise_linear_speed": round(float(self.cruise_linear_speed), 4),
                "lookahead_dist": round(float(self.lookahead_dist), 4),
                "w_cross_track": round(float(self.w_cross_track), 4),
                "w_heading": round(float(self.w_heading), 4),
                "static_rep_dist": round(float(self.static_repulsive_dist), 4),
                "static_w_rep": round(float(self.static_w_repulsive), 4),
                "scales": [round(float(s), 4) for s in tuned_snapshot.get("scales", [])],
                "infer_ms": round(float(tuned_snapshot.get("infer_ms", 0.0)), 4),
                "speed_cap_ratio": round(float(self.speed_cap_ratio), 4),
                "v_cap_active": round(float(v_cap_active), 4),
                "v_env": round(float(v_env), 4),
                "open_space_alpha": round(float(alpha_open), 4),
                "preview_curvature": round(float(kappa_preview), 4),
                "eff_lookahead_dist": round(float(L_eff), 4),
            })
            self.mppi_tuner_pub.publish(tuner_msg)

        v_mean = v_env

        if is_yielding_hold:
            # Evaluate deterministic zero-noise forward probe trajectory while holding in YIELDING so random
            # MPPI sampling noise cannot accidentally clear all_colliding, and hysteresis checks forward clearance.
            v_seq = np.full((self.num_samples, self.horizon), v_probe)
        elif self._is_pivoting:
            v_seq = np.zeros((self.num_samples, self.horizon))
        else:
            v_seq = np.random.normal(v_mean, self.noise_v, (self.num_samples, self.horizon))
            v_seq[0, :] = v_mean

        # Swerve side commitment: guides MPPI sampling prior using predicted CPA position
        if is_yielding_hold:
            self._swerve_bias = 0.0
            self._swerve_lock_ticks = 0
        elif len(close_dyn) > 0 and is_evading:
            # If already deviating (> 45 deg) from target heading, cancel swerve bias to prioritize path realignment
            if abs_h_err > math.radians(45):
                self._swerve_bias = 0.0
                self._swerve_lock_ticks = 0
            elif self._swerve_lock_ticks <= 0:
                nearest = min(close_dyn, key=lambda d: math.hypot(
                    float(d['pos'][0]) - self.current_x, float(d['pos'][1]) - self.current_y))
                dx_t = target_x - self.current_x
                dy_t = target_y - self.current_y

                # Evaluate predicted Closest Point of Approach (CPA) along GRU rollout so we pass BEHIND crossing pedestrians
                obs_ref_x = float(nearest['pos'][0])
                obs_ref_y = float(nearest['pos'][1])
                pred_traj = nearest.get('pred_traj')
                if pred_traj is not None and len(pred_traj) > 0:
                    check_n = min(10, len(pred_traj))
                    t_vec = (np.arange(1, check_n + 1, dtype=np.float32) * self.mppi_dt)
                    ego_x = self.current_x + v_mean * math.cos(self.current_yaw) * t_vec
                    ego_y = self.current_y + v_mean * math.sin(self.current_yaw) * t_vec
                    cpa_dists = np.hypot(pred_traj[:check_n, 0] - ego_x, pred_traj[:check_n, 1] - ego_y)
                    cpa_idx = int(np.argmin(cpa_dists))
                    obs_ref_x = float(pred_traj[cpa_idx, 0])
                    obs_ref_y = float(pred_traj[cpa_idx, 1])

                dx_o = obs_ref_x - self.current_x
                dy_o = obs_ref_y - self.current_y
                cross = dx_t * dy_o - dy_t * dx_o  # >0 = predicted obstacle on left -> swerve right
                obs_dist = math.hypot(float(nearest['pos'][0]) - self.current_x, float(nearest['pos'][1]) - self.current_y)
                proposed_bias_sign = -1.0 if cross > 0 else 1.0

                # Respect physical wall/furniture clearance so robot never swerves into a wall or parked trolley
                left_clear, right_clear = self._compute_lateral_corridor_clearances(target_heading)
                min_side_clear = self.robot_radius + 0.14
                if proposed_bias_sign < 0 and right_clear < min_side_clear and left_clear > right_clear + 0.12:
                    proposed_bias_sign = 1.0
                elif proposed_bias_sign > 0 and left_clear < min_side_clear and right_clear > left_clear + 0.12:
                    proposed_bias_sign = -1.0
                side_str = "RIGHT" if proposed_bias_sign < 0 else "LEFT"

                raw_bias = self.swerve_bias_strength * (self.evasion_range / max(0.25, obs_dist))
                max_bias = 0.65 if self.use_sim_time else 0.35
                bias_mag = min(max_bias, max(0.18, raw_bias))
                self._swerve_bias = proposed_bias_sign * bias_mag
                self._swerve_lock_ticks = self.swerve_lock_duration
                self.get_logger().info(
                    f"[BRAIN: SWERVE] Committed predictive evasion swerve {side_str} for {self.swerve_lock_duration} ticks | "
                    f"bias={self._swerve_bias:+.2f} rad/s (dist={obs_dist:.2f}m, L={left_clear:.2f}m, R={right_clear:.2f}m)"
                )
            else:
                self._swerve_lock_ticks -= 1
        else:
            if self._swerve_lock_ticks > 0:
                self._swerve_lock_ticks -= 1
            else:
                self._swerve_bias = 0.0

        # MPPI Angular Sampling Prior: blend proportional heading guidance with evasion bias
        kp_heading = self.kp_heading
        w_guidance = kp_heading * heading_error

        # In-place pivot torque boost: smooth, gentle angular velocity that preserves LiDAR scan fidelity and AMCL stability
        if corner_scale == 0.0 and abs(heading_error) > math.radians(5):
            min_pivot_w = 0.24  # Gentle torque boost that preserves LiDAR scan fidelity and AMCL stability
            if abs(w_guidance) < min_pivot_w:
                w_guidance = math.copysign(min_pivot_w, heading_error)

        w_mean = float(np.clip(w_guidance + self._swerve_bias, -self.w_max, self.w_max))
        if is_yielding_hold:
            w_seq = np.full((self.num_samples, self.horizon), w_mean)
        else:
            eff_noise_w = self.noise_w * (1.35 if is_evading else 1.0)
            w_eps = np.random.normal(0.0, eff_noise_w, (self.num_samples, self.horizon))
            w_noise = np.empty_like(w_eps)
            w_noise[:, 0] = w_eps[:, 0]
            rho_w = 0.78
            rho_scale = math.sqrt(1.0 - rho_w * rho_w)
            for t in range(1, self.horizon):
                w_noise[:, t] = rho_w * w_noise[:, t - 1] + rho_scale * w_eps[:, t]
            w_seq = w_mean + w_noise
            w_seq[0, :] = w_mean
        v_seq = np.clip(v_seq, 0.0, self.v_max)
        w_seq = np.clip(w_seq, -self.w_max, self.w_max)

        # 2. Rollout AGV Trajectories (using fixed 0.1s mppi_dt, float32 for Pi 5 speed)
        v_seq32 = np.asarray(v_seq, dtype=np.float32)
        w_seq32 = np.asarray(w_seq, dtype=np.float32)
        mppi_dt32 = np.float32(self.mppi_dt)
        x_rollout = np.full((self.num_samples, self.horizon), self.current_x, dtype=np.float32)
        y_rollout = np.full((self.num_samples, self.horizon), self.current_y, dtype=np.float32)
        yaw_rollout = np.full((self.num_samples, self.horizon), self.current_yaw, dtype=np.float32)

        for t in range(1, self.horizon):
            prev_yaw = yaw_rollout[:, t - 1]
            prev_v = v_seq32[:, t - 1]
            yaw_rollout[:, t] = prev_yaw + w_seq32[:, t - 1] * mppi_dt32
            x_rollout[:, t] = x_rollout[:, t - 1] + prev_v * np.cos(prev_yaw) * mppi_dt32
            y_rollout[:, t] = y_rollout[:, t - 1] + prev_v * np.sin(prev_yaw) * mppi_dt32

        # 3. Evaluate Costs
        costs = np.zeros(self.num_samples, dtype=np.float64)

        # Velocity tracking cost J_vel against target envelope v_env (with asymmetric overshoot penalty)
        if self.horizon > 1:
            v_err = v_seq[:, :-1] - v_env
        else:
            v_err = v_seq - v_env
        v_over = np.maximum(0.0, v_err)
        costs += self.w_vel * np.mean(v_err * v_err, axis=1) + self.w_vel_overshoot * np.mean(v_over * v_over, axis=1)

        # Terminal distance cost
        terminal_dists = np.sqrt((x_rollout[:, -1] - np.float32(target_x))**2 + (y_rollout[:, -1] - np.float32(target_y))**2)
        costs += self.w_dist * terminal_dists

        # Horizon-wide heading cost (evaluate alignment to target_heading)
        h_err_all = np.arctan2(
            np.sin(np.float32(target_heading) - yaw_rollout),
            np.cos(np.float32(target_heading) - yaw_rollout),
        )
        costs += (self.w_heading / self.horizon) * np.sum(np.abs(h_err_all), axis=1)

        # Cross-track error cost (float32 squared distances; sqrt only after min)
        local_path_full = self.path_plan[self.current_target_index : target_idx + 2]
        local_path = np.array([(p[0], p[1]) for p in local_path_full], dtype=np.float32)
        if len(local_path) > 0:
            dx_ct = x_rollout[:, :, None] - local_path[None, None, :, 0]
            dy_ct = y_rollout[:, :, None] - local_path[None, None, :, 1]
            min_dists = np.sqrt(np.min(dx_ct * dx_ct + dy_ct * dy_ct, axis=-1))
            costs += self.w_cross_track * np.mean(min_dists, axis=-1)

        # Collision & Uncertainty-Aware Repulsion from Dynamic Moving Obstacles (Kalman-NN 1-2s Rollout)
        if len(self.dynamic_obstacles) > 0:
            rollout_xy = np.stack([x_rollout, y_rollout], axis=-1)  # (K, T, 2) float32
            t_vec = (np.arange(1, self.horizon + 1, dtype=np.float32) * mppi_dt32)[:, None]
            for dyn_obs in self.dynamic_obstacles:
                obs_pos = np.asarray(dyn_obs['pos'], dtype=np.float32)
                obs_vel = np.asarray(dyn_obs['vel'], dtype=np.float32)
                r_obs = float(dyn_obs.get('radius', 0.28))
                pred_traj = dyn_obs.get('pred_traj')
                pred_std = dyn_obs.get('pred_std')

                if pred_traj is not None and len(pred_traj) >= self.horizon:
                    traj_t = np.asarray(pred_traj[:self.horizon], dtype=np.float32)
                    std_t = np.asarray(pred_std[:self.horizon], dtype=np.float32) if (pred_std is not None and len(pred_std) >= self.horizon) else np.full((self.horizon, 2), 0.10, dtype=np.float32)
                else:
                    traj_t = obs_pos[None, :] + obs_vel[None, :] * t_vec
                    std_t = np.full((self.horizon, 2), 0.08, dtype=np.float32) + 0.12 * t_vec

                diff = rollout_xy - traj_t[None, :, :]  # (K, T, 2) float32
                d2_dyn = diff[:, :, 0] ** 2 + diff[:, :, 1] ** 2

                # Effective collision clearance accounts for robot radius + physical obstacle radius + bounded uncertainty pad
                # Add +0.05m hysteresis margin while holding YIELDING to prevent chatter exit.
                yield_dyn_hyst = 0.05 if is_yielding_hold else 0.0
                sigma_mag = np.hypot(std_t[:, 0], std_t[:, 1])
                sigma_pad = np.minimum(0.16, 0.40 * sigma_mag)
                eff_coll_r = (self.robot_radius + 0.04 + r_obs + sigma_pad + yield_dyn_hyst).astype(np.float32)[None, :]
                col_any = np.any(d2_dyn < (eff_coll_r * eff_coll_r), axis=1)
                costs[col_any] += self.w_collision

                # Smooth uncertainty-expanded social repulsion + anisotropic Gaussian risk
                eff_bubble = np.maximum(
                    np.float32(self.dynamic_repulsive_dist),
                    eff_coll_r + np.float32(self.person_social_margin + 0.20) + np.mean(std_t, axis=-1)[None, :],
                )
                rep_mask = d2_dyn < (eff_bubble * eff_bubble)
                if np.any(rep_mask):
                    dists_dyn = np.sqrt(d2_dyn)
                    pen = np.where(rep_mask, eff_bubble - dists_dyn, np.float32(0.0))
                    costs += self.dynamic_w_repulsive * np.sum(pen + np.float32(0.75) * pen * pen, axis=1)

                # Mild probabilistic Mahalanobis risk over predicted covariance envelope
                sx2 = (std_t[:, 0] + r_obs + self.robot_radius) ** 2 + np.float32(1e-4)
                sy2 = (std_t[:, 1] + r_obs + self.robot_radius) ** 2 + np.float32(1e-4)
                maha2 = (diff[:, :, 0] ** 2) / sx2[None, :] + (diff[:, :, 1] ** 2) / sy2[None, :]
                costs += 18.0 * np.sum(np.exp(-0.5 * np.minimum(maha2, 20.0)), axis=1)

        # Collision & Repulsion from Static Obstacles (Walls, Shelves) using float32 squared distances
        if len(self.obstacles) > 0:
            obs_arr = np.asarray(self.obstacles, dtype=np.float32)
            # Spatial pre-filter: keep only obstacles within 3.5m radius of the robot
            obs_dists_sq = (obs_arr[:, 0] - np.float32(self.current_x))**2 + (obs_arr[:, 1] - np.float32(self.current_y))**2
            near_mask = obs_dists_sq < 12.25  # 3.5^2
            near_obs = obs_arr[near_mask]

            # Exclude points belonging to active moving PERSON obstacles at t >= 2 so they aren't frozen as walls
            static_only_obs = near_obs
            keep_static = np.ones(len(near_obs), dtype=bool)
            if len(near_obs) > 0 and len(self.dynamic_obstacles) > 0:
                for dob in self.dynamic_obstacles:
                    dp = np.asarray(dob['pos'], dtype=np.float32)
                    dr = float(dob.get('radius', 0.30)) + 0.14
                    keep_static &= (((near_obs[:, 0] - dp[0]) ** 2 + (near_obs[:, 1] - dp[1]) ** 2) > (dr * dr))
                static_only_obs = near_obs[keep_static]

            if len(near_obs) > 0:
                # Classify unmapped points (standing legs, unmapped clutter) for larger physical buffer
                if self.static_wall_mask is not None or self._static_wall_edt is not None:
                    unmapped_imm = self._unmapped_mask(near_obs, margin_m=0.17)
                else:
                    unmapped_imm = np.ones(len(near_obs), dtype=bool)
                unmapped_pad = 0.060 if is_yielding_hold else 0.025
                unmapped_coll_r = self.collision_radius + unmapped_pad
                col_r_imm = np.where(unmapped_imm, unmapped_coll_r, self.collision_radius).astype(np.float32)
                col_r_imm2 = col_r_imm * col_r_imm
                unmapped_fut = unmapped_imm[keep_static] if len(static_only_obs) > 0 else None
                col_r_fut2 = col_r_imm2[keep_static] if len(static_only_obs) > 0 else None

                obs_imm_x = near_obs[:, 0][None, :]
                obs_imm_y = near_obs[:, 1][None, :]
                obs_fut_x = static_only_obs[:, 0][None, :] if len(static_only_obs) > 0 else None
                obs_fut_y = static_only_obs[:, 1][None, :] if len(static_only_obs) > 0 else None
                rep_d2 = np.float32(self.static_repulsive_dist * self.static_repulsive_dist)
                unmapped_rep_d = np.float32(max(self.static_repulsive_dist, self.collision_radius + 0.185))
                unmapped_rep_d2 = np.float32(unmapped_rep_d * unmapped_rep_d)
                has_unmapped_imm = bool(np.any(unmapped_imm))
                has_unmapped_fut = bool(unmapped_fut is not None and np.any(unmapped_fut))
                for t in range(1, self.horizon):
                    ox_t = obs_imm_x if t < 2 else obs_fut_x
                    oy_t = obs_imm_y if t < 2 else obs_fut_y
                    if ox_t is None:
                        continue
                    dx_s = x_rollout[:, t][:, None] - ox_t
                    dy_s = y_rollout[:, t][:, None] - oy_t
                    d2_s = dx_s * dx_s + dy_s * dy_s
                    min_d2 = np.min(d2_s, axis=1)

                    # Hard collision (expanded buffer on unmapped points even outside YIELDING)
                    col_r2_t = col_r_imm2 if t < 2 else col_r_fut2
                    col_mask = np.any(d2_s < col_r2_t[None, :], axis=1)
                    costs[col_mask] += self.w_collision

                    # Graduated repulsion field on mapped static points
                    rep_mask = min_d2 < rep_d2
                    if np.any(rep_mask):
                        costs[rep_mask] += self.static_w_repulsive * ((self.static_repulsive_dist - np.sqrt(min_d2[rep_mask])) ** 2)

                    # Stronger 0.33m linear+quadratic cushion around unmapped obstacles (legs/clutter) for early swerving
                    u_mask_t = unmapped_imm if t < 2 else unmapped_fut
                    if (has_unmapped_imm if t < 2 else has_unmapped_fut):
                        min_u_d2 = np.min(d2_s[:, u_mask_t], axis=1)
                        u_rep_mask = min_u_d2 < unmapped_rep_d2
                        if np.any(u_rep_mask):
                            pen_u = np.maximum(np.float32(0.0), unmapped_rep_d - np.sqrt(min_u_d2[u_rep_mask]))
                            costs[u_rep_mask] += 220.0 * pen_u + 300.0 * (pen_u * pen_u)

        # --- Traffic & Yielding Decision ---
        best_cost = np.min(costs)
        non_col_idx = np.where(costs < self.w_collision)[0]
        if len(non_col_idx) == 0:
            all_colliding = True
        elif (
            not is_yielding_hold
            and obstacle_blocking_path
            and v_mean > 0.0
            and costs[0] >= self.w_collision
            and len(non_col_idx) <= max(4, int(0.08 * self.num_samples))
            and not (dist_to_final < 0.25 and best_cost < 100.0)
        ):
            mean_v_nc = np.mean(v_seq[non_col_idx, :-1], axis=1)
            dx_nc = x_rollout[non_col_idx, :] - self.current_x
            dy_nc = y_rollout[non_col_idx, :] - self.current_y
            lat_nc = np.max(
                np.abs(-dx_nc * math.sin(self.current_yaw) + dy_nc * math.cos(self.current_yaw)),
                axis=1,
            )
            # Require >=3 collision-free samples or genuine >=10cm lateral swerve before suppressing YIELDING
            v_lat_min = max(self.min_linear_speed, 0.45 * v_mean)
            has_valid_evasion = (
                (len(non_col_idx) >= 3 and bool(np.any(mean_v_nc >= 0.85 * v_mean)))
                or (len(non_col_idx) >= 3 and bool(np.any(mean_v_nc >= 0.50 * v_mean)))
                or (len(non_col_idx) >= 2 and bool(np.any((mean_v_nc >= v_lat_min) & (lat_nc >= 0.10))))
            )
            all_colliding = not has_valid_evasion
        else:
            all_colliding = False

        # Determine dynamic vs stationary yield timeout
        is_dynamic_block = False
        if corridor_obs is not None:
            is_dynamic_block = corridor_obs['is_dynamic']
        elif len(close_dyn) > 0:
            is_dynamic_block = True

        current_yield_timeout = self.yield_timeout_dynamic if is_dynamic_block else self.yield_timeout_static

        detour_underway = (
            self.active_detour is not None
            and self.current_target_index < self.active_detour['rejoin_idx']
        )
        detour_tight_or_blocked = (
            d_front < (self.critical_proximity + 0.08)
            or (
                obstacle_blocking_path
                and (
                    _blocking_diag is None
                    or _blocking_diag[2] < 0.16
                    or _blocking_diag[3] < 0.70
                )
            )
        )
        if all_colliding and (obstacle_blocking_path or (detour_underway and d_front < (self.critical_proximity + 0.08))):
            # If an active detour is underway and clear, allow MPPI to continue tracking along the detour arc;
            # otherwise enter YIELDING when d_front is critically tight or an obstacle blocks the detour arc.
            if detour_underway and not detour_tight_or_blocked:
                pass
            elif self.state == "NAVIGATING":
                self.active_detour = None
                self.state = "YIELDING"
                self._publish_agv_state("YIELDING")
                # Preserve existing yield_start_time on momentary exit/re-entry before sustained progress
                if self.yield_start_time is None:
                    self.yield_start_time = now
                self._yield_clear_ticks = 0
                self._yield_resume_time = None
                self._yield_resume_pos = None
                self._swerve_bias = 0.0
                self._swerve_lock_ticks = 0
                self._record_online_edge_congestion()
                ox, oy, dp, dr = _blocking_diag if _blocking_diag else (0.0, 0.0, 0.0, 0.0)
                obs_type_str = "Dynamic obstacle" if is_dynamic_block else "Stationary unmapped obstacle"
                self.get_logger().warn(
                    f"[BRAIN: STATE_MACHINE] Commanded YIELD (v=0.0). "
                    f"Cause: {obs_type_str} at map({ox:.3f}, {oy:.3f}), "
                    f"dist_to_path={dp:.3f}m, dist_to_robot={dr:.3f}m, MPPI_best_cost={best_cost:.1f}. "
                    f"Holding position up to {current_yield_timeout:.1f}s before re-routing..."
                )
                self._last_block_log_time = now
                self._stop_robot()
                return
            elif self.state == "YIELDING":
                self._yield_clear_ticks = 0
                if self.yield_start_time is None:
                    self.yield_start_time = now
                elapsed = now - self.yield_start_time
                if elapsed >= current_yield_timeout:
                    obs_type_str = "dynamic" if is_dynamic_block else "stationary unmapped"
                    self.get_logger().warn(
                        f"[BRAIN: STATE_MACHINE] Yield timeout ({elapsed:.1f}s >= {current_yield_timeout:.1f}s) exceeded for {obs_type_str} blockage! "
                        f"Delegating to Dijkstra Brain for dynamic re-route."
                    )
                    self.trigger_reroute()
                    return
                else:
                    # Rate-limited diagnostic while waiting
                    if (now - self._last_block_log_time) > 1.0:
                        ox, oy, dp, dr = _blocking_diag if _blocking_diag else (0.0, 0.0, 0.0, 0.0)
                        self.get_logger().warn(
                            f"[BRAIN: STATE_MACHINE] Holding YIELD ({elapsed:.1f}s/{current_yield_timeout:.1f}s): "
                            f"Obstacle at map({ox:.3f}, {oy:.3f}), dist_path={dp:.3f}m, dist_robot={dr:.3f}m."
                        )
                        self._last_block_log_time = now
                    self._stop_robot()
                    return

        # Never fall through into MPPI motion while YIELDING; require consecutive clear dwell ticks with hysteresis
        elif self.state == "YIELDING":
            if (not all_colliding) and (not obstacle_blocking_path):
                self._yield_clear_ticks += 1
                if self._yield_clear_ticks < self._yield_dwell_ticks:
                    self._stop_robot()
                    return
                self.get_logger().info(
                    f"[BRAIN: STATE_MACHINE] Corridor cleared ({self._yield_clear_ticks} consecutive ticks)! "
                    f"Resuming NAVIGATING mode at ({self.current_x:.2f}, {self.current_y:.2f})."
                )
                self.state = "NAVIGATING"
                self._publish_agv_state("NAVIGATING")
                self._yield_clear_ticks = 0
                self._yield_resume_time = now
                self._yield_resume_pos = (self.current_x, self.current_y)
            else:
                self._yield_clear_ticks = 0
                if self.yield_start_time is None:
                    self.yield_start_time = now
                elapsed = now - self.yield_start_time
                if elapsed >= current_yield_timeout:
                    self.get_logger().warn(
                        f"[BRAIN: STATE_MACHINE] Yield timeout ({elapsed:.1f}s >= {current_yield_timeout:.1f}s) exceeded while held! "
                        f"Delegating to Dijkstra Brain for dynamic re-route."
                    )
                    self.trigger_reroute()
                    return
                if (now - self._last_block_log_time) > 1.0:
                    self.get_logger().warn(
                        f"[BRAIN: STATE_MACHINE] Holding YIELD ({elapsed:.1f}s/{current_yield_timeout:.1f}s): "
                        f"MPPI_best_cost={best_cost:.1f}, blocking={obstacle_blocking_path}."
                    )
                    self._last_block_log_time = now
                self._stop_robot()
                return

        # Only reset yield timer / reroute / recovery counters after sustained NAVIGATING progress
        if self.state == "NAVIGATING" and (
            self.yield_start_time is not None
            or self._yield_reroute_attempts > 0
            or self._yield_recovery_cycles > 0
        ):
            if self._yield_resume_time is None:
                self._yield_resume_time = now
                self._yield_resume_pos = (self.current_x, self.current_y)
            else:
                moved_since_resume = (
                    math.hypot(self.current_x - self._yield_resume_pos[0], self.current_y - self._yield_resume_pos[1])
                    if self._yield_resume_pos is not None
                    else 0.0
                )
                if moved_since_resume > 0.10 or (now - self._yield_resume_time) >= 1.5:
                    self.yield_start_time = None
                    self._yield_reroute_attempts = 0
                    self._yield_recovery_cycles = 0
                    self._yield_resume_time = None
                    self._yield_resume_pos = None

        # 4. Softmax Weighting and Command Execution
        beta = np.min(costs)
        weights = np.exp(-1.0 / self.lambda_weight * (costs - beta))
        weights = weights / np.sum(weights)

        optimal_v = float(np.sum(weights * v_seq[:, 0]))
        optimal_w = float(np.sum(weights * w_seq[:, 0]))

        # Bypass clipped-Gaussian attenuation during pure in-place pivots so robot turns at full calibrated rate
        if self._is_pivoting and corner_scale == 0.0 and not is_yielding_hold and not is_evading:
            optimal_v = 0.0
            optimal_w = w_mean

        # Deterministic obstacle-gated P final docking (check unmapped obstacles so mapped walls don't block docking)
        if len(self.obstacles) > 0:
            dock_pts = self.obstacles[self._unmapped_mask(self.obstacles)] if (
                self.static_wall_mask is not None or self._static_wall_edt is not None
            ) else self.obstacles
            min_obs_dock = (
                float(np.min(np.linalg.norm(dock_pts - np.array([self.current_x, self.current_y]), axis=-1)))
                if len(dock_pts) > 0 else 99.0
            )
        else:
            min_obs_dock = 99.0
        if (
            self.state == "NAVIGATING"
            and dist_to_final < 0.22
            and dist_to_final >= self.goal_arrival_tolerance
            and self.active_detour is None
            and not is_evading
            and not obstacle_blocking_path
            and not all_colliding
            and len(self.dynamic_obstacles) == 0
            and d_front > (dist_to_final + 0.12)
            and min_obs_dock > (self.collision_radius + 0.12)
        ):
            dock_heading = math.atan2(final_y - self.current_y, final_x - self.current_x)
            dock_err = math.atan2(
                math.sin(dock_heading - self.current_yaw),
                math.cos(dock_heading - self.current_yaw),
            )
            abs_dock_err = abs(dock_err)
            if self._is_pivoting:
                optimal_v = 0.0
                w_dock = self.kp_heading * dock_err
                if abs_dock_err > math.radians(5) and abs(w_dock) < 0.24:
                    w_dock = math.copysign(0.24, dock_err)
                optimal_w = float(np.clip(w_dock, -self.w_max, self.w_max))
            else:
                dock_v = min(self.v_max, self.cruise_linear_speed * 0.65, 0.8 * dist_to_final)
                optimal_v = float(np.clip(dock_v * (max(0.0, math.cos(dock_err)) ** 1.5), 0.0, self.v_max))
                optimal_w = float(np.clip(self.kp_heading * dock_err, -self.w_max * 0.70, self.w_max * 0.70))

        # Periodic High-Level Telemetry Logger (every 1.5s)
        if (now - self._last_pose_log_time) > 1.5:
            self._last_pose_log_time = now
            min_obs_d = float(np.min(np.linalg.norm(self.obstacles - np.array([self.current_x, self.current_y]), axis=-1))) if len(self.obstacles) > 0 else 99.0
            num_dyn = len(self.dynamic_obstacles)
            self.get_logger().info(
                f"[TELEMETRY] Pose=({self.current_x:.2f}, {self.current_y:.2f}, {math.degrees(self.current_yaw):.1f}°) | "
                f"Node={snapped_node} | GoalDist={dist_to_final:.2f}m | "
                f"Cmd=(v={optimal_v:.2f}m/s, w={optimal_w:.2f}rad/s) | MinObs={min_obs_d:.2f}m | DynObs={num_dyn} | State={self.state}"
            )

        # Turn Area & Sharp Steering Telemetry Logger
        abs_h_err_deg = math.degrees(abs(heading_error))
        if (abs_h_err_deg > 15.0 or abs(optimal_w) > 0.3) and (now - self._last_turn_log_time) > 0.8:
            self._last_turn_log_time = now
            min_obs_d = float(np.min(np.linalg.norm(self.obstacles - np.array([self.current_x, self.current_y]), axis=-1))) if len(self.obstacles) > 0 else 99.0
            self.get_logger().info(
                f"[TURN TELEMETRY] Node={snapped_node} | Pose=({self.current_x:.2f}, {self.current_y:.2f}, {math.degrees(self.current_yaw):.1f}°) | "
                f"Wpt={target_idx}/{len(self.path_plan)} ({target_x:.2f}, {target_y:.2f}) | "
                f"HeadingErr={abs_h_err_deg:.1f}° | Cmd=(v={optimal_v:.2f}, w={optimal_w:.2f}) | MinObs={min_obs_d:.2f}m"
            )

        # Stuck detector: count ticks where robot is not translating (halted or spinning in place without progress)
        # Excluded during intentional YIELDING (where robot is waiting for traffic to pass up to 4.5s)
        if self._recovery_phase is None and self.state != "YIELDING":
            if self._last_stuck_check_pos is not None:
                moved = math.hypot(
                    self.current_x - self._last_stuck_check_pos[0],
                    self.current_y - self._last_stuck_check_pos[1]
                )
                is_spinning = abs(optimal_w) > 0.20
                halted_thresh = max(0.025, self.min_linear_speed * 0.65)
                is_halted = optimal_v < halted_thresh

                # Kinematic-Aware Turn Progress Guard:
                # Differentiate intentional in-place turn toward target from physical stall
                is_turning_in_place = is_spinning and (is_halted or optimal_v < 0.055)
                heading_err_abs = abs(heading_error)
                heading_progress = False
                if self._prev_heading_err is not None:
                    # Heading error is actively reducing (~0.08 rad/s)
                    heading_progress = (heading_err_abs < self._prev_heading_err - 0.08 * self.dt)
                self._prev_heading_err = heading_err_abs

                if is_turning_in_place and heading_progress:
                    # Healthy in-place pivot toward waypoint: reset stuck counter!
                    self._stuck_counter = 0
                elif dist_to_final < max(0.16, self.goal_arrival_tolerance * 2.0) and optimal_v >= halted_thresh:
                    self._stuck_counter = 0
                    self._last_stuck_check_pos = (self.current_x, self.current_y)
                elif moved < 0.03:
                    self._stuck_counter += 1
                else:
                    self._stuck_counter = 0
                    self._last_stuck_check_pos = (self.current_x, self.current_y)
            else:
                self._last_stuck_check_pos = (self.current_x, self.current_y)
                self._prev_heading_err = abs(heading_error)

            if self._stuck_counter >= self._stuck_threshold_ticks:
                self.get_logger().warn(
                    f"[BRAIN: STUCK_DETECTOR] Stuck for {self._stuck_counter} ticks ({self._stuck_counter*self.dt:.1f}s) at "
                    f"({self.current_x:.2f}, {self.current_y:.2f}). Triggering recovery."
                )
                self._stuck_counter = 0
                self._last_stuck_check_pos = None
                self._prev_heading_err = None
                self._swerve_bias = 0.0
                self._swerve_lock_ticks = 0
                self._execute_recovery()
                return

        # 1. EMA Low-Pass Filter on raw MPPI Monte Carlo outputs to eliminate tick-to-tick flutter
        # Bypass EMA lag during stop/emergency braking when S-curve already shapes velocity.
        if self.enable_scurve and (
            abs(optimal_v) <= 0.005
            or (d_front < (self.critical_proximity + 0.08) and optimal_v < self.last_target_v)
        ):
            target_v = optimal_v
            target_w = optimal_w
        else:
            target_v = self.ema_alpha_v * optimal_v + (1.0 - self.ema_alpha_v) * self.last_target_v
            target_w = self.ema_alpha_w * optimal_w + (1.0 - self.ema_alpha_w) * self.last_target_w
        self.last_target_v = target_v
        self.last_target_w = target_w

        # 2. Jerk-limited S-curve (or fallback linear slew) filtering for smooth physical motion
        if self.enable_scurve:
            if (
                abs(self.last_cmd_v - self._scurve_synced_v) > 1e-9
                or abs(self.last_cmd_w - self._scurve_synced_w) > 1e-9
            ):
                self._scurve_filter.reset(self.last_cmd_v, self.last_cmd_w)
                self.last_pub_v = self.last_cmd_v
                self.last_pub_w = self.last_cmd_w
            self._update_scurve_limits()
            # Boost braking deceleration on close-proximity slowdowns so S-curve lag doesn't glide into obstacles
            if d_front < (self.critical_proximity + 0.08) and target_v < (self.last_cmd_v - 0.01):
                self._scurve_filter.update_limits(
                    v_limits=SCurveLimits(
                        v_min=self.v_min,
                        v_max=self.v_max,
                        accel_max=self.accel_lim_v,
                        decel_max=max(self.decel_lim_v, self.decel_lim_v * 2.0),
                        jerk_max=max(self.jerk_lim_v, self.jerk_lim_v * 2.0),
                    ),
                )
            slew_v, slew_w = self._scurve_filter.step(target_v, target_w, self.dt, bypass=False)
            slew_v = float(np.clip(slew_v, self.v_min, self.v_max))
            slew_w = float(np.clip(slew_w, -self.w_max, self.w_max))
        else:
            dv = target_v - self.last_cmd_v
            if dv > 0.0:
                max_dv = self.accel_lim_v * self.dt
                cmd_v = self.last_cmd_v + min(dv, max_dv)
            else:
                max_dv = self.decel_lim_v * self.dt
                cmd_v = self.last_cmd_v + max(dv, -max_dv)

            dw = target_w - self.last_cmd_w
            max_dw = self.accel_lim_w * self.dt
            cmd_w = self.last_cmd_w + float(np.clip(dw, -max_dw, max_dw))

            slew_v = float(np.clip(cmd_v, self.v_min, self.v_max))
            slew_w = float(np.clip(cmd_w, -self.w_max, self.w_max))

        # Store slew state
        self.last_cmd_v = slew_v
        self.last_cmd_w = slew_w
        self._scurve_synced_v = slew_v
        self._scurve_synced_w = slew_w

        # Motor Deadband & Breakaway Protection applied to published command:
        # maintain >= min_linear_speed while actively navigating (dist_to_final >= 0.12 and target_v > 0.012),
        # and allow smooth taper to 0.0 when stopping/docking or pivoting.
        pub_v = slew_v
        pub_w = slew_w
        min_move_v = min(self.v_max, self.min_linear_speed)
        if self._is_pivoting:
            pub_v = 0.0
            if abs(target_w) > 0.04 and (target_w * pub_w) < 0.0:
                # Decelerating through zero to reverse turn direction: pause briefly instead of pushing wrong way
                pub_w = 0.0
            elif abs(pub_w) > 0.04 and abs(pub_w) < 0.22:
                pub_w = math.copysign(0.22, pub_w)
            elif abs(pub_w) <= 0.04:
                pub_w = 0.0
        elif (
            target_v > 0.012
            and dist_to_final >= 0.12
            and self.last_pub_v >= 0.015
            and pub_v > 0.005
            and pub_v < min_move_v
        ):
            pub_v = min_move_v
            if self.enable_scurve:
                self._scurve_filter.v_state.pos_v = pub_v
                self._scurve_filter.v_state.acc = 0.0
            self.last_cmd_v = pub_v
            self._scurve_synced_v = pub_v
        elif abs(pub_v) <= 0.005:
            pub_v = 0.0

        # Clamp sub-0.005 m/s wheel targets cleanly to zero (URDF wheel_separation L = 0.240m)
        half_diff = 0.12 * pub_w
        if abs(pub_v - half_diff) < 0.005 and abs(pub_v + half_diff) < 0.005:
            pub_v = 0.0
            pub_w = 0.0
        elif pub_v == 0.0 and abs(half_diff) < 0.005:
            pub_w = 0.0

        self.last_pub_v = pub_v
        self.last_pub_w = pub_w

        twist = Twist()
        twist.linear.x = pub_v
        twist.angular.z = pub_w
        self.cmd_pub.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    node = RouteRunner()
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