#!/usr/bin/env python3
"""
AMR Differential Drive Hardware & Odometry Node for Raspberry Pi 5
===================================================================
Hardware Interfaces:
  - SBC: Raspberry Pi 5 (RP1 Southbridge via lgpio)
  - Driver: RMCS-2305 Dual DC Motor Driver
  - Encoders: 6-Wire Quadrature Hall-Effect Encoders (3.3V Logic)

Calibrated Constants:
  - Wheel Diameter (D)     : 0.070 m (70 mm)
  - Wheel Radius (r)       : 0.035 m (35 mm)
  - Wheel Separation (L)   : 0.240 m (240 mm)
  - Ticks Per Revolution   : 4246 ticks (Dec 7 calibrated 4713 / 1.11; 4x quadrature decoding)

Pinout (BCM Numbering):
  - Left Motor : PWM = GPIO 12 (Pin 32), DIR = GPIO 16 (Pin 36) [DIR: 0=Fwd, 1=Rev]
  - Right Motor: PWM = GPIO 13 (Pin 33), DIR = GPIO 26 (Pin 37) [DIR: 1=Fwd, 0=Rev]
  - Left Enc   : Ch A = GPIO 17 (Pin 11), Ch B = GPIO 27 (Pin 13) [Polarity: Inverted]
  - Right Enc  : Ch A = GPIO 22 (Pin 15), Ch B = GPIO 23 (Pin 16) [Polarity: Normal]
  - SLP1 & SLP2: Left unconnected / open (Hardware default awake)
  - GND        : Pin 39

Topics:
  - Subscribes: /cmd_vel (geometry_msgs/Twist)
  - Publishes : /odom (nav_msgs/Odometry)
  - Broadcasts: odom -> base_link TF (optional, default false when EKF is active)
"""

import json
import math
import os
import sys
import threading
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSHistoryPolicy, QoSReliabilityPolicy
try:
    from rclpy.executors import ExternalShutdownException
except ImportError:
    class ExternalShutdownException(Exception):
        pass
from geometry_msgs.msg import Twist, TransformStamped, Quaternion
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState, Imu
from std_msgs.msg import Bool, String
from tf2_ros import TransformBroadcaster

# GPIO Pinout
LEFT_PWM_PIN  = 12
LEFT_DIR_PIN  = 16
RIGHT_PWM_PIN = 13
RIGHT_DIR_PIN = 26

LEFT_ENC_A    = 17
LEFT_ENC_B    = 27
RIGHT_ENC_A   = 22
RIGHT_ENC_B   = 23

PWM_FREQ      = 1000

# Quadrature lookup table
QUAD_TABLE = [
     0,  1, -1,  0,
    -1,  0,  0,  1,
     1,  0,  0, -1,
     0, -1,  1,  0
]


def _clip(value: float, low: float, high: float) -> float:
    if value < low:
        return low
    if value > high:
        return high
    return value


def _step_scurve_axis(
    v: float,
    a: float,
    v_ref: float,
    dt: float,
    v_min: float,
    v_max: float,
    accel_max: float,
    decel_max: float,
    jerk_max: float,
    bypass: bool = False,
) -> tuple[float, float]:
    """Advance one velocity axis using the discrete 3rd-order phase-plane S-curve law."""
    if bypass or not math.isfinite(v_ref):
        return 0.0, 0.0

    v_min = float(v_min)
    v_max = float(v_max)
    if v_min > v_max:
        v_min, v_max = v_max, v_min

    if not math.isfinite(dt) or dt <= 0.0:
        return _clip(float(v), v_min, v_max), float(a)

    accel_max = max(0.0, float(accel_max))
    decel_max = max(0.0, float(decel_max))
    j_max = max(0.0, float(jerk_max))

    v = float(v)
    a = float(a)
    v_target = _clip(float(v_ref), v_min, v_max)
    e_v = v_target - v

    decelerating = (v > 0.0 and e_v < 0.0) or (v < 0.0 and e_v > 0.0)
    a_lim = decel_max if decelerating else accel_max

    snap_vel_tol = max(1e-4, 0.5 * j_max * dt * dt)
    snap_acc_tol = j_max * dt
    if abs(e_v) <= snap_vel_tol and abs(a) <= snap_acc_tol:
        return v_target, 0.0

    if e_v == 0.0:
        a_curve = 0.0
    else:
        j_dt = j_max * dt
        disc = j_dt * j_dt + 8.0 * j_max * abs(e_v)
        a_mag = min(a_lim, 0.5 * (-j_dt + math.sqrt(disc)))
        a_curve = math.copysign(a_mag, e_v)

    da_max = j_max * dt
    a_slewed = a + _clip(a_curve - a, -da_max, da_max)

    if v > 0.0:
        a_lo, a_hi = -decel_max, accel_max
    elif v < 0.0:
        a_lo, a_hi = -accel_max, decel_max
    else:
        a_lo, a_hi = -accel_max, accel_max

    a_next = _clip(a_slewed, a_lo, a_hi)
    v_next = _clip(v + a_next * dt, v_min, v_max)

    if abs(v_target) < 1e-4 and (v * v_next <= 0.0):
        return 0.0, 0.0

    return v_next, a_next


def _step_transparent_axis(cur: float, ref: float, max_up_step: float) -> float:
    """Track reference with a fast protective ramp-up and immediate pass-through on decel/stop."""
    if not math.isfinite(ref):
        return 0.0
    if max_up_step <= 0.0:
        return ref
    if cur * ref < 0.0:
        if abs(ref) > max_up_step:
            return math.copysign(max_up_step, ref)
        return ref
    if abs(ref) > abs(cur):
        step = ref - cur
        if abs(step) > max_up_step:
            return cur + math.copysign(max_up_step, step)
        return ref
    return ref


def euler_to_quaternion(yaw: float) -> Quaternion:
    q = Quaternion()
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw * 0.5)
    q.w = math.cos(yaw * 0.5)
    return q


class AMRHardwareDriveNode(Node):
    def __init__(self):
        super().__init__('amr_hardware_drive_node')

        # Declare ROS 2 Parameters
        self.declare_parameter('wheel_radius', 0.035)
        self.declare_parameter('wheel_separation', 0.240)
        # Dec 7 calibration: encoder odometry under-read by ~1.11x linearly (1.1202x angularly);
        # scale ticks_per_rev = 4713 / 1.11 = 4246 while keeping wheel_radius=0.035 aligned with URDF.
        self.declare_parameter('ticks_per_rev', 4246)
        self.declare_parameter('max_wheel_speed', 0.65)       # m/s free speed calibration
        self.declare_parameter('speed_cap_ratio', 0.70)       # 70% global speed safety cap
        self.declare_parameter('max_linear_speed', 0.28)      # unscaled max linear speed (70% -> 0.196 m/s)
        self.declare_parameter('max_angular_speed', 2.0)      # rad/s max angular speed safety clamp
        self.declare_parameter('enable_scurve_interp', False) # disable double S-curve when RouteRunner already smooths /cmd_vel
        self.declare_parameter('linear_accel_lim', 0.35)      # m/s^2 S-curve acceleration limit
        self.declare_parameter('linear_decel_lim', 0.45)      # m/s^2 S-curve deceleration limit
        self.declare_parameter('linear_jerk_lim', 1.0)        # m/s^3 S-curve jerk limit
        self.declare_parameter('angular_accel_lim', 1.2)      # rad/s^2 S-curve angular accel limit
        self.declare_parameter('angular_jerk_lim', 3.5)       # rad/s^3 S-curve angular jerk limit
        self.declare_parameter('min_pwm', 18.0)               # retained for launch compatibility
        self.declare_parameter('max_pwm', 100.0)              # % duty absolute max
        self.declare_parameter('max_pwm_cap', 35.0)           # % duty safety ceiling for closed-loop PI
        self.declare_parameter('nominal_pwm_cap', 35.0)       # % nominal PWM ceiling (synced with max_pwm_cap)
        self.declare_parameter('hurdle_pwm_cap', 60.0)        # % temporary hurdle-boost PWM ceiling
        self.declare_parameter('enable_hurdle_boost', True)   # enable automatic threshold/hurdle PWM boost
        self.declare_parameter('hurdle_vel_lag_ratio', 0.45)  # trigger if |v_filt| < (1 - ratio) * |v_tgt|
        self.declare_parameter('hurdle_min_cmd_v', 0.03)      # m/s min wheel target to qualify for hurdle boost
        self.declare_parameter('hurdle_trigger_sec', 0.12)    # seconds of lag+saturation before boost
        self.declare_parameter('hurdle_clear_vel_ratio', 0.75)  # clear when both active wheels >= ratio * |v_tgt|
        self.declare_parameter('hurdle_clear_sec', 0.10)      # seconds of recovered speed before reverting
        self.declare_parameter('hurdle_max_duration_sec', 1.2)  # max continuous boost duration before cooldown
        self.declare_parameter('hurdle_cooldown_sec', 0.8)    # cooldown seconds after max_duration timeout
        self.declare_parameter('hurdle_imu_accel_thresh', 1.2)  # m/s^2 |ax| bump surge threshold
        self.declare_parameter('hurdle_imu_pitch_rad', 0.06)  # rad filtered pitch bump threshold
        self.declare_parameter('min_pivot_pwm', 16.0)         # retained for launch compatibility
        self.declare_parameter('max_pivot_pwm', 22.0)         # retained for launch compatibility
        self.declare_parameter('ff_offset', 0.0)              # % duty kinetic friction offset (calibrated to Dec 7 steady-state curve)
        self.declare_parameter('ff_slope', 110.0)             # % duty per (m/s) feedforward slope
        self.declare_parameter('breakaway_pwm', 14.5)         # % duty static stiction assist while stationary
        self.declare_parameter('pid_kp', 85.0)                # % duty per (m/s) error
        self.declare_parameter('pid_ki', 160.0)               # % duty per m integral error
        self.declare_parameter('odom_rate', 50.0)             # Hz
        self.declare_parameter('cmd_vel_timeout', 0.5)        # seconds safety watchdog (<= 0.5s)
        self.declare_parameter('nav_cmd_vel_timeout', 0.45)   # seconds tight watchdog during active autonomous nav
        self.declare_parameter('agv_state_topic', '/agv_state')
        self.declare_parameter('stall_duty_threshold', 20.0)  # % PWM threshold for stall/encoder-disconnect check
        self.declare_parameter('stall_timeout', 0.6)          # seconds continuous stall before latching fault
        self.declare_parameter('motor_fault_topic', '/motor_fault')
        self.declare_parameter('enable_stall_detection_in_mock', False)
        self.declare_parameter('allow_mock', True)
        self.declare_parameter('publish_tf', False)           # Set True only if EKF is disabled
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('swap_encoders', False)
        self.declare_parameter('invert_odom_yaw', False)
        self.declare_parameter('invert_odom_linear', True)
        self.declare_parameter('use_ml_feedforward', True)
        self.declare_parameter('ff_model_path', '')
        self.declare_parameter('motor_telemetry_rate', 20.0)
        self.declare_parameter('enable_imu_wz_trim', True)
        self.declare_parameter('enable_cross_wheel_coupling', True)
        self.declare_parameter('enable_saturation_coupling', True)
        self.declare_parameter('imu_topic', '/imu/data')
        self.declare_parameter('imu_timeout', 0.25)
        self.declare_parameter('imu_wz_kp', 0.35)
        self.declare_parameter('imu_wz_ki', 0.80)
        self.declare_parameter('imu_wz_max_trim', 0.18)
        self.declare_parameter('odom_vyaw_cov_base', 0.06)
        self.declare_parameter('odom_vyaw_cov_turn_gain', 1.5)
        self.declare_parameter('odom_vyaw_cov_max', 2.0)

        # Read Parameters
        self.r = self.get_parameter('wheel_radius').value
        self.L = self.get_parameter('wheel_separation').value
        self.ticks_per_rev = float(self.get_parameter('ticks_per_rev').value)
        self.max_speed = float(self.get_parameter('max_wheel_speed').value)
        self.speed_cap_ratio = _clip(float(self.get_parameter('speed_cap_ratio').value), 0.0, 1.0)
        self.max_linear_speed = max(0.0, float(self.get_parameter('max_linear_speed').value))
        self.max_angular_speed = max(0.0, float(self.get_parameter('max_angular_speed').value))
        self.enable_scurve_interp = bool(self.get_parameter('enable_scurve_interp').value)
        self.linear_accel_lim = max(0.0, float(self.get_parameter('linear_accel_lim').value))
        self.linear_decel_lim = max(0.0, float(self.get_parameter('linear_decel_lim').value))
        self.linear_jerk_lim = max(0.0, float(self.get_parameter('linear_jerk_lim').value))
        self.angular_accel_lim = max(0.0, float(self.get_parameter('angular_accel_lim').value))
        self.angular_jerk_lim = max(0.0, float(self.get_parameter('angular_jerk_lim').value))
        self.eff_max_linear_speed = self.speed_cap_ratio * self.max_linear_speed
        self.eff_max_wheel_speed = self.speed_cap_ratio * self.max_speed
        self.min_pwm = self.get_parameter('min_pwm').value
        self.max_pwm = self.get_parameter('max_pwm').value
        raw_max_pwm_cap = float(self.get_parameter('max_pwm_cap').value)
        raw_nominal_pwm_cap = float(self.get_parameter('nominal_pwm_cap').value)
        if abs(raw_nominal_pwm_cap - 35.0) > 1e-6:
            synced_nominal = raw_nominal_pwm_cap
        elif abs(raw_max_pwm_cap - 35.0) > 1e-6:
            synced_nominal = raw_max_pwm_cap
        else:
            synced_nominal = 35.0
        synced_nominal = _clip(synced_nominal, 0.0, float(self.max_pwm))
        self._hurdle_boost_active = False
        self.enable_hurdle_boost = bool(self.get_parameter('enable_hurdle_boost').value)
        self._nominal_pwm_cap = synced_nominal
        self._max_pwm_cap = synced_nominal
        self._synced_nominal_pwm_cap = synced_nominal
        self._synced_max_pwm_cap = synced_nominal
        self._effective_pwm_cap = synced_nominal
        self.hurdle_pwm_cap = _clip(float(self.get_parameter('hurdle_pwm_cap').value), self.nominal_pwm_cap, float(self.max_pwm))
        self.hurdle_vel_lag_ratio = _clip(float(self.get_parameter('hurdle_vel_lag_ratio').value), 0.0, 1.0)
        self.hurdle_min_cmd_v = max(0.0, float(self.get_parameter('hurdle_min_cmd_v').value))
        self.hurdle_trigger_sec = max(0.01, float(self.get_parameter('hurdle_trigger_sec').value))
        self.hurdle_clear_vel_ratio = _clip(float(self.get_parameter('hurdle_clear_vel_ratio').value), 0.0, 1.0)
        self.hurdle_clear_sec = max(0.01, float(self.get_parameter('hurdle_clear_sec').value))
        self.hurdle_max_duration_sec = max(0.05, float(self.get_parameter('hurdle_max_duration_sec').value))
        self.hurdle_cooldown_sec = max(0.0, float(self.get_parameter('hurdle_cooldown_sec').value))
        self.hurdle_imu_accel_thresh = max(0.0, float(self.get_parameter('hurdle_imu_accel_thresh').value))
        self.hurdle_imu_pitch_rad = max(0.0, float(self.get_parameter('hurdle_imu_pitch_rad').value))
        self.min_pivot_pwm = float(self.get_parameter('min_pivot_pwm').value)
        self.max_pivot_pwm = float(self.get_parameter('max_pivot_pwm').value)
        self.ff_offset = float(self.get_parameter('ff_offset').value)
        self.ff_slope = float(self.get_parameter('ff_slope').value)
        self.breakaway_pwm = float(self.get_parameter('breakaway_pwm').value)
        self.pid_kp = float(self.get_parameter('pid_kp').value)
        self.pid_ki = float(self.get_parameter('pid_ki').value)
        self.cmd_timeout = self.get_parameter('cmd_vel_timeout').value
        self.nav_cmd_vel_timeout = float(self.get_parameter('nav_cmd_vel_timeout').value)
        self.agv_state_topic = str(self.get_parameter('agv_state_topic').value).strip() or '/agv_state'
        self.stall_duty_threshold = float(self.get_parameter('stall_duty_threshold').value)
        self.stall_timeout = float(self.get_parameter('stall_timeout').value)
        self.motor_fault_topic = str(self.get_parameter('motor_fault_topic').value).strip() or '/motor_fault'
        self.enable_stall_detection_in_mock = bool(self.get_parameter('enable_stall_detection_in_mock').value)
        self.allow_mock = bool(self.get_parameter('allow_mock').value)
        self.publish_tf = self.get_parameter('publish_tf').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.swap_encoders = self.get_parameter('swap_encoders').value
        self.invert_odom_yaw = self.get_parameter('invert_odom_yaw').value
        self.invert_odom_linear = self.get_parameter('invert_odom_linear').value
        self.use_ml_feedforward = bool(self.get_parameter('use_ml_feedforward').value)
        self.ff_model_path_param = str(self.get_parameter('ff_model_path').value).strip()
        self.motor_telemetry_rate = max(1.0, float(self.get_parameter('motor_telemetry_rate').value))
        self.enable_imu_wz_trim = bool(self.get_parameter('enable_imu_wz_trim').value)
        self.enable_cross_wheel_coupling = bool(self.get_parameter('enable_cross_wheel_coupling').value)
        self.enable_saturation_coupling = bool(self.get_parameter('enable_saturation_coupling').value)
        self.imu_topic = str(self.get_parameter('imu_topic').value).strip() or '/imu/data'
        self.imu_timeout = max(0.05, float(self.get_parameter('imu_timeout').value))
        self.imu_wz_kp = max(0.0, float(self.get_parameter('imu_wz_kp').value))
        self.imu_wz_ki = max(0.0, float(self.get_parameter('imu_wz_ki').value))
        self.imu_wz_max_trim = max(0.0, float(self.get_parameter('imu_wz_max_trim').value))
        self.odom_vyaw_cov_base = float(self.get_parameter('odom_vyaw_cov_base').value)
        self.odom_vyaw_cov_turn_gain = float(self.get_parameter('odom_vyaw_cov_turn_gain').value)
        self.odom_vyaw_cov_max = float(self.get_parameter('odom_vyaw_cov_max').value)

        self.meters_per_tick = (2.0 * math.pi * self.r) / self.ticks_per_rev

        self.get_logger().info(
            f"Initializing AMR Hardware Drive Node: r={self.r:.3f}m, L={self.L:.3f}m, "
            f"ticks_per_rev={self.ticks_per_rev:.0f} ({self.meters_per_tick*1000:.4f} mm/tick)"
        )

        # Initialize all state variables BEFORE claiming hardware interrupts
        self._enc_lock = threading.Lock()
        self.left_ticks = 0
        self.right_ticks = 0
        self.prev_left_ticks = 0
        self.prev_right_ticks = 0

        self.left_state = 0
        self.right_state = 0

        # Odometry Pose State
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self._wheel_pos_l = 0.0
        self._wheel_pos_r = 0.0
        self.last_odom_time = self.get_clock().now()

        # Watchdog & motor stall / encoder-disconnect safety state
        self.last_cmd_time = self.get_clock().now()
        self._watchdog_stopped = True
        self._nav_active = False
        self._stall_elapsed = {'left': 0.0, 'right': 0.0}
        self.motor_stall_latched = False
        self.motor_stall_side = None
        self._safety_fault_state = None
        self._last_motor_fault_payload = None
        self._last_motor_fault_pub_sec = None

        # Closed-loop per-wheel PI + ML residual feedforward state
        self.target_vx = 0.0
        self.target_wz = 0.0
        self._scurve_vx = 0.0
        self._scurve_ax = 0.0
        self._scurve_wz = 0.0
        self._scurve_aw = 0.0
        self._ramped_vx = 0.0
        self._ramped_wz = 0.0
        self._last_scurve_ramped_vx = 0.0
        self._last_scurve_ramped_wz = 0.0
        self.target_v_l = 0.0
        self.target_v_r = 0.0
        self.active_duty_l = 0.0
        self.active_duty_r = 0.0
        self._last_motor_log_sec = 0.0
        self._last_telemetry_sec = 0.0
        self._telemetry_period = 1.0 / self.motor_telemetry_rate
        # Hurdle boost FSM state
        self._hurdle_boost_active = False
        self._effective_pwm_cap = self.nominal_pwm_cap
        self._hurdle_boost_reason = 'none' if self.enable_hurdle_boost else 'disabled'
        self._hurdle_trigger_elapsed = 0.0
        self._hurdle_clear_elapsed = 0.0
        self._hurdle_active_elapsed = 0.0
        self._hurdle_cooldown_until = 0.0
        self._wheel_pi = {
            'left':  {
                'v_filt': 0.0, 'integ': 0.0, 'prev_sign': 0,
                'prev_target_v': 0.0, 'slow_integ_bias': 0.0, 'last_ff': 0.0,
                'last_u_unsat': 0.0,
            },
            'right': {
                'v_filt': 0.0, 'integ': 0.0, 'prev_sign': 0,
                'prev_target_v': 0.0, 'slow_integ_bias': 0.0, 'last_ff': 0.0,
                'last_u_unsat': 0.0,
            },
        }
        # Coupled 50 Hz (vx, wz) + IMU yaw-rate trim & pitch/bump state
        self._imu_wz_filt = 0.0
        self._imu_pitch_rad = 0.0
        self._imu_bump_accel = 0.0
        self._last_imu_time = None
        self._last_imu_accel_time = None
        self._imu_wz_active = False
        self._wz_integ = 0.0
        self._prev_ramped_wz = 0.0
        self._last_wz_meas = 0.0
        self._last_wz_trim = 0.0
        self._last_sat_coupled = False
        self.ml_ff_active = False
        self._ff_model = None
        self._load_ff_model()

        # Hardware Initialization (lgpio)
        self.lgpio = None
        self.chip = None
        self.mock_mode = False
        self.callbacks = []
        self._gpio_reopen_attempts = 0
        self._max_gpio_reopen_attempts = 3

        self._init_hardware()

        # ROS 2 Subscriptions & Publishers
        self.estop_active = False
        self.estop_sub = self.create_subscription(
            Bool,
            '/agv_estop',
            self.estop_callback,
            10
        )
        self.cmd_vel_sub = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )
        self.imu_sub = self.create_subscription(
            Imu,
            self.imu_topic,
            self.imu_callback,
            10
        )
        self.agv_state_sub = self.create_subscription(
            String,
            self.agv_state_topic,
            self.agv_state_callback,
            10
        )
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.motor_telemetry_pub = self.create_publisher(String, '/motor_telemetry', 10)
        motor_fault_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            reliability=QoSReliabilityPolicy.RELIABLE,
        )
        self.motor_fault_pub = self.create_publisher(String, self.motor_fault_topic, motor_fault_qos)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None

        # Timer for Odometry & Watchdog (50 Hz)
        odom_period = 1.0 / self.get_parameter('odom_rate').value
        self.odom_timer = self.create_timer(odom_period, self.update_odometry)

        self.get_logger().info("AMR Hardware Drive Node online & listening on /cmd_vel")

    def _cleanup_gpio(self):
        for cb in self.callbacks:
            try:
                cb.cancel()
            except Exception:
                pass
        self.callbacks = []
        if self.chip is not None and self.lgpio is not None:
            try:
                self.lgpio.gpiochip_close(self.chip)
            except Exception:
                pass
        self.chip = None

    def _claim_gpio(self):
        self._cleanup_gpio()
        import lgpio
        self.lgpio = lgpio

        for chip_num in [4, 0, 1]:
            try:
                self.chip = lgpio.gpiochip_open(chip_num)
                self.get_logger().info(f"Opened /dev/gpiochip{chip_num} via lgpio")
                break
            except Exception:
                self.chip = None

        if self.chip is None:
            raise RuntimeError("Failed to open gpiochip (4, 0, 1)")

        # Setup Motor Outputs (start at 0% PWM)
        self.lgpio.gpio_claim_output(self.chip, LEFT_DIR_PIN, 0)
        self.lgpio.gpio_claim_output(self.chip, RIGHT_DIR_PIN, 0)
        self.lgpio.gpio_claim_output(self.chip, LEFT_PWM_PIN, 0)
        self.lgpio.gpio_claim_output(self.chip, RIGHT_PWM_PIN, 0)

        # Setup Encoder Inputs & Alerts
        for pin in [LEFT_ENC_A, LEFT_ENC_B, RIGHT_ENC_A, RIGHT_ENC_B]:
            self.lgpio.gpio_claim_input(self.chip, pin)
            self.lgpio.gpio_claim_alert(self.chip, pin, self.lgpio.BOTH_EDGES)

        la = self.lgpio.gpio_read(self.chip, LEFT_ENC_A)
        lb = self.lgpio.gpio_read(self.chip, LEFT_ENC_B)
        self.left_state = (la << 1) | lb

        ra = self.lgpio.gpio_read(self.chip, RIGHT_ENC_A)
        rb = self.lgpio.gpio_read(self.chip, RIGHT_ENC_B)
        self.right_state = (ra << 1) | rb

        cb1 = self.lgpio.callback(self.chip, LEFT_ENC_A, self.lgpio.BOTH_EDGES, self._on_left_a)
        cb2 = self.lgpio.callback(self.chip, LEFT_ENC_B, self.lgpio.BOTH_EDGES, self._on_left_b)
        cb3 = self.lgpio.callback(self.chip, RIGHT_ENC_A, self.lgpio.BOTH_EDGES, self._on_right_a)
        cb4 = self.lgpio.callback(self.chip, RIGHT_ENC_B, self.lgpio.BOTH_EDGES, self._on_right_b)
        self.callbacks = [cb1, cb2, cb3, cb4]
        self.mock_mode = False
        self._gpio_reopen_attempts = 0

    def _reopen_gpio(self) -> bool:
        if self.mock_mode or self._gpio_reopen_attempts >= self._max_gpio_reopen_attempts:
            return False
        self._gpio_reopen_attempts += 1
        attempt = self._gpio_reopen_attempts
        try:
            self._claim_gpio()
            self.get_logger().info(
                f"Reopened GPIO hardware successfully on retry {attempt}/{self._max_gpio_reopen_attempts}."
            )
            return True
        except Exception as e:
            self._cleanup_gpio()
            self.get_logger().error(
                f"GPIO reopen attempt {attempt}/{self._max_gpio_reopen_attempts} failed: {e}"
            )
            return False

    def _init_hardware(self):
        max_attempts = 1 if self.allow_mock else self._max_gpio_reopen_attempts
        last_err = None
        for attempt in range(1, max_attempts + 1):
            try:
                self._claim_gpio()
                self.get_logger().info("Hardware GPIO & Encoder interrupts claimed successfully.")
                return
            except Exception as e:
                last_err = e
                self._cleanup_gpio()
                if attempt < max_attempts:
                    self.get_logger().warn(
                        f"Hardware GPIO init attempt {attempt}/{max_attempts} failed ({e}); retrying..."
                    )
                    time.sleep(0.25)

        if self.allow_mock:
            self.get_logger().warn(
                f"Hardware initialization failed ({last_err}). Running in SIMULATION MOCK mode."
            )
            self.mock_mode = True
        else:
            self.get_logger().error(
                f"Hardware initialization failed ({last_err}) with allow_mock=False; refusing mock mode."
            )
            raise RuntimeError(f"Hardware GPIO initialization failed: {last_err}")

    # ── Encoder ISR Callbacks ──────────────────────────────────────────────
    def _on_left_a(self, chip, gpio, level, tick):
        lb = self.lgpio.gpio_read(self.chip, LEFT_ENC_B)
        new_state = (level << 1) | lb
        with self._enc_lock:
            transition = (self.left_state << 2) | new_state
            delta = QUAD_TABLE[transition & 0x0F]
            # Left encoder polarity is inverted to match forward rotation
            self.left_ticks -= delta
            self.left_state = new_state

    def _on_left_b(self, chip, gpio, level, tick):
        la = self.lgpio.gpio_read(self.chip, LEFT_ENC_A)
        new_state = (la << 1) | level
        with self._enc_lock:
            transition = (self.left_state << 2) | new_state
            delta = QUAD_TABLE[transition & 0x0F]
            self.left_ticks -= delta
            self.left_state = new_state

    def _on_right_a(self, chip, gpio, level, tick):
        rb = self.lgpio.gpio_read(self.chip, RIGHT_ENC_B)
        new_state = (level << 1) | rb
        with self._enc_lock:
            transition = (self.right_state << 2) | new_state
            delta = QUAD_TABLE[transition & 0x0F]
            # Right encoder polarity is normal
            self.right_ticks += delta
            self.right_state = new_state

    def _on_right_b(self, chip, gpio, level, tick):
        ra = self.lgpio.gpio_read(self.chip, RIGHT_ENC_A)
        new_state = (ra << 1) | level
        with self._enc_lock:
            transition = (self.right_state << 2) | new_state
            delta = QUAD_TABLE[transition & 0x0F]
            self.right_ticks += delta
            self.right_state = new_state

    # ── Pure-Python ML Feedforward Loader & Evaluator (Zero NumPy) ─────────
    def _resolve_ff_model_path(self):
        if self.ff_model_path_param:
            if os.path.exists(self.ff_model_path_param):
                return self.ff_model_path_param
            self.get_logger().warn(
                f"[ML_FF] Explicit ff_model_path '{self.ff_model_path_param}' not found; falling back to linear feedforward."
            )
            return None
        candidates = []
        try:
            from ament_index_python.packages import get_package_share_directory
            candidates.append(os.path.join(get_package_share_directory('agv_description'), 'config', 'motor_feedforward.json'))
        except Exception:
            pass
        env_ws = os.environ.get('AMR_WS', '').strip()
        if env_ws:
            candidates.append(os.path.join(env_ws, 'src', 'agv_description', 'config', 'motor_feedforward.json'))
        candidates.append(os.path.join(os.path.dirname(os.path.dirname(os.path.realpath(__file__))), 'config', 'motor_feedforward.json'))
        candidates.append(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'config', 'motor_feedforward.json'))
        candidates.append(os.path.expanduser('~/AMR/AMR-main/src/agv_description/config/motor_feedforward.json'))
        candidates.append(os.path.expanduser('~/AMR/src/agv_description/config/motor_feedforward.json'))
        for c in candidates:
            if os.path.exists(c):
                return c
        return None

    @staticmethod
    def _orient_matrix(mat, out_dim: int, in_dim: int):
        if len(mat) == out_dim and len(mat[0]) == in_dim:
            return [[float(v) for v in row] for row in mat]
        if len(mat) == in_dim and len(mat[0]) == out_dim:
            return [[float(mat[r][c]) for r in range(in_dim)] for c in range(out_dim)]
        raise ValueError(f"Expected ({out_dim}, {in_dim}) matrix, got ({len(mat)}, {len(mat[0]) if mat else 0})")

    def _load_ff_model(self):
        self.ml_ff_active = False
        self._ff_model = None
        if not self.use_ml_feedforward:
            self.get_logger().info("[ML_FF] Disabled by parameter (use_ml_feedforward=False); using linear feedforward.")
            return
        model_path = self._resolve_ff_model_path()
        if not model_path:
            self.get_logger().info("[ML_FF] motor_feedforward.json not found; falling back to linear feedforward.")
            return
        try:
            with open(model_path, 'r') as f:
                cfg = json.load(f)

            mean = [float(v) for v in (cfg.get('mean') or cfg.get('feat_mean') or cfg.get('input_mean') or [0.0] * 7)]
            std = [max(1e-5, float(v)) for v in (cfg.get('std') or cfg.get('feat_std') or cfg.get('input_std') or [1.0] * 7)]
            if len(mean) != 7 or len(std) != 7:
                raise ValueError(f"Expected 7-dim normalization vectors, got {len(mean)} and {len(std)}")

            if 'layers' in cfg and isinstance(cfg['layers'], list) and len(cfg['layers']) == 3:
                raw_layers = [(l['weight'], l['bias']) for l in cfg['layers']]
            else:
                key_triples = [
                    (('w1', 'b1'), ('w2', 'b2'), ('w3', 'b3')),
                    (('fc1_w', 'fc1_b'), ('fc2_w', 'fc2_b'), ('fc3_w', 'fc3_b')),
                    (('W1', 'b1'), ('W2', 'b2'), ('W3', 'b3')),
                ]
                raw_layers = None
                for t in key_triples:
                    if all(wk in cfg and bk in cfg for wk, bk in t):
                        raw_layers = [(cfg[wk], cfg[bk]) for wk, bk in t]
                        break
                if raw_layers is None:
                    raise ValueError("Missing 7->16->8->1 MLP layer weights in motor_feedforward.json")

            dims = None
            hidden_dims = cfg.get('hidden_dims')
            if isinstance(hidden_dims, list) and len(hidden_dims) == 2:
                h1, h2 = int(hidden_dims[0]), int(hidden_dims[1])
                dims = ((h1, 7), (h2, h1), (1, h2))
            else:
                h1 = len(raw_layers[0][1])
                h2 = len(raw_layers[1][1])
                if h1 > 0 and h2 > 0:
                    dims = ((h1, 7), (h2, h1), (1, h2))
            if dims is None:
                raise ValueError("Invalid hidden layer dimensions in motor_feedforward.json")

            layers = []
            for (w_raw, b_raw), (out_d, in_d) in zip(raw_layers, dims):
                w_mat = self._orient_matrix(w_raw, out_d, in_d)
                b_vec = [float(v) for v in b_raw]
                if len(b_vec) != out_d:
                    raise ValueError(f"Expected bias len {out_d}, got {len(b_vec)}")
                layers.append((w_mat, b_vec))

            feat_names = cfg.get('feature_names')
            if isinstance(feat_names, list) and len(feat_names) == 7:
                feat_names = [str(x).lower() for x in feat_names]
            else:
                feat_names = None

            has_tanh_residual = 'residual_bound' in cfg
            still_sigma = float(cfg.get('still_blend_sigma', 0.0))
            ff_off_cfg = float(cfg.get('ff_offset', cfg.get('anchor_offset', self.ff_offset)))
            ff_slp_cfg = float(cfg.get('ff_slope', cfg.get('anchor_slope', self.ff_slope)))

            self._ff_model = {
                'mean': mean,
                'std': std,
                'layers': layers,
                'hidden_dims': [dims[0][0], dims[1][0]],
                'has_tanh_residual': has_tanh_residual,
                'residual_bound': max(0.0, float(cfg.get('residual_bound', 15.0))),
                'ff_offset': ff_off_cfg,
                'ff_slope': ff_slp_cfg,
                'anchor_offset': float(cfg.get('anchor_offset', ff_off_cfg)),
                'anchor_slope': float(cfg.get('anchor_slope', ff_slp_cfg)),
                'anchor_breakaway': float(cfg.get('anchor_breakaway', cfg.get('breakaway_pwm', self.breakaway_pwm))),
                'residual_clip': max(0.0, float(cfg.get('residual_clip', 4.5))),
                'max_pwm_cap_cfg': float(cfg.get('max_pwm_cap', self.max_pwm_cap)),
                'still_blend_sigma': still_sigma,
                'feature_names': feat_names,
            }
            self.ml_ff_active = True
            self.get_logger().info(
                f"[ML_FF] Loaded pure-Python 7->{dims[0][0]}->{dims[1][0]}->1 feedforward model "
                f"({cfg.get('selected_model', 'MLP')}) from {model_path}"
            )
        except Exception as e:
            self._ff_model = None
            self.ml_ff_active = False
            self.get_logger().warn(f"[ML_FF] Failed to load {model_path} ({e}); falling back to linear feedforward.")

    def _eval_ff_mlp(self, raw_feats) -> float:
        m = self._ff_model
        x = [(v - mu) / sd for v, mu, sd in zip(raw_feats, m['mean'], m['std'])]
        layers = m['layers']
        for layer_idx, (w_mat, b_vec) in enumerate(layers):
            relu = (layer_idx < len(layers) - 1)
            nxt = []
            for row, bias in zip(w_mat, b_vec):
                acc = bias
                for xi, wi in zip(x, row):
                    acc += xi * wi
                nxt.append(acc if (not relu or acc > 0.0) else 0.0)
            x = nxt
        return float(x[0])

    # ── Cap & Hurdle Helpers ───────────────────────────────────────────────
    def _eff_max_linear_speed(self) -> float:
        self.eff_max_linear_speed = max(0.0, float(self.speed_cap_ratio) * float(self.max_linear_speed))
        return self.eff_max_linear_speed

    def _eff_max_wheel_speed(self) -> float:
        self.eff_max_wheel_speed = max(0.0, float(self.speed_cap_ratio) * float(self.max_speed))
        return self.eff_max_wheel_speed

    @property
    def nominal_pwm_cap(self) -> float:
        return self._nominal_pwm_cap

    @nominal_pwm_cap.setter
    def nominal_pwm_cap(self, value: float):
        synced = _clip(float(value), 0.0, float(self.max_pwm))
        self._nominal_pwm_cap = synced
        self._max_pwm_cap = synced
        self._synced_nominal_pwm_cap = synced
        self._synced_max_pwm_cap = synced
        if not getattr(self, 'enable_hurdle_boost', True):
            self._hurdle_boost_active = False
        if not getattr(self, '_hurdle_boost_active', False):
            self._effective_pwm_cap = synced

    @property
    def max_pwm_cap(self) -> float:
        return self._max_pwm_cap

    @max_pwm_cap.setter
    def max_pwm_cap(self, value: float):
        synced = _clip(float(value), 0.0, float(self.max_pwm))
        self._max_pwm_cap = synced
        self._nominal_pwm_cap = synced
        self._synced_max_pwm_cap = synced
        self._synced_nominal_pwm_cap = synced
        if not getattr(self, 'enable_hurdle_boost', True):
            self._hurdle_boost_active = False
        if not getattr(self, '_hurdle_boost_active', False):
            self._effective_pwm_cap = synced

    def _sync_nominal_pwm_cap(self):
        """Keep nominal_pwm_cap and max_pwm_cap synchronized even if modified at runtime."""
        if abs(float(self._nominal_pwm_cap) - self._synced_nominal_pwm_cap) > 1e-9:
            self.nominal_pwm_cap = self._nominal_pwm_cap
        elif abs(float(self._max_pwm_cap) - self._synced_max_pwm_cap) > 1e-9:
            self.max_pwm_cap = self._max_pwm_cap
        if not self.enable_hurdle_boost:
            self._hurdle_boost_active = False
        if not self._hurdle_boost_active:
            self._effective_pwm_cap = min(float(self._nominal_pwm_cap), float(self._max_pwm_cap))

    # ── Motor Driver Output (50 Hz Per-Wheel Closed-Loop PI) ───────────────
    def _compute_wheel_duty(
        self, side: str, target_v: float, dt: float, pwm_cap: float = None
    ) -> float:
        """Compute closed-loop PWM duty (%) for one wheel from filtered encoder velocity."""
        self._sync_nominal_pwm_cap()
        active_pwm_cap = self._effective_pwm_cap if pwm_cap is None else max(0.0, float(pwm_cap))
        st = self._wheel_pi[side]
        if abs(target_v) < 0.005:
            st['integ'] = 0.0
            st['prev_sign'] = 0
            st['prev_target_v'] = 0.0
            st['last_ff'] = 0.0
            st['last_u_unsat'] = 0.0
            return 0.0

        sign = 1 if target_v >= 0.0 else -1
        if sign != st['prev_sign']:
            # Reset integral windup on direction reversal so stops/pivots stay crisp
            st['integ'] = 0.0
            st['prev_sign'] = sign

        speed_tgt = abs(target_v)
        speed_meas = st['v_filt'] if sign > 0 else -st['v_filt']
        err = speed_tgt - speed_meas
        prev_tgt = st['prev_target_v']
        dv_tgt = max(-1.5, min(1.5, (speed_tgt - abs(prev_tgt)) / max(0.005, dt)))

        if self.ml_ff_active and self._ff_model is not None:
            m = self._ff_model
            sigma = m['still_blend_sigma']
            if sigma > 0.0:
                still_blend = math.exp(-((st['v_filt'] / sigma) ** 2))
            else:
                still_blend = max(0.0, min(1.0, (0.015 - abs(st['v_filt'])) / 0.015))
            side_sign = -1.0 if side == 'left' else 1.0
            abs_wz_tgt = abs(self.target_wz)
            slow_bias = max(-0.20, min(0.20, st['slow_integ_bias']))
            feat_names = m['feature_names']
            if feat_names is not None:
                feat_map = {
                    'side_sign': side_sign,
                    'speed_tgt': speed_tgt, 'v_tgt': speed_tgt, 'target_speed': speed_tgt,
                    'abs_v_tgt': speed_tgt, 'v_target': speed_tgt,
                    'speed_meas': speed_meas, 'v_meas': speed_meas, 'meas_speed': speed_meas,
                    'v_filt': speed_meas, 'abs_v_meas': abs(speed_meas),
                    'abs_wz_tgt': abs_wz_tgt, 'abs_wz': abs_wz_tgt,
                    'dv_tgt': dv_tgt, 'accel_tgt': dv_tgt, 'dv_dt': dv_tgt,
                    'delta_v_tgt': target_v - prev_tgt,
                    'still_blend': still_blend, 'stiction_blend': still_blend, 'is_still': still_blend,
                    'is_right': 1.0 if side == 'right' else 0.0,
                    'wheel_side': 1.0 if side == 'right' else 0.0,
                    'side': 1.0 if side == 'right' else 0.0,
                    'sign': float(sign), 'dir_sign': float(sign), 'direction': float(sign),
                    'slow_integ_bias': slow_bias,
                    'integ_bias': slow_bias,
                    'slow_bias': slow_bias,
                }
                if all(fn in feat_map for fn in feat_names):
                    raw_feats = [feat_map[fn] for fn in feat_names]
                else:
                    raw_feats = [
                        side_sign, speed_tgt, float(sign), abs_wz_tgt,
                        dv_tgt, still_blend, slow_bias,
                    ]
            else:
                raw_feats = [
                    side_sign, speed_tgt, float(sign), abs_wz_tgt,
                    dv_tgt, still_blend, slow_bias,
                ]

            raw_mlp = self._eval_ff_mlp(raw_feats)
            pwm_ceil = min(active_pwm_cap, m['max_pwm_cap_cfg'])
            if m['has_tanh_residual']:
                anchor = m['ff_offset'] + m['ff_slope'] * speed_tgt
                ff_total = max(0.0, min(pwm_ceil, anchor + m['residual_bound'] * math.tanh(raw_mlp)))
            else:
                rclip = m['residual_clip']
                clipped_delta = max(-rclip, min(rclip, raw_mlp))
                base_anchor = m['anchor_offset'] + m['anchor_slope'] * speed_tgt
                anchor = base_anchor + max(0.0, m['anchor_breakaway'] - base_anchor) * still_blend
                ff_total = max(0.0, min(pwm_ceil, anchor + clipped_delta))
        else:
            ff = self.ff_offset + self.ff_slope * speed_tgt
            if speed_tgt >= 0.005:
                min_kinetic_ff = 6.0
                ff = max(ff, min_kinetic_ff)
            # Smooth Gaussian breakaway blending eliminates low-speed stick-slip chatter
            # across the stiction-to-kinetic transition around 0.008-0.015 m/s.
            still_blend = math.exp(-((abs(st['v_filt']) / 0.015) ** 2))
            kick = max(0.0, self.breakaway_pwm - ff) * still_blend
            ff_total = ff + kick

        st['last_ff'] = ff_total
        st['prev_target_v'] = target_v

        u_unsat = ff_total + self.pid_kp * err + self.pid_ki * st['integ']
        st['last_u_unsat'] = u_unsat
        still_blend_duty = math.exp(-((abs(st['v_filt']) / 0.015) ** 2))
        stiction_floor = (
            self.min_pivot_pwm if abs(self.target_vx) < 0.005 else max(self.breakaway_pwm, self.min_pwm)
        )
        kinetic_floor = 6.0
        duty_floor = min(
            active_pwm_cap,
            kinetic_floor + max(0.0, stiction_floor - kinetic_floor) * still_blend_duty,
        )
        duty = max(duty_floor, min(active_pwm_cap, u_unsat))

        # Conditional anti-windup: freeze integrator if saturated in the error direction
        if not ((duty >= active_pwm_cap and err > 0.0) or (duty <= duty_floor and err < 0.0)):
            st['integ'] = max(-0.20, min(0.20, st['integ'] + err * dt))

        alpha = dt / (4.0 + dt)
        st['slow_integ_bias'] = (1.0 - alpha) * st['slow_integ_bias'] + alpha * st['integ']

        return duty

    def _compute_wz_trim(self, ramped_wz: float, dt_ctrl: float, now_sec: float):
        """Compute bounded 50 Hz yaw-rate PI trim from fresh /imu/data or encoder differential."""
        imu_fresh = (
            self.enable_imu_wz_trim
            and self._last_imu_time is not None
            and (0.0 <= (now_sec - self._last_imu_time) <= self.imu_timeout)
        )
        prev_imu_active = self._imu_wz_active
        if imu_fresh:
            wz_meas = self._imu_wz_filt
            self._imu_wz_active = True
        elif self.enable_cross_wheel_coupling and self.L > 1e-4:
            wz_meas = (self._wheel_pi['right']['v_filt'] - self._wheel_pi['left']['v_filt']) / self.L
            self._imu_wz_active = False
        else:
            self._imu_wz_active = False
            self._wz_integ = 0.0
            self._last_wz_meas = 0.0
            self._last_wz_trim = 0.0
            return 0.0, 0.0, 0.0

        # Reset yaw-rate integrator on IMU/ENC source switch, direction reversal,
        # turn-to-straight transition, or straight-to-turn transition.
        if (
            (prev_imu_active != self._imu_wz_active)
            or (self._prev_ramped_wz != 0.0 and self._prev_ramped_wz * ramped_wz < 0.0)
            or (abs(ramped_wz) < 0.005 and abs(self._prev_ramped_wz) >= 0.005)
            or (abs(self._prev_ramped_wz) < 0.005 and abs(ramped_wz) >= 0.005)
        ):
            self._wz_integ = 0.0

        wz_err = ramped_wz - wz_meas
        wz_trim_raw = self.imu_wz_kp * wz_err + self.imu_wz_ki * self._wz_integ
        wz_trim = max(-self.imu_wz_max_trim, min(self.imu_wz_max_trim, wz_trim_raw))
        self._last_wz_meas = wz_meas
        self._last_wz_trim = wz_trim
        return wz_trim, wz_err, wz_trim_raw

    def _step_scurve_50hz(self, dt: float) -> tuple[float, float]:
        """Advance linear and angular 3rd-order S-curve states via <=50 Hz sub-steps."""
        dt_total = max(0.0, float(dt))
        if dt_total <= 0.0:
            return self._scurve_vx, self._scurve_wz

        eff_v_max = self._eff_max_linear_speed()
        w_bound = max(10.0, abs(float(self.target_wz)), abs(self._scurve_wz))
        n_sub = max(1, int(math.ceil(dt_total / 0.02 - 1e-4)))
        sub_dt = dt_total / n_sub

        v_ref = _clip(float(self.target_vx), -eff_v_max, eff_v_max)
        w_ref = float(self.target_wz)

        for _ in range(n_sub):
            self._scurve_vx, self._scurve_ax = _step_scurve_axis(
                self._scurve_vx,
                self._scurve_ax,
                v_ref,
                sub_dt,
                -eff_v_max,
                eff_v_max,
                self.linear_accel_lim,
                self.linear_decel_lim,
                self.linear_jerk_lim,
                bypass=False,
            )
            self._scurve_wz, self._scurve_aw = _step_scurve_axis(
                self._scurve_wz,
                self._scurve_aw,
                w_ref,
                sub_dt,
                -w_bound,
                w_bound,
                self.angular_accel_lim,
                self.angular_accel_lim,
                self.angular_jerk_lim,
                bypass=False,
            )

        self._ramped_vx = self._scurve_vx
        self._ramped_wz = self._scurve_wz
        self._last_scurve_ramped_vx = self._scurve_vx
        self._last_scurve_ramped_wz = self._scurve_wz
        return self._scurve_vx, self._scurve_wz

    def _update_hurdle_boost_fsm(self, v_left: float, v_right: float, dt_ctrl: float, now_sec: float):
        """Manage temporary hurdle/threshold PWM boost FSM using wheel lag, saturation, and IMU bump cues."""
        self._sync_nominal_pwm_cap()
        if not self.enable_hurdle_boost:
            self._hurdle_boost_active = False
            self._effective_pwm_cap = min(float(self.nominal_pwm_cap), float(self.max_pwm_cap))
            self._hurdle_boost_reason = 'disabled'
            self._hurdle_trigger_elapsed = 0.0
            self._hurdle_clear_elapsed = 0.0
            self._hurdle_active_elapsed = 0.0
            return

        wheel_targets = (('left', v_left), ('right', v_right))
        active_wheels = [(side, vt) for side, vt in wheel_targets if abs(vt) >= self.hurdle_min_cmd_v]

        if not active_wheels:
            self._hurdle_boost_active = False
            self._effective_pwm_cap = self.nominal_pwm_cap
            self._hurdle_boost_reason = 'none'
            self._hurdle_trigger_elapsed = 0.0
            self._hurdle_clear_elapsed = 0.0
            self._hurdle_active_elapsed = 0.0
            return

        hurdle_cap = max(self.nominal_pwm_cap, min(float(self.max_pwm), float(self.hurdle_pwm_cap)))

        if self._hurdle_boost_active:
            self._hurdle_active_elapsed += dt_ctrl
            if self._hurdle_active_elapsed >= self.hurdle_max_duration_sec:
                self._hurdle_boost_active = False
                self._effective_pwm_cap = self.nominal_pwm_cap
                self._hurdle_boost_reason = 'max_duration_cooldown'
                self._hurdle_trigger_elapsed = 0.0
                self._hurdle_clear_elapsed = 0.0
                self._hurdle_active_elapsed = 0.0
                self._hurdle_cooldown_until = now_sec + self.hurdle_cooldown_sec
                return

            both_recovered = all(
                (self._wheel_pi[side]['v_filt'] * vt > 0.0)
                and (abs(self._wheel_pi[side]['v_filt']) >= self.hurdle_clear_vel_ratio * abs(vt))
                for side, vt in active_wheels
            )
            if both_recovered:
                self._hurdle_clear_elapsed += dt_ctrl
                if self._hurdle_clear_elapsed >= self.hurdle_clear_sec:
                    self._hurdle_boost_active = False
                    self._effective_pwm_cap = self.nominal_pwm_cap
                    self._hurdle_boost_reason = 'recovered'
                    self._hurdle_trigger_elapsed = 0.0
                    self._hurdle_clear_elapsed = 0.0
                    self._hurdle_active_elapsed = 0.0
            else:
                self._hurdle_clear_elapsed = 0.0
            self._effective_pwm_cap = hurdle_cap if self._hurdle_boost_active else self.nominal_pwm_cap
            return

        # Inactive: check cooldown before arming
        if now_sec < self._hurdle_cooldown_until:
            self._hurdle_trigger_elapsed = 0.0
            self._effective_pwm_cap = self.nominal_pwm_cap
            self._hurdle_boost_reason = 'cooldown'
            return

        lag_and_sat = any(
            abs(self._wheel_pi[side]['v_filt']) < (1.0 - self.hurdle_vel_lag_ratio) * abs(vt)
            and self._wheel_pi[side]['last_u_unsat'] >= 0.90 * self.nominal_pwm_cap
            for side, vt in active_wheels
        )
        if not lag_and_sat:
            self._hurdle_trigger_elapsed = 0.0
            self._effective_pwm_cap = self.nominal_pwm_cap
            self._hurdle_boost_reason = 'none'
            return

        imu_accel_fresh = (
            self._last_imu_accel_time is not None
            and 0.0 <= (now_sec - self._last_imu_accel_time) <= self.imu_timeout
        )
        imu_bump_detected = imu_accel_fresh and (
            abs(self._imu_pitch_rad) >= self.hurdle_imu_pitch_rad
            or self._imu_bump_accel >= self.hurdle_imu_accel_thresh
        )
        tau_trig = 0.5 * self.hurdle_trigger_sec if imu_bump_detected else self.hurdle_trigger_sec

        self._hurdle_trigger_elapsed += dt_ctrl
        if self._hurdle_trigger_elapsed >= tau_trig:
            self._hurdle_boost_active = True
            self._effective_pwm_cap = hurdle_cap
            self._hurdle_boost_reason = 'imu_bump_lag' if imu_bump_detected else 'wheel_lag_saturated'
            self._hurdle_trigger_elapsed = 0.0
            self._hurdle_clear_elapsed = 0.0
            self._hurdle_active_elapsed = 0.0
        else:
            self._effective_pwm_cap = self.nominal_pwm_cap
            self._hurdle_boost_reason = 'none'

    def _apply_closed_loop_motors(self, dt: float, now_sec: float):
        """Run coupled (vx, wz) + 50 Hz S-curve + IMU trim & hurdle boost, then write GPIO PWM."""
        self._sync_nominal_pwm_cap()
        if abs(self.target_vx) < 0.005 and abs(self.target_wz) < 0.005:
            self.stop_motors()
            return

        dt_ctrl = max(0.005, min(0.10, dt))
        if self.enable_scurve_interp:
            if abs(self._ramped_vx - self._last_scurve_ramped_vx) > 1e-9:
                self._scurve_vx = float(self._ramped_vx)
                self._scurve_ax = 0.0
            if abs(self._ramped_wz - self._last_scurve_ramped_wz) > 1e-9:
                self._scurve_wz = float(self._ramped_wz)
                self._scurve_aw = 0.0

            scurve_vx, scurve_wz = self._step_scurve_50hz(dt_ctrl)
        else:
            eff_v_max = self._eff_max_linear_speed()
            max_w = max(0.0, float(self.max_angular_speed))
            v_ref = _clip(float(self.target_vx), -eff_v_max, eff_v_max)
            w_ref = _clip(float(self.target_wz), -max_w, max_w)
            ramp_up_vx = max(1.2, 2.0 * float(self.linear_accel_lim)) * dt_ctrl
            ramp_up_wz = max(2.4, 2.0 * float(self.angular_accel_lim)) * dt_ctrl
            self._ramped_vx = _step_transparent_axis(self._ramped_vx, v_ref, ramp_up_vx)
            self._ramped_wz = _step_transparent_axis(self._ramped_wz, w_ref, ramp_up_wz)
            self._scurve_vx = self._ramped_vx
            self._scurve_ax = 0.0
            self._scurve_wz = self._ramped_wz
            self._scurve_aw = 0.0
            self._last_scurve_ramped_vx = self._ramped_vx
            self._last_scurve_ramped_wz = self._ramped_wz
            scurve_vx, scurve_wz = self._ramped_vx, self._ramped_wz

        wz_trim, wz_err, wz_trim_raw = self._compute_wz_trim(scurve_wz, dt_ctrl, now_sec)
        self._prev_ramped_wz = scurve_wz

        vx_eff = scurve_vx
        wz_eff = scurve_wz + wz_trim
        half_diff = wz_eff * self.L / 2.0

        # Kinematic turn-priority saturation: preserve angular rate wz_eff if wheel speed exceeds eff_max_wheel_speed
        eff_max_wheel_speed = self._eff_max_wheel_speed()
        if self.enable_saturation_coupling and eff_max_wheel_speed > 0.0:
            if abs(half_diff) > eff_max_wheel_speed:
                half_diff = math.copysign(eff_max_wheel_speed, half_diff)
                wz_eff = (2.0 * half_diff) / self.L
                vx_eff = 0.0
            elif abs(vx_eff) + abs(half_diff) > eff_max_wheel_speed:
                vx_eff = math.copysign(max(0.0, eff_max_wheel_speed - abs(half_diff)), vx_eff)

        v_left = vx_eff - half_diff
        v_right = vx_eff + half_diff
        self.target_v_l = v_left
        self.target_v_r = v_right

        # Update hurdle boost FSM before computing per-wheel duties
        self._update_hurdle_boost_fsm(v_left, v_right, dt_ctrl, now_sec)
        pwm_cap = self._effective_pwm_cap

        # Left Motor: 0 = Forward, 1 = Reverse | Right Motor: 1 = Forward, 0 = Reverse
        dir_left = 0 if v_left >= 0.0 else 1
        dir_right = 1 if v_right >= 0.0 else 0

        prev_integ_l = self._wheel_pi['left']['integ']
        prev_slow_l = self._wheel_pi['left']['slow_integ_bias']
        prev_integ_r = self._wheel_pi['right']['integ']
        prev_slow_r = self._wheel_pi['right']['slow_integ_bias']

        duty_left = self._compute_wheel_duty('left', v_left, dt_ctrl, pwm_cap=pwm_cap)
        duty_right = self._compute_wheel_duty('right', v_right, dt_ctrl, pwm_cap=pwm_cap)

        # Actuator PWM saturation coupling: preserve differential turn torque on same-direction arcs
        sat_coupled = False
        u_l = self._wheel_pi['left']['last_u_unsat']
        u_r = self._wheel_pi['right']['last_u_unsat']
        if (
            self.enable_saturation_coupling
            and v_left * v_right > 0.0
            and abs(v_left) >= 0.005
            and abs(v_right) >= 0.005
        ):
            if u_r > pwm_cap and u_l <= pwm_cap:
                excess = u_r - pwm_cap
                duty_left = max(0.0, duty_left - excess)
                self._wheel_pi['left']['integ'] = prev_integ_l
                self._wheel_pi['left']['slow_integ_bias'] = prev_slow_l
                sat_coupled = True
            elif u_l > pwm_cap and u_r <= pwm_cap:
                excess = u_l - pwm_cap
                duty_right = max(0.0, duty_right - excess)
                self._wheel_pi['right']['integ'] = prev_integ_r
                self._wheel_pi['right']['slow_integ_bias'] = prev_slow_r
                sat_coupled = True

        self._last_sat_coupled = sat_coupled

        # Conditional anti-windup for 50 Hz yaw-rate trim integrator
        if self._imu_wz_active or self.enable_cross_wheel_coupling:
            any_wheel_sat = sat_coupled or (u_l >= pwm_cap) or (u_r >= pwm_cap)
            trim_sat = (
                (wz_trim_raw >= self.imu_wz_max_trim and wz_err > 0.0)
                or (wz_trim_raw <= -self.imu_wz_max_trim and wz_err < 0.0)
            )
            if not any_wheel_sat and not trim_sat:
                self._wz_integ = max(-0.25, min(0.25, self._wz_integ + wz_err * dt_ctrl))

        self.active_duty_l = duty_left
        self.active_duty_r = duty_right

        if self.mock_mode or self.chip is None:
            return

        if not self._write_motor_gpio(dir_left, duty_left, dir_right, duty_right):
            return

        if (duty_left > 0.0 or duty_right > 0.0) and (now_sec - self._last_motor_log_sec >= 0.5):
            self._last_motor_log_sec = now_sec
            imu_tag = "IMU" if self._imu_wz_active else "ENC"
            self.get_logger().info(
                f"[MOTORS PI] L: {v_left:+.3f}m/s (meas {self._wheel_pi['left']['v_filt']:+.3f}) PWM={duty_left:.1f}% | "
                f"R: {v_right:+.3f}m/s (meas {self._wheel_pi['right']['v_filt']:+.3f}) PWM={duty_right:.1f}% | "
                f"{imu_tag}_wz={self._last_wz_meas:+.3f} trim={wz_trim:+.3f}"
            )

    def stop_motors(self):
        self.target_vx = 0.0
        self.target_wz = 0.0
        self._scurve_vx = 0.0
        self._scurve_ax = 0.0
        self._scurve_wz = 0.0
        self._scurve_aw = 0.0
        self._ramped_vx = 0.0
        self._ramped_wz = 0.0
        self._last_scurve_ramped_vx = 0.0
        self._last_scurve_ramped_wz = 0.0
        self._prev_ramped_wz = 0.0
        self._wz_integ = 0.0
        self._last_wz_meas = 0.0
        self._last_wz_trim = 0.0
        self._last_sat_coupled = False
        self._hurdle_boost_active = False
        self._sync_nominal_pwm_cap()
        self._effective_pwm_cap = self.nominal_pwm_cap
        self._hurdle_boost_reason = 'none' if self.enable_hurdle_boost else 'disabled'
        self._hurdle_trigger_elapsed = 0.0
        self._hurdle_clear_elapsed = 0.0
        self._hurdle_active_elapsed = 0.0
        self._hurdle_cooldown_until = 0.0
        self.target_v_l = 0.0
        self.target_v_r = 0.0
        self.active_duty_l = 0.0
        self.active_duty_r = 0.0
        for st in self._wheel_pi.values():
            st['integ'] = 0.0
            st['prev_sign'] = 0
            st['prev_target_v'] = 0.0
            st['slow_integ_bias'] = 0.0
            st['last_ff'] = 0.0
            st['last_u_unsat'] = 0.0
        if self.mock_mode or self.chip is None:
            return
        try:
            self.lgpio.tx_pwm(self.chip, LEFT_PWM_PIN, PWM_FREQ, 0)
            self.lgpio.tx_pwm(self.chip, RIGHT_PWM_PIN, PWM_FREQ, 0)
            self._gpio_reopen_attempts = 0
        except Exception as e:
            self.get_logger().error(f"[GPIO] Failed to zero motor PWM ({e}); attempting GPIO reopen...")
            if self._reopen_gpio() and self.chip is not None:
                try:
                    self.lgpio.tx_pwm(self.chip, LEFT_PWM_PIN, PWM_FREQ, 0)
                    self.lgpio.tx_pwm(self.chip, RIGHT_PWM_PIN, PWM_FREQ, 0)
                except Exception as e2:
                    self.get_logger().error(f"[GPIO] Failed to zero motor PWM after reopen: {e2}")

    def _write_motor_gpio(self, dir_left: int, duty_left: float, dir_right: int, duty_right: float) -> bool:
        try:
            self.lgpio.gpio_write(self.chip, LEFT_DIR_PIN, dir_left)
            self.lgpio.tx_pwm(self.chip, LEFT_PWM_PIN, PWM_FREQ, duty_left)
            self.lgpio.gpio_write(self.chip, RIGHT_DIR_PIN, dir_right)
            self.lgpio.tx_pwm(self.chip, RIGHT_PWM_PIN, PWM_FREQ, duty_right)
            self._gpio_reopen_attempts = 0
            return True
        except Exception as e:
            self.get_logger().error(f"[GPIO] Motor write/PWM error ({e}); attempting bounded GPIO reopen...")
            if self._reopen_gpio() and self.chip is not None:
                try:
                    self.lgpio.gpio_write(self.chip, LEFT_DIR_PIN, dir_left)
                    self.lgpio.tx_pwm(self.chip, LEFT_PWM_PIN, PWM_FREQ, duty_left)
                    self.lgpio.gpio_write(self.chip, RIGHT_DIR_PIN, dir_right)
                    self.lgpio.tx_pwm(self.chip, RIGHT_PWM_PIN, PWM_FREQ, duty_right)
                    return True
                except Exception as e2:
                    self.get_logger().error(f"[GPIO] Motor write/PWM failed after reopen ({e2}); zeroing duties.")
            self.active_duty_l = 0.0
            self.active_duty_r = 0.0
            return False

    def imu_callback(self, msg: Imu):
        gz = float(msg.angular_velocity.z)
        if not math.isfinite(gz):
            return
        now_sec = self.get_clock().now().nanoseconds / 1e9
        if self._last_imu_time is None or (now_sec - self._last_imu_time) > self.imu_timeout:
            self._imu_wz_filt = gz
        else:
            self._imu_wz_filt = 0.5 * gz + 0.5 * self._imu_wz_filt
        self._last_imu_time = now_sec

        ax = float(msg.linear_acceleration.x)
        ay = float(msg.linear_acceleration.y)
        az = float(msg.linear_acceleration.z)
        if math.isfinite(ax) and math.isfinite(ay) and math.isfinite(az):
            pitch_raw = math.atan2(-ax, math.sqrt(ay * ay + az * az + 1e-6))
            bump_raw = abs(ax)
            if self._last_imu_accel_time is None or (now_sec - self._last_imu_accel_time) > self.imu_timeout:
                self._imu_pitch_rad = pitch_raw
            else:
                self._imu_pitch_rad = 0.5 * pitch_raw + 0.5 * self._imu_pitch_rad
            self._imu_bump_accel = bump_raw
            self._last_imu_accel_time = now_sec

    # ── Emergency Stop, State & Command Velocity Callbacks ────────────────
    _ACTIVE_NAV_STATES = (
        'PLANNING', 'NAVIGATING', 'YIELDING', 'DETOURING',
        'RE_ROUTING', 'RECOVERY', 'RECOVERING',
    )
    _IDLE_NAV_STATES = ('IDLE', 'ARRIVED', 'CANCELLED', 'PREEMPTED')
    _HALT_STATES = (
        'YIELDING', 'ESTOP', 'OBSTACLE_BLOCKED',
        'WHEEL_SLIP', 'MAP_MISMATCH', 'MOTOR_STALL',
        'SCAN_STALE', 'TF_STALE',
    )
    _HARD_FAULT_STATES = (
        'ESTOP', 'MOTOR_STALL',
    )
    _LATCHED_SAFETY_FAULTS = (
        'ESTOP', 'MOTOR_STALL',
    )
    _FAULT_CLEAR_STATES = ('IDLE', 'PLANNING', 'NAVIGATING')

    def agv_state_callback(self, msg: String):
        s = msg.data.strip().upper()
        if s in self._ACTIVE_NAV_STATES:
            self._nav_active = True
        elif s in self._IDLE_NAV_STATES:
            self._nav_active = False

        if s in self._FAULT_CLEAR_STATES:
            if (
                self._safety_fault_state is not None
                and self._safety_fault_state not in self._LATCHED_SAFETY_FAULTS
            ):
                self.get_logger().info(
                    f"[SAFETY] Clearing halted fault '{self._safety_fault_state}' on /agv_state={s}."
                )
                self._safety_fault_state = None

        if s in self._HARD_FAULT_STATES:
            if self._safety_fault_state != s:
                self.get_logger().warn(
                    f"[SAFETY] /agv_state={s} — halting motors & blocking non-zero /cmd_vel until cleared."
                )
            self._safety_fault_state = s

        if s in self._HALT_STATES:
            self._watchdog_stopped = True
            self.stop_motors()

    def estop_callback(self, msg: Bool):
        if msg.data:
            if not self.estop_active:
                self.get_logger().warn("[E-STOP] /agv_estop triggered — halting motors & locking /cmd_vel.")
            self.estop_active = True
            self._watchdog_stopped = True
            self.stop_motors()
        else:
            if self.estop_active:
                self.get_logger().info("[E-STOP] /agv_estop cleared — /cmd_vel unlocked.")
            self.estop_active = False
            self._safety_fault_state = None
            if self.motor_stall_latched:
                self.get_logger().info(
                    f"[SAFETY: MOTOR_STALL] /agv_estop False received — clearing latched {self.motor_stall_side} stall."
                )
            self.motor_stall_latched = False
            self.motor_stall_side = None
            self._last_motor_fault_payload = None
            self._last_motor_fault_pub_sec = None
            self._stall_elapsed = {'left': 0.0, 'right': 0.0}

    def cmd_vel_callback(self, msg: Twist):
        vx = float(msg.linear.x)
        wz = float(msg.angular.z)
        if not (math.isfinite(vx) and math.isfinite(wz)):
            self._watchdog_stopped = True
            self.stop_motors()
            return
        if self.estop_active or self.motor_stall_latched or self._safety_fault_state is not None:
            self._watchdog_stopped = True
            self.stop_motors()
            return

        now = self.get_clock().now()
        self.last_cmd_time = now

        eff_v_max = self._eff_max_linear_speed()
        vx = _clip(vx, -eff_v_max, eff_v_max)
        max_w = max(0.0, float(self.max_angular_speed))
        wz = _clip(wz, -max_w, max_w)

        if abs(vx) < 0.005 and abs(wz) < 0.005:
            self._watchdog_stopped = True
            self.stop_motors()
            return

        self._watchdog_stopped = False
        self.target_vx = vx
        self.target_wz = wz

    # ── 50 Hz Odometry & Watchdog Loop ─────────────────────────────────────
    def update_odometry(self):
        current_time = self.get_clock().now()
        dt = (current_time - self.last_odom_time).nanoseconds / 1e9

        if dt <= 0.0:
            return
        dt_ctrl = min(dt, 0.25)

        # Watchdog check: halt active motion once when /cmd_vel stream drops
        active_cmd_timeout = (
            min(self.cmd_timeout, self.nav_cmd_vel_timeout) if self._nav_active else self.cmd_timeout
        )
        time_since_cmd = (current_time - self.last_cmd_time).nanoseconds / 1e9
        timed_out = (time_since_cmd > active_cmd_timeout)
        if timed_out:
            was_moving = (
                self.active_duty_l > 0.0 or self.active_duty_r > 0.0 or
                abs(self.target_vx) >= 0.005 or abs(self.target_wz) >= 0.005
            )
            if was_moving or not self._watchdog_stopped:
                self.stop_motors()
                self._watchdog_stopped = True
                if was_moving:
                    self.get_logger().warn(
                        f"[WATCHDOG] /cmd_vel silent for {time_since_cmd:.2f}s (> {active_cmd_timeout:.2f}s); motors halted."
                    )

        # Capture encoder deltas atomically (swap channels if physically inverted)
        with self._enc_lock:
            if self.swap_encoders:
                cur_l = self.right_ticks
                cur_r = self.left_ticks
            else:
                cur_l = self.left_ticks
                cur_r = self.right_ticks

        delta_l = cur_l - self.prev_left_ticks
        delta_r = cur_r - self.prev_right_ticks

        self.prev_left_ticks = cur_l
        self.prev_right_ticks = cur_r

        # 50 Hz per-wheel motor-stall / encoder-disconnect detection
        if (
            (not self.mock_mode or self.enable_stall_detection_in_mock)
            and not timed_out
            and not self.estop_active
            and not self.motor_stall_latched
        ):
            wheel_checks = (
                ('left', self.active_duty_l, delta_l),
                ('right', self.active_duty_r, delta_r),
            )
            for side, duty, delta in wheel_checks:
                if duty > self.stall_duty_threshold and delta == 0:
                    self._stall_elapsed[side] += dt_ctrl
                else:
                    self._stall_elapsed[side] = 0.0

            for side, duty, _ in wheel_checks:
                if self._stall_elapsed[side] > self.stall_timeout:
                    self.motor_stall_latched = True
                    self.motor_stall_side = side
                    fault_duty = duty
                    fault_dur = self._stall_elapsed[side]
                    self.stop_motors()
                    now_sec_fault = current_time.nanoseconds / 1e9
                    fault_msg = String()
                    fault_msg.data = json.dumps({
                        'fault': 'MOTOR_STALL',
                        'side': side,
                        'duty_pct': round(float(fault_duty), 2),
                        'delta_ticks': 0,
                        'stall_sec': round(float(fault_dur), 3),
                        'timestamp': round(now_sec_fault, 3),
                    })
                    self._last_motor_fault_payload = fault_msg.data
                    self._last_motor_fault_pub_sec = now_sec_fault
                    self.motor_fault_pub.publish(fault_msg)
                    self.get_logger().error(
                        f"[SAFETY: MOTOR_STALL] {side} wheel duty={fault_duty:.1f}% "
                        f"(> {self.stall_duty_threshold:.1f}%) with delta_ticks=0 for "
                        f"{fault_dur:.3f}s (> {self.stall_timeout:.2f}s); motors halted & latched."
                    )
                    break

        now_sec = current_time.nanoseconds / 1e9
        if (
            self.motor_stall_latched
            and self._last_motor_fault_payload is not None
            and (
                self._last_motor_fault_pub_sec is None
                or (now_sec - self._last_motor_fault_pub_sec) >= 1.0
            )
        ):
            self._last_motor_fault_pub_sec = now_sec
            reannounce_msg = String()
            reannounce_msg.data = self._last_motor_fault_payload
            self.motor_fault_pub.publish(reannounce_msg)

        # Distance traveled by each wheel
        d_left = delta_l * self.meters_per_tick
        d_right = delta_r * self.meters_per_tick

        d_center = (d_right + d_left) / 2.0
        if self.invert_odom_linear:
            d_center = -d_center

        delta_theta = (d_right - d_left) / self.L
        if self.invert_odom_yaw:
            delta_theta = -delta_theta

        # Runge-Kutta 2nd Order Odometry Integration
        self.x += d_center * math.cos(self.theta + delta_theta / 2.0)
        self.y += d_center * math.sin(self.theta + delta_theta / 2.0)
        self.theta = math.atan2(math.sin(self.theta + delta_theta), math.cos(self.theta + delta_theta))

        # Velocities in verified kinematic robot frame (invariant to encoder channel inversion/swap)
        vx = d_center / dt_ctrl
        wz = delta_theta / dt_ctrl
        v_l_meas = vx - (wz * self.L / 2.0)
        v_r_meas = vx + (wz * self.L / 2.0)
        self._wheel_pi['left']['v_filt'] = 0.45 * v_l_meas + 0.55 * self._wheel_pi['left']['v_filt']
        self._wheel_pi['right']['v_filt'] = 0.45 * v_r_meas + 0.55 * self._wheel_pi['right']['v_filt']

        # 50 Hz Closed-loop per-wheel PI velocity control
        if (
            not timed_out
            and not self.estop_active
            and not self.motor_stall_latched
            and self._safety_fault_state is None
        ):
            self._apply_closed_loop_motors(dt_ctrl, now_sec)

        # Orientation Quaternion
        q = euler_to_quaternion(self.theta)

        # Build Odometry message
        odom = Odometry()
        odom.header.stamp = current_time.to_msg()
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation = q

        # Covariance matrices (x, y, z, roll, pitch, yaw)
        odom.pose.covariance = [
            0.001, 0.0,   0.0, 0.0, 0.0, 0.0,
            0.0,   0.001, 0.0, 0.0, 0.0, 0.0,
            0.0,   0.0,   1e6, 0.0, 0.0, 0.0,
            0.0,   0.0,   0.0, 1e6, 0.0, 0.0,
            0.0,   0.0,   0.0, 0.0, 1e6, 0.0,
            0.0,   0.0,   0.0, 0.0, 0.0, 0.01
        ]

        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = 0.0
        odom.twist.twist.linear.z = 0.0
        odom.twist.twist.angular.x = 0.0
        odom.twist.twist.angular.y = 0.0
        odom.twist.twist.angular.z = wz

        wz_cov = min(
            self.odom_vyaw_cov_max,
            max(
                self.odom_vyaw_cov_base,
                self.odom_vyaw_cov_base + self.odom_vyaw_cov_turn_gain * (wz * wz),
            ),
        )
        odom.twist.covariance = [
            0.001, 0.0,   0.0, 0.0, 0.0, 0.0,
            0.0,   0.001, 0.0, 0.0, 0.0, 0.0,
            0.0,   0.0,   1e6, 0.0, 0.0, 0.0,
            0.0,   0.0,   0.0, 1e6, 0.0, 0.0,
            0.0,   0.0,   0.0, 0.0, 1e6, 0.0,
            0.0,   0.0,   0.0, 0.0, 0.0, float(wz_cov)
        ]

        self.odom_pub.publish(odom)

        # Broadcast JointState so robot_state_publisher articulates wheel transforms in RViz
        self._wheel_pos_l += (d_center - delta_theta * self.L * 0.5) / self.r
        self._wheel_pos_r += (d_center + delta_theta * self.L * 0.5) / self.r
        js = JointState()
        js.header.stamp = current_time.to_msg()
        js.header.frame_id = self.base_frame
        js.name = ['left_wheel_joint', 'right_wheel_joint']
        js.position = [
            self._wheel_pos_l,
            self._wheel_pos_r,
        ]
        js.velocity = [
            v_l_meas / self.r,
            v_r_meas / self.r,
        ]
        self.joint_pub.publish(js)

        # Optional TF Broadcast (odom -> base_link)
        if self.publish_tf and self.tf_broadcaster:
            t = TransformStamped()
            t.header.stamp = current_time.to_msg()
            t.header.frame_id = self.odom_frame
            t.child_frame_id = self.base_frame
            t.transform.translation.x = self.x
            t.transform.translation.y = self.y
            t.transform.translation.z = 0.0
            t.transform.rotation = q
            self.tf_broadcaster.sendTransform(t)

        # Throttled motor telemetry JSON (default 20 Hz) for run_logger & ML feedforward training
        now_sec = current_time.nanoseconds / 1e9
        if (now_sec - self._last_telemetry_sec) >= (self._telemetry_period - 1e-4):
            self._last_telemetry_sec = now_sec
            tel_msg = String()
            tel_msg.data = json.dumps({
                'v_tgt_l': round(float(self.target_v_l), 4),
                'v_tgt_r': round(float(self.target_v_r), 4),
                'v_meas_l': round(float(self._wheel_pi['left']['v_filt']), 4),
                'v_meas_r': round(float(self._wheel_pi['right']['v_filt']), 4),
                'duty_l': round(float(self.active_duty_l), 3),
                'duty_r': round(float(self.active_duty_r), 3),
                'ff_l': round(float(self._wheel_pi['left']['last_ff']), 3),
                'ff_r': round(float(self._wheel_pi['right']['last_ff']), 3),
                'integ_l': round(float(self._wheel_pi['left']['integ']), 5),
                'integ_r': round(float(self._wheel_pi['right']['integ']), 5),
                'ml_ff_active': bool(self.ml_ff_active),
                'wz_meas': round(float(self._last_wz_meas), 4),
                'wz_trim': round(float(self._last_wz_trim), 4),
                'imu_wz_active': bool(self._imu_wz_active),
                'sat_coupled': bool(self._last_sat_coupled),
                'stall_latched': bool(self.motor_stall_latched),
                'stall_side': self.motor_stall_side,
                'hurdle_boost_active': bool(self._hurdle_boost_active),
                'effective_pwm_cap': round(float(self._effective_pwm_cap), 2),
                'hurdle_boost_reason': str(self._hurdle_boost_reason),
                'imu_pitch_rad': round(float(self._imu_pitch_rad), 4),
                'scurve_vx': round(float(self._scurve_vx), 4),
                'scurve_wz': round(float(self._scurve_wz), 4),
            })
            self.motor_telemetry_pub.publish(tel_msg)

        self.last_odom_time = current_time

    def destroy_node(self):
        self.stop_motors()
        if not self.mock_mode and self.chip is not None:
            for cb in self.callbacks:
                try:
                    cb.cancel()
                except Exception:
                    pass
            try:
                self.lgpio.gpiochip_close(self.chip)
            except Exception:
                pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = AMRHardwareDriveNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        try:
            node.get_logger().info("Shutting down AMR Hardware Drive Node...")
        except Exception:
            pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

