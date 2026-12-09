"""ROS 2 S-curve velocity smoother node for differential-drive AGV control.

Subscribes to ``cmd_vel_in`` (geometry_msgs/Twist), ``/agv_estop``
(std_msgs/Bool), and ``/agv_state`` (std_msgs/String), applies a 3rd-order
jerk-limited S-curve filter with a 70% speed cap (``speed_cap_ratio *
max_linear_speed``), and publishes smoothed commands to ``cmd_vel_out`` at
``smoothing_frequency`` (default 25.0 Hz).
"""

import math
import time
from typing import FrozenSet

from geometry_msgs.msg import Twist
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String

from agv_navigation.scurve_profiler import DifferentialSCurveFilter, SCurveLimits

HALT_STATES: FrozenSet[str] = frozenset({
    'YIELDING',
    'ESTOP',
    'OBSTACLE_BLOCKED',
    'MOTOR_STALL',
    'WHEEL_SLIP',
    'MAP_MISMATCH',
})

ACTIVE_NAV_STATES: FrozenSet[str] = frozenset({
    'NAVIGATING',
    'PLANNING',
    'DETOURING',
    'RE_ROUTING',
    'RECOVERY',
    'RECOVERING',
})


def _clip(value: float, low: float, high: float) -> float:
    """Clamp ``value`` into ``[low, high]``."""
    if value < low:
        return low
    if value > high:
        return high
    return value


class SCurveSmootherNode(Node):
    """ROS 2 node wrapping ``DifferentialSCurveFilter`` with safety interlocks."""

    def __init__(self, **kwargs) -> None:
        super().__init__('scurve_smoother', **kwargs)

        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', False)
        self.use_sim_time = bool(self.get_parameter('use_sim_time').value)

        # Canonical unscaled defaults (70% cap yields 0.196 m/s HW, 0.525 m/s Sim)
        default_v_max = 0.75 if self.use_sim_time else 0.28
        default_v_rev = 0.75 if self.use_sim_time else 0.28
        default_w_max = 1.80 if self.use_sim_time else 0.45
        default_accel_v = 0.60 if self.use_sim_time else 0.25
        default_decel_v = 0.90 if self.use_sim_time else 0.40
        default_jerk_v = 2.50 if self.use_sim_time else 1.20
        default_accel_w = 1.60 if self.use_sim_time else 0.80
        default_decel_w = 2.40 if self.use_sim_time else 1.20
        default_jerk_w = 6.00 if self.use_sim_time else 3.00

        self.declare_parameter('smoothing_frequency', 25.0)
        self.declare_parameter('speed_cap_ratio', 0.70)
        self.declare_parameter('max_linear_speed', default_v_max)
        self.declare_parameter('max_reverse_speed', default_v_rev)
        self.declare_parameter('max_angular_speed', default_w_max)
        self.declare_parameter('accel_lim_v', default_accel_v)
        self.declare_parameter('decel_lim_v', default_decel_v)
        self.declare_parameter('jerk_lim_v', default_jerk_v)
        self.declare_parameter('accel_lim_w', default_accel_w)
        self.declare_parameter('decel_lim_w', default_decel_w)
        self.declare_parameter('jerk_lim_w', default_jerk_w)
        self.declare_parameter('cmd_timeout_sec', 0.60)
        self.declare_parameter('active_nav_timeout_sec', 0.45)
        self.declare_parameter('bypass_on_zero_cmd', True)

        self.smoothing_frequency = max(
            1.0, float(self.get_parameter('smoothing_frequency').value)
        )
        self.speed_cap_ratio = _clip(
            float(self.get_parameter('speed_cap_ratio').value), 0.0, 1.0
        )
        self.max_linear_speed = max(
            0.0, float(self.get_parameter('max_linear_speed').value)
        )
        self.max_reverse_speed = max(
            0.0, float(self.get_parameter('max_reverse_speed').value)
        )
        self.max_angular_speed = max(
            0.0, float(self.get_parameter('max_angular_speed').value)
        )
        self.accel_lim_v = max(0.0, float(self.get_parameter('accel_lim_v').value))
        self.decel_lim_v = max(0.0, float(self.get_parameter('decel_lim_v').value))
        self.jerk_lim_v = max(0.0, float(self.get_parameter('jerk_lim_v').value))
        self.accel_lim_w = max(0.0, float(self.get_parameter('accel_lim_w').value))
        self.decel_lim_w = max(0.0, float(self.get_parameter('decel_lim_w').value))
        self.jerk_lim_w = max(0.0, float(self.get_parameter('jerk_lim_w').value))
        self.cmd_timeout_sec = max(
            0.05, float(self.get_parameter('cmd_timeout_sec').value)
        )
        self.active_nav_timeout_sec = max(
            0.05, float(self.get_parameter('active_nav_timeout_sec').value)
        )
        self.bypass_on_zero_cmd = bool(
            self.get_parameter('bypass_on_zero_cmd').value
        )

        v_limits, w_limits = self._build_limits()
        self._filter = DifferentialSCurveFilter(v_limits=v_limits, w_limits=w_limits)

        # Runtime command & safety interlock state
        self._v_ref: float = 0.0
        self._w_ref: float = 0.0
        self._estop_active: bool = False
        self._agv_state: str = 'IDLE'
        self._zero_cmd_active: bool = True
        self._has_cmd: bool = False
        self._last_cmd_ros_time: float = 0.0
        self._last_cmd_wall_time: float = 0.0
        self._last_tick_ros_time: float = 0.0
        self._last_invalid_log_time: float = 0.0

        # Publishers & Subscribers
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel_out', 10)
        self.cmd_sub = self.create_subscription(
            Twist, 'cmd_vel_in', self._cmd_vel_callback, 10
        )
        self.estop_sub = self.create_subscription(
            Bool, '/agv_estop', self._estop_callback, 10
        )
        self.state_sub = self.create_subscription(
            String, '/agv_state', self._agv_state_callback, 10
        )

        self.add_on_set_parameters_callback(self._on_set_parameters)
        self.timer = self.create_timer(
            1.0 / self.smoothing_frequency, self._timer_callback
        )

        self.get_logger().info(
            f'S-Curve Smoother active at {self.smoothing_frequency:.1f} Hz '
            f'(v_cap={self._effective_v_cap():.3f} m/s, '
            f'v_min={self._effective_v_min():.3f} m/s, '
            f'w_max={self.max_angular_speed:.3f} rad/s, '
            f'cap_ratio={self.speed_cap_ratio:.2f}).'
        )

    def _now_sec(self) -> float:
        """Return current ROS clock time in seconds (sim-time aware)."""
        return self.get_clock().now().nanoseconds * 1e-9

    def _effective_v_cap(self) -> float:
        """Return maximum forward linear speed after applying speed_cap_ratio."""
        return self.speed_cap_ratio * self.max_linear_speed

    def _effective_v_min(self) -> float:
        """Return minimum linear speed bounded by -v_cap and max_reverse_speed."""
        v_cap = self._effective_v_cap()
        rev_cap = min(v_cap, self.speed_cap_ratio * self.max_reverse_speed)
        return -rev_cap

    def _build_limits(self) -> tuple[SCurveLimits, SCurveLimits]:
        """Construct ``SCurveLimits`` for linear and angular axes."""
        v_limits = SCurveLimits(
            v_min=self._effective_v_min(),
            v_max=self._effective_v_cap(),
            accel_max=self.accel_lim_v,
            decel_max=self.decel_lim_v,
            jerk_max=self.jerk_lim_v,
        )
        w_limits = SCurveLimits(
            v_min=-self.max_angular_speed,
            v_max=self.max_angular_speed,
            accel_max=self.accel_lim_w,
            decel_max=self.decel_lim_w,
            jerk_max=self.jerk_lim_w,
        )
        return v_limits, w_limits

    def publish_zero(self) -> None:
        """Immediately publish a zero velocity Twist on ``cmd_vel_out``."""
        self.cmd_pub.publish(Twist())

    def _estop_callback(self, msg: Bool) -> None:
        """Latch or release emergency stop; True resets S-curve and stops motors."""
        if bool(msg.data):
            if not self._estop_active:
                self.get_logger().warn('E-STOP asserted: resetting S-curve to zero.')
            self._estop_active = True
            self._v_ref = 0.0
            self._w_ref = 0.0
            self._zero_cmd_active = True
            self._filter.reset(0.0, 0.0)
            self.publish_zero()
        else:
            if self._estop_active:
                self.get_logger().info('E-STOP cleared: awaiting fresh cmd_vel_in.')
            self._estop_active = False

    def _agv_state_callback(self, msg: String) -> None:
        """Track AGV state; YIELDING/ESTOP/OBSTACLE_BLOCKED reset S-curve."""
        state = msg.data.strip().upper()
        if not state:
            return
        prev_state = self._agv_state
        self._agv_state = state
        if state in HALT_STATES:
            if prev_state != state:
                self.get_logger().info(
                    f'AGV state {state}: resetting S-curve and halting output.'
                )
            self._v_ref = 0.0
            self._w_ref = 0.0
            self._zero_cmd_active = True
            self._filter.reset(0.0, 0.0)
            self.publish_zero()

    def _cmd_vel_callback(self, msg: Twist) -> None:
        """Accept incoming Twist command, enforce caps, and handle zero stop."""
        v_in = float(msg.linear.x)
        w_in = float(msg.angular.z)
        self._last_cmd_ros_time = self._now_sec()
        self._last_cmd_wall_time = time.monotonic()
        self._has_cmd = True

        if not (math.isfinite(v_in) and math.isfinite(w_in)):
            now_mono = time.monotonic()
            if now_mono - self._last_invalid_log_time >= 1.0:
                self.get_logger().warn(
                    'Non-finite cmd_vel_in received; forcing emergency zero stop.'
                )
                self._last_invalid_log_time = now_mono
            self._v_ref = 0.0
            self._w_ref = 0.0
            self._zero_cmd_active = True
            self._filter.reset(0.0, 0.0)
            self.publish_zero()
            return

        if self._estop_active or self._agv_state in HALT_STATES:
            self._v_ref = 0.0
            self._w_ref = 0.0
            self._zero_cmd_active = True
            self._filter.reset(0.0, 0.0)
            return

        is_zero_cmd = abs(v_in) < 1e-4 and abs(w_in) < 1e-4
        self._zero_cmd_active = is_zero_cmd
        if is_zero_cmd and self.bypass_on_zero_cmd:
            self._v_ref = 0.0
            self._w_ref = 0.0
            self._filter.reset(0.0, 0.0)
            self.publish_zero()
            return

        self._v_ref = _clip(v_in, self._effective_v_min(), self._effective_v_cap())
        self._w_ref = _clip(w_in, -self.max_angular_speed, self.max_angular_speed)

    def _is_cmd_timed_out(self) -> bool:
        """Return True if no cmd_vel_in was received within the active watchdog."""
        if not self._has_cmd:
            return True
        timeout = (
            self.active_nav_timeout_sec
            if self._agv_state in ACTIVE_NAV_STATES
            else self.cmd_timeout_sec
        )
        now_ros = self._now_sec()
        if now_ros > 0.0 and self._last_cmd_ros_time > 0.0:
            elapsed = now_ros - self._last_cmd_ros_time
        else:
            elapsed = time.monotonic() - self._last_cmd_wall_time
        return elapsed > timeout

    def _timer_callback(self) -> None:
        """Step S-curve filter and publish bounded Twist on ``cmd_vel_out``."""
        now_ros = self._now_sec()
        nominal_dt = 1.0 / max(1.0, self.smoothing_frequency)
        if (
            now_ros > 0.0
            and self._last_tick_ros_time > 0.0
            and now_ros > self._last_tick_ros_time
        ):
            dt = _clip(
                now_ros - self._last_tick_ros_time,
                1e-4,
                max(0.25, 2.5 * nominal_dt),
            )
        else:
            dt = nominal_dt
        if now_ros > 0.0:
            self._last_tick_ros_time = now_ros

        timed_out = self._is_cmd_timed_out()
        if timed_out:
            self._v_ref = 0.0
            self._w_ref = 0.0

        bypass = (
            self._estop_active
            or (self._agv_state in HALT_STATES)
            or timed_out
            or (self.bypass_on_zero_cmd and self._zero_cmd_active)
        )

        v_out, w_out = self._filter.step(self._v_ref, self._w_ref, dt, bypass=bypass)
        v_out = _clip(v_out, self._effective_v_min(), self._effective_v_cap())
        w_out = _clip(w_out, -self.max_angular_speed, self.max_angular_speed)

        out_msg = Twist()
        out_msg.linear.x = float(v_out)
        out_msg.angular.z = float(w_out)
        self.cmd_pub.publish(out_msg)

    def _on_set_parameters(self, params) -> SetParametersResult:
        """Validate and apply dynamic parameter updates to S-curve limits."""
        non_negative_floats = {
            'max_linear_speed',
            'max_reverse_speed',
            'max_angular_speed',
            'accel_lim_v',
            'decel_lim_v',
            'jerk_lim_v',
            'accel_lim_w',
            'decel_lim_w',
            'jerk_lim_w',
        }
        positive_floats = {
            'smoothing_frequency': 1.0,
            'cmd_timeout_sec': 0.05,
            'active_nav_timeout_sec': 0.05,
        }

        freq_changed = False
        for param in params:
            name = param.name
            val = param.value
            if name == 'speed_cap_ratio':
                fval = float(val)
                if not math.isfinite(fval) or fval < 0.0 or fval > 1.0:
                    return SetParametersResult(
                        successful=False,
                        reason='speed_cap_ratio must be within [0.0, 1.0]',
                    )
                self.speed_cap_ratio = fval
            elif name in non_negative_floats:
                fval = float(val)
                if not math.isfinite(fval) or fval < 0.0:
                    return SetParametersResult(
                        successful=False,
                        reason=f'{name} must be finite and >= 0.0',
                    )
                setattr(self, name, fval)
            elif name in positive_floats:
                fval = float(val)
                min_val = positive_floats[name]
                if not math.isfinite(fval) or fval < min_val:
                    return SetParametersResult(
                        successful=False,
                        reason=f'{name} must be finite and >= {min_val}',
                    )
                setattr(self, name, fval)
                if name == 'smoothing_frequency':
                    freq_changed = True
            elif name == 'bypass_on_zero_cmd':
                self.bypass_on_zero_cmd = bool(val)

        v_limits, w_limits = self._build_limits()
        self._filter.update_limits(v_limits=v_limits, w_limits=w_limits)
        if freq_changed:
            self.timer.cancel()
            self.timer = self.create_timer(
                1.0 / self.smoothing_frequency, self._timer_callback
            )
        return SetParametersResult(successful=True)


def main(args=None) -> None:
    """Entrypoint for the ``scurve_smoother`` ROS 2 node."""
    rclpy.init(args=args)
    node = SCurveSmootherNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.publish_zero()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
