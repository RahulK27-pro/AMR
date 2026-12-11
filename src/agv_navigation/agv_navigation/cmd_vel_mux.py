"""ROS 2 /cmd_vel priority multiplexer for manual teleop vs autonomous explore.

Arbitrates between high-priority manual teleop commands (``/cmd_vel_teleop``)
and low-priority autonomous exploration commands (``/cmd_vel_explore``), while
enforcing immediate suppression on ``/explore/resume == False`` and immediate
zero-velocity blocking on ``/agv_estop == True``.
"""

import math
import time
from typing import Optional

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool


def _copy_twist(msg: Optional[Twist]) -> Twist:
    """Return a sanitized copy of ``msg``; non-finite values yield zero Twist."""
    out = Twist()
    if msg is None:
        return out
    vals = (
        float(msg.linear.x),
        float(msg.linear.y),
        float(msg.linear.z),
        float(msg.angular.x),
        float(msg.angular.y),
        float(msg.angular.z),
    )
    if not all(math.isfinite(v) for v in vals):
        return out
    out.linear.x, out.linear.y, out.linear.z = vals[0], vals[1], vals[2]
    out.angular.x, out.angular.y, out.angular.z = vals[3], vals[4], vals[5]
    return out


class CmdVelMuxNode(Node):
    """Priority /cmd_vel multiplexer separating manual teleop and explore."""

    def __init__(self, **kwargs) -> None:
        super().__init__('cmd_vel_mux', **kwargs)

        self.declare_parameter('teleop_topic', '/cmd_vel_teleop')
        self.declare_parameter('explore_topic', '/cmd_vel_explore')
        self.declare_parameter('output_topic', '/cmd_vel')
        self.declare_parameter('explore_resume_topic', '/explore/resume')
        self.declare_parameter('estop_topic', '/agv_estop')
        self.declare_parameter('teleop_timeout_sec', 1.2)
        self.declare_parameter('publish_zero_on_pause', True)

        self.teleop_topic = str(self.get_parameter('teleop_topic').value)
        self.explore_topic = str(self.get_parameter('explore_topic').value)
        self.output_topic = str(self.get_parameter('output_topic').value)
        self.explore_resume_topic = str(self.get_parameter('explore_resume_topic').value)
        self.estop_topic = str(self.get_parameter('estop_topic').value)
        self.teleop_timeout_sec = max(
            0.0, float(self.get_parameter('teleop_timeout_sec').value)
        )
        self.publish_zero_on_pause = bool(
            self.get_parameter('publish_zero_on_pause').value
        )

        self._estop_active: bool = False
        self._explore_paused: bool = False
        self._last_teleop_time: Optional[float] = None
        self._last_teleop_twist: Twist = Twist()

        self.cmd_pub = self.create_publisher(Twist, self.output_topic, 10)
        self.teleop_sub = self.create_subscription(
            Twist, self.teleop_topic, self._teleop_callback, 10
        )
        self.explore_sub = self.create_subscription(
            Twist, self.explore_topic, self._explore_callback, 10
        )
        self.explore_resume_sub = self.create_subscription(
            Bool, self.explore_resume_topic, self._explore_resume_callback, 10
        )
        self.estop_sub = self.create_subscription(
            Bool, self.estop_topic, self._estop_callback, 10
        )

        self.get_logger().info(
            f'cmd_vel_mux active: {self.teleop_topic} (prio, '
            f'timeout={self.teleop_timeout_sec:.2f}s) + {self.explore_topic} '
            f'-> {self.output_topic}'
        )

    def _now_sec(self) -> float:
        """Return current ROS clock time in seconds, falling back to monotonic."""
        now_ns = self.get_clock().now().nanoseconds
        if now_ns > 0:
            return now_ns * 1e-9
        return time.monotonic()

    def is_teleop_active(self, now_sec: Optional[float] = None) -> bool:
        """Return True while the latest teleop command is within the hold window."""
        if self._last_teleop_time is None:
            return False
        t = self._now_sec() if now_sec is None else float(now_sec)
        elapsed = t - self._last_teleop_time
        return 0.0 <= elapsed <= self.teleop_timeout_sec

    def arbitrate_twist(
        self,
        source: str,
        incoming: Optional[Twist],
        now_sec: Optional[float] = None,
    ) -> Optional[Twist]:
        """Pure arbitration helper for incoming teleop or explore Twist triggers.

        Args:
            source: ``'teleop'`` or ``'explore'``.
            incoming: Incoming ``Twist`` message.
            now_sec: Optional timestamp in seconds (defaults to node clock).

        Returns:
            ``Twist`` to publish on ``output_topic``, or ``None`` if suppressed.
        """
        t = self._now_sec() if now_sec is None else float(now_sec)

        if self._estop_active:
            return Twist()

        if source == 'teleop':
            sanitized = _copy_twist(incoming)
            self._last_teleop_time = t
            self._last_teleop_twist = sanitized
            return _copy_twist(sanitized)

        if source == 'explore':
            if self.is_teleop_active(t):
                # Hold manual teleop exclusively during the timeout window so
                # 20 Hz velocity_smoother / collision_monitor stops cannot bleed through.
                return None
            if self._explore_paused:
                return None
            return _copy_twist(incoming)

        raise ValueError(f'Unknown cmd_vel source: {source!r}')

    def select_cmd_vel(
        self,
        now_sec: Optional[float] = None,
        explore_twist: Optional[Twist] = None,
    ) -> Twist:
        """Pure state-based selector returning the effective output Twist."""
        t = self._now_sec() if now_sec is None else float(now_sec)
        if self._estop_active:
            return Twist()
        if self.is_teleop_active(t):
            return _copy_twist(self._last_teleop_twist)
        if self._explore_paused:
            return Twist()
        return _copy_twist(explore_twist)

    def _teleop_callback(self, msg: Twist, now_sec: Optional[float] = None) -> None:
        out = self.arbitrate_twist('teleop', msg, now_sec=now_sec)
        if out is not None:
            self.cmd_pub.publish(out)

    def _explore_callback(self, msg: Twist, now_sec: Optional[float] = None) -> None:
        out = self.arbitrate_twist('explore', msg, now_sec=now_sec)
        if out is not None:
            self.cmd_pub.publish(out)

    def _explore_resume_callback(
        self, msg: Bool, now_sec: Optional[float] = None
    ) -> None:
        paused = not bool(msg.data)
        was_paused = self._explore_paused
        self._explore_paused = paused
        if paused and not was_paused:
            if (
                self.publish_zero_on_pause
                and not self._estop_active
                and not self.is_teleop_active(now_sec)
            ):
                self.cmd_pub.publish(Twist())

    def _estop_callback(self, msg: Bool) -> None:
        active = bool(msg.data)
        self._estop_active = active
        if active:
            self._last_teleop_time = None
            self._last_teleop_twist = Twist()
            self.cmd_pub.publish(Twist())


def main(args=None) -> None:
    """Entrypoint for the ``cmd_vel_mux`` ROS 2 node."""
    rclpy.init(args=args)
    node = CmdVelMuxNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.cmd_pub.publish(Twist())
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

