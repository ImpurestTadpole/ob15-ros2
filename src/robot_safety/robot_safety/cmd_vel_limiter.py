#!/usr/bin/env python3
"""
cmd_vel_limiter.py — Velocity limiter with watchdog and E-stop.

Sits between command publishers (Nav2, bridge, voice) and the wheel driver.

  Multiple publishers ─┐
   /cmd_vel_raw ───────┼──────► [cmd_vel_limiter] ─► /cmd_vel ─► kiwi_drive_node
   /cmd_vel_nav ───────┤
   /cmd_vel_bridge ────┘

Subscribes:
  /cmd_vel_raw     geometry_msgs/Twist   any command publisher writes here
  /e_stop          std_msgs/Bool         hardware E-stop state (true = E-stop active)

Services:
  ~/set_active     std_srvs/SetBool      enable/disable limiter (default enabled)

Publishes:
  /cmd_vel         geometry_msgs/Twist   clipped, watchdog-gated output

Parameters:
  max_linear_vel       (default 0.3 m/s)   linear x and y individually clipped
  max_angular_vel      (default 1.0 rad/s) angular z clipped
  max_linear_accel     (default 0.5 m/s²)  rate-limit (slew rate)
  max_angular_accel    (default 2.0 rad/s²) rate-limit (slew rate)
  watchdog_timeout_s   (default 0.5 s)     stop if no input for this duration
  publish_rate_hz      (default 30.0 Hz)   output rate
  use_estop            (default true)      subscribe to /e_stop and gate on it
  estop_unknown_stops  (default true)      until the first /e_stop message, hold the base still (unknown = stopped)
  estop_timeout_s      (default 1.0 s)     no /e_stop for this long (safety_monitor publishes at 10 Hz): hold the base still; 0 = never

Design notes:
  - Watchdog: if no /cmd_vel_raw message arrives within watchdog_timeout_s,
    the output is forced to zero until commands resume.
  - Slew rate limit: prevents jerky motion when policies issue large step changes.
  - E-stop: when /e_stop is true, output is forced to zero regardless of input. It is also forced to zero while the e-stop state is UNKNOWN (nothing heard
    yet since this node started) and when /e_stop has gone silent (see limiter_logic.py): only a fresh /e_stop = false lets commands through.
  - The limiter publishes at a fixed rate, independent of input rate. This
    smooths out variable-rate sources (Nav2 ~20Hz, policy ~30Hz).

For full XLerobot: this node is the safety floor when Nav2 is bypassed during
policy execution (per architecture.md). The bridge writes to /cmd_vel_raw, this
node clips and gates, and the wheel driver only ever sees /cmd_vel.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
from std_srvs.srv import SetBool

from robot_safety.limiter_logic import estop_gate


class CmdVelLimiter(Node):
    def __init__(self, **node_kwargs):                # node_kwargs: parameter_overrides etc. (tests); the launch file never passes any
        super().__init__('cmd_vel_limiter', **node_kwargs)

        # ── Parameters ────────────────────────────────────────────────────
        self.declare_parameter('max_linear_vel', 0.3)
        self.declare_parameter('max_angular_vel', 1.0)
        self.declare_parameter('max_linear_accel', 0.5)
        self.declare_parameter('max_angular_accel', 2.0)
        self.declare_parameter('watchdog_timeout_s', 0.5)
        self.declare_parameter('publish_rate_hz', 30.0)
        self.declare_parameter('use_estop', True)
        self.declare_parameter('input_topic', '/cmd_vel_raw')
        self.declare_parameter('output_topic', '/cmd_vel')
        self.declare_parameter('estop_topic', '/e_stop')
        self.declare_parameter('estop_unknown_stops', True)
        self.declare_parameter('estop_timeout_s', 1.0)

        self.max_lin = self.get_parameter('max_linear_vel').value
        self.max_ang = self.get_parameter('max_angular_vel').value
        self.max_lin_accel = self.get_parameter('max_linear_accel').value
        self.max_ang_accel = self.get_parameter('max_angular_accel').value
        self.watchdog_timeout = self.get_parameter('watchdog_timeout_s').value
        self.use_estop = self.get_parameter('use_estop').value
        rate = self.get_parameter('publish_rate_hz').value

        # ── State ─────────────────────────────────────────────────────────
        self.latest_cmd = Twist()           # most recent input
        self.published_cmd = Twist()        # most recent published output (for slew limit)
        self.last_input_time = self.get_clock().now()
        self.estop_active = False
        self.estop_heard: float | None = None     # monotonic-ish node time (s) of the last /e_stop message
        self.estop_hold_why = ''                  # why the e-stop gate is holding the base, for the log
        self.active = True                  # can be disabled via service

        # ── Pub/Sub/Service ───────────────────────────────────────────────
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        self.cmd_sub = self.create_subscription(
            Twist,
            self.get_parameter('input_topic').value,
            self._on_cmd,
            qos,
        )
        self.cmd_pub = self.create_publisher(
            Twist,
            self.get_parameter('output_topic').value,
            qos,
        )
        if self.use_estop:
            self.estop_sub = self.create_subscription(
                Bool,
                self.get_parameter('estop_topic').value,
                self._on_estop,
                qos,
            )

        self.set_active_srv = self.create_service(
            SetBool,
            '~/set_active',
            self._on_set_active,
        )

        # ── Periodic publish ──────────────────────────────────────────────
        self.timer = self.create_timer(1.0 / rate, self._publish_tick)
        self._dt = 1.0 / rate

        self.get_logger().info(
            f'cmd_vel_limiter ready: '
            f'max_lin={self.max_lin}m/s, max_ang={self.max_ang}rad/s, '
            f'watchdog={self.watchdog_timeout}s, rate={rate}Hz, '
            f'E-stop={"enabled" if self.use_estop else "disabled"}'
        )

    def _on_cmd(self, msg: Twist):
        """Receive a raw cmd_vel; cache it for the next publish tick."""
        self.latest_cmd = msg
        self.last_input_time = self.get_clock().now()

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def _on_estop(self, msg: Bool):
        self.estop_heard = self._now_s()
        if msg.data and not self.estop_active:
            self.get_logger().warn('E-stop activated — forcing /cmd_vel to zero')
        elif self.estop_active and not msg.data:
            self.get_logger().info('E-stop cleared')
        self.estop_active = msg.data

    def _on_set_active(self, request, response):
        self.active = request.data
        response.success = True
        response.message = f'active={self.active}'
        if not self.active:
            self.get_logger().warn('Limiter disabled — output forced to zero')
        return response

    def _publish_tick(self):
        """Compute and publish the limited cmd_vel."""
        target = Twist()

        # 1. Determine target velocity
        hold, why = estop_gate(
            self.use_estop, self.estop_active, self.estop_heard, self._now_s(),
            bool(self.get_parameter('estop_unknown_stops').value), float(self.get_parameter('estop_timeout_s').value),
        )
        if why != self.estop_hold_why:
            if hold and why != 'e-stop latched':              # a latched e-stop is already logged by _on_estop
                self.get_logger().warn(f'holding the base still: {why}')
            elif not hold and self.estop_hold_why not in ('', 'e-stop latched'):
                self.get_logger().info('/e_stop heard and clear: commands pass again')
            self.estop_hold_why = why
        if not self.active or hold:
            # Forced zero
            target.linear.x = 0.0
            target.linear.y = 0.0
            target.angular.z = 0.0
        else:
            # Check watchdog
            now = self.get_clock().now()
            age = (now - self.last_input_time).nanoseconds / 1e9
            if age > self.watchdog_timeout:
                # No recent input — stop
                target.linear.x = 0.0
                target.linear.y = 0.0
                target.angular.z = 0.0
            else:
                # Clip to magnitude limits
                target.linear.x = self._clip(self.latest_cmd.linear.x, self.max_lin)
                target.linear.y = self._clip(self.latest_cmd.linear.y, self.max_lin)
                target.angular.z = self._clip(self.latest_cmd.angular.z, self.max_ang)

        # 2. Apply slew rate (limit how fast cmd can change)
        max_dlin = self.max_lin_accel * self._dt
        max_dang = self.max_ang_accel * self._dt

        out = Twist()
        out.linear.x = self._slew(
            self.published_cmd.linear.x, target.linear.x, max_dlin
        )
        out.linear.y = self._slew(
            self.published_cmd.linear.y, target.linear.y, max_dlin
        )
        out.angular.z = self._slew(
            self.published_cmd.angular.z, target.angular.z, max_dang
        )

        # 3. Publish
        self.cmd_pub.publish(out)
        self.published_cmd = out

    @staticmethod
    def _clip(val: float, limit: float) -> float:
        return max(-limit, min(limit, val))

    @staticmethod
    def _slew(current: float, target: float, max_delta: float) -> float:
        """Return current moved toward target by at most max_delta."""
        delta = target - current
        if abs(delta) <= max_delta:
            return target
        return current + math.copysign(max_delta, delta)


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelLimiter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Send a final zero before exit (best-effort -- context may already be
        # shut down if launch's SIGINT handler raced ahead of us here).
        if rclpy.ok():
            try:
                node.cmd_pub.publish(Twist())
            except Exception:
                pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
