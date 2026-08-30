#!/usr/bin/env python3
"""
safety_monitor.py — Higher-level safety monitor.

Watches for indications of collision or runaway motion, and triggers E-stop
if detected. Enabled by default (see safety.launch.py); expand detection
sources as more hardware becomes available to test with.

Detection sources:
  - IMU spike: linear acceleration above threshold suggests impact
  - IMU staleness: no IMU message within imu_timeout_s fails safe to E-stop
  - Self-collision: /self_collision (from self_collision_monitor, a MoveIt
    collision check against live joint_states) latches E-stop when true.
    Opt-in via require_self_collision_monitor -- if that node isn't
    launched (e.g. arms not attached yet), silence on this topic does NOT
    fail-safe, unlike the IMU.
  - Wheel current spike: motor stall against an obstacle (TODO)
  - Velocity mismatch: commanded velocity vs measured velocity disagreement (TODO)

Outputs:
  /e_stop  std_msgs/Bool   true = stop everything

This is the single authoritative /e_stop publisher -- other nodes (e.g.
self_collision_monitor) publish their own narrower topic and this node
folds it in, rather than also publishing /e_stop directly. See
robot_web_ui/README.md's "E-STOP" section for why two uncoordinated
publishers on one topic is a real bug.

Parameters:
  imu_topic                    default /imu
  cmd_vel_topic                default /cmd_vel
  odom_topic                   default /odom
  accel_threshold_m_s2         default 8.0  (about 0.8g — heavy bump)
  imu_timeout_s                default 0.5  (fail safe to E-stop if IMU goes silent)
  self_collision_topic         default /self_collision
  require_self_collision_monitor default False (fail safe if that topic goes silent too)
  self_collision_timeout_s     default 0.5
  velocity_mismatch_threshold  default 0.5 m/s for 1.0s sustained
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from std_srvs.srv import Trigger


class SafetyMonitor(Node):
    def __init__(self):
        super().__init__('safety_monitor')

        self.declare_parameter('imu_topic', '/imu')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('estop_topic', '/e_stop')
        self.declare_parameter('accel_threshold_m_s2', 8.0)
        self.declare_parameter('velocity_mismatch_threshold', 0.5)
        self.declare_parameter('velocity_mismatch_duration_s', 1.0)
        self.declare_parameter('imu_timeout_s', 0.5)
        self.declare_parameter('self_collision_topic', '/self_collision')
        self.declare_parameter('require_self_collision_monitor', False)
        self.declare_parameter('self_collision_timeout_s', 0.5)

        self.accel_threshold = self.get_parameter('accel_threshold_m_s2').value
        self.imu_timeout_s = self.get_parameter('imu_timeout_s').value
        self.require_self_collision_monitor = self.get_parameter(
            'require_self_collision_monitor'
        ).value
        self.self_collision_timeout_s = self.get_parameter('self_collision_timeout_s').value

        self.imu_sub = self.create_subscription(
            Imu, self.get_parameter('imu_topic').value, self._on_imu, 10,
        )
        self.self_collision_sub = self.create_subscription(
            Bool, self.get_parameter('self_collision_topic').value, self._on_self_collision, 10,
        )
        self.cmd_sub = self.create_subscription(
            Twist, self.get_parameter('cmd_vel_topic').value, self._on_cmd, 10,
        )
        self.odom_sub = self.create_subscription(
            Odometry, self.get_parameter('odom_topic').value, self._on_odom, 10,
        )
        self.estop_pub = self.create_publisher(
            Bool, self.get_parameter('estop_topic').value, 10,
        )
        self.reset_estop_srv = self.create_service(
            Trigger, '~/reset_estop', self._on_reset_estop,
        )

        self.estop_state = False
        self.latest_cmd = Twist()
        self.latest_odom = Odometry()
        self.last_imu_time = None
        self.last_self_collision_time = None
        self.self_collision_active = False

        # Publish initial state, and fail-safe if the IMU goes stale
        self.create_timer(0.1, self._publish_estop)

        self.get_logger().info(
            f'safety_monitor: accel_threshold={self.accel_threshold} m/s²'
        )

    def _on_imu(self, msg: Imu):
        self.last_imu_time = self.get_clock().now()
        ax, ay = msg.linear_acceleration.x, msg.linear_acceleration.y
        # Don't include z because it includes gravity; we want only horizontal impacts
        magnitude = (ax * ax + ay * ay) ** 0.5
        if magnitude > self.accel_threshold:
            if not self.estop_state:
                self.get_logger().warn(
                    f'IMU impact detected: {magnitude:.2f} m/s² > '
                    f'{self.accel_threshold} m/s² — triggering E-stop'
                )
            self.estop_state = True

    def _on_self_collision(self, msg: Bool):
        self.last_self_collision_time = self.get_clock().now()
        if msg.data:
            if not self.estop_state:
                self.get_logger().warn(
                    'Self-collision detected (self_collision_monitor) — triggering E-stop'
                )
            self.self_collision_active = True
            self.estop_state = True
        else:
            self.self_collision_active = False

    def _on_cmd(self, msg: Twist):
        self.latest_cmd = msg

    def _on_odom(self, msg: Odometry):
        self.latest_odom = msg
        # TODO: velocity mismatch detection (compare cmd_vel to odom.twist.twist)

    def _publish_estop(self):
        imu_stale = (
            self.last_imu_time is None
            or (self.get_clock().now() - self.last_imu_time).nanoseconds
            > self.imu_timeout_s * 1e9
        )
        if imu_stale and not self.estop_state:
            self.get_logger().error(
                f'IMU data stale (no message for >{self.imu_timeout_s}s) — '
                f'failing safe, triggering E-stop'
            )

        self_collision_stale = (
            self.require_self_collision_monitor
            and (
                self.last_self_collision_time is None
                or (self.get_clock().now() - self.last_self_collision_time).nanoseconds
                > self.self_collision_timeout_s * 1e9
            )
        )
        if self_collision_stale and not self.estop_state:
            self.get_logger().error(
                f'self_collision_monitor data stale (no message for '
                f'>{self.self_collision_timeout_s}s) — failing safe, triggering E-stop'
            )

        self.estop_state = (
            self.estop_state or imu_stale or self.self_collision_active or self_collision_stale
        )

        msg = Bool()
        msg.data = self.estop_state
        self.estop_pub.publish(msg)

    def _on_reset_estop(self, _request, response):
        self.estop_state = False
        self.get_logger().info('E-stop cleared')
        response.success = True
        response.message = 'E-stop cleared'
        return response


def main(args=None):
    rclpy.init(args=args)
    node = SafetyMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
