#!/usr/bin/env python3
"""
safety_monitor.py — Higher-level safety monitor.

Watches for indications of collision or runaway motion, and triggers E-stop
if detected. This is a stub; expand once you have the hardware to test with.

Detection sources:
  • IMU spike: linear acceleration above threshold suggests impact
  • Wheel current spike: motor stall against an obstacle
  • Velocity mismatch: commanded velocity vs measured velocity disagreement

Outputs:
  /e_stop  std_msgs/Bool   true = stop everything

In the early build (bob_1 + nav only), this node is optional. Add when:
  • Arms are attached (collision risk during manipulation)
  • Policy starts commanding base motion (less predictable than Nav2)
  • Operating in an environment with humans or pets

Parameters:
  imu_topic                   default /imu
  cmd_vel_topic               default /cmd_vel
  odom_topic                  default /odom
  accel_threshold_m_s2        default 8.0  (about 0.8g — heavy bump)
  velocity_mismatch_threshold default 0.5 m/s for 1.0s sustained
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool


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

        self.accel_threshold = self.get_parameter('accel_threshold_m_s2').value

        self.imu_sub = self.create_subscription(
            Imu, self.get_parameter('imu_topic').value, self._on_imu, 10,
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

        self.estop_state = False
        self.latest_cmd = Twist()
        self.latest_odom = Odometry()

        # Publish initial state
        self.create_timer(0.1, self._publish_estop)

        self.get_logger().info(
            f'safety_monitor: accel_threshold={self.accel_threshold} m/s²'
        )

    def _on_imu(self, msg: Imu):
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

    def _on_cmd(self, msg: Twist):
        self.latest_cmd = msg

    def _on_odom(self, msg: Odometry):
        self.latest_odom = msg
        # TODO: velocity mismatch detection (compare cmd_vel to odom.twist.twist)

    def _publish_estop(self):
        msg = Bool()
        msg.data = self.estop_state
        self.estop_pub.publish(msg)

    def reset_estop(self):
        """Call this externally (via service) to clear an active E-stop."""
        self.estop_state = False
        self.get_logger().info('E-stop cleared')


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
