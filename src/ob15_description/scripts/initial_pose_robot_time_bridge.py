#!/usr/bin/env python3
"""Subscribe to /initialpose and republish with header.stamp = this node's clock.

RViz on a remote PC stamps geometry_msgs/PoseWithCovarianceStamped with the laptop
time. AMCL looks up base_link→odom at msg.header.stamp; if that stamp is ahead of
TF data on the robot (clock skew), you get extrapolation warnings and AMCL falls
back to identity odometry correction.

Republishing with the robot's clock keeps AMCL's TF lookup consistent. Still use
chrony between PC and robot so /scan and all TF edges agree.

Graph: RViz → /initialpose → this node → /initialpose_robot → AMCL (remapped).
"""
from geometry_msgs.msg import PoseWithCovarianceStamped

import rclpy
from rclpy.node import Node


class Bridge(Node):
    def __init__(self) -> None:
        super().__init__("initial_pose_robot_time_bridge")
        self._pub = self.create_publisher(
            PoseWithCovarianceStamped, "initialpose_robot", 10
        )
        self._sub = self.create_subscription(
            PoseWithCovarianceStamped,
            "initialpose",
            self._cb,
            10,
        )

    def _cb(self, msg: PoseWithCovarianceStamped) -> None:
        msg.header.stamp = self.get_clock().now().to_msg()
        self._pub.publish(msg)


def main() -> None:
    rclpy.init()
    node = Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        # The launch's SIGINT handler may already have shut the context down.
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
