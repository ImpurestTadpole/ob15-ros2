"""map_pose: the pure parts, and the TF-or-/amcl_pose wait against an isolated rclpy graph."""
import math
import os

os.environ["ROS_LOCALHOST_ONLY"] = "1"
os.environ["ROS_DOMAIN_ID"] = "88"

import time

import pytest

from ob15_mission.map_pose import DEFAULT_WAIT_S, yaw_of_quaternion


def test_yaw_of_quaternion_and_the_wait_is_long_enough_for_a_loaded_jetson():
    assert abs(yaw_of_quaternion(0, 0, math.sin(0.4), math.cos(0.4)) - 0.8) < 1e-9
    assert DEFAULT_WAIT_S >= 15.0


def test_wait_pose_falls_back_to_amcl_pose():
    rclpy = pytest.importorskip("rclpy")
    pytest.importorskip("tf2_ros")
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from tf2_ros import Buffer, TransformListener
    from ob15_mission.map_pose import wait_pose
    rclpy.init()
    try:
        pub_node = rclpy.create_node("amcl_stub")
        node = rclpy.create_node("wait_pose_test")
        pub = pub_node.create_publisher(PoseWithCovarianceStamped, "/amcl_pose",
                                        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        m = PoseWithCovarianceStamped()
        m.header.frame_id = "map"
        m.pose.pose.position.x, m.pose.pose.position.y = 1.5, -2.0
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(0.25), math.cos(0.25)
        pub.publish(m)                                                  # latched: arrives although nothing publishes map -> base_link
        buf = Buffer()
        TransformListener(buf, node)
        t0 = time.monotonic()
        got = wait_pose(node, buf, "map", timeout_s=6.0)
        assert got is not None and abs(got[0] - 1.5) < 1e-6 and abs(got[1] + 2.0) < 1e-6 and abs(got[2] - 0.5) < 1e-6
        assert time.monotonic() - t0 < 5.0
        assert wait_pose(node, buf, "odom", timeout_s=0.5) is None          # other frames: TF only
    finally:
        rclpy.try_shutdown()
