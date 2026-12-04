"""The robot's pose in a frame for the command-line tools: TF first, /amcl_pose as a second source, a generous wait.

The Jetson is busy and AMCL republishes the map -> odom transform slowly while the robot stands still, so a 3-5 s wait for
map -> base_link gave "no transform" while `tf2_echo` showed one. 15 s, and AMCL's own (latched) /amcl_pose counts too."""

from __future__ import annotations

import math
import time

DEFAULT_WAIT_S = 15.0


def yaw_of_quaternion(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def wait_pose(node, buf, frame: str = "map", timeout_s: float = DEFAULT_WAIT_S):
    """(x, y, yaw) of base_link in `frame`, or None. `buf` is a tf2 Buffer already attached to a TransformListener on `node`."""
    import rclpy
    from rclpy.duration import Duration
    from rclpy.time import Time
    amcl: list = []
    if frame == "map":
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", amcl.append, qos)
    t_end = time.monotonic() + timeout_s
    while time.monotonic() < t_end:
        rclpy.spin_once(node, timeout_sec=0.1)
        try:
            t = buf.lookup_transform(frame, "base_link", Time(), Duration(seconds=0.1)).transform
            return (t.translation.x, t.translation.y, yaw_of_quaternion(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w))
        except Exception:
            pass
        if amcl:
            p = amcl[-1].pose.pose
            return (p.position.x, p.position.y, yaw_of_quaternion(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w))
    return None
