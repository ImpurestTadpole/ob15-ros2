#!/usr/bin/env python3
"""Detect mast flex by comparing the base BNO055 IMU against the head RealSense IMU.

Both IMUs measure angular velocity, but at opposite ends of the mast. If the
mast were perfectly rigid, the head IMU's reading (in base_link frame) would
equal the base IMU's reading plus whatever angular velocity the head_pan/
head_tilt servos are commanding. Any leftover ("residual") after subtracting
those two predictable contributions is motion the mast itself is doing that
nothing else explains -- i.e. mast flex/vibration.

This node only measures and reports that residual; it does not correct
anything itself. See docs/NEXT_STEPS.md "Mast flex under motion" and
docs/stage1_report.md for why this was flagged as a risk, and
docs/mapping_stack_decision.md for why elevation_mapping (pose-uncertainty
aware fusion) is the natural consumer of this signal once integrated -- it
can inflate per-point uncertainty when flex_magnitude is high, instead of
this node trying to correct TF itself.

Requires:
  - /bno055/imu (base IMU, see imu_bno055.launch.py)
  - /camera/camera/imu (head IMU; robot_nav.launch.py now launches RealSense
    with enable_gyro:=true enable_accel:=true unite_imu_method:=1)
  - /joint_states carrying head_pan_joint / head_tilt_joint velocities
  - TF: base_link -> <base imu frame>, base_link -> <head imu frame>,
    base_link -> head_pan, base_link -> head_tilt

Publishes:
  - ~/flex_magnitude (std_msgs/Float32): smoothed residual angular speed, rad/s
  - ~/high_vibration (std_msgs/Bool): true while flex_magnitude exceeds threshold
"""

import numpy as np
import rclpy
import tf2_geometry_msgs  # noqa: F401  (registers do_transform_vector3 for Vector3Stamped)
import tf2_ros
from geometry_msgs.msg import Vector3Stamped
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Bool, Float32

# URDF joint axes, expressed in each joint's own frame (ob15.xacro).
_HEAD_PAN_FRAME = "head_pan"
_HEAD_PAN_AXIS = (0.0, 0.0, 1.0)
_HEAD_TILT_FRAME = "head_tilt"
_HEAD_TILT_AXIS = (0.0, -1.0, 0.0)


def _vec3(x, y, z):
    v = Vector3Stamped()
    v.vector.x, v.vector.y, v.vector.z = x, y, z
    return v


def _to_np(v: Vector3Stamped):
    return np.array([v.vector.x, v.vector.y, v.vector.z])


class MastFlexMonitor(Node):
    def __init__(self):
        super().__init__("mast_flex_monitor")

        self.declare_parameter("base_imu_topic", "/bno055/imu")
        self.declare_parameter("head_imu_topic", "/camera/camera/imu")
        self.declare_parameter("base_link_frame", "base_link")
        self.declare_parameter("high_vibration_threshold", 0.35)  # rad/s, needs hardware tuning
        self.declare_parameter("smoothing_alpha", 0.3)  # EMA weight on newest sample

        self._base_link = self.get_parameter("base_link_frame").value
        self._threshold = float(self.get_parameter("high_vibration_threshold").value)
        self._alpha = float(self.get_parameter("smoothing_alpha").value)

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        self._latest_base_imu: Imu | None = None
        self._head_pan_vel = 0.0
        self._head_tilt_vel = 0.0
        self._smoothed_residual = 0.0

        base_topic = self.get_parameter("base_imu_topic").value
        head_topic = self.get_parameter("head_imu_topic").value

        self.create_subscription(Imu, base_topic, self._on_base_imu, 20)
        self.create_subscription(Imu, head_topic, self._on_head_imu, 50)
        self.create_subscription(JointState, "/joint_states", self._on_joint_states, 20)

        self._mag_pub = self.create_publisher(Float32, "~/flex_magnitude", 10)
        self._flag_pub = self.create_publisher(Bool, "~/high_vibration", 10)

        self.get_logger().info(
            f"mast_flex_monitor: comparing {base_topic} vs {head_topic} in "
            f"{self._base_link} frame, threshold={self._threshold:.2f} rad/s"
        )

    def _on_base_imu(self, msg: Imu):
        self._latest_base_imu = msg

    def _on_joint_states(self, msg: JointState):
        for name, vel in zip(msg.name, msg.velocity):
            if name == "head_pan_joint":
                self._head_pan_vel = vel
            elif name == "head_tilt_joint":
                self._head_tilt_vel = vel

    def _transform_vec(self, vec: Vector3Stamped, target_frame: str, source_frame: str, stamp):
        vec.header.frame_id = source_frame
        vec.header.stamp = stamp
        try:
            tf = self._tf_buffer.lookup_transform(
                target_frame, source_frame, Time(), timeout=rclpy.duration.Duration(seconds=0.05)
            )
        except (tf2_ros.LookupException, tf2_ros.ExtrapolationException, tf2_ros.ConnectivityException) as exc:
            self.get_logger().warn(f"TF lookup {target_frame}<-{source_frame} failed: {exc}", throttle_duration_sec=5.0)
            return None
        return tf2_geometry_msgs.do_transform_vector3(vec, tf)

    def _on_head_imu(self, msg: Imu):
        if self._latest_base_imu is None:
            return

        stamp = msg.header.stamp

        head_av = self._transform_vec(
            _vec3(*[getattr(msg.angular_velocity, a) for a in ("x", "y", "z")]),
            self._base_link,
            msg.header.frame_id,
            stamp,
        )
        base_av = self._transform_vec(
            _vec3(*[getattr(self._latest_base_imu.angular_velocity, a) for a in ("x", "y", "z")]),
            self._base_link,
            self._latest_base_imu.header.frame_id,
            stamp,
        )
        pan_axis = self._transform_vec(_vec3(*_HEAD_PAN_AXIS), self._base_link, _HEAD_PAN_FRAME, stamp)
        tilt_axis = self._transform_vec(_vec3(*_HEAD_TILT_AXIS), self._base_link, _HEAD_TILT_FRAME, stamp)
        if head_av is None or base_av is None or pan_axis is None or tilt_axis is None:
            return

        joint_contrib = self._head_pan_vel * _to_np(pan_axis) + self._head_tilt_vel * _to_np(tilt_axis)
        expected_head_av = _to_np(base_av) + joint_contrib
        residual = _to_np(head_av) - expected_head_av
        residual_mag = float(np.linalg.norm(residual))

        self._smoothed_residual = (
            self._alpha * residual_mag + (1.0 - self._alpha) * self._smoothed_residual
        )

        self._mag_pub.publish(Float32(data=self._smoothed_residual))
        self._flag_pub.publish(Bool(data=self._smoothed_residual > self._threshold))


def main():
    rclpy.init()
    node = MastFlexMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
