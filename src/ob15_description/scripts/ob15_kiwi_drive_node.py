#!/usr/bin/env python3
"""
ob15_kiwi_drive_node.py  –  3-wheel Kiwi (holonomic) drive kinematics for OB15

OB15 uses three omni wheels placed 120° apart.  Wheel geometry from the URDF:

  Wheel layout (top-down view, +x = robot forward, +y = robot left)
  Positions from ob15.urdf (base_link frame):

    wheel_1  (0.055, -0.095)  θ ≈  -60°  (y-)
    wheel_2  (0.055,  0.095)  θ ≈  +60°  (y+)
    wheel_3  (-0.109, 0.000)  θ ≈ +180°  (rear)

  R ≈ 0.1094 m  (base_link origin → wheel contact)

Inverse kinematics  (body velocity → wheel angular velocities)

  Kᵢ = [-sin(θᵢ), cos(θᵢ), R]   (standard omni-wheel IK row)

  ω_wheel = (1/r) · K · [vx, vy, ωz]

Subscribed topics
  /cmd_vel                              geometry_msgs/Twist
  /joint_states                         sensor_msgs/JointState

Published topics
  /sts3215_node/velocity_cmd            std_msgs/Float32MultiArray  → [ω1, ω2, ω3] rad/s
  /odom                                 nav_msgs/Odometry
  /tf                                   odom → base_link  (if publish_tf = true)
"""

import math
import numpy as np

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist, TransformStamped
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32MultiArray
from tf2_ros import TransformBroadcaster


# ── Kiwi-drive kinematic matrices ────────────────────────────────────────────

def build_ik_matrix(R: float) -> np.ndarray:
    """
    Inverse-kinematic matrix K for OB15.

    wheel_rad_per_s = (1/r) * K @ [v_x, v_y, omega_z]

    OB15 wheel position angles (ob15.urdf joint xyz, atan2(y, x)):
      wheel_1: (0.0547, -0.0948)  → θ ≈ -60°
      wheel_2: (0.0547,  0.0948)  → θ ≈ +60°
      wheel_3: (-0.1095, 0)       → θ ≈ 180°

    K row: [-sin(θ), cos(θ), R]
    """
    th1 = math.atan2(-0.0947864804442074, 0.0547249999999991)  # wheel_1
    th2 = math.atan2(0.0947864804442066, 0.0547250000000005)   # wheel_2
    th3 = math.atan2(0.0, -0.10945)                            # wheel_3
    return np.array([
        [-math.sin(th1),  math.cos(th1),  R],   # wheel_1
        [-math.sin(th2),  math.cos(th2),  R],   # wheel_2
        [-math.sin(th3),  math.cos(th3),  R],   # wheel_3
    ])


def build_fk_matrix(R: float) -> np.ndarray:
    """Forward-kinematic matrix: Moore-Penrose pseudo-inverse of K."""
    return np.linalg.pinv(build_ik_matrix(R))


# ─────────────────────────────────────────────────────────────────────────────

class OB15KiwiDriveNode(Node):

    def __init__(self):
        super().__init__("ob15_kiwi_drive_node")

        # ── parameters ───────────────────────────────────────────────────────
        # wheel_radius: measure the actual omni wheel; 0.030 m is a starting
        # estimate — calibrate by driving a known distance and comparing odom.
        self.declare_parameter("wheel_radius",    0.030)
        # wheel_base: distance from base_link origin to wheel contact (URDF-derived)
        self.declare_parameter("wheel_base",      0.1094)
        # Sign correction per wheel to handle motor mounting orientation.
        # Adjust if wheels move backwards when commanded to go forward.
        self.declare_parameter("wheel_directions", [1, 1, 1])
        self.declare_parameter("max_linear_speed",  0.5)
        self.declare_parameter("max_angular_speed", 2.0)
        self.declare_parameter("odom_frame",  "odom")
        self.declare_parameter("base_frame",  "base_link")
        self.declare_parameter("publish_tf",  True)
        self.declare_parameter("linear_deadband",   0.012)   # m/s
        self.declare_parameter("angular_deadband",  0.03)    # rad/s
        self.declare_parameter("cmd_vel_timeout_sec", 0.35)
        self.declare_parameter("motion_enable_delay_sec", 2.0)

        self._r   = float(self.get_parameter("wheel_radius").value)
        self._R   = float(self.get_parameter("wheel_base").value)
        self._dir = np.array(
            self.get_parameter("wheel_directions").value, dtype=float)
        self._v_max  = float(self.get_parameter("max_linear_speed").value)
        self._w_max  = float(self.get_parameter("max_angular_speed").value)
        self._odom_frame = self.get_parameter("odom_frame").value
        self._base_frame = self.get_parameter("base_frame").value
        self._pub_tf     = bool(self.get_parameter("publish_tf").value)
        self._lin_db     = float(self.get_parameter("linear_deadband").value)
        self._ang_db     = float(self.get_parameter("angular_deadband").value)
        self._cv_timeout = float(self.get_parameter("cmd_vel_timeout_sec").value)
        self._motion_delay = float(self.get_parameter("motion_enable_delay_sec").value)
        self._node_start = self.get_clock().now()
        self._last_cmd_stamp = None

        # ── kinematics matrices ───────────────────────────────────────────────
        self._K  = build_ik_matrix(self._R)    # (3×3)  IK: body → wheels
        self._FK = build_fk_matrix(self._R)    # (3×3)  FK: wheels → body

        # ── odometry state ────────────────────────────────────────────────────
        self._x   = 0.0
        self._y   = 0.0
        self._yaw = 0.0
        self._last_stamp = None

        # Joint names as reported by JointGroupVelocityController / joint_state_broadcaster
        # Joint names from sts3215_node / ob15.urdf (nav stack, not ros2_control).
        self._joint_names = ["wheel_1", "wheel_2", "wheel_3"]

        # ── publishers ────────────────────────────────────────────────────────
        self._vel_pub  = self.create_publisher(
            Float32MultiArray, "/sts3215_node/velocity_cmd", 10)
        self._odom_pub = self.create_publisher(Odometry, "/odom", 10)

        if self._pub_tf:
            self._tf_broadcaster = TransformBroadcaster(self)

        # ── subscribers ───────────────────────────────────────────────────────
        self.create_subscription(Twist, "/cmd_vel", self._cmd_vel_cb, 10)
        self.create_subscription(
            JointState, "/joint_states", self._joint_state_cb, 10)

        self._watchdog = self.create_timer(0.05, self._cmd_vel_watchdog_cb)
        self._publish_wheel_zeros()

        self.get_logger().info(
            f"ob15_kiwi_drive_node ready  r={self._r * 1000:.1f} mm  "
            f"R={self._R * 1000:.1f} mm"
        )

    # ─────────────────────────────────────────────────────────────────────────

    def _elapsed_since_start_sec(self) -> float:
        return (self.get_clock().now() - self._node_start).nanoseconds * 1e-9

    def _publish_wheel_zeros(self) -> None:
        msg = Float32MultiArray()
        msg.data = [0.0, 0.0, 0.0]
        self._vel_pub.publish(msg)

    def _cmd_vel_watchdog_cb(self) -> None:
        if self._cv_timeout <= 0.0 or self._last_cmd_stamp is None:
            return
        age = (self.get_clock().now() - self._last_cmd_stamp).nanoseconds * 1e-9
        if age > self._cv_timeout:
            self._publish_wheel_zeros()
            self._last_cmd_stamp = None

    # ── cmd_vel callback (inverse kinematics) ─────────────────────────────────

    def _cmd_vel_cb(self, msg: Twist) -> None:
        self._last_cmd_stamp = self.get_clock().now()

        vx = float(np.clip(msg.linear.x,  -self._v_max,  self._v_max))
        vy = float(np.clip(msg.linear.y,  -self._v_max,  self._v_max))
        wz = float(np.clip(msg.angular.z, -self._w_max,  self._w_max))

        if math.hypot(vx, vy) < self._lin_db:
            vx = vy = 0.0
        if abs(wz) < self._ang_db:
            wz = 0.0

        if self._motion_delay > 0.0 and self._elapsed_since_start_sec() < self._motion_delay:
            self._publish_wheel_zeros()
            return

        # ω_wheel = (1/r) · K · body_vel  (rad/s), corrected for mounting direction
        wheel_vel = (1.0 / self._r) * (self._K @ np.array([vx, vy, wz])) * self._dir

        out = Float32MultiArray()
        out.data = [float(w) for w in wheel_vel]
        self._vel_pub.publish(out)

    # ── JointState callback (forward kinematics → odometry) ──────────────────

    def _joint_state_cb(self, msg: JointState) -> None:
        stamp = msg.header.stamp

        # Look indices up per message: /joint_states has several publishers (wheel
        # node, head feedback, joint_state_publisher, ...). Caching the first
        # message's indices and applying them to every later message would read
        # another publisher's joints as wheel speeds whenever it carries >=3
        # velocities. Messages without all three wheels are simply not ours.
        idx = {name: i for i, name in enumerate(msg.name) if name in self._joint_names}
        if len(idx) < 3:
            return
        try:
            omega = np.array([
                msg.velocity[idx["wheel_1"]],
                msg.velocity[idx["wheel_2"]],
                msg.velocity[idx["wheel_3"]],
            ]) * self._dir
        except (IndexError, KeyError):
            return

        # Forward kinematics: [vx, vy, ωz] in base_link frame
        vx, vy, wz = self._r * (self._FK @ omega)

        # Integrate pose
        now = stamp.sec + stamp.nanosec * 1e-9
        if self._last_stamp is None:
            self._last_stamp = now
            return
        dt = now - self._last_stamp
        self._last_stamp = now
        if dt <= 0.0 or dt > 0.5:
            return

        cos_yaw = math.cos(self._yaw)
        sin_yaw = math.sin(self._yaw)
        self._x   += (vx * cos_yaw - vy * sin_yaw) * dt
        self._y   += (vx * sin_yaw + vy * cos_yaw) * dt
        self._yaw  = math.atan2(
            math.sin(self._yaw + wz * dt),
            math.cos(self._yaw + wz * dt))

        qz = math.sin(self._yaw / 2.0)
        qw = math.cos(self._yaw / 2.0)

        # Publish odometry
        odom = Odometry()
        odom.header.stamp    = stamp
        odom.header.frame_id = self._odom_frame
        odom.child_frame_id  = self._base_frame

        odom.pose.pose.position.x    = self._x
        odom.pose.pose.position.y    = self._y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        odom.twist.twist.linear.x  = vx
        odom.twist.twist.linear.y  = vy
        odom.twist.twist.angular.z = wz

        # Non-zero covariances so SLAM can down-weight wheel odometry.
        pc = [0.0] * 36
        pc[0]  = 0.10   # x
        pc[7]  = 0.10   # y
        pc[14] = 1e6    # z (unknown — planar robot)
        pc[21] = 1e-4   # roll
        pc[28] = 1e-4   # pitch
        pc[35] = 0.75   # yaw (omni wheels slip significantly on rotation)
        odom.pose.covariance = pc

        tc = [0.0] * 36
        tc[0]  = 0.02
        tc[7]  = 0.02
        tc[14] = 1e6
        tc[21] = 1e-4
        tc[28] = 1e-4
        tc[35] = 0.04
        odom.twist.covariance = tc

        self._odom_pub.publish(odom)

        if self._pub_tf:
            tf = TransformStamped()
            tf.header.stamp    = stamp
            tf.header.frame_id = self._odom_frame
            tf.child_frame_id  = self._base_frame
            tf.transform.translation.x = self._x
            tf.transform.translation.y = self._y
            tf.transform.rotation.z    = qz
            tf.transform.rotation.w    = qw
            self._tf_broadcaster.sendTransform(tf)


# ─────────────────────────────────────────────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = OB15KiwiDriveNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
