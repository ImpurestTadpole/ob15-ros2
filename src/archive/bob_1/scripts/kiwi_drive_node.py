#!/usr/bin/env python3
"""
kiwi_drive_node.py  –  3-wheel Kiwi (holonomic) drive kinematics for Bob-1

Bob-1 uses the same wheel geometry as the LeKiwi robot
(https://github.com/SIGRobotics-UIUC/LeKiwi): three omni wheels placed 120°
apart, each driven by a Feetech STS3215 servo via sts3215_control.

══════════════════════════════════════════════════════════════════════════════
  Wheel layout (top-down view, +x = robot forward, +y = robot left)

                wheel_1  (front-left,  joint yaw = −60°)
          +y
           |
  wheel_3  +──── +x        wheel_2  (front-right, joint yaw = +60°)
  (rear,   yaw = 180°)

  R = 0.1095 m  (base_link origin → wheel contact, from URDF)
══════════════════════════════════════════════════════════════════════════════

  Inverse kinematics  (body velocity → wheel angular velocities)

    ⎡ω₁⎤         ⎡ √3/2   1/2   R ⎤ ⎡v_x⎤
    ⎢ω₂⎥ = (1/r)·⎢−√3/2   1/2   R ⎥·⎢v_y⎥
    ⎣ω₃⎦         ⎣  0    −1     R ⎦ ⎣ω_z⎦

  Forward kinematics  (wheel angular velocities → body velocity)

    ⎡v_x⎤   r    ⎡ √3/2  −√3/2   0  ⎤ ⎡ω₁⎤
    ⎢v_y⎥ = ─── ·⎢ 1/2    1/2   −1  ⎥·⎢ω₂⎥
    ⎣ω_z⎦   3/2  ⎣ 1/R   1/R   1/R ⎦ ⎣ω₃⎦

  (The FK matrix is the Moore–Penrose pseudo-inverse of K, scaled by r.)

══════════════════════════════════════════════════════════════════════════════

Subscribed topics
  /cmd_vel                    geometry_msgs/Twist
  /joint_states               sensor_msgs/JointState   (from sts3215_node)

Published topics
  /sts3215_node/velocity_cmd  std_msgs/Float32MultiArray  → [ω1, ω2, ω3] rad/s
  /odom                       nav_msgs/Odometry
  /tf                         odom → base_link  (if publish_tf = true)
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
    Inverse-kinematic matrix K.

    wheel_rad_per_s = (1/r) * K @ [v_x, v_y, omega_z]

    Rows: wheel_1 (front-left, −60°), wheel_2 (front-right, +60°),
          wheel_3 (rear, 180°).
    """
    s60 = math.sqrt(3.0) / 2.0   # sin 60° = cos 30°
    c60 = 0.5                     # cos 60°
    return np.array([
        [ s60,  c60,  R],   # wheel_1
        [-s60,  c60,  R],   # wheel_2
        [ 0.0, -1.0,  R],   # wheel_3
    ])


def build_fk_matrix(R: float) -> np.ndarray:
    """
    Forward-kinematic matrix F = pseudo-inverse of K.

    [v_x, v_y, omega_z] = r * F @ [omega_1, omega_2, omega_3]
    """
    K = build_ik_matrix(R)
    return np.linalg.pinv(K)     # shape (3, 3)


# ─────────────────────────────────────────────────────────────────────────────

class KiwiDriveNode(Node):

    def __init__(self):
        super().__init__("kiwi_drive_node")

        # ── parameters ───────────────────────────────────────────────────────
        self.declare_parameter("wheel_radius",    0.030)
        self.declare_parameter("wheel_base",      0.1095)
        self.declare_parameter("wheel_directions", [1, 1, 1])
        self.declare_parameter("max_linear_speed",  0.5)
        self.declare_parameter("max_angular_speed", 2.0)
        self.declare_parameter("odom_frame",  "odom")
        self.declare_parameter("base_frame",  "base_link")
        self.declare_parameter("publish_tf",  True)
        self.declare_parameter("odom_hz",     50.0)
        # Ignore tiny commands (sensor noise / DWB jitter) and avoid motion during Nav2 bringup.
        self.declare_parameter("linear_deadband",   0.012)   # m/s
        self.declare_parameter("angular_deadband",  0.03)    # rad/s
        # Stop wheels if /cmd_vel goes stale (runaway prevention).
        self.declare_parameter("cmd_vel_timeout_sec", 0.35)
        # After launch, hold motors at 0 this many seconds while stacks latch TF (set 0 to disable).
        self.declare_parameter("motion_enable_delay_sec", 2.0)

        self._r   = self.get_parameter("wheel_radius").value
        self._R   = self.get_parameter("wheel_base").value
        self._dir = np.array(
            self.get_parameter("wheel_directions").value, dtype=float)
        self._v_max  = self.get_parameter("max_linear_speed").value
        self._w_max  = self.get_parameter("max_angular_speed").value
        self._odom_frame = self.get_parameter("odom_frame").value
        self._base_frame = self.get_parameter("base_frame").value
        self._pub_tf     = self.get_parameter("publish_tf").value
        self._lin_db     = float(self.get_parameter("linear_deadband").value)
        self._ang_db     = float(self.get_parameter("angular_deadband").value)
        self._cv_timeout = float(self.get_parameter("cmd_vel_timeout_sec").value)
        self._motion_delay = float(self.get_parameter("motion_enable_delay_sec").value)
        self._node_start = self.get_clock().now()
        self._last_cmd_stamp = None

        # ── kinematics matrices ───────────────────────────────────────────────
        self._K  = build_ik_matrix(self._R)   # (3×3)  IK: body → wheels
        self._FK = build_fk_matrix(self._R)   # (3×3)  FK: wheels → body

        # ── odometry state ────────────────────────────────────────────────────
        self._x   = 0.0
        self._y   = 0.0
        self._yaw = 0.0
        self._last_stamp = None

        # Joint-name → index mapping (filled on first JointState message)
        self._joint_indices: dict[str, int] = {}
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
            f"kiwi_drive_node ready  r={self._r*1000:.1f} mm  "
            f"R={self._R*1000:.1f} mm"
        )

    def _elapsed_since_start_sec(self) -> float:
        dt = self.get_clock().now() - self._node_start
        return dt.nanoseconds * 1e-9

    def _publish_wheel_zeros(self) -> None:
        out = Float32MultiArray()
        out.data = [0.0, 0.0, 0.0]
        self._vel_pub.publish(out)

    def _cmd_vel_watchdog_cb(self) -> None:
        """Stop wheels if /cmd_vel stops (Nav2 crash) or serial commands dry up."""
        if self._cv_timeout <= 0.0 or self._last_cmd_stamp is None:
            return
        age = (self.get_clock().now() - self._last_cmd_stamp).nanoseconds * 1e-9
        if age > self._cv_timeout:
            self._publish_wheel_zeros()
            self._last_cmd_stamp = None

    # ── cmd_vel callback (inverse kinematics) ─────────────────────────────────

    def _cmd_vel_cb(self, msg: Twist):
        self._last_cmd_stamp = self.get_clock().now()

        vx = float(np.clip(msg.linear.x,  -self._v_max,  self._v_max))
        vy = float(np.clip(msg.linear.y,  -self._v_max,  self._v_max))
        wz = float(np.clip(msg.angular.z, -self._w_max,  self._w_max))

        speed_xy = math.hypot(vx, vy)
        if speed_xy < self._lin_db:
            vx = 0.0
            vy = 0.0
        if abs(wz) < self._ang_db:
            wz = 0.0

        if self._motion_delay > 0.0 and self._elapsed_since_start_sec() < self._motion_delay:
            self._publish_wheel_zeros()
            return

        body_vel = np.array([vx, vy, wz])

        # ω_wheel = (1/r) · K · body_vel  (rad/s)
        wheel_vel = (1.0 / self._r) * (self._K @ body_vel) * self._dir

        out = Float32MultiArray()
        out.data = [float(w) for w in wheel_vel]
        self._vel_pub.publish(out)

    # ── JointState callback (forward kinematics → odometry) ──────────────────

    def _joint_state_cb(self, msg: JointState):
        stamp = msg.header.stamp

        # Build index map once
        if not self._joint_indices:
            for i, name in enumerate(msg.name):
                if name in self._joint_names:
                    self._joint_indices[name] = i
            if len(self._joint_indices) < 3:
                return  # not all joints present yet

        # Gather wheel velocities (rad/s) in [wheel_1, wheel_2, wheel_3] order
        try:
            omega = np.array([
                msg.velocity[self._joint_indices["wheel_1"]],
                msg.velocity[self._joint_indices["wheel_2"]],
                msg.velocity[self._joint_indices["wheel_3"]],
            ]) * self._dir
        except (IndexError, KeyError):
            return

        # Forward kinematics: [v_x, v_y, ω_z] in base_link frame
        body_vel = self._r * (self._FK @ omega)
        vx, vy, wz = body_vel

        # Integrate pose
        now = stamp.sec + stamp.nanosec * 1e-9
        if self._last_stamp is None:
            self._last_stamp = now
            return
        dt = now - self._last_stamp
        self._last_stamp = now
        if dt <= 0.0 or dt > 0.5:
            return

        # Rotate body velocity into world frame and integrate
        cos_yaw = math.cos(self._yaw)
        sin_yaw = math.sin(self._yaw)
        self._x   += (vx * cos_yaw - vy * sin_yaw) * dt
        self._y   += (vx * sin_yaw + vy * cos_yaw) * dt
        self._yaw += wz * dt
        self._yaw  = math.atan2(math.sin(self._yaw), math.cos(self._yaw))

        # Build quaternion from yaw
        qz = math.sin(self._yaw / 2.0)
        qw = math.cos(self._yaw / 2.0)

        # Publish odometry
        odom = Odometry()
        odom.header.stamp    = stamp
        odom.header.frame_id = self._odom_frame
        odom.child_frame_id  = self._base_frame

        odom.pose.pose.position.x  = self._x
        odom.pose.pose.position.y  = self._y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw

        odom.twist.twist.linear.x  = vx
        odom.twist.twist.linear.y  = vy
        odom.twist.twist.angular.z = wz

        # Non-zero covariances so SLAM can down-weight wheel odometry (especially yaw:
        # omni wheels slip on rotation). Zeros look like infinite confidence to some stacks.
        pc = [0.0] * 36
        pc[0]  = 0.10   # x — holonomic slip; higher → fusion trusts LiDAR more
        pc[7]  = 0.10   # y
        pc[14] = 1e6    # z unknown (finite — RTAB-Map/GTSAM reject ~1e9 as degenerate)
        # Roll/pitch: planar robot on flat floor — use small variance (not ~1e9; RTAB-Map warns and
        # graph optimization fails with "angular variance" / ill-conditioned systems).
        pc[21] = 1e-4   # roll
        pc[28] = 1e-4   # pitch
        pc[35] = 0.75   # yaw — omni slip is large; higher variance → slam trusts scan matching
        odom.pose.covariance = pc

        tc = [0.0] * 36
        tc[0]  = 0.02   # vx
        tc[7]  = 0.02   # vy
        tc[14] = 1e6    # vz (finite for filter stacks that reject NaN/inf-scale values)
        tc[21] = 1e-4   # vroll — 2D robot
        tc[28] = 1e-4   # vpitch
        tc[35] = 0.04   # ωz — keep moderate; RTAB-Map warns if twist angular covariance looks huge
        odom.twist.covariance = tc

        self._odom_pub.publish(odom)

        # Broadcast TF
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
    node = KiwiDriveNode()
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
