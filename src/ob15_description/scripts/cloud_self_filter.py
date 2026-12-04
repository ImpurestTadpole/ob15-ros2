#!/usr/bin/env python3
"""cloud_self_filter -- drop the robot's own body from the head camera point cloud.

The head D435i looks down over OB15's stowed arms: ~13 % of every depth cloud (2.7k of 21k points,
z 0.6-0.85 m, 0-0.2 m ahead of base_link) is the robot itself. The STVL layer marked those points,
leaving a 15 s trail of "obstacles" wherever the robot drove; MPPI then saw its own footprint in
collision (cost 99, lethal 0.16 m from centre) and wandered / failed to compute a path.

This node removes every point inside a base_link-aligned box around the body and republishes the
rest unchanged (same fields, same frame). Real obstacles that close are still in the lidar layer.

Parameters:
  input_topic   (/camera/camera/depth/color/points)
  output_topic  (/camera/camera/depth/color/points_self_filtered)
  robot_frame   (base_link)
  box_min       [-0.20, -0.36, -0.50]   base_link x/y/z (m)
  box_max       [ 0.40,  0.36,  1.60]
  max_rate_hz   (4.0)  clouds arriving faster than this are dropped before any work (STVL consumes ~2-4 Hz); 0 = no limit
"""
import array
import os
import time

# numpy's BLAS spins up one thread per core for the (N,3)@(3,3) product below and burns >200 % CPU for a ~1 ms job on the
# Orin; this node does no big linear algebra, so keep BLAS single-threaded (must be set before numpy is imported).
for _v in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_v, "1")

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from tf2_ros import Buffer, TransformException, TransformListener


def _quat_to_mat(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float32)


def xyz_view(msg_data, n_pts, step, row_step, height, width, offs):
    """(n,3) float32 x/y/z of a PointCloud2 without copying when the fields are the usual 4-byte floats."""
    raw = np.frombuffer(msg_data, dtype=np.uint8)
    if row_step != width * step:  # padded rows: drop the padding
        raw = raw.reshape(height, row_step)[:, : width * step]
    rows = raw.reshape(n_pts, step)
    if step % 4 == 0 and all(offs[k] % 4 == 0 for k in ("x", "y", "z")):
        f = np.ascontiguousarray(rows).view(np.float32).reshape(n_pts, step // 4)
        xyz = f[:, [offs["x"] // 4, offs["y"] // 4, offs["z"] // 4]]
    else:
        xyz = np.stack([rows[:, offs[k]: offs[k] + 4].copy().view(np.float32).ravel() for k in ("x", "y", "z")], axis=1)
    return rows, xyz


def keep_mask(xyz, R, t, bmin, bmax):
    """True for finite points that are NOT inside the base_link box. No (N,3) temporaries, no BLAS."""
    x, y, z = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    inside = None
    for i in range(3):
        c = R[i, 0] * x + R[i, 1] * y + R[i, 2] * z + t[i]
        m = (c >= bmin[i]) & (c <= bmax[i])
        inside = m if inside is None else inside & m
    return ~inside & np.isfinite(x) & np.isfinite(y) & np.isfinite(z)


class CloudSelfFilter(Node):
    def __init__(self):
        super().__init__("cloud_self_filter")
        self.declare_parameter("input_topic", "/camera/camera/depth/color/points")
        self.declare_parameter("output_topic", "/camera/camera/depth/color/points_self_filtered")
        self.declare_parameter("robot_frame", "base_link")
        self.declare_parameter("box_min", [-0.20, -0.36, -0.50])
        self.declare_parameter("box_max", [0.40, 0.36, 1.60])
        self.declare_parameter("max_rate_hz", 4.0)
        self.min_period = 1.0 / float(self.get_parameter("max_rate_hz").value) if float(self.get_parameter("max_rate_hz").value) > 0 else 0.0
        self._last_t = 0.0
        self.robot_frame = self.get_parameter("robot_frame").value
        self.bmin = np.array(self.get_parameter("box_min").value, dtype=np.float32)
        self.bmax = np.array(self.get_parameter("box_max").value, dtype=np.float32)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        # RELIABLE publisher: matches both reliable (STVL / message_filters) and best-effort subscribers.
        self.pub = self.create_publisher(PointCloud2, self.get_parameter("output_topic").value, 5)
        self.create_subscription(PointCloud2, self.get_parameter("input_topic").value, self._on_cloud, qos_profile_sensor_data)
        self.stats = {"n": 0, "in": 0, "out": 0, "tf_fail": 0, "ms": 0.0, "dropped": 0}
        self.create_timer(30.0, self._report)
        self.get_logger().info(
            f"cloud_self_filter: dropping points in {self.robot_frame} box {self.bmin.tolist()}..{self.bmax.tolist()}")

    def _report(self):
        s = self.stats
        if s["n"]:
            self.get_logger().info(
                f"{s['n']} clouds in 30 s, removed {100.0 * (s['in'] - s['out']) / max(1, s['in']):.1f}% of points "
                f"(robot body), {s['ms'] / s['n']:.1f} ms/cloud, tf failures {s['tf_fail']}, "
                f"rate-limited {s['dropped']}")
        self.stats = {"n": 0, "in": 0, "out": 0, "tf_fail": 0, "ms": 0.0, "dropped": 0}

    def _on_cloud(self, msg: PointCloud2):
        t_start = time.perf_counter()
        if self.min_period and t_start - self._last_t < self.min_period:
            self.stats["dropped"] += 1
            return
        self._last_t = t_start
        try:
            # Latest transform: the camera->base_link chain only changes when the head moves, and a
            # stamped lookup with a timeout blocked up to 50 ms per cloud.
            tf = self.tf_buffer.lookup_transform(self.robot_frame, msg.header.frame_id, Time())
        except TransformException:
            self.stats["tf_fail"] += 1
            return
        offs = {f.name: f.offset for f in msg.fields}
        if not all(k in offs for k in ("x", "y", "z")):
            return
        n_pts = msg.width * msg.height
        step = msg.point_step
        rows, xyz = xyz_view(msg.data, n_pts, step, msg.row_step, msg.height, msg.width, offs)
        R = _quat_to_mat(tf.transform.rotation)
        t = np.array([tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z], dtype=np.float32)
        keep = keep_mask(xyz, R, t, self.bmin, self.bmax)
        out = PointCloud2()
        out.header = msg.header
        out.height = 1
        out.width = int(keep.sum())
        out.fields = msg.fields
        out.is_bigendian = msg.is_bigendian
        out.point_step = step
        out.row_step = step * out.width
        out.is_dense = True
        # array('B') skips rclpy's per-element type check on uint8[] (Humble): bytes took ~200 ms here.
        out.data = array.array("B", rows[keep].tobytes())
        self.pub.publish(out)
        self.stats["n"] += 1
        self.stats["in"] += n_pts
        self.stats["out"] += out.width
        self.stats["ms"] += 1000.0 * (time.perf_counter() - t_start)


def main():
    rclpy.init()
    node = CloudSelfFilter()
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
