#!/usr/bin/env python3
"""scan_self_filter: /scan -> /scan_filtered with the lidar's own-body return removed (the collision monitor's scan source; see scan_mask.py for the design).

Subscribes  /scan (sensor QoS)
Publishes   /scan_filtered (same stamp/frame/geometry, beams inside a mask box set to +inf)
Parameters  scan_in (/scan), scan_out (/scan_filtered), base_frame (base_link), mask_boxes (flat x_min,y_min,x_max,y_max list in base_link; default scan_mask.DEFAULT_BOXES),
            topic_prefix ("" on the robot; tests move every topic)
Fail closed: a box that is not entirely inside the footprint (or too big) = the node REFUSES to start. No transform to base_frame = nothing is published (never the raw scan), so
cmd_vel_gate's scan watchdog closes the monitor path within 1 s. A dead filter = the same.
"""
from __future__ import annotations

import math
import time

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

from robot_safety.scan_mask import DEFAULT_BOXES, boxes_from_flat, filter_ranges, validate_boxes


class ScanSelfFilter(Node):
    def __init__(self, **node_kwargs) -> None:
        super().__init__("scan_self_filter", **node_kwargs)
        self.declare_parameter("scan_in", "/scan")
        self.declare_parameter("scan_out", "/scan_filtered")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("mask_boxes", list(DEFAULT_BOXES))
        self.declare_parameter("topic_prefix", "")
        self.boxes = boxes_from_flat([float(v) for v in self.get_parameter("mask_boxes").value])
        validate_boxes(self.boxes)                                   # raises: refuse to start with a mask that could hide a real obstacle
        pre = str(self.get_parameter("topic_prefix").value)
        self.base = str(self.get_parameter("base_frame").value)
        self.buf = Buffer()
        self.listener = TransformListener(self.buf, self)
        self.pub = self.create_publisher(LaserScan, pre + str(self.get_parameter("scan_out").value), qos_profile_sensor_data)
        self.create_subscription(LaserScan, pre + str(self.get_parameter("scan_in").value), self._on_scan, qos_profile_sensor_data)
        self.dropped_total = 0
        self._last_log = 0.0
        self._warned = 0.0

    def _on_scan(self, m: LaserScan) -> None:
        try:
            t = self.buf.lookup_transform(self.base, m.header.frame_id, rclpy.time.Time(), Duration(seconds=0.05)).transform
        except Exception as e:  # noqa: BLE001 - any tf failure = publish nothing
            if time.monotonic() - self._warned > 5.0:
                self._warned = time.monotonic()
                self.get_logger().warn(f"no transform {m.header.frame_id} -> {self.base}: publishing NO filtered scan (the gate closes the monitor path): {e}")
            return
        q = t.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        ranges, n = filter_ranges(m.ranges, m.angle_min, m.angle_increment, (t.translation.x, t.translation.y, yaw), self.boxes)
        out = LaserScan()
        out.header, out.angle_min, out.angle_max, out.angle_increment = m.header, m.angle_min, m.angle_max, m.angle_increment
        out.time_increment, out.scan_time, out.range_min, out.range_max = m.time_increment, m.scan_time, m.range_min, m.range_max
        out.ranges, out.intensities = ranges, list(m.intensities)
        self.pub.publish(out)
        self.dropped_total += n
        if n and time.monotonic() - self._last_log > 30.0:
            self._last_log = time.monotonic()
            self.get_logger().info(f"self-return filter: dropped {n} beam(s) this scan ({self.dropped_total} in total)")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ScanSelfFilter()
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
