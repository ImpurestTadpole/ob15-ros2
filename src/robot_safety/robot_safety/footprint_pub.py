#!/usr/bin/env python3
"""footprint_pub: publishes the robot footprint (+ a margin) for the collision monitor's APPROACH polygon.

Why: in Humble an `action_type: approach` polygon IGNORES its `points` and reads its shape from a PolygonStamped topic (`footprint_topic`, default
local_costmap/published_footprint). Without a message the polygon is empty and the approach rule silently never fires (found 2026-12-04 with the real monitor).
The shape is the monitor config's own emergency ring (PolygonStop = OB15_FOOTPRINT + 1 cm), so there is a single source of truth: collision_monitor.yaml.
Publishes   <topic> (default /ob15/collision_footprint), geometry_msgs/PolygonStamped, frame base_link, every 0.2 s
Parameters  monitor_config (path to collision_monitor.yaml, required), polygon (default PolygonStop), topic, frame_id, hz
If this node is dead the approach rule is off (the stop ring and the slow zone still work).
"""
import sys

import rclpy
import yaml
from geometry_msgs.msg import Point32, PolygonStamped
from rclpy.node import Node


def ring_points(cfg: dict, polygon: str = "PolygonStop") -> list:
    flat = cfg["collision_monitor"]["ros__parameters"][polygon]["points"]
    return list(zip((float(v) for v in flat[0::2]), (float(v) for v in flat[1::2])))


class FootprintPub(Node):
    def __init__(self, **node_kwargs) -> None:
        super().__init__("footprint_pub", **node_kwargs)
        for n, v in (("monitor_config", ""), ("polygon", "PolygonStop"), ("topic", "/ob15/collision_footprint"), ("frame_id", "base_link"), ("hz", 5.0)):
            self.declare_parameter(n, v)
        path = str(self.get_parameter("monitor_config").value)
        if not path:
            raise SystemExit("footprint_pub: parameter monitor_config (path to collision_monitor.yaml) is required")
        with open(path, encoding="utf-8") as f:
            self.points = ring_points(yaml.safe_load(f), str(self.get_parameter("polygon").value))
        self.pub = self.create_publisher(PolygonStamped, str(self.get_parameter("topic").value), 10)
        self.create_timer(1.0 / float(self.get_parameter("hz").value), self._tick)

    def _tick(self) -> None:
        m = PolygonStamped()
        m.header.frame_id = str(self.get_parameter("frame_id").value)
        m.header.stamp = self.get_clock().now().to_msg()
        m.polygon.points = [Point32(x=x, y=y, z=0.0) for x, y in self.points]
        self.pub.publish(m)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FootprintPub()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main(sys.argv)
