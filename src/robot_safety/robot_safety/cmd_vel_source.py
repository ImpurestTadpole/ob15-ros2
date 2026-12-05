#!/usr/bin/env python3
"""cmd_vel_source: publishes which velocity source twist_mux is passing, from the SAME table (velocity_source.py). Listens only; never publishes a velocity.

Publishes   /ob15/cmd_vel_source  std_msgs/String  JSON {"source", "passes", "moving", "fresh", "why", "footprint_ok"}  at `publish_hz` (and latched for late joiners)
            footprint_ok: null = not watched, true/false = the collision monitor's footprint (/ob15/collision_footprint, robot_safety/footprint_pub) is / is not arriving
Parameters  mux_config (path to config/twist_mux.yaml, required), publish_hz (5.0), watch_footprint (false: true when the collision monitor runs), topic_prefix
"""
import json
import sys
import time

import rclpy
import yaml
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String

from geometry_msgs.msg import PolygonStamped
from robot_safety.footprint_watch import FootprintWatch
from robot_safety.velocity_source import SourceTracker, load_table


class CmdVelSource(Node):
    def __init__(self, **node_kwargs) -> None:         # node_kwargs: namespace / parameter_overrides (tests)
        super().__init__("cmd_vel_source", **node_kwargs)
        self.declare_parameter("mux_config", "")
        self.declare_parameter("publish_hz", 5.0)
        self.declare_parameter("watch_footprint", False)
        self.declare_parameter("topic_prefix", "")        # tests move every topic under a private prefix; empty on the robot
        path = str(self.get_parameter("mux_config").value)
        if not path:
            raise SystemExit("cmd_vel_source: parameter mux_config (path to twist_mux.yaml) is required")
        with open(path, encoding="utf-8") as f:
            inputs, locks = load_table(yaml.safe_load(f))
        self.tracker = SourceTracker(inputs, locks)
        pre = str(self.get_parameter("topic_prefix").value)
        for e in inputs:
            self.create_subscription(Twist, pre + e.topic, lambda m, n=e.name: self.tracker.on_cmd(n, time.monotonic(), (m.linear.x, m.linear.y, m.angular.z)), 10)
        for e in locks:
            self.create_subscription(Bool, pre + e.topic, lambda m, n=e.name: self.tracker.on_lock(n, time.monotonic(), m.data), 10)
        self.pub = self.create_publisher(String, pre + "/ob15/cmd_vel_source", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                                                                           reliability=ReliabilityPolicy.RELIABLE))
        self.fp_watch = FootprintWatch(started=time.monotonic()) if bool(self.get_parameter("watch_footprint").value) else None
        if self.fp_watch is not None:
            self.create_subscription(PolygonStamped, pre + "/ob15/collision_footprint", lambda _m: self.fp_watch.on_msg(time.monotonic()), 10)
        self.create_timer(1.0 / float(self.get_parameter("publish_hz").value), self._tick)
        self._last = ""

    def _tick(self) -> None:
        d = self.tracker.decide(time.monotonic())
        fp_ok = None
        if self.fp_watch is not None:
            now = time.monotonic()
            fp_ok = self.fp_watch.ok(now)
            edge = self.fp_watch.edge(now)
            if edge == "missing":
                self.get_logger().warn("collision monitor footprint is NOT being published (footprint_pub down?): the approach rule keeps its last shape, or has none if it never got one")
            elif edge == "recovered":
                self.get_logger().info("collision monitor footprint is being published again")
        msg = json.dumps({"source": d.source, "passes": d.passes, "moving": d.moving, "fresh": list(d.fresh), "why": d.why, "footprint_ok": fp_ok}, separators=(",", ":"))
        self.pub.publish(String(data=msg))
        if d.source != self._last:
            self.get_logger().info(f"velocity source: {d.source}" + (f" ({d.why})" if d.why else ""))
            self._last = d.source


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CmdVelSource()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
