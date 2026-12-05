#!/usr/bin/env python3
"""cmd_vel_gate: the fail-closed gate after the collision monitor (rules and the bypass for the dock: gate_logic.py).

Subscribes  /cmd_vel_mux (twist_mux out), /cmd_vel_safe (collision_monitor out), every twist_mux input and the e-stop lock (to run its OWN SourceTracker: it does not
            depend on the cmd_vel_source node)
Publishes   /cmd_vel_raw  (the limiter's input; this node is the only publisher of it)
            /ob15/collision_footprint (the approach rule's shape: a missing/old one closes the monitor path, see gate_logic.py)
Parameters  mux_config (path to twist_mux.yaml, required), topic_prefix ("" on the robot; tests move every topic), tick_hz (20),
            /scan_filtered (the monitor's scan source: no message for scan_timeout_s closes the monitor path, Humble would otherwise ignore the dead source)
            require_footprint (true), footprint_timeout_s (1.0), require_scan (true), scan_timeout_s (1.0), dock_max_linear (0.06), dock_max_angular (0.15)
Publishes   /ob15/gate_event (std_msgs/String JSON {kind: closed|reopened|estop_latch, why, count}, latched: the footprint watchdog's closures/reopenings; the status shows them)
Calls       /safety_monitor/trigger_estop (assert only) when the monitor path closed more than 3 times in 5 min
"""
import sys
import time

import rclpy
import yaml
from geometry_msgs.msg import Twist
from rclpy.node import Node
import json
import threading

from geometry_msgs.msg import PolygonStamped
from rclpy.qos import qos_profile_sensor_data, DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from robot_safety.gate_logic import Gate
from robot_safety.velocity_source import SourceTracker, load_table


def _vel(m: Twist):
    return (float(m.linear.x), float(m.linear.y), float(m.angular.z))


class CmdVelGate(Node):
    def __init__(self, **node_kwargs) -> None:
        super().__init__("cmd_vel_gate", **node_kwargs)
        self.declare_parameter("mux_config", "")
        self.declare_parameter("topic_prefix", "")
        self.declare_parameter("tick_hz", 20.0)
        self.declare_parameter("require_footprint", True)
        self.declare_parameter("footprint_timeout_s", 1.0)
        self.declare_parameter("require_scan", True)
        self.declare_parameter("scan_timeout_s", 1.0)
        self.declare_parameter("scan_topic", "/scan_filtered")
        self.declare_parameter("dock_max_linear", 0.06)
        self.declare_parameter("dock_max_angular", 0.15)
        path = str(self.get_parameter("mux_config").value)
        if not path:
            raise SystemExit("cmd_vel_gate: parameter mux_config (path to twist_mux.yaml) is required")
        with open(path, encoding="utf-8") as f:
            inputs, locks = load_table(yaml.safe_load(f))
        self.tracker = SourceTracker(inputs, locks)
        pre_ev = str(self.get_parameter("topic_prefix").value)
        self.gate = Gate(self.tracker, require_footprint=bool(self.get_parameter("require_footprint").value),
                         footprint_timeout_s=float(self.get_parameter("footprint_timeout_s").value),
                         require_scan=bool(self.get_parameter("require_scan").value), scan_timeout_s=float(self.get_parameter("scan_timeout_s").value),
                         dock_max_linear=float(self.get_parameter("dock_max_linear").value), dock_max_angular=float(self.get_parameter("dock_max_angular").value))
        self.event_pub = self.create_publisher(String, pre_ev + "/ob15/gate_event", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                                                                               reliability=ReliabilityPolicy.RELIABLE))
        self.estop_cli = self.create_client(Trigger, pre_ev + "/safety_monitor/trigger_estop")
        self._latch_pending = False
        self._latch_fut = None
        self._ev_lock = threading.Lock()
        pre = str(self.get_parameter("topic_prefix").value)
        self.out = self.create_publisher(Twist, pre + "/cmd_vel_raw", 10)
        for e in inputs:
            self.create_subscription(Twist, pre + e.topic, lambda m, e=e: self._on_input(e.name, m), 10)
        for e in locks:
            self.create_subscription(Bool, pre + e.topic, lambda m, n=e.name: self.tracker.on_lock(n, time.monotonic(), m.data), 10)
        self.create_subscription(LaserScan, pre + str(self.get_parameter("scan_topic").value), lambda _m: self.gate.on_scan(time.monotonic()), qos_profile_sensor_data)
        self.create_subscription(PolygonStamped, pre + "/ob15/collision_footprint", lambda _m: self.gate.on_footprint(time.monotonic()), 10)
        self.create_subscription(Twist, pre + "/cmd_vel_mux", self._on_mux, 10)
        self.create_subscription(Twist, pre + "/cmd_vel_safe", self._on_safe, 10)
        self.create_timer(1.0 / float(self.get_parameter("tick_hz").value), self._tick)
        self._last_why = ""

    def _on_input(self, name: str, m: Twist) -> None:
        now = time.monotonic()
        self.tracker.on_cmd(name, now, _vel(m))
        if name == self.gate.dock_name:
            self.gate.on_dock(now, _vel(m))

    def _events(self) -> None:
        with self._ev_lock:
            self._events_locked()

    def _events_locked(self) -> None:
        for ev in self.gate.pop_events():
            self.event_pub.publish(String(data=json.dumps({"kind": ev.kind, "why": ev.why, "count": ev.count}, separators=(",", ":"))))
            self.get_logger().warn(f"gate: {ev.kind}: {ev.why}") if ev.kind != "reopened" else self.get_logger().info(f"gate: {ev.kind}: {ev.why}")
            if ev.kind == "estop_latch":
                self._latch_pending = True
        if self._latch_pending and (self._latch_fut is None or self._latch_fut.done()):
            if self._latch_fut is not None and self._latch_fut.done():
                r = self._latch_fut.result()
                self._latch_fut = None
                if r is not None and r.success:
                    self._latch_pending = False
                    return
            if self.estop_cli.service_is_ready():
                self._latch_fut = self.estop_cli.call_async(Trigger.Request())
            else:
                self.get_logger().error("gate: must latch the e-stop but /safety_monitor/trigger_estop is not available (retrying)")

    def _publish(self, o) -> None:
        if o is None:
            return
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = o.vel
        self.out.publish(msg)

    def _log(self) -> None:
        if self.gate.closed_why != self._last_why:
            self._last_why = self.gate.closed_why
            self.get_logger().warn(f"gate: monitor path closed: {self._last_why}") if self._last_why else self.get_logger().info("gate: monitor path open")

    def _on_mux(self, m: Twist) -> None:
        self._publish(self.gate.on_mux(time.monotonic(), _vel(m)))
        self._log()

    def _on_safe(self, m: Twist) -> None:
        self._publish(self.gate.on_safe(time.monotonic(), _vel(m)))
        self._log()
        self._events()

    def _tick(self) -> None:
        self._publish(self.gate.tick(time.monotonic()))
        self._events()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CmdVelGate()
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
