#!/usr/bin/env python3
"""cmd_vel_gate: the fail-closed gate after the collision monitor (rules and the bypass for the dock: gate_logic.py).

Subscribes  /cmd_vel_mux (twist_mux out), /cmd_vel_safe (collision_monitor out), every twist_mux input and the e-stop lock (to run its OWN SourceTracker: it does not
            depend on the cmd_vel_source node)
Publishes   /cmd_vel_raw  (the limiter's input; this node is the only publisher of it)
Parameters  mux_config (path to twist_mux.yaml, required), topic_prefix ("" on the robot; tests move every topic), tick_hz (20)
"""
import sys
import time

import rclpy
import yaml
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool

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
        path = str(self.get_parameter("mux_config").value)
        if not path:
            raise SystemExit("cmd_vel_gate: parameter mux_config (path to twist_mux.yaml) is required")
        with open(path, encoding="utf-8") as f:
            inputs, locks = load_table(yaml.safe_load(f))
        self.tracker = SourceTracker(inputs, locks)
        self.gate = Gate(self.tracker)
        pre = str(self.get_parameter("topic_prefix").value)
        self.out = self.create_publisher(Twist, pre + "/cmd_vel_raw", 10)
        for e in inputs:
            self.create_subscription(Twist, pre + e.topic, lambda m, e=e: self._on_input(e.name, m), 10)
        for e in locks:
            self.create_subscription(Bool, pre + e.topic, lambda m, n=e.name: self.tracker.on_lock(n, time.monotonic(), m.data), 10)
        self.create_subscription(Twist, pre + "/cmd_vel_mux", self._on_mux, 10)
        self.create_subscription(Twist, pre + "/cmd_vel_safe", self._on_safe, 10)
        self.create_timer(1.0 / float(self.get_parameter("tick_hz").value), self._tick)
        self._last_why = ""

    def _on_input(self, name: str, m: Twist) -> None:
        now = time.monotonic()
        self.tracker.on_cmd(name, now, _vel(m))
        if name == self.gate.dock_name:
            self.gate.on_dock(now, _vel(m))

    def _publish(self, o) -> None:
        if o is None:
            return
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = o.vel
        self.out.publish(msg)

    def _log(self) -> None:
        if self.gate.last_why != self._last_why:
            self._last_why = self.gate.last_why
            if self._last_why:
                self.get_logger().info(f"gate: not passing / no bypass: {self._last_why}")

    def _on_mux(self, m: Twist) -> None:
        self._publish(self.gate.on_mux(time.monotonic(), _vel(m)))
        self._log()

    def _on_safe(self, m: Twist) -> None:
        self._publish(self.gate.on_safe(time.monotonic(), _vel(m)))
        self._log()

    def _tick(self) -> None:
        self._publish(self.gate.tick(time.monotonic()))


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
