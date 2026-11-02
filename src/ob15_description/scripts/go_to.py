#!/usr/bin/env python3
"""go_to — send OB15 to a named place (front end for go_to_zone_node).

    ros2 run ob15_description go_to kitchen      # drive there, print progress until done
    ros2 run ob15_description go_to --list       # list places
    ros2 run ob15_description go_to --cancel     # stop the current go-to
    ros2 run ob15_description go_to kitchen --no-wait

Ctrl-C while waiting cancels the trip.
"""

import argparse
import json
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

NS = "/go_to_zone"
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)


class Client(Node):
    def __init__(self) -> None:
        super().__init__("go_to_cli")
        self.status = None
        self.zones = None
        self.create_subscription(String, f"{NS}/status", lambda m: setattr(self, "status", json.loads(m.data)), LATCHED)
        self.create_subscription(String, f"{NS}/zones", lambda m: setattr(self, "zones", json.loads(m.data)), LATCHED)
        self.goal_pub = self.create_publisher(String, f"{NS}/goal", 10)
        self.cancel_cli = self.create_client(Trigger, f"{NS}/cancel")

    def spin_until(self, pred, timeout: float) -> bool:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            if pred():
                return True
        return False

    def cancel(self) -> str:
        if not self.cancel_cli.wait_for_service(timeout_sec=3.0):
            return "go_to_zone node not running"
        fut = self.cancel_cli.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        return fut.result().message if fut.result() else "no reply"


def main() -> int:
    ap = argparse.ArgumentParser(description="Send OB15 to a named place.")
    ap.add_argument("zone", nargs="?")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--cancel", action="store_true")
    ap.add_argument("--no-wait", action="store_true")
    a, _ = ap.parse_known_args()

    rclpy.init()
    c = Client()
    try:
        if not c.spin_until(lambda: c.zones is not None, 5.0):
            print("go_to_zone node not found -- start nav_bringup (it launches go_to_zone).")
            return 2
        if a.cancel:
            print(c.cancel())
            return 0
        if a.list or not a.zone:
            for z in c.zones:
                t = z["target"]
                flag = "  (unmeasured)" if z["unmeasured"] else ""
                print(f"  {z['name']:26} {z['type']:16} ({t['x']:6.2f}, {t['y']:6.2f}){flag}")
            return 0

        # Wait for the publisher<->subscriber match, then send.
        c.spin_until(lambda: c.goal_pub.get_subscription_count() > 0, 3.0)
        before = json.dumps(c.status)
        c.goal_pub.publish(String(data=a.zone))
        if not c.spin_until(lambda: json.dumps(c.status) != before, 5.0):
            print("no response from go_to_zone")
            return 2
        if a.no_wait:
            print(f"{c.status['state']}: {c.status['message']}")
            return 0
        last = None
        try:
            while True:
                rclpy.spin_once(c, timeout_sec=0.2)
                s = c.status
                line = f"{s['state']}: {s['message']}"
                if s.get("distance_remaining") is not None and s["state"] == "navigating":
                    line += f"  ({s['distance_remaining']:.2f} m left"
                    line += f", ~{s['eta_s']:.0f} s)" if s.get("eta_s") else ")"
                if line != last:
                    print(line, flush=True)
                    last = line
                if s["state"] != "navigating":
                    return 0 if s["state"] == "succeeded" else 1
        except KeyboardInterrupt:
            print("\ncancelling...", c.cancel())
            return 130
    finally:
        c.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
