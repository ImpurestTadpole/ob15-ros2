"""Optional ROS 2 bridge for the web UI's "Go to" card.

Talks to ob15_description's go_to_zone node (std_msgs/std_srvs only):
  /go_to_zone/zones   (String JSON, latched)  -> GET  /api/nav/zones
  /go_to_zone/status  (String JSON, latched)  -> GET  /api/nav/status
  /go_to_zone/goal    (String)                <- POST /api/nav/go {"zone": name}
  /go_to_zone/cancel  (Trigger)               <- POST /api/nav/cancel

The HTTP server itself stays stdlib-only. This module imports rclpy lazily, and if that
fails (panel run outside a sourced ROS environment) NavBridge.available is False and the
card reports why instead of breaking the rest of the panel.
"""

from __future__ import annotations

import json
import threading
import time

NS = "/go_to_zone"


class NavBridge:
    def __init__(self) -> None:
        self.available = False
        self.error = ""
        self._zones = None
        self._status = None
        self._status_at = 0.0
        self._lock = threading.Lock()
        try:
            import rclpy
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.node import Node
            from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
            from std_msgs.msg import String
            from std_srvs.srv import Trigger
        except ImportError as exc:  # not running in a sourced ROS 2 shell
            self.error = f"ROS 2 not available to the web UI ({exc}); source ros2_ws/install/setup.bash"
            return

        self._String = String
        self._Trigger = Trigger
        rclpy.init(args=None)
        self._rclpy = rclpy
        node = Node("web_ui_nav_bridge")
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(String, f"{NS}/zones", self._on_zones, latched)
        node.create_subscription(String, f"{NS}/status", self._on_status, latched)
        self._goal_pub = node.create_publisher(String, f"{NS}/goal", 10)
        self._cancel_cli = node.create_client(Trigger, f"{NS}/cancel")
        self._node = node
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(node)
        threading.Thread(target=self._spin, daemon=True, name="nav_bridge").start()
        self.available = True

    def _spin(self) -> None:
        try:
            self._executor.spin()
        except Exception:  # shutdown races at exit
            pass

    def _on_zones(self, msg) -> None:
        with self._lock:
            self._zones = json.loads(msg.data)

    def _on_status(self, msg) -> None:
        with self._lock:
            self._status = json.loads(msg.data)
            self._status_at = time.time()

    # ── API used by server.py ────────────────────────────────────────────────

    def zones(self) -> dict:
        if not self.available:
            return {"available": False, "error": self.error, "zones": []}
        with self._lock:
            zones = self._zones
        if zones is None:
            return {"available": True, "connected": False, "zones": [],
                    "error": "go_to_zone node not found -- is nav_bringup running?"}
        return {"available": True, "connected": True, "zones": zones}

    def status(self) -> dict:
        if not self.available:
            return {"available": False, "error": self.error}
        with self._lock:
            status = dict(self._status) if self._status else None
        connected = self._goal_pub.get_subscription_count() > 0
        return {"available": True, "connected": connected, "status": status}

    def go(self, zone: str) -> tuple[bool, str]:
        if not self.available:
            return False, self.error
        if self._goal_pub.get_subscription_count() == 0:
            return False, "go_to_zone node not found -- is nav_bringup running?"
        self._goal_pub.publish(self._String(data=zone))
        return True, f"sent {zone}"

    def cancel(self) -> tuple[bool, str]:
        if not self.available:
            return False, self.error
        if not self._cancel_cli.wait_for_service(timeout_sec=2.0):
            return False, "go_to_zone node not found"
        done = threading.Event()
        fut = self._cancel_cli.call_async(self._Trigger.Request())
        fut.add_done_callback(lambda _f: done.set())
        if not done.wait(5.0):
            return False, "no reply from go_to_zone"
        res = fut.result()
        return bool(res.success), res.message

    def shutdown(self) -> None:
        if self.available:
            try:
                self._executor.shutdown(timeout_sec=1.0)
                self._node.destroy_node()
                self._rclpy.shutdown()
            except Exception:
                pass
