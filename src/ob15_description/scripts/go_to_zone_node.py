#!/usr/bin/env python3
"""go_to_zone_node — drive OB15 to a named place from robot_zones' apartment_zones.yaml.

Topics (std_msgs only, so the CLI and web UI need no custom message package):
    ~/goal    (std_msgs/String, sub)  zone name to drive to, e.g. "kitchen"
    ~/status  (std_msgs/String, pub, latched)  JSON:
                {"seq": n, "state": "idle|navigating|succeeded|failed|canceled|rejected",
                 "zone": ..., "target": {"x","y","yaw"}, "message": ...,
                 "distance_remaining": m, "eta_s": s, "map_ok": bool}
    ~/zones   (std_msgs/String, pub, latched)  JSON list of
                {"name", "type", "room", "target": {...}, "unmeasured": bool}
Services:
    ~/cancel  (std_srvs/Trigger)  cancel the current go-to
    ~/reload  (std_srvs/Trigger)  re-read zones_file

Which pose is used: a zone's approach_pose if it has one (work surfaces -- Nav2 stops
there, ~0.30 m back from the surface, because a goal pressed against a counter fights
inflation), otherwise its parking_pose (rooms). Zones whose pose is still the 0,0,0
placeholder are listed as "unmeasured" and refused.

Map check: zone poses are only meaningful in the frame of the map they were drawn on
(robot_zones/maps/apartment_lidar.yaml). The live /map's origin and resolution must match
expected_map_yaml, otherwise goals are refused. That stops a SLAM session (whose map
frame starts wherever the robot booted) sending the robot to the wrong place.
"""

import json
import math
import os
from threading import Lock

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from geometry_msgs.msg import PoseStamped, Quaternion
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

_STATE_NAMES = {
    GoalStatus.STATUS_SUCCEEDED: "succeeded",
    GoalStatus.STATUS_CANCELED: "canceled",
    GoalStatus.STATUS_ABORTED: "failed",
}


def _robot_zones_file(*parts: str) -> str:
    try:
        return os.path.join(get_package_share_directory("robot_zones"), *parts)
    except PackageNotFoundError:
        return ""


def _latched(depth: int = 1) -> QoSProfile:
    return QoSProfile(
        depth=depth,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        reliability=ReliabilityPolicy.RELIABLE,
    )


class GoToZoneNode(Node):
    def __init__(self) -> None:
        super().__init__("go_to_zone")

        self.declare_parameter("zones_file", _robot_zones_file("config", "apartment_zones.yaml"))
        self.declare_parameter("expected_map_yaml", _robot_zones_file("maps", "apartment_lidar.yaml"))
        self.declare_parameter("map_topic", "/map")
        self.declare_parameter("nav_timeout_s", 180.0)

        self._lock = Lock()
        self._zones: dict[str, dict] = {}
        self._goal_handle = None
        self._status = {"seq": 0, "state": "idle", "zone": "", "target": None, "message": "",
                        "distance_remaining": None, "eta_s": None, "map_ok": False}
        self._expected_map = self._load_expected_map()
        self._map_ok = False
        self._map_msg = (self._expected_map or {}).get("error", "waiting for /map")

        cb = ReentrantCallbackGroup()
        self._status_pub = self.create_publisher(String, "~/status", _latched())
        self._zones_pub = self.create_publisher(String, "~/zones", _latched())
        self._nav = ActionClient(self, NavigateToPose, "/navigate_to_pose", callback_group=cb)
        self.create_subscription(String, "~/goal", self._on_goal, 10, callback_group=cb)
        self.create_subscription(
            OccupancyGrid, self.get_parameter("map_topic").value, self._on_map, _latched(),
            callback_group=cb,
        )
        self.create_service(Trigger, "~/cancel", self._cancel_cb, callback_group=cb)
        self.create_service(Trigger, "~/reload", self._reload_cb, callback_group=cb)
        self._deadline_timer = None

        self._load_zones()
        self._publish_status()
        self.get_logger().info(
            f"go_to_zone ready: {len(self._zones)} zones from {self.get_parameter('zones_file').value}"
        )

    # ── zones / map ──────────────────────────────────────────────────────────

    def _load_zones(self) -> None:
        path = self.get_parameter("zones_file").value
        try:
            with open(path) as fh:
                data = yaml.safe_load(fh) or {}
        except OSError as exc:
            self.get_logger().error(f"cannot read zones_file {path}: {exc}")
            data = {}
        zones = {}
        for z in data.get("zones", []):
            name = z.get("name")
            pose = z.get("approach_pose") or z.get("parking_pose")
            if not name or not pose:
                continue
            target = {k: float(pose.get(k, 0.0)) for k in ("x", "y", "yaw")}
            zones[name] = {
                "name": name,
                "type": z.get("type", "unknown"),
                "room": z.get("room", ""),
                "target": target,
                "uses_approach_pose": bool(z.get("approach_pose")),
                # 0,0,0 is the template placeholder (e.g. packing_station before it's measured)
                "unmeasured": all(abs(v) < 1e-9 for v in target.values()),
            }
        with self._lock:
            self._zones = zones
        listing = [
            {k: v for k, v in z.items() if k != "uses_approach_pose"}
            for z in sorted(zones.values(), key=lambda z: (z["type"] != "navigation_only", z["name"]))
        ]
        self._zones_pub.publish(String(data=json.dumps(listing)))

    def _load_expected_map(self):
        """None = check disabled (empty param). {"error": ...} = refuse every goal."""
        path = self.get_parameter("expected_map_yaml").value
        if not path:
            return None
        try:
            with open(path) as fh:
                d = yaml.safe_load(fh)
            return {"origin": [float(v) for v in d["origin"][:2]], "resolution": float(d["resolution"])}
        except (OSError, KeyError, TypeError, ValueError) as exc:
            # nav_bringup passes a non-existent path in slam mode on purpose: no saved
            # map means zone poses can't be trusted, so this must fail closed.
            self.get_logger().warn(f"cannot read expected_map_yaml {path}: {exc}; refusing goals")
            return {"error": "no saved map loaded (slam mode?) -- named places need "
                             "localize mode on robot_zones/maps/apartment_lidar.yaml"}

    def _on_map(self, msg: OccupancyGrid) -> None:
        if self._expected_map is None:
            self._map_ok, self._map_msg = True, "map check disabled"
        elif "error" in self._expected_map:
            self._map_ok, self._map_msg = False, self._expected_map["error"]
        else:
            o = msg.info.origin.position
            exp = self._expected_map
            ok = (abs(o.x - exp["origin"][0]) < 0.06 and abs(o.y - exp["origin"][1]) < 0.06
                  and abs(msg.info.resolution - exp["resolution"]) < 1e-6)
            self._map_ok = ok
            self._map_msg = "" if ok else (
                f"/map is not the apartment map (origin {o.x:.2f},{o.y:.2f} vs expected "
                f"{exp['origin'][0]:.2f},{exp['origin'][1]:.2f}) -- zones only work in "
                "localize mode on robot_zones/maps/apartment_lidar.yaml"
            )
        self._publish_status()

    # ── status ───────────────────────────────────────────────────────────────

    def _set(self, **kw) -> None:
        with self._lock:
            self._status.update(kw)
            self._status["seq"] += 1  # lets clients see a repeat of the same state
        self._publish_status()

    def _publish_status(self) -> None:
        with self._lock:
            self._status["map_ok"] = self._map_ok
            if self._status["state"] == "idle":
                self._status["message"] = "ready" if self._map_ok else self._map_msg
            payload = json.dumps(self._status)
        self._status_pub.publish(String(data=payload))

    # ── commands ─────────────────────────────────────────────────────────────

    def _on_goal(self, msg: String) -> None:
        name = msg.data.strip()
        with self._lock:
            zone = self._zones.get(name)
            busy = self._goal_handle is not None
        if zone is None:
            self._set(state="rejected", zone=name, target=None, message=f"unknown zone '{name}'")
            return
        if zone["unmeasured"]:
            self._set(state="rejected", zone=name, target=None,
                      message=f"'{name}' has no measured pose yet (still 0,0,0)")
            return
        if not self._map_ok:
            self._set(state="rejected", zone=name, target=None, message=self._map_msg)
            return
        if busy:
            # Replace the current goal: detach it first so its "canceled" result is
            # ignored by _on_result (it checks identity), then cancel it.
            with self._lock:
                old, self._goal_handle = self._goal_handle, None
            if old is not None:
                old.cancel_goal_async()
        if not self._nav.wait_for_server(timeout_sec=3.0):
            self._set(state="rejected", zone=name, target=None,
                      message="Nav2 NavigateToPose server not available -- is navigation running?")
            return

        t = zone["target"]
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = t["x"]
        goal.pose.pose.position.y = t["y"]
        half = t["yaw"] * 0.5
        goal.pose.pose.orientation = Quaternion(x=0.0, y=0.0, z=math.sin(half), w=math.cos(half))

        where = "approach pose" if zone["uses_approach_pose"] else "pose"
        self.get_logger().info(
            f"go_to {name}: {where} ({t['x']:.2f}, {t['y']:.2f}, yaw={math.degrees(t['yaw']):.0f}°)"
        )
        self._set(state="navigating", zone=name, target=t, message=f"driving to {name}",
                  distance_remaining=None, eta_s=None)
        fut = self._nav.send_goal_async(goal, feedback_callback=self._on_feedback)
        fut.add_done_callback(lambda f, n=name: self._on_goal_response(f, n))

    def _on_goal_response(self, future, name: str) -> None:
        gh = future.result()
        if gh is None or not gh.accepted:
            self._set(state="rejected", message=f"Nav2 rejected the goal for {name}")
            return
        with self._lock:
            self._goal_handle = gh
        timeout = float(self.get_parameter("nav_timeout_s").value)
        if self._deadline_timer is not None:
            self._deadline_timer.cancel()
        self._deadline_timer = self.create_timer(timeout, lambda g=gh: self._on_deadline(g))
        gh.get_result_async().add_done_callback(lambda f, g=gh, n=name: self._on_result(f, g, n))

    def _on_feedback(self, fb_msg) -> None:
        fb = fb_msg.feedback
        eta = fb.estimated_time_remaining.sec + fb.estimated_time_remaining.nanosec * 1e-9
        self._set(distance_remaining=round(float(fb.distance_remaining), 2),
                  eta_s=round(eta, 1) if eta > 0 else None)

    def _on_deadline(self, gh) -> None:
        if self._deadline_timer is not None:
            self._deadline_timer.cancel()
        with self._lock:
            current = self._goal_handle is gh
        if current:
            self.get_logger().warn("go_to: timed out, cancelling")
            gh.cancel_goal_async()
            self._set(message="timed out")

    def _on_result(self, future, gh, name: str) -> None:
        with self._lock:
            if self._goal_handle is not gh:
                return  # superseded by a newer goal
            self._goal_handle = None
        if self._deadline_timer is not None:
            self._deadline_timer.cancel()
        res = future.result()
        state = _STATE_NAMES.get(res.status if res else None, "failed")
        msg = {"succeeded": f"arrived at {name}", "canceled": "canceled"}.get(
            state, f"Nav2 could not reach {name}")
        self.get_logger().info(f"go_to {name}: {state}")
        self._set(state=state, message=msg, eta_s=None)

    def _cancel_cb(self, _req, res):
        with self._lock:
            gh = self._goal_handle
        if gh is None:
            res.success, res.message = False, "not navigating"
            return res
        gh.cancel_goal_async()
        res.success, res.message = True, "cancel requested"
        return res

    def _reload_cb(self, _req, res):
        self._load_zones()
        res.success, res.message = True, f"{len(self._zones)} zones loaded"
        return res


def main() -> None:
    rclpy.init()
    node = GoToZoneNode()
    from rclpy.executors import MultiThreadedExecutor

    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
