"""ROS node: save the robot's current map pose as a named waypoint when /ob15/waypoint/save receives a name (the same file, format and map id
tag as `ros2 run ob15_mission save_waypoint`). Replies on /ob15/waypoint/saved (latched, JSON). Started by the launch file in the interact/drive
profiles. It moves nothing."""

import json
import math
import os
import queue
import threading
from concurrent.futures import Future
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from ob15_interfaces.srv import SavePosition
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from ob15_foxglove.position_logic import check_save_position
from ob15_foxglove.waypoint_logic import parse_request


def _yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class WaypointSaver(Node):
    def __init__(self) -> None:
        super().__init__("foxglove_waypoint_saver")
        self.declare_parameter("waypoints_file", "~/ob15_missions/waypoints.yaml")
        self.declare_parameter("pose_max_age_s", 2.0)
        self.file = os.path.expanduser(str(self.get_parameter("waypoints_file").value))
        self.buf = Buffer()
        self.tfl = TransformListener(self.buf, self)
        self._amcl: tuple[float, tuple[float, float, float]] | None = None
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self._on_amcl, latched)
        self.pub = self.create_publisher(String, "/ob15/waypoint/saved", latched)
        self.q: queue.Queue = queue.Queue(maxsize=4)
        self.create_subscription(String, "/ob15/waypoint/save", self._on_save, 10)
        self.create_service(SavePosition, "/ob15/save_position", self._on_service, callback_group=ReentrantCallbackGroup())
        threading.Thread(target=self._worker, daemon=True, name="waypoint_worker").start()
        self.get_logger().info(f"waypoint saver: /ob15/waypoint/save -> {self.file}")

    def _on_amcl(self, m: PoseWithCovarianceStamped) -> None:
        p = m.pose.pose
        self._amcl = (time.monotonic(), (p.position.x, p.position.y, _yaw(p.orientation)))

    def _on_save(self, m: String) -> None:
        try:
            self.q.put_nowait((m.data, None))
        except queue.Full:
            self._reply({"ok": False, "error": "busy saving another waypoint: try again"})

    def _on_service(self, req: SavePosition.Request, res: SavePosition.Response) -> SavePosition.Response:
        """SAVE POSITION button: the same save as the topic, typed (name, overwrite) -> (ok, message, map_id). Runs in the worker so the TF / map-id calls never block this callback."""
        box: Future = Future()
        try:
            self.q.put_nowait(((req.name.strip(), bool(req.overwrite)), box))
        except queue.Full:
            res.ok, res.message = False, "busy saving another position: try again"
            return res
        try:
            d = box.result(timeout=15.0)
        except Exception as exc:
            d = {"ok": False, "error": f"no answer from the saver: {type(exc).__name__}"}
        res.ok = bool(d.get("ok"))
        res.message = (f"saved '{d['name']}' at x {d['x']}, y {d['y']}, yaw {d['yaw_deg']} deg on {d['map_id']}" if res.ok else str(d.get("error", "failed")))
        res.map_id = str(d.get("map_id", "")) if res.ok else ""
        return res

    def _reply(self, d: dict) -> None:
        self.get_logger().info(f"waypoint: {d}")
        self.pub.publish(String(data=json.dumps(d)))

    def _pose(self):
        try:
            t = self.buf.lookup_transform("map", "base_link", Time(), Duration(seconds=0.2)).transform
            return (t.translation.x, t.translation.y, _yaw(t.rotation))
        except Exception:
            pass
        if self._amcl and time.monotonic() - self._amcl[0] <= float(self.get_parameter("pose_max_age_s").value):
            return self._amcl[1]
        return None

    def _worker(self) -> None:
        while True:
            payload, box = self.q.get()
            try:
                d = self._save(payload)
            except Exception as exc:                                  # never let one bad request kill the worker
                d = {"ok": False, "error": f"{type(exc).__name__}: {exc}"}
            self._reply(d)
            if box is not None:
                box.set_result(d)

    def _save(self, payload) -> dict:
        from ob15_mission.mapid import fetch_current_map_id
        from ob15_mission.waypoints import NavPose, load_waypoints, upsert_waypoint
        try:
            existing = set(load_waypoints(self.file))
        except Exception:
            existing = set()
        here = self._pose()
        if isinstance(payload, tuple):                                # the service: (name, overwrite)
            name, overwrite = payload
            err = check_save_position(name, overwrite, existing, here is not None)
        else:                                                         # the topic: "name" or "overwrite:name"
            name, overwrite, err = parse_request(payload, existing)
            if not err and here is None:
                err = "no map -> base_link pose (is navigation running and localized?)"
        if err:
            return {"ok": False, "name": name, "error": err}
        mid = fetch_current_map_id(self, timeout=2.0, spin=False) or ""
        upsert_waypoint(self.file, NavPose(name, here[0], here[1], here[2], "map", mid), "saved from Foxglove")
        return {"ok": True, "name": name, "overwrote": overwrite, "x": round(here[0], 3), "y": round(here[1], 3),
               "yaw_deg": round(math.degrees(here[2]), 1), "map_id": mid or "(unknown: not tagged)", "file": self.file}


def main() -> None:
    rclpy.init()
    node = WaypointSaver()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
