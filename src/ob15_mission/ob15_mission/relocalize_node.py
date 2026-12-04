"""Relocalize on load: put AMCL at the right pose on a saved map from one lidar scan. Never moves the robot.

    ros2 run ob15_mission relocalize                      # then:  ros2 service call /ob15/relocalize std_srvs/srv/Trigger
    ros2 run ob15_mission relocalize --ros-args -p map_yaml:=/home/jetson/maps/workroom_v1.yaml -p region:="[0.0,6.0,-3.0,2.0]"

The robot must stand still (checked: odom must not change during the collection). The service collects `collect_s`
of /scan, matches it against the map (ob15_mission.relocalize), first near AMCL's current pose, then over the whole
map/region, and publishes /initialpose ONLY when the match is unambiguous (score, margin and inlier thresholds).
Otherwise it refuses and returns the competing candidates; nothing is published. The Trigger response `message` is the
JSON summary. `-p publish:=false` matches and reports without publishing.

Parameters: map_yaml ("" = ask /map_server), scan_topic (/scan), collect_s (2.5), region ([] = whole map),
use_amcl_near (true), near_radius_m (1.5), publish (true), min_score (0.5), min_margin (0.08), min_inlier_frac (0.5).
"""
from __future__ import annotations

import json
import math
import threading
import time
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from .relocalize import MatchConfig, load_map, match_with_fallback, wrap
from .shape_match import scan_to_xy


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class RelocalizeNode(Node):
    def __init__(self) -> None:
        super().__init__("relocalize")
        for name, default in (("map_yaml", ""), ("scan_topic", "/scan"), ("collect_s", 2.5), ("region", [0.0] * 0),
                              ("use_amcl_near", True), ("near_radius_m", 1.5), ("publish", True), ("min_score", 0.5),
                              ("min_margin", 0.08), ("min_inlier_frac", 0.5)):
            self.declare_parameter(name, default)
        self._scans: deque = deque(maxlen=60)       # (monotonic arrival, LaserScan)
        self.tf = Buffer()
        self._tfl = TransformListener(self.tf, self)
        self._map_cache: tuple | None = None        # (yaml path, mtime, MapScore)
        self._busy = threading.Lock()
        self.create_subscription(LaserScan, self.get_parameter("scan_topic").value, lambda m: self._scans.append((time.monotonic(), m)),
                                 qos_profile_sensor_data, callback_group=ReentrantCallbackGroup())
        self._pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.create_service(Trigger, "/ob15/relocalize", self._on_call, callback_group=MutuallyExclusiveCallbackGroup())
        self.get_logger().info("relocalize ready: ros2 service call /ob15/relocalize std_srvs/srv/Trigger")

    # ── helpers ─────────────────────────────────────────────────────────
    def _cfg(self) -> MatchConfig:
        return MatchConfig(min_score=float(self.get_parameter("min_score").value), min_margin=float(self.get_parameter("min_margin").value),
                           min_inlier_frac=float(self.get_parameter("min_inlier_frac").value),
                           near_radius_m=float(self.get_parameter("near_radius_m").value))

    def _map_yaml(self) -> str | None:
        y = str(self.get_parameter("map_yaml").value)
        if y:
            return y
        try:
            from rcl_interfaces.srv import GetParameters
            cli = self.create_client(GetParameters, "/map_server/get_parameters")
            if not cli.wait_for_service(timeout_sec=1.0):
                return None
            req = GetParameters.Request()
            req.names = ["yaml_filename"]
            fut = cli.call_async(req)
            end = time.monotonic() + 2.0
            while not fut.done() and time.monotonic() < end:
                time.sleep(0.05)
            self.destroy_client(cli)
            if fut.done() and fut.result().values and fut.result().values[0].string_value:
                return fut.result().values[0].string_value
        except Exception:
            pass
        return None

    def _pose(self, target: str, source: str):
        try:
            t = self.tf.lookup_transform(target, source, Time(), Duration(seconds=0.3)).transform
            return (t.translation.x, t.translation.y, yaw_of(t.rotation))
        except Exception:
            return None

    def _points(self, scans) -> np.ndarray:
        out = []
        for _t, m in scans:
            try:
                ts = self.tf.lookup_transform("base_link", m.header.frame_id, Time(), Duration(seconds=0.3)).transform
            except Exception:
                continue
            out.append(scan_to_xy(m.ranges, m.angle_min, m.angle_increment, m.range_min, m.range_max,
                                  ts.translation.x, ts.translation.y, yaw_of(ts.rotation), max_range=8.0))
        return np.vstack(out) if out else np.zeros((0, 2))

    # ── the service ─────────────────────────────────────────────────────
    def _on_call(self, _req, resp):
        if not self._busy.acquire(blocking=False):
            resp.success, resp.message = False, json.dumps({"trusted": False, "reasons": ["another relocalize call is running"]})
            return resp
        try:
            out = self.run_once()
        except Exception as exc:                      # never let a bad map/scan kill the service
            out = {"trusted": False, "published": False, "reasons": [f"error: {exc}"]}
        finally:
            self._busy.release()
        resp.success = bool(out.get("published")) or (bool(out.get("trusted")) and not self.get_parameter("publish").value)
        resp.message = json.dumps(out)
        return resp

    def run_once(self) -> dict:
        yaml_path = self._map_yaml()
        if not yaml_path:
            return {"trusted": False, "published": False, "reasons": ["no map: set -p map_yaml:=... (no /map_server yaml_filename found)"]}
        import os
        mt = os.path.getmtime(yaml_path)
        if self._map_cache is None or self._map_cache[:2] != (yaml_path, mt):
            self._map_cache = (yaml_path, mt, load_map(yaml_path, self._cfg()))
        m = self._map_cache[2]

        start_odom = self._pose("odom", "base_link")
        t_start = time.monotonic()
        time.sleep(float(self.get_parameter("collect_s").value))
        scans = [(t, s) for t, s in list(self._scans) if t >= t_start]
        end_odom = self._pose("odom", "base_link")
        if len(scans) < 3:
            return {"trusted": False, "published": False, "reasons": [f"only {len(scans)} scans in {self.get_parameter('collect_s').value} s: is /scan running?"]}
        if start_odom is None or end_odom is None:
            return {"trusted": False, "published": False, "reasons": ["no odom -> base_link transform: is the base up?"]}
        moved = math.hypot(end_odom[0] - start_odom[0], end_odom[1] - start_odom[1])
        turned = abs(math.degrees(wrap(end_odom[2] - start_odom[2])))
        if moved > 0.03 or turned > 3.0:
            return {"trusted": False, "published": False, "reasons": [f"the robot moved while scanning ({moved * 100:.0f} cm, {turned:.0f} deg): stand still and retry"]}
        pts = self._points(scans)

        region = list(self.get_parameter("region").value)
        region = tuple(region) if len(region) == 4 else None
        near = self._pose("map", "base_link") if self.get_parameter("use_amcl_near").value else None
        res = match_with_fallback(pts, m, self._cfg(), region=region, near=near)
        out = res.summary()
        out.update({"map": yaml_path, "scans": len(scans), "published": False})
        if res.trusted and self.get_parameter("publish").value:
            self._publish(res.pose)
            out["published"] = True
        return out

    def _publish(self, pose) -> None:
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(pose[0]), float(pose[1])
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.01        # ~10 cm: AMCL starts tight and refines
        msg.pose.covariance[35] = 0.01                                 # ~6 deg
        self._pub.publish(msg)
        self.get_logger().info(f"published /initialpose ({pose[0]:.2f}, {pose[1]:.2f}, {math.degrees(pose[2]):.0f} deg)")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RelocalizeNode()
    ex = MultiThreadedExecutor(num_threads=4)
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
