"""
zone_server — ROS2 node that loads apartment_zones.yaml and answers zone queries.

Services:
    ~/get_zone     (robot_zones_msgs/GetZone)   — query one zone by name
    ~/get_zone_at  (robot_zones_msgs/GetZoneAt) — which zone's region_polygon
                                                   contains this (x, y)?
    ~/list_zones   (std_srvs/Trigger)           — list all zone names

region_polygon is a separate, optional concept from parking_pose: a zone in
apartment_zones.yaml can define both (drive here to manipulate, AND this is
the room's boundary for "what room is the robot in" queries), either alone,
or neither. See apartment_zones.yaml's schema comment block for the field
format. Zones with no region_polygon simply never match get_zone_at -- they
have a point (parking_pose), not an area.
"""

from __future__ import annotations

import os
from typing import Any

import yaml
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from std_srvs.srv import Trigger
from robot_zones_msgs.srv import GetZone, GetZoneAt


def _point_in_polygon(x: float, y: float, polygon: list[list[float]]) -> bool:
    """Standard ray-casting point-in-polygon test.

    polygon is a list of [x, y] vertices, open (no need to repeat the first
    point at the end). Works for simple (non-self-intersecting) polygons,
    convex or not. Points exactly on an edge may resolve either way -- not
    a concern here (room boundaries, not precision geometry).
    """
    inside = False
    n = len(polygon)
    x1, y1 = polygon[-1]
    for i in range(n):
        x2, y2 = polygon[i]
        if ((y1 > y) != (y2 > y)) and (
            x < (x2 - x1) * (y - y1) / (y2 - y1) + x1
        ):
            inside = not inside
        x1, y1 = x2, y2
    return inside


def _default_zones_file() -> str:
    # Config is installed to share/robot_zones/config/ (see setup.py's
    # data_files) -- not resolvable via a relative path from the installed
    # module's own location (lib/pythonX/site-packages/robot_zones/), which
    # is a different directory tree from share/ after colcon install.
    return os.path.join(
        get_package_share_directory("robot_zones"), "config", "apartment_zones.yaml"
    )


class ZoneServer(Node):
    def __init__(self) -> None:
        super().__init__("zone_server")

        self.declare_parameter("zones_file", _default_zones_file())

        self._zones: dict[str, dict] = {}
        self._load_zones()

        self._get_zone_srv = self.create_service(
            GetZone, "~/get_zone", self._get_zone_cb
        )
        self._get_zone_at_srv = self.create_service(
            GetZoneAt, "~/get_zone_at", self._get_zone_at_cb
        )
        self._list_zones_srv = self.create_service(
            Trigger, "~/list_zones", self._list_zones_cb
        )

        self.get_logger().info(
            f"zone_server ready — {len(self._zones)} zones loaded"
        )
        for name in self._zones:
            self.get_logger().info(f"  zone: {name}")

    # ── data loading ─────────────────────────────────────────────────────────

    def _load_zones(self) -> None:
        path = self.get_parameter("zones_file").value
        if not os.path.isfile(path):
            self.get_logger().warn(f"zones_file not found: {path}")
            return
        with open(path) as fh:
            data = yaml.safe_load(fh) or {}
        for zone in data.get("zones", []):
            name = zone.get("name")
            if not name:
                continue
            polygon = zone.get("region_polygon")
            if polygon is not None and len(polygon) < 3:
                self.get_logger().warn(
                    f"zone '{name}': region_polygon has {len(polygon)} point(s), "
                    f"need >= 3 to enclose an area — dropping it (this zone won't "
                    f"match get_zone_at; get_zone will report region_polygon: null)"
                )
                zone = {**zone, "region_polygon": None}
            self._zones[name] = zone
        self.get_logger().info(f"Loaded zones from {path}")

    # ── service callbacks ─────────────────────────────────────────────────────

    def _get_zone_cb(self, request: GetZone.Request, response: GetZone.Response) -> GetZone.Response:
        """Return one zone as YAML, looked up by request.name."""
        name = request.name

        if not name or name not in self._zones:
            response.success = False
            response.zone_yaml = ""
            return response

        response.success = True
        response.zone_yaml = yaml.dump(self._zones[name], default_flow_style=False)
        return response

    def _get_zone_at_cb(self, request: GetZoneAt.Request, response: GetZoneAt.Response) -> GetZoneAt.Response:
        """Which zone's region_polygon contains (request.x, request.y)?

        Only zones with a valid region_polygon are checked -- point-only
        zones (parking_pose but no region_polygon) can never match, they
        have no area. First match (in zones_file list order) wins as the
        single zone_name; every match is reported in matches for callers
        that want to detect overlapping regions themselves.
        """
        matches = []
        for name, zone in self._zones.items():
            polygon = zone.get("region_polygon")
            if not polygon:
                continue
            if _point_in_polygon(request.x, request.y, polygon):
                matches.append(name)

        response.success = len(matches) > 0
        response.zone_name = matches[0] if matches else ""
        response.matches = matches
        return response

    def _list_zones_cb(self, _req, response: Trigger.Response) -> Trigger.Response:
        """Return YAML list of all zone names and their types."""
        summary = [
            {"name": z["name"], "type": z.get("type", "unknown")}
            for z in self._zones.values()
        ]
        response.success = True
        response.message = yaml.dump(summary, default_flow_style=False)
        return response


# ---------------------------------------------------------------------------
# entry point
# ---------------------------------------------------------------------------

def main(args=None) -> None:
    rclpy.init(args=args)
    node = ZoneServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
