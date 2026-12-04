"""Named waypoints (map-frame poses) for nav2 subtasks (no ROS imports).

File format (also reads ohho-omnibot's waypoints.yaml, which nests x/y under ``position``):

  frame_id: map
  map: /home/jetson/ros_maps/apartment.yaml   # the map these poses belong to (informational)
  waypoints:
    - name: packing_station
      x: 1.25
      y: -0.40
      yaw_deg: 90.0
"""

from __future__ import annotations

import math
import os
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Mapping

import yaml


@dataclass(frozen=True)
class NavPose:
    name: str
    x: float
    y: float
    yaw: float           # rad
    frame_id: str = "map"
    map_id: str = ""     # the map this pose was recorded on (ob15_mission.mapid); "" = recorded before maps were tracked


class NavGoalError(ValueError):
    def __init__(self, reason: str, message: str):
        super().__init__(message)
        self.reason = reason


def _yaw_of(entry: Mapping[str, Any]) -> float:
    if "yaw" in entry:
        return float(entry["yaw"])
    if "yaw_deg" in entry:
        return math.radians(float(entry["yaw_deg"]))
    q = entry.get("orientation")
    if isinstance(q, Mapping):
        qx, qy, qz, qw = (float(q.get(k, 0.0)) for k in ("x", "y", "z", "w"))
        return math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    return 0.0


def parse_waypoints(data: Mapping[str, Any] | None) -> dict[str, NavPose]:
    data = data or {}
    frame = str(data.get("frame_id") or "map")
    out: dict[str, NavPose] = {}
    for entry in data.get("waypoints") or []:
        name = str(entry.get("name", "")).strip()
        if not name:
            continue
        pos = entry.get("position") if isinstance(entry.get("position"), Mapping) else entry
        x, y, yaw = float(pos["x"]), float(pos["y"]), _yaw_of(entry)
        if not all(math.isfinite(v) for v in (x, y, yaw)):
            raise ValueError(f"waypoint {name!r} is not finite")
        out[name] = NavPose(name, x, y, yaw, str(entry.get("frame_id") or frame), str(entry.get("map_id") or ""))
    return out


def load_waypoints(path: str | Path) -> dict[str, NavPose]:
    p = Path(path).expanduser()
    if not p.exists():
        return {}
    return parse_waypoints(yaml.safe_load(p.read_text(encoding="utf-8")))


def upsert_waypoint(path: str | Path, pose: NavPose, note: str = "") -> None:
    """Add or replace one waypoint, keeping the others and the file's top-level keys."""
    p = Path(path).expanduser()
    data: dict[str, Any] = {}
    if p.exists():
        data = yaml.safe_load(p.read_text(encoding="utf-8")) or {}
    data.setdefault("frame_id", "map")
    wps = [w for w in (data.get("waypoints") or []) if str(w.get("name")) != pose.name]
    entry: dict[str, Any] = {"name": pose.name, "x": round(pose.x, 3), "y": round(pose.y, 3),
                             "yaw_deg": round(math.degrees(pose.yaw), 1)}
    if pose.frame_id != data["frame_id"]:
        entry["frame_id"] = pose.frame_id
    if pose.map_id:
        entry["map_id"] = pose.map_id
    if note:
        entry["note"] = note
    wps.append(entry)
    data["waypoints"] = wps
    p.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(dir=str(p.parent), suffix=".yaml")
    with os.fdopen(fd, "w") as fh:
        yaml.safe_dump(data, fh, sort_keys=False)
    os.replace(tmp, p)


def travel_yaw(start_xy: tuple[float, float], goal: NavPose, max_dev_deg: float = 25.0, min_dist_m: float = 0.6) -> float:
    """Goal heading that avoids Nav2's final turn in place: the bearing from where the robot is to the goal, when that is within
    max_dev_deg of the wanted heading (the last path leg then already points that way); otherwise the wanted heading itself.
    Used for a station's predock pose, whose heading error the station planner corrects (its first-fix capture is +-30 deg)."""
    dx, dy = goal.x - start_xy[0], goal.y - start_xy[1]
    if math.hypot(dx, dy) < min_dist_m:
        return goal.yaw
    bearing = math.atan2(dy, dx)
    d = math.atan2(math.sin(bearing - goal.yaw), math.cos(bearing - goal.yaw))
    return bearing if abs(math.degrees(d)) <= max_dev_deg else goal.yaw


def already_there(here: tuple[float, float, float], goal: NavPose, xy_m: float, yaw_deg: float,
                  lateral_m: float | None = None) -> tuple[bool, str]:
    """Is the robot (map pose x, y, yaw) within xy_m and yaw_deg of the goal's own pose? (-> skip the Nav2 leg)
    lateral_m: also require the sideways offset in the goal's frame to be this small (a dock wants the robot ON its line: 18 cm to
    the side is "0.18 m away" but leaves the dock a big lateral correction that Nav2 would have removed)."""
    dx, dyw = here[0] - goal.x, here[1] - goal.y
    d = math.hypot(dx, dyw)
    dy = abs(math.degrees(math.atan2(math.sin(here[2] - goal.yaw), math.cos(here[2] - goal.yaw))))
    along = math.cos(goal.yaw) * dx + math.sin(goal.yaw) * dyw
    lat = -math.sin(goal.yaw) * dx + math.cos(goal.yaw) * dyw
    ok = d <= xy_m and dy <= yaw_deg and (lateral_m is None or abs(lat) <= lateral_m)
    return ok, f"{d:.2f} m / {dy:.0f} deg from {goal.name} (along {along*100:+.0f} cm, sideways {lat*100:+.0f} cm)"


def resolve_nav_goal(params: Mapping[str, Any], poses: Mapping[str, NavPose], current_map: str | None = None,
                     require_map_id: bool = False, check_map: bool = False) -> NavPose:
    """Named waypoint, or an explicit pose (x, y, optional yaw in rad or yaw_deg).

    With check_map=True a named waypoint must have been recorded on `current_map` (a different map is refused as "wrong_map";
    an untagged one is refused only when require_map_id is set). Explicit poses are the caller's responsibility."""
    if not isinstance(params, Mapping):
        raise NavGoalError("rejected", "nav2 params must be an object")
    name = params.get("waypoint")
    if isinstance(name, str) and name.strip():
        pose = poses.get(name.strip())
        if pose is None:
            known = ", ".join(sorted(poses)) or "(none saved)"
            raise NavGoalError("rejected", f"unknown waypoint {name.strip()!r}; known: {known}")
        if check_map:
            from ob15_mission.mapid import check
            verdict, why = check(pose.map_id, current_map)
            if verdict in ("mismatch", "unknown") or (verdict == "untagged" and require_map_id):
                raise NavGoalError("wrong_map", f"waypoint {pose.name!r}: {why}")
        return pose
    if "x" in params and "y" in params:
        try:
            x, y, yaw = float(params["x"]), float(params["y"]), _yaw_of(params)
        except (TypeError, ValueError) as exc:
            raise NavGoalError("rejected", "nav2 pose is not numeric") from exc
        if not all(math.isfinite(v) for v in (x, y, yaw)):
            raise NavGoalError("rejected", "nav2 pose is not finite")
        return NavPose(str(params.get("label") or "pose"), x, y, yaw, str(params.get("frame_id") or "map"))
    raise NavGoalError("rejected", "nav2 subtask needs 'waypoint' or 'x' and 'y'")
