"""Landmark bookkeeping tied to maps (no ROS imports; the CLIs below wrap it).

* `retag` rewrites the map id of waypoints / station predock poses (e.g. live SLAM session -> the map it was saved as).
* `predock_from_measure` re-derives a station's predock pose in the CURRENT map from a `measure_only` result and AMCL's pose.
"""

from __future__ import annotations

import math
import os
import tempfile
from pathlib import Path
from typing import Any

import yaml

from ob15_mission.shape_match import compose, inverse

Pose = tuple


def predock_from_measure(robot_in_map: Pose, rel: Pose, predock_offset: Pose = (-0.70, 0.0, 0.0)) -> tuple[Pose, Pose]:
    """(target_in_map, predock_in_map).

    `rel` is the robot pose in the station's TARGET frame (what `station measure_only` reports, e.g. (-0.579, +0.045, 1.7 deg));
    robot_map = target_map o rel, so target_map = robot_map o inverse(rel), and the predock pose is target_map o predock_offset."""
    target = compose(tuple(robot_in_map), inverse(tuple(rel)))
    return target, compose(target, tuple(predock_offset))


def _atomic_dump(path: Path, data: Any) -> None:
    fd, tmp = tempfile.mkstemp(dir=str(path.parent), suffix=".yaml")
    with os.fdopen(fd, "w") as fh:
        yaml.safe_dump(data, fh, sort_keys=False)
    os.replace(tmp, path)


def retag(waypoints_file: str | Path | None, stations_file: str | Path | None, new_id: str, only_from: str | None = None,
          dry_run: bool = False) -> list[str]:
    """Set `map_id` to new_id on waypoints and station predock poses.

    only_from=None   : only entries that have NO map id yet (adopt the untagged ones)
    only_from="live" : only entries tagged `live` (a SLAM session that has now been saved as new_id)
    only_from="any"  : every entry (re-bind after you checked the map really is the same place)
    Returns a line per entry changed."""
    changes: list[str] = []

    def wanted(cur: str) -> bool:
        return (not cur) if only_from is None else True if only_from == "any" else cur == only_from

    if waypoints_file and Path(waypoints_file).expanduser().exists():
        p = Path(waypoints_file).expanduser()
        data = yaml.safe_load(p.read_text(encoding="utf-8")) or {}
        for w in data.get("waypoints") or []:
            cur = str(w.get("map_id") or "")
            if wanted(cur) and cur != new_id:
                changes.append(f"waypoint {w.get('name')}: {cur or '(untagged)'} -> {new_id}")
                w["map_id"] = new_id
        if changes and not dry_run:
            _atomic_dump(p, data)
    n_wp = len(changes)
    if stations_file and Path(stations_file).expanduser().exists():
        p = Path(stations_file).expanduser()
        data = yaml.safe_load(p.read_text(encoding="utf-8")) or {}
        for e in data.get("stations") or []:
            pre = e.get("predock")
            if isinstance(pre, dict) and any(k in pre for k in ("x", "y")):
                cur = str(pre.get("map_id") or "")
                if wanted(cur) and cur != new_id:
                    changes.append(f"station {e.get('name')} predock: {cur or '(untagged)'} -> {new_id}")
                    pre["map_id"] = new_id
        if len(changes) > n_wp and not dry_run:
            _atomic_dump(p, data)
    return changes


def rederive_predock(stations_file: str | Path, name: str, robot_in_map: Pose, rel: Pose, map_id: str,
                     waypoints_file: str | Path | None = None, dry_run: bool = False) -> dict[str, Any]:
    """Write the station's predock map pose (and its predock waypoint, if it names one) from a measure_only result."""
    from ob15_mission.station import resolve_station, upsert_station
    from ob15_mission.waypoints import NavPose, upsert_waypoint
    st = resolve_station(name, stations_file)
    target, pre = predock_from_measure(robot_in_map, rel, st.predock_offset)
    entry = dict(st.predock)
    entry.update({"x": round(pre[0], 3), "y": round(pre[1], 3), "yaw_deg": round(math.degrees(pre[2]), 1), "frame_id": "map", "map_id": map_id})
    out = {"target": target, "predock": pre, "entry": entry}
    if not dry_run:
        upsert_station(stations_file, name, predock=entry)
        wp = entry.get("waypoint")
        if wp and waypoints_file:
            upsert_waypoint(waypoints_file, NavPose(str(wp), pre[0], pre[1], pre[2], "map", map_id), f"re-derived from station {name} measure")
    return out
