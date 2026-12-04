"""Saved positions and saving maps from Foxglove: the rules (pure, tested). The nodes around them are ob15_api.py, waypoint_saver.py and map_saver.py.

A saved position is a waypoint of ~/ob15_missions/waypoints.yaml (map frame, tagged with the map it was saved on). The robot only drives to one when
that map is the one loaded now: a pose on another map is a pose in another place.
"""

from __future__ import annotations

import math
import re
from typing import Any, Callable, Mapping

NAME_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_-]{0,39}$")
MAP_NAME_RE = NAME_RE
CheckMap = Callable[[str | None, str | None], tuple[str, str]]     # ob15_mission.mapid.check: (entry map id, current map id) -> (verdict, why)


def position_usable(map_id: str, current_map: str | None, check: CheckMap) -> tuple[bool, str]:
    """Can the robot drive to a position saved on `map_id` while `current_map` is loaded? Untagged positions are not trusted."""
    verdict, why = check(map_id, current_map)
    if verdict == "ok":
        return True, ""
    return False, why or verdict


def position_rows(wps: Mapping[str, Any], current_map: str | None, check: CheckMap) -> list[dict[str, Any]]:
    """The rows of /ob15/positions, sorted by name. `wps` maps name -> an object with x, y, yaw (rad), map_id (and optionally note)."""
    rows = []
    for name in sorted(wps):
        w = wps[name]
        ok, why = position_usable(str(w.map_id or ""), current_map, check)
        rows.append({"name": name, "x": float(w.x), "y": float(w.y), "yaw_deg": round(math.degrees(float(w.yaw)), 1), "map_id": str(w.map_id or ""),
                     "usable": ok, "reason": why, "note": str(getattr(w, "note", "") or "")})
    return rows


def check_go_to_position(name: str, wps: Mapping[str, Any], current_map: str | None, estop: bool | None, mission_running: bool,
                         check: CheckMap, dry_run: bool = False) -> tuple[Any, str]:
    """(position, refusal). The refusal says why the robot must not drive there now ("" = go ahead)."""
    if not NAME_RE.match(name or ""):
        return None, "position must be a name (letters, digits, _ and -, up to 40 characters)"
    w = wps.get(name)
    if w is None:
        return None, f"no saved position called '{name}'; saved: {', '.join(sorted(wps)) or '(none)'}"
    if current_map is None:
        return None, "cannot tell which map is loaded (is navigation running?)"
    ok, why = position_usable(str(w.map_id or ""), current_map, check)
    if not ok:
        return None, f"'{name}' cannot be used on this map: {why}"
    if not dry_run:
        if estop is None:
            return None, "no /e_stop state yet: not navigating"
        if estop:
            return None, "e-stop is latched: clear it first"
        if mission_running:
            return None, "a mission is running: stop it first"
    return w, ""


def check_save_position(name: str, overwrite: bool, existing: set[str], have_pose: bool) -> str:
    """'' if the position may be saved, else why not."""
    if not NAME_RE.match(name or ""):
        return "position name must be 1-40 characters: letters, digits, _ or - (starting with a letter or digit)"
    if name in existing and not overwrite:
        return f"a position called '{name}' already exists: tick overwrite to replace it"
    if overwrite and name not in existing:
        return f"no position called '{name}' to overwrite: untick overwrite to create it"
    if not have_pose:
        return "no map -> base_link pose (is navigation running and localized?)"
    return ""


def check_save_map(name: str, overwrite: bool, exists: bool, slam_running: bool, localize_running: bool) -> str:
    """'' if the map may be saved now, else why not. Maps are saved while mapping (slam_toolbox); nothing here switches the stack mode."""
    if not MAP_NAME_RE.match(name or ""):
        return "map name must be 1-40 characters: letters, digits, _ or - (starting with a letter or digit)"
    if not slam_running:
        return ("no SLAM session running: maps are saved while mapping (the stack is in localize mode: start a mapping session first)"
                if localize_running else "no SLAM session running: maps are saved while mapping (slam_toolbox is not up)")
    if exists and not overwrite:
        return f"a map called '{name}' already exists: tick overwrite to replace it"
    return ""
