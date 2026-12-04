"""Mission task graph: load, validate and order subtasks (no ROS imports).

Format follows ohho-omnibot's ``ohho.taskgraph/v1`` (subtasks with ``id``, ``depends_on``,
``backend``, ``params``) so graphs written for that runner load here too. OB15 backends:

  nav2    params: {"waypoint": "<name>"}  or  {"x": .., "y": .., "yaw": .., "frame_id": "map"}
  policy  params: {"profile": "<name in policies.yaml>", "duration_s": .., "task": ..}
  wait    params: {"seconds": ..}
  dock    params: {"gap_m": .., "speed": .., "max_travel_m": .., "measure_only": false}
  undock  params: {"distance_m": .., "speed": ..}
  station params: {"station": "<name in stations.yaml>", "measure_only": false, "set_predock": false, "undock_on_fail": true, "retries": 0}
          (measure_only + set_predock: also write the station's predock pose on the loaded map from the measurement and AMCL's pose)
          (retries: after a failure whose retreat confirmed, run the dock again from where the retreat left the robot; not after a
          stop rule or an e-stop reason)
          tagless table docking from the predock pose by shape matching (see station.py); the robot must
          already be at the station's predock pose (a preceding nav2 step)

  align       params: {"x": .., "y": .., "yaw_deg": ..}  slow holonomic slide (vx<=0.05, vy<=0.03, never reversing, lidar-swept) onto a map pose
              within 0.40 m / 20 deg of the robot, so the dock starts centred; further away it reports 'skipped' (Nav2's job)
  preflight   params: {"station": "<name>", "predock_map_id": ".."}  refuse BEFORE any motion: e-stop, arms stowed, Nav2, map->base_link,
          fresh scan / depth cloud, and the station's predock pose belongs to the loaded map (see tasks.preflight_problems)
  relocalize  params: {"only_if_poor": true}  match the lidar scan to the loaded map (/ob15/relocalize) when AMCL is unsure; fails
          the mission if it is unsure and no trusted match is found (the robot never drives on a guess)
  nav2 also takes {"skip_if_within_m": 0.3, "skip_if_within_deg": 10, "skip_if_lateral_m": 0.05}: succeed without driving when the robot is already that close to the
          goal (as taught) and AMCL is sure of its pose; {"yaw_mode": "travel", "max_dev_deg": 25}: arrive heading along the travel direction (when within max_dev of the
          given yaw) so Nav2 makes no final turn in place; {"mission_start": true} is the map pose the robot had when the mission began (to drive back)

Any other backend loads, then fails at run time with "backend unavailable" (same as ohho).
"""

from __future__ import annotations

import json
import re
from pathlib import Path
from typing import Any, Mapping

SCHEMAS = frozenset({"ob15.taskgraph/v1", "ohho.taskgraph/v1"})
BACKENDS = frozenset({"nav2", "policy", "wait", "dock", "undock", "station", "preflight", "relocalize", "align"})
ID_RE = re.compile(r"^[A-Za-z][A-Za-z0-9_-]{0,63}$")


class MissionGraphError(ValueError):
    """The graph file is not a usable mission."""


def load_graph(source: Mapping[str, Any] | str | Path) -> dict[str, Any]:
    """Load a graph from a dict, a JSON string, or a path, and validate it."""
    if isinstance(source, Mapping):
        graph = dict(source)
    else:
        text = str(source)
        path = Path(text).expanduser()
        if not text.lstrip().startswith("{") and path.exists():
            text = path.read_text(encoding="utf-8")
        try:
            graph = json.loads(text)
        except json.JSONDecodeError as exc:
            raise MissionGraphError(f"not valid JSON: {exc}") from exc
    validate_graph(graph)
    return graph


def validate_graph(graph: Mapping[str, Any]) -> None:
    if not isinstance(graph, Mapping):
        raise MissionGraphError("graph must be a JSON object")
    schema = graph.get("schema")
    if schema not in SCHEMAS:
        raise MissionGraphError(f"schema must be one of {sorted(SCHEMAS)}, got {schema!r}")
    subtasks = graph.get("subtasks")
    if not isinstance(subtasks, list) or not subtasks:
        raise MissionGraphError("subtasks must be a non-empty list")
    seen: set[str] = set()
    for i, task in enumerate(subtasks):
        if not isinstance(task, Mapping):
            raise MissionGraphError(f"subtask {i} is not an object")
        tid = task.get("id")
        if not isinstance(tid, str) or not ID_RE.match(tid):
            raise MissionGraphError(f"subtask {i}: id {tid!r} must match {ID_RE.pattern}")
        if tid in seen:
            raise MissionGraphError(f"duplicate subtask id {tid!r}")
        seen.add(tid)
        if not isinstance(task.get("backend"), str) or not task["backend"]:
            raise MissionGraphError(f"subtask {tid!r}: backend must be a non-empty string")
        deps = task.get("depends_on", [])
        if not isinstance(deps, list) or not all(isinstance(d, str) for d in deps):
            raise MissionGraphError(f"subtask {tid!r}: depends_on must be a list of ids")
        params = task.get("params", {})
        if not isinstance(params, Mapping):
            raise MissionGraphError(f"subtask {tid!r}: params must be an object")
        if task["backend"] == "station" and not (isinstance(params.get("station"), str) and params["station"].strip()):
            raise MissionGraphError(f"subtask {tid!r}: a station subtask needs params.station (a name in stations.yaml)")
    for task in subtasks:
        for dep in task.get("depends_on", []):
            if dep not in seen:
                raise MissionGraphError(f"subtask {task['id']!r} depends on unknown id {dep!r}")
            if dep == task["id"]:
                raise MissionGraphError(f"subtask {task['id']!r} depends on itself")
    order_subtasks(subtasks)  # raises on cycles


def order_subtasks(subtasks: list[Mapping[str, Any]]) -> list[Mapping[str, Any]]:
    """Dependency order, keeping file order among ready subtasks (stable Kahn sort)."""
    remaining = list(subtasks)
    done: set[str] = set()
    ordered: list[Mapping[str, Any]] = []
    while remaining:
        ready = [t for t in remaining if all(d in done for d in t.get("depends_on", []))]
        if not ready:
            ids = ", ".join(t["id"] for t in remaining)
            raise MissionGraphError(f"dependency cycle among: {ids}")
        nxt = ready[0]
        ordered.append(nxt)
        done.add(nxt["id"])
        remaining.remove(nxt)
    return ordered
