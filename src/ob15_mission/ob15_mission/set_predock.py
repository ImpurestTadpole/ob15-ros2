"""set_predock: re-derive a station's predock pose from where the robot stands now (it moves nothing).

    ros2 run ob15_mission set_predock STATION [--dry-run]

RECOMMENDED:  ros2 run ob15_mission set_predock STATION --from-here
Place the robot ON the working spot (exactly the pose the policy was recorded at, arms stowed). It relocalizes (trusted scan match),
then target = the map pose, predock = target o predock_offset. Nothing moves.

Without --from-here: put the robot within 0.30 m of the target with the table in view and AMCL sure of its pose
(AUTO-LOCALIZE first); a measurement taken farther out is refused (the sideways reading slides along a flat table edge and is wrong
by more than 15 cm). It runs the station's `measure_only`, then target = AMCL pose o inverse(measure), predock = target o predock_offset,
and writes the predock into stations.yaml tagged with the loaded map's id (and the predock waypoint, if the station names one).
Exit 0 when the pose was written, 1 when the measurement or the localisation was not good enough (nothing is written then).
"""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
from pathlib import Path

from ob15_mission.station import DEFAULT_FILE as STATIONS_FILE


def build_graph(station: str, from_here: bool = False) -> dict:
    name = f"set_predock_{station}_{time.strftime('%Y%m%d_%H%M%S')}"
    if from_here:
        # the robot stands ON the working spot: a fresh trusted relocalize, then the target is the map pose itself (rel = 0)
        return {"schema": "ob15.taskgraph/v1", "name": name.replace("set_predock", "set_station"),
                "subtasks": [{"id": "relocalize", "depends_on": [], "backend": "relocalize", "params": {"only_if_poor": False}},
                             {"id": "set-station", "depends_on": ["relocalize"], "backend": "station",
                              "params": {"station": station, "from_here": True, "set_predock": True}}]}
    return {"schema": "ob15.taskgraph/v1", "name": name,
            "subtasks": [{"id": "measure", "depends_on": [], "backend": "station",
                          "params": {"station": station, "measure_only": True, "set_predock": True}}]}


def main(argv: list[str] | None = None) -> None:
    ap = argparse.ArgumentParser(prog="set_predock", description=__doc__.split("\n\n")[0])
    ap.add_argument("station")
    ap.add_argument("--stations-file", default=STATIONS_FILE)
    ap.add_argument("--graph-dir", default=os.path.expanduser("~/ob15_missions/graphs"))
    ap.add_argument("--from-here", action="store_true",
                    help="the robot stands ON the working spot (recommended): relocalize, then write target = map pose, predock = target o offset")
    ap.add_argument("--dry-run", action="store_true", help="print the graph, do not run it")
    a = ap.parse_args(argv)
    from ob15_mission.station import StationError, resolve_station
    try:
        resolve_station(a.station, a.stations_file)
    except (StationError, OSError, ValueError) as exc:
        raise SystemExit(f"REFUSED: {exc}")
    graph = build_graph(a.station, a.from_here)
    if a.dry_run:
        print(json.dumps(graph, indent=2))
        return
    d = Path(a.graph_dir).expanduser()
    d.mkdir(parents=True, exist_ok=True)
    path = d / f"{graph['name']}.json"
    path.write_text(json.dumps(graph, indent=2))
    sys.exit(subprocess.call(["ros2", "run", "ob15_mission", "mission_runner", "--ros-args", "-p", f"mission:={path}",
                              "-p", f"stations_file:={a.stations_file}"]))


if __name__ == "__main__":
    main()
