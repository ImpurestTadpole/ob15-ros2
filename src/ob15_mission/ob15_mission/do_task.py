"""do_task: do a TASK (drive to its station, dock, run its policy, undock), or go to a zone, dock at its station and run the station's policy.

    ros2 run ob15_mission do_task TASK_OR_ZONE [--station S] [--policy P] [--task "text"] [--duration SECONDS]
                                  [--return-to WAYPOINT|start] [--no-relocalize] [--no-align] [--no-undock] [--dry-run] [--json]
    ros2 run ob15_mission do_task --list [--json]

A task (~/ob15_missions/tasks.yaml, see tasks.py) names its station, policy, text and duration; a plain name is looked up as a task first, then as a
zone. `--task-name NAME` forces a task (`--task "text"` is still the policy's task text).

The plan is built from stations.yaml / the zones file / policies.yaml (see tasks.py). Anything wrong with the files is refused here,
before ROS starts, with every reason listed. What needs the live robot (e-stop, arms stowed, Nav2, map->base_link, fresh sensors, the
station's predock pose belongs to the loaded map) is the graph's first step, `preflight`, which refuses before the base moves.
Then `mission_runner` runs the graph (same restore/hand-back/stop behaviour as any mission; stop with /ob15/mission/stop).
Exit code: 0 done, 1 mission failed, 2 refused.
"""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
from pathlib import Path

from ob15_mission.tasks import TASKS_FILE, ZONES_FILE, load_task_defs, plan_task, registry, resolve_target
from ob15_mission.station import DEFAULT_FILE as STATIONS_FILE


def _share_policies() -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory("ob15_mission"), "config/policies.yaml")
    except Exception:
        return str(Path(__file__).resolve().parents[1] / "config" / "policies.yaml")


def main(argv: list[str] | None = None) -> None:
    ap = argparse.ArgumentParser(prog="do_task", description=__doc__.split("\n\n")[0])
    ap.add_argument("zone", nargs="?", help="a task name (looked up first) or a zone name")
    ap.add_argument("--task-name", help="run this task (its station, policy, text, duration); same as giving the task name alone")
    ap.add_argument("--tasks-file", default=TASKS_FILE)
    ap.add_argument("--station")
    ap.add_argument("--policy", help="policy profile (default: the station's)")
    ap.add_argument("--task", help="task text for the policy (default: the station's / the profile's)")
    ap.add_argument("--duration", type=float, help="policy run time in seconds")
    ap.add_argument("--return-to", help="a waypoint name, or 'start' (where the robot was when the task began)")
    ap.add_argument("--no-relocalize", action="store_true")
    ap.add_argument("--no-align", action="store_true", help="do not slide onto the predock before the dock")
    ap.add_argument("--no-undock", action="store_true", help="leave the robot at the table after the policy")
    ap.add_argument("--dry-run", action="store_true", help="print the plan, do not move")
    ap.add_argument("--list", action="store_true", help="list zones, stations and whether each can run")
    ap.add_argument("--json", action="store_true")
    ap.add_argument("--stations-file", default=STATIONS_FILE)
    ap.add_argument("--zones-file", default=ZONES_FILE)
    ap.add_argument("--policies-file", default=_share_policies())
    ap.add_argument("--graph-dir", default=os.path.expanduser("~/ob15_missions/graphs"))
    a = ap.parse_args(argv)

    if a.list:
        reg = registry(a.stations_file, a.zones_file, a.policies_file, tasks_file=a.tasks_file)
        if a.json:
            print(json.dumps(reg, indent=2))
        else:
            for z in reg["zones"]:
                print(f"{z['name']:<18} {z['type'] or '-':<16} stations: {', '.join(z['stations']) or '(none)'}")
            for n, s in reg["stations"].items():
                print(f"  station {n:<20} zone {s['zone'] or '-':<14} policy {s['policy'] or '-':<24} taught {s['taught']} predock {s['predock']}")
            for t in reg["tasks"]:
                print(f"  task    {t['name']:<20} station {t['station']:<20} policy {t['policy']:<24} " + ("runnable" if t["runnable"] else f"NOT runnable: {t['reason']}"))
            for e in reg["task_errors"]:
                print("  task file:", e)
            print("policies:", ", ".join(reg["policies"]))
        return
    if not a.zone and not a.task_name:
        ap.error("a task or zone name is required (or --list)")
    task_name, zone = a.task_name, a.zone or ""
    if zone and not task_name and resolve_target(zone, load_task_defs(a.tasks_file)[0])[0] == "task":
        task_name, zone = zone, ""
    plan = plan_task(zone, task_name=task_name, tasks_file=a.tasks_file, station=a.station, policy=a.policy, task_text=a.task, duration_s=a.duration, return_to=a.return_to,
                     relocalize=not a.no_relocalize, align=not a.no_align, undock=not a.no_undock, stations_file=a.stations_file,
                     zones_file=a.zones_file, policies_file=a.policies_file)
    if a.json:
        print(json.dumps(plan.to_dict(), indent=2))
    else:
        print(f"{'task ' + plan.task_name + '  ' if plan.task_name else ''}zone {plan.zone}  station {plan.station or '-'}  policy {plan.policy or '-'}  duration {plan.duration_s:g}s")
        for n in plan.notes:
            print("  note:", n)
        for t in plan.graph.get("subtasks", []):
            print(f"  {t['id']:<12} {t['backend']:<10} {json.dumps(t.get('params', {}))}")
        for r in plan.reasons:
            print("REFUSED:", r)
    if not plan.ok:
        sys.exit(2)
    if a.dry_run:
        return
    gdir = Path(a.graph_dir).expanduser()
    gdir.mkdir(parents=True, exist_ok=True)
    path = gdir / f"{plan.graph['name']}.json"
    path.write_text(json.dumps(plan.graph, indent=2))
    cmd = ["ros2", "run", "ob15_mission", "mission_runner", "--ros-args", "-p", f"mission:={path}",
           "-p", f"policies_file:={a.policies_file}", "-p", f"stations_file:={a.stations_file}"]
    sys.exit(subprocess.call(cmd))


if __name__ == "__main__":
    main()
