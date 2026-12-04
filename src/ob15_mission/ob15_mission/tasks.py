"""Zones -> stations -> policies, and the `do_task` plan (pure Python, no ROS).

The registry is made of files that already exist:

  zones file     robot_zones/config/apartment_zones.yaml: `zones:` with name, type, parking_pose/approach_pose, region_polygon,
                 optional `stations: [..]` and `default_station:` (a zone can also be just a station's `region`)
  stations.yaml  one entry per taught table: region (= zone name), predock pose (+ map_id), signatures, `policy_profile`,
                 and the optional per-station defaults `task` (text) and `duration_s`
  policies.yaml  policy profiles (what `lerobot-rollout` runs)

A task is "do the policy of STATION in ZONE": defaults come from the station, a call may override station, policy, task text
and duration. `plan_task` returns the mission graph plus every reason the task cannot run, decided from the files alone;
the checks that need the live robot (map loaded, arms stowed, e-stop, localisation) are the graph's first step, `preflight`.

Graph:  preflight -> [relocalize (only if AMCL is unsure)] -> nav2 predock -> [relocalize again at the predock if AMCL grew unsure] -> station dock -> policy -> undock -> [nav2 back]
"""

from __future__ import annotations

import math
import os
import re
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Mapping

import yaml

from ob15_mission.mapid import check as check_map_id
from ob15_mission.profiles import ProfileError, build_run, load_profiles
from ob15_mission.station import DEFAULT_FILE as STATIONS_FILE, StationError, load_stations

ZONES_FILE = os.path.expanduser("~/ros2_ws/src/robot_zones/config/apartment_zones.yaml")
SIGMA_XY_POOR_M = 0.25          # AMCL position std-dev above this: not sure where we are
SIGMA_YAW_POOR_DEG = 10.0


class TaskError(ValueError):
    """A task that cannot be planned; .reasons lists every problem found."""

    def __init__(self, reasons: list[str]):
        super().__init__("; ".join(reasons))
        self.reasons = reasons


# ── files ─────────────────────────────────────────────────────────────────────
def _yaml(path: str | Path) -> dict[str, Any]:
    p = Path(path).expanduser()
    if not p.exists():
        return {}
    return yaml.safe_load(p.read_text(encoding="utf-8")) or {}


TASKS_FILE = os.path.expanduser("~/ob15_missions/tasks.yaml")           # the operator's tasks; when it is missing the packaged config/tasks.yaml is used
TASK_NAME_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]{0,59}$")
TASK_DURATION_MAX_S = 900.0
ZONES_OVERLAY = os.path.expanduser("~/ob15_missions/zones.yaml")     # zones drawn in the web panel: same format, tagged with a map id


def load_zones(path: str | Path = ZONES_FILE, overlay: str | Path | None = ZONES_OVERLAY) -> dict[str, dict[str, Any]]:
    """The zones file plus the panel's overlay (an overlay zone replaces a zone of the same name; the commented base file is never written)."""
    out = {str(z["name"]): dict(z) for z in (_yaml(path).get("zones") or []) if isinstance(z, Mapping) and z.get("name")}
    if overlay:
        for z in _yaml(overlay).get("zones") or []:
            if isinstance(z, Mapping) and z.get("name"):
                out[str(z["name"])] = {**dict(z), "source": "overlay"}
    return out


def _packaged_tasks_file() -> Path:
    try:
        from ament_index_python.packages import get_package_share_directory
        p = Path(get_package_share_directory("ob15_mission")) / "config" / "tasks.yaml"
        if p.exists():
            return p
    except Exception:
        pass
    return Path(__file__).resolve().parents[1] / "config" / "tasks.yaml"


def load_task_defs(path: str | Path | None = TASKS_FILE) -> tuple[dict[str, dict[str, Any]], list[str]]:
    """The task registry: ({name: {name, station, policy, task, duration_s, return_to}}, problems). Each entry is checked for its shape only
    (the station / profile / map are checked by plan_task); a bad entry is dropped and named in the problems, the others still load.
    `path` missing -> the packaged config/tasks.yaml; path None -> no tasks."""
    if path is None:
        return {}, []
    p = Path(path).expanduser()
    if not p.exists():
        p = _packaged_tasks_file()
    try:
        raw = _yaml(p).get("tasks") or []
    except (OSError, yaml.YAMLError) as exc:
        return {}, [f"cannot read {p}: {exc}"]
    out: dict[str, dict[str, Any]] = {}
    bad: list[str] = []
    if not isinstance(raw, list):
        return {}, [f"{p}: `tasks:` must be a list"]
    for i, e in enumerate(raw):
        label = f"{p.name} task #{i + 1}"
        if not isinstance(e, Mapping):
            bad.append(f"{label}: not a mapping")
            continue
        name = str(e.get("name") or "")
        label = f"task {name!r}" if name else label
        if not TASK_NAME_RE.match(name):
            bad.append(f"{label}: name must be letters, digits, _ . - (up to 60 characters)")
        elif name in out:
            bad.append(f"{label}: defined twice")
        elif not (isinstance(e.get("station"), str) and e["station"]):
            bad.append(f"{label}: `station` is required (a taught station)")
        elif not (isinstance(e.get("policy"), str) and e["policy"]):
            bad.append(f"{label}: `policy` is required (a profile in policies.yaml)")
        elif e.get("duration_s") not in (None, "") and (isinstance(e["duration_s"], bool) or not isinstance(e["duration_s"], (int, float))
                                                       or not 1.0 <= float(e["duration_s"]) <= TASK_DURATION_MAX_S):
            bad.append(f"{label}: duration_s must be between 1 and {TASK_DURATION_MAX_S:g} seconds")
        elif e.get("task") not in (None, "") and not isinstance(e["task"], str):
            bad.append(f"{label}: `task` must be text")
        elif e.get("return_to") not in (None, "") and not (isinstance(e["return_to"], str) and TASK_NAME_RE.match(e["return_to"])):
            bad.append(f"{label}: return_to must be a waypoint name or 'start'")
        else:
            out[name] = {"name": name, "station": e["station"], "policy": e["policy"], "task": str(e.get("task") or ""),
                         "duration_s": float(e["duration_s"]) if e.get("duration_s") not in (None, "") else None,
                         "return_to": str(e.get("return_to") or "")}
    return out, bad


def resolve_target(name: str, tasks: Mapping[str, Any]) -> tuple[str, str]:
    """A plain `do_task NAME`: a task name wins over a zone name. -> ("task" | "zone", name)."""
    return ("task", name) if name in tasks else ("zone", name)


def zone_names(zones: Mapping[str, Any], stations: Mapping[str, Any]) -> list[str]:
    """Every zone the robot can be told about: those in the zones file, plus the region of any taught station."""
    return sorted(set(zones) | {s.region for s in stations.values() if s.region})


def stations_in_zone(zone: str, zones: Mapping[str, Any], stations: Mapping[str, Any]) -> list[str]:
    listed = [str(n) for n in (zones.get(zone, {}).get("stations") or [])]
    return sorted({n for n in listed if n in stations} | {n for n, s in stations.items() if s.region == zone})


# ── localisation ──────────────────────────────────────────────────────────────
def reloc_still_valid(done: tuple[float, tuple[float, float, float]] | None, here: tuple[float, float, float] | None, now: float,
                      max_age_s: float = 180.0, max_move_m: float = 0.25, max_turn_deg: float = 15.0) -> bool:
    """A trusted scan-match relocalize ran at `done` = (monotonic time, map pose) and the robot is still within max_move_m / max_turn_deg of
    that pose: AMCL's sigma may be wide again after a long Nav2 leg, but the pose has not been lost."""
    if done is None or here is None or now - done[0] > max_age_s:
        return False
    d = math.hypot(here[0] - done[1][0], here[1] - done[1][1])
    dth = abs(math.degrees(math.atan2(math.sin(here[2] - done[1][2]), math.cos(here[2] - done[1][2]))))
    return d <= max_move_m and dth <= max_turn_deg


def amcl_is_poor(cov: list[float] | None, sigma_xy_m: float = SIGMA_XY_POOR_M, sigma_yaw_deg: float = SIGMA_YAW_POOR_DEG) -> tuple[bool, str]:
    """AMCL's 6x6 pose covariance (row-major, x y z roll pitch yaw): is its pose too uncertain to navigate on?"""
    if not cov or len(cov) != 36:
        return True, "no AMCL pose yet"
    sxy = math.sqrt(max(cov[0], cov[7], 0.0))
    syaw = math.degrees(math.sqrt(max(cov[35], 0.0)))
    if not all(math.isfinite(v) for v in (sxy, syaw)):
        return True, "AMCL covariance is not finite"
    if sxy > sigma_xy_m:
        return True, f"AMCL position sigma {sxy:.2f} m > {sigma_xy_m:g} m"
    if syaw > sigma_yaw_deg:
        return True, f"AMCL yaw sigma {syaw:.1f} deg > {sigma_yaw_deg:g} deg"
    return False, f"AMCL sigma {sxy:.2f} m / {syaw:.1f} deg"


def preflight_problems(f: Mapping[str, Any]) -> list[str]:
    """Reasons the robot cannot start the task NOW, from facts the mission node gathers (all keys optional = unknown = a problem):
    estop (bool), arms (bool, why), nav2 (bool), tf_map (bool), scan_age_s, cloud_age_s, map_current (id or None), predock_map_id,
    predock_taught (bool)."""
    out: list[str] = []
    if f.get("estop") is None:
        out.append("no /e_stop state received (is safety_monitor running?)")
    elif f["estop"]:
        out.append("E-STOP is latched (clear it deliberately; this task never does)")
    if not f.get("arms_ok"):
        out.append(f"arms not stowed: {f.get('arms_why') or 'unknown'}")
    if not f.get("nav2"):
        out.append("Nav2 navigate_to_pose server not available")
    if f.get("head_problem"):
        out.append(str(f["head_problem"]))
    if f.get("relocalize_needed") and not f.get("relocalize_ok"):
        out.append("/ob15/relocalize is not running (it starts with nav_bringup in localize mode; or: ros2 run ob15_mission relocalize)")
    if not f.get("tf_map"):
        out.append("no map->base_link transform (AMCL has no pose: relocalize or set the initial pose)")
    for key, label in (("scan_age_s", "/scan"), ("cloud_age_s", "self-filtered depth cloud")):
        age = f.get(key)
        if age is None or age > 2.0:
            out.append(f"{label} is not arriving" + ("" if age is None else f" (last {age:.1f} s ago)"))
    if f.get("predock_map_id") is not None or f.get("map_current") is not None:
        verdict, why = check_map_id(f.get("predock_map_id"), f.get("map_current"))
        if verdict in ("mismatch", "unknown"):
            out.append(f"station predock pose: {why}")
        elif verdict == "untagged" and f.get("require_map_id"):
            out.append(f"station predock pose: {why}")
    return out


# ── plan ──────────────────────────────────────────────────────────────────────
@dataclass
class TaskPlan:
    zone: str
    station: str = ""
    task_name: str = ""
    policy: str = ""
    task_text: str = ""
    duration_s: float = 0.0
    graph: dict[str, Any] = field(default_factory=dict)
    reasons: list[str] = field(default_factory=list)      # why it cannot run (empty = may run)
    notes: list[str] = field(default_factory=list)

    @property
    def ok(self) -> bool:
        return not self.reasons

    def to_dict(self) -> dict[str, Any]:
        return {"ok": self.ok, "zone": self.zone, "task_name": self.task_name, "station": self.station, "policy": self.policy, "task": self.task_text,
                "duration_s": self.duration_s, "reasons": self.reasons, "notes": self.notes,
                "steps": [{"id": t["id"], "backend": t["backend"], "params": t.get("params", {})} for t in self.graph.get("subtasks", [])]}


def _predock_pose(entry: Mapping[str, Any]) -> tuple[float, float, float] | None:
    pre = entry.get("predock") or {}
    try:
        return float(pre["x"]), float(pre["y"]), float(pre.get("yaw_deg", math.degrees(float(pre["yaw"])) if "yaw" in pre else 0.0))
    except (KeyError, TypeError, ValueError):
        return None


def _choose_station(plan: "TaskPlan", zone: str, station: str | None, stations: Mapping[str, Any], zones: Mapping[str, Any]) -> str | None:
    """The station to use in ZONE (or None, with the reason in plan.reasons)."""
    known = zone_names(zones, stations)
    if zone not in known:
        plan.reasons.append(f"unknown zone {zone!r}; known: {', '.join(known) or '(none)'}")
        return None
    candidates = stations_in_zone(zone, zones, stations)
    if station:
        if station not in stations:
            plan.reasons.append(f"unknown station {station!r}; taught: {', '.join(sorted(stations)) or '(none)'}")
            return None
        if station not in candidates:
            plan.reasons.append(f"station {station!r} belongs to zone {stations[station].region or '(none)'!r}, not {zone!r}")
            return None
        return station
    if not candidates:
        plan.reasons.append(f"zone {zone!r} has no taught station (teach one with `teach_station`, set its region to {zone!r})")
        return None
    if len(candidates) == 1:
        return candidates[0]
    default = str(zones.get(zone, {}).get("default_station") or "")
    if default in candidates:
        return default
    plan.reasons.append(f"zone {zone!r} has several stations ({', '.join(candidates)}): pass --station")
    return None


def plan_task(zone: str = "", *, task_name: str | None = None, current_map: str | None = None, tasks_file: str | Path | None = TASKS_FILE,
              station: str | None = None, policy: str | None = None, task_text: str | None = None,
              duration_s: float | None = None, return_to: str | None = None, relocalize: bool = True, undock: bool = True, align: bool = True,
              stations_file: str | Path = STATIONS_FILE, zones_file: str | Path = ZONES_FILE, policies_file: str | Path | None = None,
              profiles: Mapping[str, Any] | None = None, zones_overlay: str | Path | None = ZONES_OVERLAY) -> TaskPlan:
    """Resolve ZONE to a station and a policy and build the mission graph. Never raises for a bad task: see TaskPlan.reasons."""
    plan = TaskPlan(zone=zone)
    stations = {}
    try:
        stations = load_stations(stations_file)
    except (StationError, OSError, ValueError, yaml.YAMLError) as exc:
        plan.reasons.append(f"cannot read {stations_file}: {exc}")
        return plan
    zones = load_zones(zones_file, zones_overlay)
    if task_name:
        # TASK first: the task names its station (the predefined location), policy, text, duration and return point; a call may still override them
        tasks, _bad = load_task_defs(tasks_file)
        td = tasks.get(task_name)
        plan.task_name = task_name
        if td is None:
            why = next((b for b in _bad if f"task {task_name!r}" in b), "")
            plan.reasons.append(why or f"unknown task {task_name!r}; known: {', '.join(sorted(tasks)) or '(none)'}")
            return plan
        if td["station"] not in stations:
            plan.reasons.append(f"task {task_name!r}: station {td['station']!r} does not exist; taught: {', '.join(sorted(stations)) or '(none)'}")
            return plan
        if station and station != td["station"]:
            plan.reasons.append(f"task {task_name!r} runs at station {td['station']!r}, not {station!r}")
            return plan
        if zone and zone != stations[td["station"]].region:
            plan.reasons.append(f"task {task_name!r} runs at station {td['station']!r} (zone {stations[td['station']].region or '(none)'!r}), not zone {zone!r}")
            return plan
        chosen = td["station"]
        plan.zone = stations[chosen].region or ""
        policy = policy or td["policy"]
        task_text = task_text if task_text is not None else (td["task"] or None)
        duration_s = duration_s if duration_s is not None else td["duration_s"]
        return_to = return_to or td["return_to"] or None
    else:
        picked = _choose_station(plan, zone, station, stations, zones)
        if picked is None:
            return plan
        chosen = picked
    plan.station = chosen
    st = stations[chosen]
    raw = next((e for e in (_yaml(stations_file).get("stations") or []) if str(e.get("name")) == chosen), {})

    # station must be taught
    for pre in (False, True):
        try:
            p = st.sig_path(pre)
            if not p.exists():
                plan.reasons.append(f"station {chosen!r}: signature file {p} is missing")
        except StationError as exc:
            if not pre:
                plan.reasons.append(str(exc))
            else:
                plan.notes.append("no predock signature: the dock starts without the far-view match")
    pose = _predock_pose(raw)
    if pose is None:
        plan.reasons.append(f"station {chosen!r} has no predock pose (x, y, yaw_deg): run `rederive_predock` or `teach_station --predock`")
    elif current_map:
        verdict, why = check_map_id((st.predock or {}).get("map_id"), current_map)
        if verdict == "mismatch":
            plan.reasons.append(f"station {chosen!r} predock pose: {why}")
        elif verdict == "untagged":
            plan.notes.append(f"station {chosen!r} predock pose: {why}")

    # policy: station default, overridable per call
    plan.policy = policy or st.policy_profile
    if not plan.policy:
        plan.reasons.append(f"station {chosen!r} has no policy_profile and none was given (--policy)")
    prof = profiles
    if prof is None and policies_file:
        try:
            prof = load_profiles(policies_file)
        except (ProfileError, OSError, ValueError, yaml.YAMLError) as exc:
            plan.reasons.append(f"cannot read policy profiles: {exc}")
    if plan.policy and prof is not None:
        text = task_text if task_text is not None else (raw.get("task") or None)
        dur = duration_s if duration_s is not None else (raw.get("duration_s") or None)
        params: dict[str, Any] = {"profile": plan.policy}
        if text:
            params["task"] = str(text)
        if dur:
            params["duration_s"] = float(dur)
        try:
            run = build_run(prof, params)
            plan.task_text, plan.duration_s = run.task, run.duration_s
        except ProfileError as exc:
            plan.reasons.append(str(exc))
    if plan.reasons:
        return plan

    stamp = time.strftime("%Y%m%d_%H%M%S")
    sub: list[dict[str, Any]] = []

    def add(i: str, backend: str, **params: Any) -> str:
        sub.append({"id": i, "depends_on": [sub[-1]["id"]] if sub else [], "backend": backend, "params": params})
        return i

    add("preflight", "preflight", station=chosen, predock_map_id=str((st.predock or {}).get("map_id") or ""), relocalize_needed=bool(relocalize))
    if relocalize:
        add("relocalize", "relocalize", only_if_poor=True)
    add("go-predock", "nav2", x=round(pose[0], 3), y=round(pose[1], 3), yaw_deg=round(pose[2], 1), label=f"{chosen}_predock", yaw_mode="travel",
        skip_if_within_m=0.30, skip_if_within_deg=10.0, skip_if_lateral_m=0.05)
    if relocalize:
        # after a long Nav2 leg AMCL's sigma has grown (17 deg after 33 s on the robot) although the pose is fine: a stationary scan match here
        # costs ~3 s and gives the dock a trusted map pose to seed its first fix from. Skipped when AMCL is still sure.
        add("relocalize-predock", "relocalize", only_if_poor=True)
    if align:
        # Nav2 stops 5-10 cm off and the dock would spend its 10 cm strafe budget on that: a slow holonomic slide onto the predock first
        add("align-predock", "align", x=round(pose[0], 3), y=round(pose[1], 3), yaw_deg=round(pose[2], 1))
    add("dock", "station", station=chosen, undock_on_fail=True, retries=1)
    pp: dict[str, Any] = {"profile": plan.policy, "duration_s": plan.duration_s}
    if plan.task_text:
        pp["task"] = plan.task_text
    add("policy", "policy", **pp)
    if undock:
        add("undock", "undock")
    if return_to:
        add("go-back", "nav2", **({"mission_start": True} if return_to == "start" else {"waypoint": return_to}))
    elif not undock:
        plan.notes.append("no undock: the robot stays at the table")
    plan.graph = {"schema": "ob15.taskgraph/v1", "name": f"do_task_{task_name or zone}_{stamp}", "subtasks": sub}
    from ob15_mission.graph import validate_graph
    validate_graph(plan.graph)
    return plan


def registry(stations_file: str | Path = STATIONS_FILE, zones_file: str | Path = ZONES_FILE, policies_file: str | Path | None = None,
             current_map: str | None = None, zones_overlay: str | Path | None = ZONES_OVERLAY,
             tasks_file: str | Path | None = TASKS_FILE) -> dict[str, Any]:
    """Everything the panel / `do_task --list` shows: zones with their stations, and per station whether it can run."""
    stations = load_stations(stations_file)
    zones = load_zones(zones_file, zones_overlay)
    prof = None
    if policies_file:
        try:
            prof = load_profiles(policies_file)
        except (ProfileError, OSError, ValueError, yaml.YAMLError):
            prof = None
    raw = {str(e.get("name")): e for e in (_yaml(stations_file).get("stations") or [])}
    out_st = {}
    for n, s in stations.items():
        pose = _predock_pose(raw.get(n, {}))
        verdict = check_map_id((s.predock or {}).get("map_id"), current_map)[0] if pose else "none"
        taught = True
        try:
            taught = s.sig_path(False).exists()
        except StationError:
            taught = False
        out_st[n] = {"zone": s.region, "policy": s.policy_profile, "task": raw.get(n, {}).get("task", ""), "duration_s": raw.get(n, {}).get("duration_s"),
                     "taught": taught, "predock": pose is not None, "predock_map": verdict}
    tdefs, task_errors = load_task_defs(tasks_file)
    task_rows = []
    for n, t in sorted(tdefs.items()):
        p = plan_task(task_name=n, stations_file=stations_file, zones_file=zones_file, profiles=prof, current_map=current_map,
                      tasks_file=tasks_file, zones_overlay=zones_overlay)
        row_reasons = list(p.reasons)
        task_rows.append({"name": n, "station": t["station"], "zone": p.zone, "policy": t["policy"], "task": p.task_text or t["task"],
                          "duration_s": p.duration_s or t["duration_s"], "return_to": t["return_to"],
                          "runnable": p.ok, "reason": "; ".join(row_reasons),
                          "predock_map": out_st.get(t["station"], {}).get("predock_map", "none")})
    return {"zones": [{"name": z, "type": zones.get(z, {}).get("type", ""), "stations": stations_in_zone(z, zones, stations)}
                      for z in zone_names(zones, stations)],
            "stations": out_st, "policies": sorted((prof or {}).get("profiles", {})), "current_map": current_map,
            "tasks": task_rows, "task_errors": task_errors}
