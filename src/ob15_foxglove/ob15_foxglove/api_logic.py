"""The simple operator interface (/ob15/do_task, /ob15/status, /ob15/stop) on top of the existing nodes: the pure parts (tested, no ROS).

Sources it merges: /e_stop, go_to_zone_node (/go_to_zone/status), the click-to-navigate relay (/ob15/nav_goal/status), the task launcher
(/ob15/task/status) and the mission runner's events (/ob15/mission/events). All of them stay as they are (one release); this is a facade.
"""

from __future__ import annotations

import math
import re
from typing import Any, Mapping

NAME_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]{0,59}$")


def stop_summary(parts: Mapping[str, str], latch: str) -> tuple[bool, str]:
    """(success, message) for /ob15/stop. latch: "ok" (the e-stop is now latched) | "not running" | "no answer" | "refused: <why>".
    2026-12-04 (Owen): STOP also latches the software e-stop, after the task is stopped and the base zeroed; clearing it stays on the web panel / the hardware.
    If the latch failed the stop itself still happened, so say both, loudly, and report failure: the operator must not think the robot is locked."""
    sent = ", ".join(f"{k}: {v}" for k, v in parts.items())
    if latch == "ok":
        return True, f"stopped and e-stop latched: clear it to move again ({sent}; base zeroed)"
    return False, f"stopped, but the e-stop was NOT latched ({latch}): use the hardware e-stop if the robot must stay locked ({sent}; base zeroed)"


def check_zone(zone: str) -> str:
    """'' if the zone name is acceptable, else why not."""
    return "" if isinstance(zone, str) and NAME_RE.match(zone or "") else "zone must be a name (letters, digits, _ . -, up to 60 characters)"


def resolve_do_task(task: str, zone: str, skip_policy: bool, task_names, waypoint: str = "") -> tuple[str, str, str]:
    """What a do_task request asks for: (kind, name, error). kind is "task", "zone" or "waypoint" (drive to a saved position).
    A task is named in `task`; a plain name in `zone` is a task if one has that name (a task wins over a zone), unless skip_policy says to only drive there."""
    if waypoint:
        if task or zone:
            return "", "", "give a saved position, a task or a zone: only one"
        if skip_policy:
            return "", "", "skip_policy only applies to going to a zone (a saved position is always navigation only)"
        err = check_zone(waypoint)
        return ("", "", err.replace("zone must be", "position must be")) if err else ("waypoint", waypoint, "")
    if task and zone:
        return "", "", "give a task or a zone, not both"
    if task and skip_policy:
        return "", "", "a task runs its policy: skip_policy only applies to going to a zone"
    if not task and not zone:
        return "", "", "give a task, a saved position or a zone to drive to"
    err = check_zone(task or zone)
    if err:
        return "", "", err.replace("zone must be", "task or zone must be")
    if task:
        return "task", task, ""
    if not skip_policy and zone in set(task_names):
        return "task", zone, ""
    return "zone", zone, ""


def task_rows(reg: Mapping[str, Any] | None) -> tuple[list[dict[str, Any]], str, list[str]]:
    """(rows, current_map, problems) from the launcher's /ob15/task/list JSON, for the typed /ob15/tasks topic."""
    reg = reg or {}
    rows = []
    for t in reg.get("tasks", []) or []:
        try:
            dur = float(t.get("duration_s") or 0.0)
        except (TypeError, ValueError):
            dur = 0.0
        rows.append({"name": str(t.get("name", "")), "station": str(t.get("station", "")), "zone": str(t.get("zone", "")), "policy": str(t.get("policy", "")),
                     "task": str(t.get("task", "")), "duration_s": dur, "runnable": bool(t.get("runnable")), "reason": str(t.get("reason", ""))})
    return rows, str(reg.get("current_map") or ""), [str(e) for e in reg.get("task_errors", []) or []]


def _failed_text(src: str, d: Mapping[str, Any]) -> str:
    why = d.get("reason") or d.get("message") or ""
    return f"{src}: {d.get('state')}" + (f" ({why})" if why else "")


def mission_phase(ev: Mapping[str, Any] | None) -> tuple[str, str]:
    """(phase, error) from the latest /ob15/mission/events entry: the running step's id, or the failed step's reason."""
    if not ev:
        return "", ""
    st = str(ev.get("status", ""))
    sub = str(ev.get("subtask", ""))
    if st == "running" and sub:
        return sub, ""
    if st in ("failed", "rejected", "replan_request"):
        return sub, f"{sub}: {ev.get('reason', '') or st} {ev.get('message', '')}".strip()
    return "", ""


def source_line(cmd_source: Mapping[str, Any] | None) -> str:
    """What /ob15/cmd_vel_source (robot_safety's tracker of the twist_mux) adds to the status detail: '' when the chain is idle or unknown to this node."""
    if not isinstance(cmd_source, Mapping):
        return ""
    src = str(cmd_source.get("source", ""))
    warn = "collision monitor: no footprint (approach rule may be off)" if cmd_source.get("footprint_ok") is False else ""
    if src == "e_stop":
        main = "e-stop locks the base"
    elif src == "unknown":
        main = "base arbiter has no e-stop state: holding"
    elif cmd_source.get("passes") and cmd_source.get("moving") and src:
        main = f"driving: {src}"
    else:
        main = ""
    return " | ".join(x for x in (main, warn) if x)


def gate_event_line(ev: Mapping[str, Any] | None) -> str:
    """The gate's last footprint-watchdog event (/ob15/gate_event) for the status detail ('' when none): closed / reopened / e-stop latched, with the reason."""
    if not isinstance(ev, Mapping):
        return ""
    kind, why = str(ev.get("kind", "")), str(ev.get("why", ""))
    if kind == "closed":
        return f"MONITOR PATH CLOSED ({int(ev.get('count', 0) or 0)} in 5 min): {why}"
    if kind == "reopened":
        return f"monitor path reopened: {why}"
    if kind == "estop_latch":
        return f"E-STOP LATCHED by the gate: {why}"
    return ""


def merge_status(estop: bool | None, goto: Mapping[str, Any] | None, nav: Mapping[str, Any] | None, task: Mapping[str, Any] | None,
                 event: Mapping[str, Any] | None, last_error: str = "", stopping: bool = False,
                 waypoint: tuple[str, float, float] | None = None, cmd_source: Mapping[str, Any] | None = None,
                 gate_event: Mapping[str, Any] | None = None) -> dict[str, Any]:
    """The one status. Priority: a running task, then go-to-zone, then a click-to-navigate goal. Failures become last_error (the caller keeps it)."""
    goto, nav, task = goto or {}, nav or {}, task or {}
    out: dict[str, Any] = {"mode": "idle", "phase": "", "zone": "", "detail": "", "remaining_m": math.nan, "last_error": last_error,
                           "estop": bool(estop), "estop_known": estop is not None, "task": ""}
    ph, ev_err = mission_phase(event)
    errors: list[str] = []
    if task.get("state") in ("refused", "failed"):
        errors.append(_failed_text("task", task))
    if goto.get("state") in ("rejected", "failed"):
        errors.append(_failed_text("go to zone", {**goto, "reason": goto.get("message")}))
    if nav.get("state") in ("refused", "aborted"):
        errors.append(_failed_text("navigation", nav))
    if ev_err and task.get("state") in ("running", "failed", "stopped"):
        errors.append(ev_err)
    if errors:
        out["last_error"] = errors[0]
    if task.get("state") == "running":
        out.update(mode="task", phase=ph or "starting", zone=str(task.get("zone", "")), task=str(task.get("task_name", "")),
                   detail=str(task.get("task") or task.get("policy") or ""))
    elif goto.get("state") == "navigating":
        out.update(mode="going_to_zone", phase="driving", zone=str(goto.get("zone", "")), detail=str(goto.get("message", "")))
        try:
            out["remaining_m"] = float(goto.get("distance_remaining"))
        except (TypeError, ValueError):
            pass
    elif nav.get("state") in ("sending", "navigating"):
        label = "click-to-navigate goal"
        if waypoint and all(isinstance(nav.get(k), (int, float)) for k in ("x", "y")) and abs(nav["x"] - waypoint[1]) < 0.01 and abs(nav["y"] - waypoint[2]) < 0.01:
            label = f"saved position {waypoint[0]}"                     # the goal that is running is the one GO TO POSITION sent
        out.update(mode="navigating", phase="driving", detail=label)
        try:
            out["remaining_m"] = float(nav.get("remaining_m"))
        except (TypeError, ValueError):
            pass
    else:
        for src in (task, goto, nav):
            if src.get("zone") or src.get("task_name"):
                out["zone"], out["task"] = str(src.get("zone", "")), str(src.get("task_name", ""))
                break
    if stopping:
        out["mode"] = "stopping"
    extra = " | ".join(x for x in (source_line(cmd_source), gate_event_line(gate_event)) if x)
    if extra:
        out["detail"] = f"{out['detail']} | {extra}" if out["detail"] else extra
    return out


def zone_lists(goto_zones: list[Mapping[str, Any]] | None, tasks_reg: Mapping[str, Any] | None) -> tuple[list[str], list[str]]:
    """(measured zones to go to, zones with a runnable task) from /go_to_zone/zones and /ob15/task/list."""
    zones = sorted(str(z["name"]) for z in (goto_zones or []) if z.get("name") and not z.get("unmeasured"))
    tasks: set[str] = set()
    reg = tasks_reg or {}
    for z in reg.get("zones", []) or []:
        for s in z.get("stations", []) or []:
            st = (reg.get("stations") or {}).get(s, {})
            if st.get("taught") and st.get("predock") and st.get("policy"):
                tasks.add(str(z.get("name")))
    return zones, sorted(tasks)
