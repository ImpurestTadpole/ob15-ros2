"""The simple operator interface (/ob15/do_task, /ob15/status, /ob15/stop) on top of the existing nodes: the pure parts (tested, no ROS).

Sources it merges: /e_stop, go_to_zone_node (/go_to_zone/status), the click-to-navigate relay (/ob15/nav_goal/status), the task launcher
(/ob15/task/status) and the mission runner's events (/ob15/mission/events). All of them stay as they are (one release); this is a facade.
"""

from __future__ import annotations

import math
import re
from typing import Any, Mapping

NAME_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]{0,59}$")


def check_zone(zone: str) -> str:
    """'' if the zone name is acceptable, else why not."""
    return "" if isinstance(zone, str) and NAME_RE.match(zone or "") else "zone must be a name (letters, digits, _ . -, up to 60 characters)"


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


def merge_status(estop: bool | None, goto: Mapping[str, Any] | None, nav: Mapping[str, Any] | None, task: Mapping[str, Any] | None,
                 event: Mapping[str, Any] | None, last_error: str = "", stopping: bool = False) -> dict[str, Any]:
    """The one status. Priority: a running task, then go-to-zone, then a click-to-navigate goal. Failures become last_error (the caller keeps it)."""
    goto, nav, task = goto or {}, nav or {}, task or {}
    out: dict[str, Any] = {"mode": "idle", "phase": "", "zone": "", "detail": "", "remaining_m": math.nan, "last_error": last_error,
                           "estop": bool(estop), "estop_known": estop is not None}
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
        out.update(mode="task", phase=ph or "starting", zone=str(task.get("zone", "")), detail=str(task.get("task") or task.get("policy") or ""))
    elif goto.get("state") == "navigating":
        out.update(mode="going_to_zone", phase="driving", zone=str(goto.get("zone", "")), detail=str(goto.get("message", "")))
        try:
            out["remaining_m"] = float(goto.get("distance_remaining"))
        except (TypeError, ValueError):
            pass
    elif nav.get("state") in ("sending", "navigating"):
        out.update(mode="navigating", phase="driving", detail="click-to-navigate goal")
        try:
            out["remaining_m"] = float(nav.get("remaining_m"))
        except (TypeError, ValueError):
            pass
    else:
        for src in (task, goto, nav):
            if src.get("zone"):
                out["zone"] = str(src["zone"])
                break
    if stopping:
        out["mode"] = "stopping"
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
