"""Starting a task (drive to a zone, dock, run the policy) from Foxglove: parsing the request (pure, tested). The node is task_launcher.py.

The START TASK / PLAN TASK buttons publish a std_msgs/String with a JSON object on /ob15/task/start:

    {"zone": "workroom", "dry_run": true}                                  PLAN TASK: check the plan, move nothing
    {"task_name": "blockpass", "dry_run": true}                            the same for a TASK (~/ob15_missions/tasks.yaml): its station, policy, text, duration
    {"zone": "office", "station": "desk", "policy": "tidy", "task": "tidy the desk", "duration": 40, "return_to": "start", "dry_run": false}

Only the keys below are accepted (anything else is refused, never ignored). `dry_run` defaults to TRUE: a request that forgets it only plans.
"""

from __future__ import annotations

import json
import math
import re
from typing import Any

NAME_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.-]{0,59}$")
TEXT_MAX = 200
DURATION_MAX_S = 900.0
KEYS = {"zone", "task_name", "station", "policy", "task", "duration", "return_to", "relocalize", "align", "undock", "dry_run"}


def parse_request(text: str) -> tuple[dict[str, Any], str]:
    """(request, error). request keys: zone | task_name, station, policy, task, duration_s, return_to, relocalize, align, undock, dry_run."""
    try:
        d = json.loads(text)
    except (TypeError, ValueError):
        return {}, "the request is not JSON: expected {\"zone\": \"...\", \"dry_run\": true}"
    if not isinstance(d, dict):
        return {}, "the request must be a JSON object"
    extra = sorted(set(d) - KEYS)
    if extra:
        return {}, f"unknown key(s) {extra}: allowed {sorted(KEYS)}"
    out: dict[str, Any] = {}
    for k in ("zone", "task_name", "station", "policy", "return_to"):
        v = d.get(k)
        if v in (None, ""):
            continue
        if not isinstance(v, str) or not NAME_RE.match(v):
            return {}, f"{k} must be a name (letters, digits, _ . -, up to 60 characters)"
        out[k] = v
    if "zone" not in out and "task_name" not in out:
        return {}, "task_name or zone is required"
    if "task_name" in out and "zone" in out:
        return {}, "give a task_name or a zone, not both"
    t = d.get("task")
    if t not in (None, ""):
        if not isinstance(t, str) or len(t) > TEXT_MAX or any(ord(c) < 32 for c in t):
            return {}, f"task must be plain text of at most {TEXT_MAX} characters"
        out["task"] = t.strip()
    dur = d.get("duration")
    if dur not in (None, ""):
        if isinstance(dur, bool) or not isinstance(dur, (int, float)) or not math.isfinite(float(dur)) or not 1.0 <= float(dur) <= DURATION_MAX_S:
            return {}, f"duration must be a number of seconds between 1 and {DURATION_MAX_S:g}"
        out["duration_s"] = float(dur)
    for k, default in (("relocalize", True), ("align", True), ("undock", True), ("dry_run", True)):
        v = d.get(k, default)
        if not isinstance(v, bool):
            return {}, f"{k} must be true or false"
        out[k] = v
    return out, ""
