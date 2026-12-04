"""What the e-stop is when safety_monitor (re)starts: the decision and the state file (pure Python, no ROS).

2026-12-04: a latched e-stop was silently released by restarting the nav stack (the web panel's stack stop + start), because safety_monitor kept the latch only
in memory and always came up clear. The latch is now saved to a small file whenever it changes, and a (re)started monitor decides from it:

  startup_policy "persist" (default)  restore what it was: latched stays latched. A missing / unreadable / malformed file counts as latched (the first start after
                                      installing this needs one deliberate reset; so does a start after the file was lost).
  startup_policy "latched"            ALWAYS start latched: every start of the stack needs a deliberate reset.
  startup_policy "clear"              the old behaviour (start clear). Not recommended.
  anything else                       treated as "latched" (fail safe), and said so.
"""

from __future__ import annotations

import json
import os
import tempfile
import time
from typing import Any

POLICIES = ("persist", "latched", "clear")
DEFAULT_FILE = "~/.ros/ob15_estop_latch.json"


def read_state(path: str) -> dict[str, Any] | None:
    """The saved state, or None when the file is missing, unreadable or not a {"latched": bool} object."""
    try:
        with open(os.path.expanduser(path), encoding="utf-8") as f:
            d = json.load(f)
    except (OSError, ValueError):
        return None
    if not isinstance(d, dict) or not isinstance(d.get("latched"), bool):
        return None
    return d


def write_state(path: str, latched: bool, reason: str, now: float | None = None) -> None:
    """Atomically replace the state file (a crash mid-write never leaves a half file). Raises OSError when it cannot."""
    p = os.path.expanduser(path)
    d = os.path.dirname(p) or "."
    os.makedirs(d, exist_ok=True)
    fd, tmp = tempfile.mkstemp(prefix=".estop_", dir=d)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            json.dump({"latched": bool(latched), "reason": str(reason), "time": round(time.time() if now is None else now, 1)}, f)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, p)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


def decide_start(policy: str, saved: dict[str, Any] | None) -> tuple[bool, str]:
    """(start latched?, why). `saved` is read_state()'s result."""
    if policy == "clear":
        return False, "startup_policy=clear"
    if policy == "latched":
        return True, "startup_policy=latched: every start needs a reset"
    if policy != "persist":
        return True, f"unknown startup_policy {policy!r}: starting latched"
    if saved is None:
        return True, "no valid saved e-stop state (first start, or the file was lost): starting latched"
    if saved["latched"]:
        return True, f"it was latched when the monitor last stopped ({saved.get('reason') or 'no reason saved'})"
    return False, ""
