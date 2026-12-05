"""Is the collision monitor's footprint (the approach rule's shape) being published? Pure logic (tested), used by cmd_vel_source for the status line and the log.

Humble's approach polygon keeps the LAST footprint it received forever (verified with the real monitor, test_collision_monitor_node.py), so a publisher that dies after
the monitor has the shape does not switch the rule off; one that was never there does. Either way the publisher is gone, so this says so (and launch respawns it).
"""
from __future__ import annotations

from dataclasses import dataclass


@dataclass
class FootprintWatch:
    stale_s: float = 1.0            # no message for this long = missing (the publisher runs at 5 Hz); the gate uses the same 1 s
    grace_s: float = 3.0            # nothing is reported missing before this long after the watcher started
    started: float = 0.0
    last: float | None = None
    _was_ok: bool | None = None

    def on_msg(self, now: float) -> None:
        self.last = now

    def ok(self, now: float) -> bool:
        if self.last is None:
            return now - self.started <= self.grace_s
        return now - self.last <= self.stale_s

    def edge(self, now: float) -> str:
        """"" | "missing" | "recovered": reported once per change, for the log."""
        ok = self.ok(now)
        was, self._was_ok = self._was_ok, ok
        if was is None or was == ok:
            return ""
        return "recovered" if ok else "missing"
