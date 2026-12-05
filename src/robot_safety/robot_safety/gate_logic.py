"""The fail-closed gate between twist_mux, the collision monitor and the limiter (pure Python, no ROS).

    sources -> twist_mux -> /cmd_vel_mux -+-> collision_monitor -> /cmd_vel_safe -+-> [GATE] -> /cmd_vel_raw -> cmd_vel_limiter -> /cmd_vel
                                          +-----------------(dock only)----------+

Owen's decision: the dock (it approaches a table inside the footprint margins) skips the monitor but still goes through the mux (so teleop 90/100 beats it, the
e-stop lock blocks it) and the limiter (e-stop, unknown, stale gates) and the dock's own stop rules. Everything else goes through the monitor.

BYPASS RULE (all three, or no bypass):
  1. the SourceTracker (same table as the mux) says the winner is "dock";
  2. no input with a higher priority than dock is fresh;
  3. the /cmd_vel_mux message equals one of the latest /cmd_vel/dock messages (the mux really passed a dock command).
Anything else goes through the monitor: its /cmd_vel_safe output is forwarded only while the tracker says a named source is passing; "unknown" (the /e_stop lock
never heard), "none" and "e_stop" forward nothing. While a bypass is active the monitor's own output (derived from the same message) is dropped, so the base never
gets both. A dead monitor therefore means: nothing from the monitor path reaches the limiter (its watchdog zeroes /cmd_vel in 0.5 s); the dock path still works.
"""
from __future__ import annotations

from dataclasses import dataclass, field

from robot_safety.velocity_source import ESTOP, NONE, UNKNOWN, SourceTracker, Vel

DOCK = "dock"
EQUAL_TOL = 1e-6
BYPASS_HOLD_S = 0.3          # a monitor message that follows a bypassed mux message by less than this is that message's twin: dropped
DOCK_HISTORY = 3


@dataclass(frozen=True)
class Out:
    vel: Vel
    path: str                # "bypass" | "monitor" | "zero"
    why: str = ""


def same(a: Vel, b: Vel, tol: float = EQUAL_TOL) -> bool:
    return all(abs(x - y) <= tol for x, y in zip(a, b))


@dataclass
class Gate:
    tracker: SourceTracker
    dock_name: str = DOCK
    _dock: list[tuple[float, Vel]] = field(default_factory=list)
    _bypass_t: float = -1e9
    _last_mux_bypassed: bool = False
    _passing: bool = False
    last_why: str = ""

    # --- inputs the node feeds (the tracker is fed by the node as well) ---
    def on_dock(self, now: float, vel: Vel) -> None:
        self._dock.append((now, vel))
        del self._dock[:-DOCK_HISTORY]

    def _bypass_ok(self, now: float, vel: Vel) -> tuple[bool, str]:
        d = self.tracker.decide(now)
        if not d.passes:
            return False, d.why or d.source
        if d.source != self.dock_name:
            return False, f"winner is {d.source}"
        dock_prio = next(e.priority for e in self.tracker.inputs if e.name == self.dock_name)
        higher = [e.name for e in self.tracker.inputs if e.priority > dock_prio and e.name in d.fresh]
        if higher:
            return False, f"higher input fresh: {higher}"
        timeout = next(e.timeout for e in self.tracker.inputs if e.name == self.dock_name)
        if not any(now - t <= timeout + 0.05 and same(v, vel) for t, v in self._dock):
            return False, "mux output does not match a recent dock command"
        return True, ""

    def on_mux(self, now: float, vel: Vel) -> Out | None:
        """A message from the mux. Returns what to publish on /cmd_vel_raw right now (only a bypassed dock command), else None (the monitor path carries it)."""
        ok, why = self._bypass_ok(now, vel)
        self.last_why = why
        self._last_mux_bypassed = ok                          # the LATEST mux message decides what its monitor twin does
        if ok:
            self._bypass_t = now
            self._passing = True
            return Out(vel, "bypass")
        return None

    def on_safe(self, now: float, vel: Vel) -> Out | None:
        """A message from the collision monitor."""
        if self._last_mux_bypassed and now - self._bypass_t < BYPASS_HOLD_S:
            return None                                       # the dock command already went straight through
        d = self.tracker.decide(now)
        if not d.passes:
            self.last_why = d.why or d.source
            return None
        self._passing = True
        return Out(vel, "monitor")

    def tick(self, now: float) -> Out | None:
        """Called at ~20 Hz: when passing stops (e-stop, unknown, nobody fresh) say zero ONCE, so the limiter does not wait for its watchdog."""
        d = self.tracker.decide(now)
        if self._passing and not d.passes:
            self._passing = False
            return Out((0.0, 0.0, 0.0), "zero", d.why or d.source)
        return None


__all__ = ["Gate", "Out", "same", "DOCK", "ESTOP", "NONE", "UNKNOWN"]
