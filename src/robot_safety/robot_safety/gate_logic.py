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

SCAN WATCHDOG (H6c): Humble's monitor IGNORES a source that went silent (measured with the real monitor: scan silent for 4 s, forward 0.1 passes at 0.1, "Ignoring the
source" in its log), so a dead lidar would leave NO obstacle protection. With `require_scan` on, the monitor path is open only while /scan_filtered (the monitor's scan source,
robot_safety/scan_self_filter) arrived within `scan_timeout_s`; same rules as the footprint watchdog (never heard = closed, zero once, auto-reopen, counts toward the latch).

FOOTPRINT WATCHDOG (H6b, Owen: fail closed, never trust the last shape): the monitor's approach rule reads the robot footprint from /ob15/collision_footprint
(robot_safety/footprint_pub) and Humble keeps the last shape forever. So when `require_footprint` is on, the monitor path is open only while a footprint message arrived
within `footprint_timeout_s` (1 s); never heard = closed (also right after start). Closed = the gate forwards nothing from the monitor and says zero once (the monitor path is
the equivalent of a full stop zone); it reopens by itself the moment the footprint is back (launch respawns footprint_pub), no operator action. The dock bypass is NOT
affected: the dock never goes through the monitor, so the monitor's shape is irrelevant to it (and the e-stop lock, tracker and limiter still apply to it).
"""
from __future__ import annotations

from dataclasses import dataclass, field

from robot_safety.velocity_source import ESTOP, NONE, UNKNOWN, SourceTracker, Vel

DOCK = "dock"
EQUAL_TOL = 1e-6
BYPASS_HOLD_S = 0.3          # a monitor message that follows a bypassed mux message by less than this is that message's twin: dropped
DOCK_HISTORY = 3
FOOTPRINT_TIMEOUT_S = 1.0
SCAN_TIMEOUT_S = 1.0
DOCK_MAX_LINEAR = 0.06        # m/s per axis (Owen 2026-12-04): a faster dock command is NOT bypassed, it goes through the monitor
DOCK_MAX_ANGULAR = 0.15       # rad/s
SPEED_EPS = 1e-6              # float32(0.15) = 0.15000000596: a limit that is EXACTLY a dock constant (station max_yaw_rate 0.15) must not flip to 'too fast' on float noise
CLOSURES_LIMIT = 3            # the monitor path closing MORE than this many times ...
CLOSURES_WINDOW_S = 300.0     # ... within this sliding window latches the e-stop


@dataclass
class ClosureCounter:
    """Sliding-window counter of monitor-path closures. `add(now)` returns True when the count inside the window exceeds `limit` (and then forgets them, so one
    latch is asked for per burst). An event is inside the window while now - t < window_s (strict: it expires exactly at window_s)."""
    limit: int = CLOSURES_LIMIT
    window_s: float = CLOSURES_WINDOW_S
    times: list[float] = field(default_factory=list)

    def count(self, now: float) -> int:
        self.times = [t for t in self.times if now - t < self.window_s]
        return len(self.times)

    def add(self, now: float) -> bool:
        self.times.append(now)
        if self.count(now) > self.limit:
            self.times.clear()
            return True
        return False


@dataclass(frozen=True)
class Event:
    kind: str                # "closed" | "reopened" | "estop_latch"
    why: str
    t: float
    count: int = 0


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
    last_why: str = ""                       # why the LAST mux message did not bypass (diagnostics)
    closed_why: str = ""                     # why the monitor path is closed right now ("" = open); this is what the node logs
    dock_max_linear: float = DOCK_MAX_LINEAR
    dock_max_angular: float = DOCK_MAX_ANGULAR
    closures: ClosureCounter = field(default_factory=ClosureCounter)
    events: list = field(default_factory=list)
    _fp_open: bool | None = None            # None until a footprint has been seen once: the first opening after start is silent
    _closed_at: float = 0.0
    require_footprint: bool = False          # the node turns it on (always on the robot); False keeps the older logic tests simple
    footprint_timeout_s: float = FOOTPRINT_TIMEOUT_S
    _footprint_t: float | None = None
    require_scan: bool = False
    scan_timeout_s: float = SCAN_TIMEOUT_S
    _scan_t: float | None = None

    # --- inputs the node feeds (the tracker is fed by the node as well) ---
    def on_dock(self, now: float, vel: Vel) -> None:
        self._dock.append((now, vel))
        del self._dock[:-DOCK_HISTORY]

    def on_footprint(self, now: float) -> None:
        self._footprint_t = now

    def on_scan(self, now: float) -> None:
        self._scan_t = now

    def scan_fresh(self, now: float) -> bool:
        if not self.require_scan:
            return True
        return self._scan_t is not None and now - self._scan_t <= self.scan_timeout_s

    def inputs_fresh(self, now: float) -> bool:
        return self.footprint_fresh(now) and self.scan_fresh(now)

    def stale_why(self, now: float) -> str:
        bad = [n for n, ok in (("footprint", self.footprint_fresh(now)), ("scan", self.scan_fresh(now))) if not ok]
        return "collision monitor " + " and ".join(bad) + " stale"

    def footprint_fresh(self, now: float) -> bool:
        """True when no footprint is required, or one arrived within the timeout. Never heard = False."""
        if not self.require_footprint:
            return True
        return self._footprint_t is not None and now - self._footprint_t <= self.footprint_timeout_s

    def pop_events(self) -> list:
        ev, self.events = self.events, []
        return ev

    def _watch_footprint(self, now: float) -> None:
        """Turn open<->closed changes of the footprint watchdog into events; a closure counts toward the e-stop latch."""
        if not (self.require_footprint or self.require_scan):
            return
        fresh = self.inputs_fresh(now)
        if self._fp_open is None:
            if fresh:
                self._fp_open = True
            return
        if fresh == self._fp_open:
            return
        self._fp_open = fresh
        if not fresh:
            self._closed_at = now
            n = self.closures.count(now) + 1
            latch = self.closures.add(now)
            self.events.append(Event("closed", self.stale_why(now) + " (no message for more than %.1f s)" % max(self.footprint_timeout_s, self.scan_timeout_s), now, n))
            if latch:
                self.events.append(Event("estop_latch", f"monitor path closed more than {self.closures.limit} times in {self.closures.window_s:.0f} s", now, n))
        else:
            self.events.append(Event("reopened", "collision monitor inputs are back (closed %.1f s)" % (now - self._closed_at), now))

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
        vx, vy, wz = vel
        if max(abs(vx), abs(vy)) > self.dock_max_linear + SPEED_EPS or abs(wz) > self.dock_max_angular + SPEED_EPS:
            return False, f"dock command above the dock speed limit ({self.dock_max_linear} m/s, {self.dock_max_angular} rad/s): through the monitor"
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
        self._watch_footprint(now)
        d = self.tracker.decide(now)
        if not d.passes:
            self.closed_why = d.why or d.source
            return None
        if not self.inputs_fresh(now):
            self.closed_why = self.stale_why(now) + ": monitor path closed"
            return None
        self.closed_why = ""
        self._passing = True
        return Out(vel, "monitor")

    def tick(self, now: float) -> Out | None:
        """Called at ~20 Hz: when passing stops (e-stop, unknown, nobody fresh) say zero ONCE, so the limiter does not wait for its watchdog."""
        self._watch_footprint(now)
        d = self.tracker.decide(now)
        fresh = self.inputs_fresh(now)
        if self._passing and (not d.passes or not fresh):
            self._passing = False
            return Out((0.0, 0.0, 0.0), "zero", (d.why or d.source) if not d.passes else self.stale_why(now))
        return None


__all__ = ["Gate", "Out", "same", "DOCK", "ESTOP", "NONE", "UNKNOWN"]
