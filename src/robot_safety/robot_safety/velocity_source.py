"""Which velocity source the twist_mux is passing right now (pure Python, no ROS): the same rule as the mux, computed from the same table.

The table is config/twist_mux.yaml (ob15_description): inputs {topic, timeout, priority} and locks {topic, timeout, priority}. The mux rule, as configured:
  * an input is FRESH while now - its last message <= its timeout (a source that streams idle zeros stays fresh: it still holds its priority);
  * a lock is ENGAGED while its last message was true and it is fresh (timeout 0 = never expires); an engaged lock blocks every input whose priority <= its own;
  * the winner is the fresh, unblocked input with the highest priority; nobody = "none".
FAIL-CLOSED additions (the mux itself is fail-open on a lock it has never heard): while the e-stop lock has never been heard the source is "unknown" and
`passes` is False. Whoever consumes this (the collision-monitor gate, the status line) treats anything but a named source as "do not pass".
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Mapping

Vel = tuple[float, float, float]
NONE, ESTOP, UNKNOWN = "none", "e_stop", "unknown"


@dataclass(frozen=True)
class Entry:
    name: str
    topic: str
    priority: int
    timeout: float


def load_table(params: Mapping[str, Any]) -> tuple[tuple[Entry, ...], tuple[Entry, ...]]:
    """(inputs, locks) from the twist_mux YAML (the whole file or its ros__parameters dict). Raises ValueError on a malformed table."""
    p = params.get("twist_mux", params)
    p = p.get("ros__parameters", p)

    def read(section: str) -> tuple[Entry, ...]:
        out = []
        for name, v in (p.get(section) or {}).items():
            try:
                out.append(Entry(str(name), str(v["topic"]), int(v["priority"]), float(v["timeout"])))
            except (KeyError, TypeError, ValueError) as exc:
                raise ValueError(f"twist_mux {section}.{name} is malformed: {exc!r}") from exc
        return tuple(out)

    inputs, locks = read("topics"), read("locks")
    if not inputs:
        raise ValueError("twist_mux table has no inputs")
    prios = [e.priority for e in inputs]
    if len(set(prios)) != len(prios):
        raise ValueError("twist_mux input priorities are not unique")
    return inputs, locks


@dataclass(frozen=True)
class Decision:
    source: str                     # an input name | "none" | "e_stop" | "unknown"
    passes: bool                    # True only for a named source
    moving: bool                    # the winner's latest velocity is non-zero
    fresh: tuple[str, ...]          # every fresh input, highest priority first
    vel: Vel | None                 # the winner's latest velocity
    why: str


@dataclass
class SourceTracker:
    inputs: tuple[Entry, ...]
    locks: tuple[Entry, ...]
    estop_lock: str = "e_stop"
    _last: dict[str, tuple[float, Vel]] = field(default_factory=dict)
    _lock: dict[str, tuple[float, bool]] = field(default_factory=dict)

    def on_cmd(self, name: str, now: float, vel: Vel) -> None:
        if all(math.isfinite(x) for x in vel):
            self._last[name] = (now, vel)

    def on_lock(self, name: str, now: float, locked: bool) -> None:
        self._lock[name] = (now, bool(locked))

    def latest(self, name: str) -> tuple[float, Vel] | None:
        return self._last.get(name)

    def _engaged(self, e: Entry, now: float) -> bool:
        heard = self._lock.get(e.name)
        if heard is None:
            return False
        t, locked = heard
        return locked and (e.timeout <= 0.0 or now - t <= e.timeout)

    def decide(self, now: float) -> Decision:
        fresh = sorted((e for e in self.inputs if e.name in self._last and now - self._last[e.name][0] <= e.timeout), key=lambda e: -e.priority)
        names = tuple(e.name for e in fresh)
        if self.estop_lock in {l.name for l in self.locks} and self.estop_lock not in self._lock:
            return Decision(UNKNOWN, False, False, names, None, f"/e_stop lock never heard: fail closed")
        engaged = [l for l in self.locks if self._engaged(l, now)]
        top = max((l.priority for l in engaged), default=-1)
        if top >= 0:
            blocked = [e for e in fresh if e.priority <= top]
            if len(blocked) == len(fresh):
                return Decision(ESTOP, False, False, names, None, f"lock {max(engaged, key=lambda l: l.priority).name} engaged")
            fresh = [e for e in fresh if e.priority > top]
        if not fresh:
            return Decision(NONE, False, False, names, None, "no fresh input")
        win = fresh[0]
        vel = self._last[win.name][1]
        return Decision(win.name, True, any(abs(x) > 1e-9 for x in vel), names, vel, "")


def describe(d: Decision) -> str:
    """A short human line for /ob15/status.detail, '' when there is nothing worth saying (idle chain)."""
    if d.source == ESTOP:
        return "e-stop locks the base"
    if d.source == UNKNOWN:
        return "base arbiter has no e-stop state: holding"
    if d.passes and d.moving:
        return f"driving: {d.source}"
    return ""
