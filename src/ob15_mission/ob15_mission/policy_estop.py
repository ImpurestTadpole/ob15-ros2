"""The e-stop during a policy run (pure Python, no ROS): when to abort, and the order of the abort. Tested without hardware.

2026-12-04: lerobot-rollout owns the arms (and head, lift) on the Feetech buses while a policy runs; ROS has released the buses (the wheels are zeroed and the base
stands still), so the software e-stop never reached it. Owen's rule: a latched /e_stop during a policy run aborts the run at once and the arms HOLD POSITION
(torque stays ON, goal = present position, never torque off); no automatic stow; the run ends with reason "estop".

WHY SIGKILL AT ONCE: lerobot-rollout turns SIGINT/SIGTERM into a graceful shutdown (utils/process.py): `--return_to_initial_position=true` (a MOTION) and then the
robot's disconnect, which releases the arm torque (disable_torque_on_disconnect defaults to true). Both are the opposite of "hold", and a second signal ends in
sys.exit, whose cleanup does the same. Only SIGKILL skips it. A SIGKILLed rollout leaves the motors torqued with their last goal; the hold step rewrites
goal = present on the arm joints ROS can address. KNOWN GAP: the lift's atexit/signal failsafe (robots/ob15/ob15.py) does not run on SIGKILL; the policy profiles
only set the lift height at the start, so the lift is not moving during the run, but this is unverified on hardware.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Callable

STALE_S = 1.0                 # /e_stop silent this long = unknown = stop (same rule as cmd_vel_limiter)


@dataclass(frozen=True)
class Verdict:
    stop: bool
    reason: str = ""          # "" | "estop" | "estop_stale"
    message: str = ""


def start_check(value: bool | None, heard_t: float | None, now: float, stale_s: float = STALE_S) -> Verdict:
    """The e-stop as seen at one instant, for the moments that are not the policy loop: before a policy starts and right after the hardware was handed back.
    Latched = "estop"; never heard or silent for more than stale_s = unknown = "estop_stale" (same rule as cmd_vel_limiter and EstopWatch). Never raises."""
    if value is True:
        return Verdict(True, "estop", "the e-stop is latched")
    if value is None or heard_t is None:
        return Verdict(True, "estop_stale", "no /e_stop heard (is safety_monitor running?)")
    if now - heard_t > stale_s:
        return Verdict(True, "estop_stale", f"/e_stop silent for {now - heard_t:.1f} s (is safety_monitor running?)")
    return Verdict(False)


@dataclass
class EstopWatch:
    """Call update() from the policy wait loop (every 0.2 s). Once it says stop it keeps saying so."""
    stale_s: float = STALE_S
    started: float = 0.0
    _tripped: Verdict | None = None

    def update(self, now: float, value: bool | None, heard_t: float | None) -> Verdict:
        if self._tripped is not None:
            return self._tripped
        if value is True:
            self._tripped = Verdict(True, "estop", "the e-stop was latched during the policy run")
        elif heard_t is None or heard_t < self.started:
            # nothing heard since this run began: unknown. Give it stale_s from the start, then stop.
            if now - self.started > self.stale_s:
                self._tripped = Verdict(True, "estop_stale", f"no /e_stop heard for {now - self.started:.1f} s since the policy started")
        elif now - heard_t > self.stale_s:
            self._tripped = Verdict(True, "estop_stale", f"/e_stop silent for {now - heard_t:.1f} s (is safety_monitor running?)")
        return self._tripped or Verdict(False)


@dataclass
class StepResult:
    name: str
    ok: bool
    message: str = ""


@dataclass
class AbortReport:
    steps: list[StepResult] = field(default_factory=list)

    @property
    def ok(self) -> bool:
        return all(s.ok for s in self.steps if s.name in REQUIRED)

    def as_dict(self) -> dict:
        return {"ok": self.ok, "steps": [{"name": s.name, "ok": s.ok, "message": s.message} for s in self.steps]}


ORDER = ("kill", "reacquire_bus", "hold_arms", "camera_on", "feedback")
REQUIRED = ("kill", "reacquire_bus", "camera_on", "feedback")      # hold_arms is best effort: its failure is reported, it does not stop the hand-back


def run_abort(kill: Callable[[], tuple[bool, str]], reacquire_bus: Callable[[], tuple[bool, str]], hold_arms: Callable[[], tuple[bool, str]],
              camera_on: Callable[[], tuple[bool, str]], feedback: Callable[[], tuple[bool, str]]) -> AbortReport:
    """Kill the rollout, take the buses back, rewrite goal = present on the arms, camera on, wait for feedback: always in this order, every step attempted.
    No stow. A step that raises is a failed step (never an exception out of the abort). If the buses cannot be reacquired the later bus steps are skipped
    (reported), the camera and feedback steps still run."""
    rep = AbortReport()
    fns = {"kill": kill, "reacquire_bus": reacquire_bus, "hold_arms": hold_arms, "camera_on": camera_on, "feedback": feedback}
    bus_ok = True
    for name in ORDER:
        if name == "hold_arms" and not bus_ok:
            rep.steps.append(StepResult(name, False, "skipped: the buses are not back under ROS"))
            continue
        try:
            ok, msg = fns[name]()
        except Exception as exc:                       # noqa: BLE001  the abort must finish
            ok, msg = False, f"{type(exc).__name__}: {exc}"
        rep.steps.append(StepResult(name, bool(ok), str(msg)))
        if name == "reacquire_bus":
            bus_ok = bool(ok)
    return rep
