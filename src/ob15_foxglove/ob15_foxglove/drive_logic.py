"""Driving the OB15 from Foxglove's Teleop panel: the relay's decisions, with no ROS in them (so they are tested).

The Teleop panel publishes /foxglove/cmd_vel (the only topic a client may publish in the drive profile). The relay forwards a CLAMPED copy to
/cmd_vel/teleop_foxglove (twist_mux input, priority 90), so the mux, the cmd_vel_limiter's acceleration caps, the safety monitor's e-stop and the kiwi base's own timeout all still apply.

Rules (DriveCore.tick, called at 20 Hz):
  * e-stop True or unknown -> publish nothing (one zero when it turns True); the relay never touches set/reset_estop.
  * another driver active on /cmd_vel/nav or /cmd_vel/dock (Nav2's chain, a mission, docking) -> publish nothing: never fight it (the mux would
    let priority 90 win; this relay chooses to yield until the task pre-emption of phase 9).
  * deadman: the last /foxglove/cmd_vel must be fresher than deadman_s (0.3 s); when it goes stale, zeros for zero_hold_s (1 s), then silence.
  * clamp: vx in [-0.08, +0.15] m/s, wz +-0.40 rad/s, vy 0 unless allow_strafe (then +-0.10); non-finite values -> zero.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

Vel = tuple[float, float, float]          # (vx, vy, wz)
ZERO: Vel = (0.0, 0.0, 0.0)


@dataclass(frozen=True)
class DriveLimits:
    vx_max: float = 0.15
    vx_min: float = -0.08
    wz_max: float = 0.40
    vy_max: float = 0.10
    allow_strafe: bool = False
    deadman_s: float = 0.3
    zero_hold_s: float = 1.0
    yield_window_s: float = 0.5
    ignore_other_zero: bool = False       # True: another driver streaming exact zeros (an idle chain) does not block driving


def clamp(cmd: Vel, lim: DriveLimits = DriveLimits()) -> Vel:
    vx, vy, wz = cmd
    if not all(math.isfinite(v) for v in (vx, vy, wz)):
        return ZERO
    vx = min(lim.vx_max, max(lim.vx_min, vx))
    wz = min(lim.wz_max, max(-lim.wz_max, wz))
    vy = min(lim.vy_max, max(-lim.vy_max, vy)) if lim.allow_strafe else 0.0
    return (vx, vy, wz)


class EchoFilter:
    """(No longer used by drive_relay: it listens to /cmd_vel/nav and /cmd_vel/dock, never to its own output.) Remembers what was published so only OTHER publishers count."""

    def __init__(self, keep_s: float = 0.5) -> None:
        self.keep_s = keep_s
        self._sent: deque[tuple[float, Vel]] = deque()

    def sent(self, now: float, v: Vel) -> None:
        self._sent.append((now, v))

    def is_own(self, now: float, v: Vel) -> bool:
        while self._sent and now - self._sent[0][0] > self.keep_s:
            self._sent.popleft()
        for i, (_t, s) in enumerate(self._sent):
            if all(abs(a - b) < 1e-9 for a, b in zip(s, v)):
                del self._sent[i]
                return True
        return False


class DriveCore:
    def __init__(self, lim: DriveLimits = DriveLimits()) -> None:
        self.lim = lim
        self.cmd: Vel | None = None
        self.cmd_t = -1e9
        self.estop: bool | None = None
        self.other_t = -1e9
        self.other_zero = True
        self._was_fresh = False
        self._zero_until = -1e9
        self._estop_zero_sent = False
        self.status = "idle"

    # inputs
    def on_cmd(self, now: float, cmd: Vel) -> None:
        self.cmd, self.cmd_t = cmd, now

    def on_estop(self, flag: bool) -> None:
        self.estop = bool(flag)

    def on_other(self, now: float, v: Vel) -> None:
        """A message on /cmd_vel/nav or /cmd_vel/dock."""
        self.other_t = now
        self.other_zero = all(abs(x) < 1e-9 for x in v)

    # output: None = publish nothing, else the twist to publish
    def tick(self, now: float) -> Vel | None:
        lim = self.lim
        if self.estop is None:
            self.status = "no /e_stop state: not driving"
            self._was_fresh = False
            return None
        if self.estop:
            self.status = "e-stop latched: not driving"
            self._was_fresh = False
            self._zero_until = -1e9
            if not self._estop_zero_sent:
                self._estop_zero_sent = True
                return ZERO
            return None
        self._estop_zero_sent = False
        if now - self.other_t <= lim.yield_window_s and not (self.other_zero and lim.ignore_other_zero):
            self.status = "another driver is publishing /cmd_vel/nav or /cmd_vel/dock: yielding"
            self._was_fresh = False
            self._zero_until = -1e9
            return None
        fresh = self.cmd is not None and now - self.cmd_t <= lim.deadman_s
        if fresh:
            self._was_fresh = True
            self._zero_until = -1e9
            self.status = "driving"
            return clamp(self.cmd, lim)
        if self._was_fresh:                      # the deadman just tripped: stop explicitly for a while
            self._was_fresh = False
            self._zero_until = now + lim.zero_hold_s
        if now < self._zero_until:
            self.status = "deadman: zeroing"
            return ZERO
        self.status = "idle"
        return None
