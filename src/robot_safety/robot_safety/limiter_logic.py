"""When cmd_vel_limiter must hold the base still because of the e-stop, and the launch rule that goes with it (pure Python, no ROS).

2026-12-04: the limiter assumed "no e-stop" until it heard /e_stop, and kept the last value forever. After a stack restart (a fresh limiter, a restarted monitor)
it would pass commands for as long as it had not heard the monitor, and it could not tell a dead monitor from a quiet one. Now the e-stop is UNKNOWN until heard, and
unknown = stopped; and a /e_stop that falls silent (the monitor publishes at 10 Hz) = stopped.
"""

from __future__ import annotations

ESTOP_TIMEOUT_S = 1.0


def estop_gate(use_estop: bool, estop_value: bool, last_heard: float | None, now: float, unknown_stops: bool = True,
               timeout_s: float = ESTOP_TIMEOUT_S) -> tuple[bool, str]:
    """(hold the base still?, why). Times are on one clock (seconds). Only a fresh /e_stop = false lets commands through."""
    if not use_estop:
        return False, ""
    if last_heard is None:
        return (True, "no /e_stop heard yet: e-stop state unknown") if unknown_stops else (bool(estop_value), "e-stop" if estop_value else "")
    if timeout_s > 0 and now - last_heard > timeout_s:
        return True, f"no /e_stop for {now - last_heard:.1f} s (is safety_monitor running?)"
    if estop_value:
        return True, "e-stop latched"
    return False, ""


def launch_conflict(use_estop: bool, use_safety_monitor: bool, external_monitor: bool) -> str:
    """'' if the launch arguments make sense, else the error to show. use_estop with no monitor would leave the base stopped for ever."""
    if use_estop and not use_safety_monitor and not external_monitor:
        return ("use_estop:=true but use_safety_monitor:=false: the limiter would wait for an /e_stop that nothing publishes and never let the robot move. "
                "Start the monitor (use_safety_monitor:=true), or turn the limiter's e-stop gate off (use_estop:=false), "
                "or, if safety_monitor runs elsewhere, add external_monitor:=true.")
    return ""
