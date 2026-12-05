"""The policy e-stop rules: watch (latched / stale / unknown) and the abort order, with no ROS and no hardware."""
import pytest

from ob15_mission.policy_estop import ORDER, EstopWatch, run_abort


def test_a_latched_estop_stops_at_once_and_stays_stopped():
    w = EstopWatch(started=100.0)
    assert not w.update(100.5, False, 100.4).stop
    v = w.update(101.0, True, 100.95)
    assert v.stop and v.reason == "estop"
    assert w.update(102.0, False, 101.9).stop                    # a flicker back to false does not resume the run


def test_a_silent_estop_is_unknown_and_stops_after_the_stale_time():
    w = EstopWatch(started=100.0)
    assert not w.update(101.0, False, 100.5).stop                # fresh enough
    assert not w.update(101.4, False, 100.5).stop                # 0.9 s old
    v = w.update(101.6, False, 100.5)                            # 1.1 s old
    assert v.stop and v.reason == "estop_stale" and "silent" in v.message


def test_nothing_heard_since_the_run_began_gets_the_grace_then_stops():
    w = EstopWatch(started=100.0)
    assert not w.update(100.9, None, None).stop
    v = w.update(101.2, None, None)
    assert v.stop and v.reason == "estop_stale"
    w2 = EstopWatch(started=100.0)
    assert w2.update(101.2, False, 99.0).stop                    # a message from BEFORE the run does not count as heard


def test_a_healthy_stream_never_stops():
    w = EstopWatch(started=0.0)
    for i in range(1, 200):
        t = i * 0.2
        assert not w.update(t, False, t - 0.1).stop


def rec():
    log = []

    def mk(name, ok=True, msg="", exc=None):
        def f():
            log.append(name)
            if exc:
                raise exc
            return ok, msg or name
        return f
    return log, mk


def test_the_abort_runs_every_step_in_order_and_never_stows():
    log, mk = rec()
    rep = run_abort(mk("kill"), mk("reacquire_bus"), mk("hold_arms"), mk("camera_on"), mk("feedback"))
    assert log == list(ORDER) == ["kill", "reacquire_bus", "hold_arms", "camera_on", "feedback"]
    assert rep.ok and not any("stow" in s.name for s in rep.steps)


def test_the_hold_comes_right_after_the_buses_and_before_the_camera():
    assert ORDER.index("kill") < ORDER.index("reacquire_bus") < ORDER.index("hold_arms") < ORDER.index("camera_on") < ORDER.index("feedback")


def test_a_failed_hold_is_reported_but_the_handback_goes_on():
    log, mk = rec()
    rep = run_abort(mk("kill"), mk("reacquire_bus"), mk("hold_arms", ok=False, msg="readonly_torque not available"), mk("camera_on"), mk("feedback"))
    assert log == list(ORDER)
    assert rep.ok is True and [s.ok for s in rep.steps] == [True, True, False, True, True]


def test_the_buses_not_coming_back_skips_the_hold_but_still_tries_camera_and_feedback():
    log, mk = rec()
    rep = run_abort(mk("kill"), mk("reacquire_bus", ok=False, msg="port busy"), mk("hold_arms"), mk("camera_on"), mk("feedback"))
    assert log == ["kill", "reacquire_bus", "camera_on", "feedback"]
    assert rep.ok is False and rep.steps[2].name == "hold_arms" and "skipped" in rep.steps[2].message


@pytest.mark.parametrize("which", ORDER)
def test_a_step_that_raises_is_a_failed_step_not_an_exception(which):
    log, mk = rec()
    fns = {n: mk(n) for n in ORDER}
    fns[which] = mk(which, exc=RuntimeError("boom"))
    rep = run_abort(**fns)
    bad = [s for s in rep.steps if s.name == which][0]
    assert not bad.ok and "boom" in bad.message
    assert log[-1] == "feedback"                                  # it still reached the end


# ---- the wiring in mission_node (no ROS graph: a fake `self`) -----------------------------------------------------
import os
import re
import signal
import subprocess
import sys
import time
from pathlib import Path
from types import SimpleNamespace

SRC = Path(__file__).resolve().parents[1] / "ob15_mission" / "mission_node.py"


class _Log:
    def error(self, *_a): pass
    info = warn = error


def _fake(proc, fail_bus=False):
    calls = []
    me = SimpleNamespace(
        _proc=proc, get_logger=lambda: _Log(),
        _set_bus=lambda en: (calls.append(("bus", en)) or (not fail_bus, "bus")),
        _hold_arms=lambda: (calls.append(("hold",)) or (True, "held")),
        _set_camera=lambda on: (calls.append(("camera", on)) or (True, "cam")),
        _wait_feedback=lambda: (calls.append(("feedback",)) or (True, "fb")),
    )
    return me, calls


def test_estop_abort_kills_a_real_child_with_sigkill_then_holds_in_order():
    from ob15_mission.mission_node import MissionNode
    # a child that would clean up gracefully on SIGINT/SIGTERM (like lerobot-rollout): it must NOT get the chance
    code = "import signal,time,sys\nfor s in (signal.SIGINT, signal.SIGTERM): signal.signal(s, lambda *a: (print('GRACEFUL',flush=True), time.sleep(30)))\nprint('up',flush=True)\ntime.sleep(60)"
    proc = subprocess.Popen([sys.executable, "-c", code], stdout=subprocess.PIPE, start_new_session=True)
    proc.stdout.readline()
    me, calls = _fake(proc)
    t = time.monotonic()
    rep = MissionNode.estop_abort(me, "test")
    assert time.monotonic() - t < 3.0 and proc.poll() == -signal.SIGKILL
    assert calls == [("bus", True), ("hold",), ("camera", True), ("feedback",)]
    assert rep["ok"] and [s["name"] for s in rep["steps"]] == list(ORDER)


def test_estop_abort_with_no_rollout_still_holds():
    from ob15_mission.mission_node import MissionNode
    me, calls = _fake(None)
    assert MissionNode.estop_abort(me, "x")["ok"] and ("hold",) in calls


def test_estop_abort_reports_failed_buses_and_skips_the_hold():
    from ob15_mission.mission_node import MissionNode
    me, calls = _fake(None, fail_bus=True)
    rep = MissionNode.estop_abort(me, "x")
    assert not rep["ok"] and ("hold",) not in calls


def test_the_policy_loop_is_wired_to_the_watch_and_never_stows_or_releases_torque_on_estop():
    text = SRC.read_text()
    body = text[text.index("    def run_policy"):text.index("    # ── dock / undock")]
    assert "EstopWatch(" in body and "self.estop_abort(" in body and "watch.update(" in body
    assert 'if "estop_abort" in data:' in body                       # no second hand-back / no stow check after the abort
    abort = text[text.index("    def estop_abort"):text.index("    def _wait_feedback")]
    assert "SIGKILL" in abort and "SIGINT" not in abort and "SIGTERM" not in abort
    assert not re.search(r"stow|torque_enable|data=False", abort), "the abort must not stow or release torque"
    hold = text[text.index("    def _hold_arms"):text.index("    def estop_abort")]
    assert "data=True" in hold and "data=False" not in hold            # torque stays ON
