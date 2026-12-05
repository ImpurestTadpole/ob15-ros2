"""The source tracker against the REAL config/twist_mux.yaml (ob15_description): every combination of fresh inputs, every timeout, the e-stop lock and fail-closed."""
import itertools
from pathlib import Path

import pytest
import yaml

from robot_safety.velocity_source import ESTOP, NONE, UNKNOWN, SourceTracker, describe, load_table

CFG = Path(__file__).resolve().parents[2] / "ob15_description" / "config" / "twist_mux.yaml"
pytestmark = pytest.mark.skipif(not CFG.is_file(), reason="ob15_description is not next to robot_safety (not run from the source tree)")


@pytest.fixture(scope="module")
def table():
    return load_table(yaml.safe_load(CFG.read_text()))


def fresh_tracker(table, heard_lock=False):
    inputs, locks = table
    tr = SourceTracker(inputs, locks)
    if heard_lock:
        tr.on_lock("e_stop", 0.0, False)
    return tr


def test_the_table_is_the_real_one(table):
    inputs, locks = table
    assert {e.name: (e.topic, e.priority, e.timeout) for e in inputs} == {
        "teleop_joy": ("/cmd_vel/teleop_joy", 100, 0.3), "teleop_foxglove": ("/cmd_vel/teleop_foxglove", 90, 0.3), "dock": ("/cmd_vel/dock", 60, 0.3),
        "hold": ("/cmd_vel/hold", 55, 0.3), "policy": ("/cmd_vel/policy", 50, 0.3), "nav": ("/cmd_vel/nav", 10, 0.5)}
    assert [(l.name, l.topic, l.priority, l.timeout) for l in locks] == [("e_stop", "/e_stop", 255, 0.0)]


def test_every_combination_of_fresh_inputs_picks_the_highest_priority(table):
    inputs, _ = table
    for r in range(len(inputs) + 1):
        for combo in itertools.combinations(inputs, r):
            tr = fresh_tracker(table, heard_lock=True)
            for e in combo:
                tr.on_cmd(e.name, 10.0, (0.1, 0.0, 0.0))
            d = tr.decide(10.05)
            if not combo:
                assert d.source == NONE and not d.passes
            else:
                best = max(combo, key=lambda e: e.priority)
                assert d.source == best.name and d.passes and d.moving and d.vel == (0.1, 0.0, 0.0)
                assert d.fresh[0] == best.name and set(d.fresh) == {e.name for e in combo}


def test_each_input_expires_exactly_at_its_own_timeout(table):
    inputs, _ = table
    for e in inputs:
        tr = fresh_tracker(table, heard_lock=True)
        tr.on_cmd(e.name, 10.0, (0.1, 0.0, 0.0))
        assert tr.decide(10.0 + e.timeout - 0.01).source == e.name
        assert tr.decide(10.0 + e.timeout + 0.01).source == NONE


def test_a_lower_source_takes_over_when_the_higher_one_goes_silent(table):
    tr = fresh_tracker(table, heard_lock=True)
    tr.on_cmd("nav", 10.0, (0.1, 0, 0))
    tr.on_cmd("teleop_joy", 10.0, (0.2, 0, 0))
    assert tr.decide(10.1).source == "teleop_joy"
    tr.on_cmd("nav", 10.35, (0.1, 0, 0))
    assert tr.decide(10.4).source == "nav"                                        # the joystick is older than 0.3 s


def test_idle_zeros_hold_the_priority_but_are_not_moving(table):
    tr = fresh_tracker(table, heard_lock=True)
    tr.on_cmd("nav", 10.0, (0.0, 0.0, 0.0))
    d = tr.decide(10.1)
    assert d.source == "nav" and d.passes and not d.moving and describe(d) == ""
    tr.on_cmd("nav", 10.1, (0.0, 0.0, 0.2))
    assert describe(tr.decide(10.15)) == "driving: nav"


def test_the_estop_lock_blocks_everything_even_when_idle_and_never_expires(table):
    tr = fresh_tracker(table, heard_lock=True)
    for e in table[0]:
        tr.on_cmd(e.name, 10.0, (0.3, 0, 0))
    tr.on_lock("e_stop", 10.0, True)
    d = tr.decide(10.1)
    assert d.source == ESTOP and not d.passes and describe(d) == "e-stop locks the base"
    assert tr.decide(5000.0).source == ESTOP                                      # timeout 0 = the lock never expires
    assert fresh_tracker(table, heard_lock=True).decide(1.0).source == NONE
    tr2 = fresh_tracker(table)
    tr2.on_lock("e_stop", 1.0, True)
    assert tr2.decide(1.1).source == ESTOP                                        # engaged lock with nobody driving is still reported
    tr.on_lock("e_stop", 10.5, False)
    tr.on_cmd("dock", 10.5, (0.1, 0, 0))
    assert tr.decide(10.55).source == "dock"                                      # released (the older inputs have timed out)


def test_fail_closed_until_the_estop_lock_has_been_heard(table):
    tr = fresh_tracker(table)
    tr.on_cmd("teleop_joy", 10.0, (0.2, 0, 0))
    d = tr.decide(10.05)
    assert d.source == UNKNOWN and not d.passes and "fail closed" in d.why and describe(d).startswith("base arbiter has no e-stop state")
    tr.on_lock("e_stop", 10.06, False)
    assert tr.decide(10.07).source == "teleop_joy"


def test_non_finite_commands_are_ignored(table):
    tr = fresh_tracker(table, heard_lock=True)
    tr.on_cmd("nav", 10.0, (float("nan"), 0.0, 0.0))
    assert tr.decide(10.01).source == NONE


@pytest.mark.parametrize("bad", [{"twist_mux": {"ros__parameters": {"topics": {}}}},
                                 {"topics": {"a": {"topic": "/a", "priority": 1, "timeout": 0.3}, "b": {"topic": "/b", "priority": 1, "timeout": 0.3}}},
                                 {"topics": {"a": {"topic": "/a", "timeout": 0.3}}}])
def test_a_malformed_table_is_refused(bad):
    with pytest.raises(ValueError):
        load_table(bad)


def test_hold_beats_the_policy_slot_and_nav_but_loses_to_the_dock_and_the_humans(table):
    for lower, name in (("nav", "nav"), ("policy", "policy")):
        tr = fresh_tracker(table, heard_lock=True)
        tr.on_cmd(lower, 10.0, (0.1, 0.0, 0.0))
        tr.on_cmd("hold", 10.0, (0.0, 0.0, 0.0))
        assert tr.decide(10.05).source == "hold", name
    for higher in ("dock", "teleop_foxglove", "teleop_joy"):
        tr = fresh_tracker(table, heard_lock=True)
        tr.on_cmd("hold", 10.0, (0.0, 0.0, 0.0))
        tr.on_cmd(higher, 10.0, (0.05, 0.0, 0.0))
        assert tr.decide(10.05).source == higher, higher


def test_hold_gives_the_base_back_after_its_timeout(table):
    tr = fresh_tracker(table, heard_lock=True)
    tr.on_cmd("hold", 10.0, (0.0, 0.0, 0.0))
    tr.on_cmd("nav", 10.2, (0.1, 0.0, 0.0))
    assert tr.decide(10.25).source == "hold" and tr.decide(10.35).source == "nav"      # hold timeout 0.3 s from its last message
