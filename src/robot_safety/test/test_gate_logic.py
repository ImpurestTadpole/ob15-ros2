"""The fail-closed gate against the REAL config/twist_mux.yaml: the 3-part bypass rule, the monitor path, fail-closed states, the zero-once."""
from pathlib import Path

import pytest
import yaml

from robot_safety.gate_logic import Gate
from robot_safety.velocity_source import SourceTracker, load_table

CFG = Path(__file__).resolve().parents[2] / "ob15_description" / "config" / "twist_mux.yaml"
pytestmark = pytest.mark.skipif(not CFG.is_file(), reason="ob15_description is not next to robot_safety")

DOCK_V = (0.05, 0.0, 0.1)


@pytest.fixture()
def rig():
    inputs, locks = load_table(yaml.safe_load(CFG.read_text()))
    tr = SourceTracker(inputs, locks)
    tr.on_lock("e_stop", 0.0, False)
    return tr, Gate(tr)


def dock_says(tr, g, now, v=DOCK_V):
    tr.on_cmd("dock", now, v)
    g.on_dock(now, v)


def test_all_three_conditions_bypass_the_monitor(rig):
    tr, g = rig
    dock_says(tr, g, 10.0)
    o = g.on_mux(10.01, DOCK_V)
    assert o is not None and o.path == "bypass" and o.vel == DOCK_V
    assert g.on_safe(10.02, (0.02, 0.0, 0.0)) is None                      # the monitor's twin of that command is dropped


def test_rule1_another_winner_goes_through_the_monitor(rig):
    tr, g = rig
    tr.on_cmd("nav", 10.0, (0.1, 0, 0))
    assert g.on_mux(10.01, (0.1, 0, 0)) is None
    o = g.on_safe(10.02, (0.05, 0, 0))                                      # the monitor may have slowed it
    assert o is not None and o.path == "monitor" and o.vel == (0.05, 0, 0)


def test_rule2_a_fresh_higher_priority_input_beats_the_dock_and_gets_the_monitor(rig):
    tr, g = rig
    dock_says(tr, g, 10.0)
    tr.on_cmd("teleop_joy", 10.0, (0.2, 0, 0))
    assert g.on_mux(10.01, (0.2, 0, 0)) is None                              # winner is the joystick
    # even if the tracker were wrong about the winner, a fresh higher input is refused explicitly: simulate with a doctored winner check
    assert g._bypass_ok(10.01, DOCK_V)[0] is False


def test_rule3_the_mux_output_must_equal_a_recent_dock_command(rig):
    tr, g = rig
    dock_says(tr, g, 10.0)
    assert g.on_mux(10.01, (0.30, 0.0, 0.0)) is None                        # a value no dock command had: not a bypass
    assert g._bypass_ok(10.01, (0.30, 0.0, 0.0))[1].startswith("mux output does not match")
    dock_says(tr, g, 10.1, (0.04, 0, 0))
    assert g.on_mux(10.11, DOCK_V) is not None                               # the previous of the last 3 dock commands still matches (message race)
    dock_says(tr, g, 10.12, (0.03, 0, 0)); dock_says(tr, g, 10.13, (0.02, 0, 0)); dock_says(tr, g, 10.14, (0.01, 0, 0))
    assert g.on_mux(10.15, DOCK_V) is None                                    # fell out of the 3-message history


def test_a_stale_dock_command_does_not_bypass(rig):
    tr, g = rig
    dock_says(tr, g, 10.0)
    assert g.on_mux(10.45, DOCK_V) is None


def test_the_monitor_path_after_a_bypass_is_not_dropped_when_the_next_source_takes_over(rig):
    tr, g = rig
    dock_says(tr, g, 10.0)
    assert g.on_mux(10.01, DOCK_V).path == "bypass"
    tr.on_cmd("teleop_foxglove", 10.05, (0.1, 0, 0))
    assert g.on_mux(10.06, (0.1, 0, 0)) is None
    o = g.on_safe(10.07, (0.1, 0, 0))
    assert o is not None and o.path == "monitor"                              # the twin rule follows the LATEST mux message only


@pytest.mark.parametrize("state", ["unknown", "none", "e_stop"])
def test_nothing_passes_when_the_source_is_unknown_none_or_locked(state):
    inputs, locks = load_table(yaml.safe_load(CFG.read_text()))
    tr = SourceTracker(inputs, locks)
    g = Gate(tr)
    if state != "unknown":
        tr.on_lock("e_stop", 0.0, state == "e_stop")
    if state == "e_stop":
        tr.on_cmd("dock", 10.0, DOCK_V)
        g.on_dock(10.0, DOCK_V)
    if state == "unknown":
        tr.on_cmd("dock", 10.0, DOCK_V)
        g.on_dock(10.0, DOCK_V)
    assert g.on_mux(10.01, DOCK_V) is None
    assert g.on_safe(10.02, DOCK_V) is None


def test_zero_is_said_once_when_passing_stops(rig):
    tr, g = rig
    tr.on_cmd("nav", 10.0, (0.1, 0, 0))
    assert g.on_safe(10.01, (0.1, 0, 0)).path == "monitor"
    assert g.tick(10.05) is None                                              # still passing
    tr.on_lock("e_stop", 10.1, True)
    z = g.tick(10.11)
    assert z is not None and z.path == "zero" and z.vel == (0.0, 0.0, 0.0)
    assert g.tick(10.12) is None and g.tick(10.5) is None                      # once, not a stream


def test_the_e_stop_lock_blocks_even_a_matching_dock_bypass(rig):
    tr, g = rig
    dock_says(tr, g, 10.0)
    tr.on_lock("e_stop", 10.0, True)
    assert g.on_mux(10.01, DOCK_V) is None


def test_the_bypass_ends_when_docking_ends_even_if_the_mux_still_repeats_the_last_dock_command(rig):
    tr, g = rig
    dock_says(tr, g, 10.0)
    assert g.on_mux(10.25, DOCK_V).path == "bypass"                           # still fresh (timeout 0.3 s)
    assert g.on_mux(10.40, DOCK_V) is None                                    # docking ended 0.4 s ago: no bypass any more
    o = g.on_safe(10.41, (0.05, 0.0, 0.1))                                    # and nothing is passed on the monitor path either: no source is fresh
    assert o is None or o.vel == (0.0, 0.0, 0.0)


def test_the_bypass_ends_when_docking_fails_a_zero_then_silence(rig):
    tr, g = rig
    dock_says(tr, g, 10.0)
    dock_says(tr, g, 10.1, (0.0, 0.0, 0.0))                                   # the dock stops the base and then publishes nothing
    assert g.on_mux(10.15, (0.0, 0.0, 0.0)).path == "bypass"                  # the zero itself is a dock command
    assert g.on_mux(10.5, (0.0, 0.0, 0.0)) is None                            # 0.4 s later: back to the monitor path (and nothing to pass)
    o = g.on_safe(10.51, (0.05, 0.0, 0.0))
    assert o is None or o.vel == (0.0, 0.0, 0.0)


def test_navigation_after_a_dock_goes_through_the_monitor_again(rig):
    tr, g = rig
    dock_says(tr, g, 10.0)
    assert g.on_mux(10.05, DOCK_V).path == "bypass"
    tr.on_cmd("nav", 10.8, (0.1, 0.0, 0.0))                                   # Nav2 takes over after the dock timed out
    assert g.on_mux(10.81, (0.1, 0.0, 0.0)) is None                           # mux output is NOT a dock command: monitor path
    o = g.on_safe(10.82, (0.05, 0.0, 0.0))                                    # the monitor's (slowed) value is what passes
    assert o is not None and o.path == "monitor" and o.vel == (0.05, 0.0, 0.0)


@pytest.fixture()
def fp_rig():
    inputs, locks = load_table(yaml.safe_load(CFG.read_text()))
    tr = SourceTracker(inputs, locks)
    tr.on_lock("e_stop", 0.0, False)
    return tr, Gate(tr, require_footprint=True)


def nav_says(tr, now, v=(0.1, 0.0, 0.0)):
    tr.on_cmd("nav", now, v)


def test_footprint_watchdog_never_heard_closes_the_monitor_path(fp_rig):
    tr, g = fp_rig
    nav_says(tr, 10.0)
    assert g.on_safe(10.01, (0.1, 0.0, 0.0)) is None and "footprint" in g.closed_why


def test_footprint_watchdog_open_while_fresh_closed_after_one_second_and_zero_said_once(fp_rig):
    tr, g = fp_rig
    g.on_footprint(10.0)
    nav_says(tr, 10.0)
    assert g.on_safe(10.01, (0.1, 0.0, 0.0)).path == "monitor"
    for t in (10.2, 10.4, 10.6, 10.8):                         # footprint_pub dies after 10.0: nav and monitor keep flowing
        nav_says(tr, t)
        assert g.tick(t) is None and g.on_safe(t, (0.1, 0.0, 0.0)).path == "monitor"
    nav_says(tr, 11.05)
    assert g.on_safe(11.05, (0.1, 0.0, 0.0)) is None           # 1.05 s since the last footprint: closed
    z = g.tick(11.06)
    assert z is not None and z.path == "zero" and z.vel == (0.0, 0.0, 0.0) and "footprint" in z.why
    assert g.tick(11.1) is None                                # said once


def test_footprint_watchdog_reopens_by_itself_when_the_footprint_is_back(fp_rig):
    tr, g = fp_rig
    g.on_footprint(10.0)
    nav_says(tr, 11.5)
    assert g.on_safe(11.5, (0.1, 0.0, 0.0)) is None
    g.on_footprint(11.6)
    nav_says(tr, 11.61)
    assert g.on_safe(11.61, (0.1, 0.0, 0.0)).path == "monitor"


def test_footprint_watchdog_does_not_touch_the_dock_bypass(fp_rig):
    tr, g = fp_rig                                              # never any footprint
    dock_says(tr, g, 10.0)
    o = g.on_mux(10.01, DOCK_V)
    assert o is not None and o.path == "bypass"                 # the dock never goes through the monitor, whose shape is irrelevant to it


def test_footprint_requirement_is_off_by_default_for_the_pure_logic(rig):
    tr, g = rig
    assert g.footprint_fresh(123.0)


# ---- sliding-window closure counter (Owen: more than 3 closures in 5 min latches the e-stop) ----------------------------------------------------------------
from robot_safety.gate_logic import ClosureCounter  # noqa: E402


def test_three_closures_in_the_window_do_not_latch_the_fourth_does():
    c = ClosureCounter()
    assert [c.add(t) for t in (0.0, 100.0, 200.0)] == [False, False, False]
    assert c.add(250.0) is True                                   # the 4th within 300 s: more than 3


def test_the_window_edge_an_event_expires_at_exactly_300_s():
    c = ClosureCounter()
    for t in (0.0, 100.0, 200.0):
        c.add(t)
    assert c.count(299.9) == 3 and c.count(300.0) == 2            # the closure at t=0 is out of the window at 300.0 (strict)
    c2 = ClosureCounter()
    for t in (0.0, 100.0, 200.0):
        c2.add(t)
    assert c2.add(299.9) is True                                  # 0.0 still inside: 4 events
    c3 = ClosureCounter()
    for t in (0.0, 100.0, 200.0):
        c3.add(t)
    assert c3.add(300.0) is False                                 # 0.0 just expired: 3 events


def test_the_counter_forgets_after_a_latch_so_one_burst_asks_once():
    c = ClosureCounter()
    for t in (0.0, 1.0, 2.0, 3.0):
        latched = c.add(t)
    assert latched and c.count(3.1) == 0 and c.add(4.0) is False


def test_slow_closures_never_latch():
    c = ClosureCounter()
    assert not any(c.add(t * 120.0) for t in range(20))           # one every 2 min: at most 3 in any 5 min... 


# ---- the gate turns footprint closures into events and a latch -------------------------------------------------------------------------------------------------
def flap(tr, g, t0, n, gap=2.0):
    """n times: footprint ok, then silent for 1.2 s (closes), starting at t0; returns the time after the last reopening."""
    t = t0
    for _ in range(n):
        g.on_footprint(t)
        g.tick(t)
        g.tick(t + 1.2)                                            # 1.2 s of silence: closed
        t += gap + 1.2
    g.on_footprint(t)
    g.tick(t)
    return t


def test_closing_and_reopening_are_events_with_a_reason(fp_rig):
    tr, g = fp_rig
    g.on_footprint(10.0)
    g.tick(10.0)
    assert g.pop_events() == []                                     # the first opening after start is silent
    g.tick(11.5)
    ev = g.pop_events()
    assert [e.kind for e in ev] == ["closed"] and "stale" in ev[0].why and ev[0].count == 1
    g.on_footprint(12.0)
    g.tick(12.0)
    ev = g.pop_events()
    assert [e.kind for e in ev] == ["reopened"] and "closed 0.5 s" in ev[0].why
    assert g.pop_events() == []


def test_the_fourth_closure_in_five_minutes_emits_the_estop_latch_event(fp_rig):
    tr, g = fp_rig
    flap(tr, g, 10.0, 3)
    kinds = [e.kind for e in g.pop_events()]
    assert kinds.count("closed") == 3 and "estop_latch" not in kinds
    flap(tr, g, 40.0, 1)
    ev = g.pop_events()
    assert [e.kind for e in ev if e.kind != "reopened"] == ["closed", "estop_latch"]


def test_startup_without_a_footprint_is_closed_but_not_counted(fp_rig):
    tr, g = fp_rig
    for t in (10.0, 11.0, 12.0, 13.0, 14.0):
        g.tick(t)
    assert g.pop_events() == [] and g.closures.count(14.0) == 0


# ---- dock speed limits (Owen: |vx|,|vy| <= 0.06 m/s, |wz| <= 0.15 rad/s, else through the monitor) -----------------------------------------------------------
@pytest.mark.parametrize("v,bypass", [((0.06, 0.0, 0.0), True), ((0.0601, 0.0, 0.0), False), ((0.0, 0.06, 0.0), True), ((0.0, -0.0601, 0.0), False),
                                      ((0.0, 0.0, 0.15), True), ((0.0, 0.0, -0.1501), False), ((0.06, 0.06, 0.15), True), ((-0.06, 0.0, 0.0), True)])
def test_the_dock_speed_limit_edges(rig, v, bypass):
    tr, g = rig
    dock_says(tr, g, 10.0, v)
    o = g.on_mux(10.01, v)
    assert (o is not None and o.path == "bypass") is bypass
    if not bypass:
        assert "speed limit" in g.last_why                          # the command goes through the monitor path instead
        assert g.on_safe(10.02, (0.02, 0.0, 0.0)).path == "monitor"


def test_the_speed_limits_are_parameters(rig):
    tr, g = rig
    g.dock_max_linear = 0.10
    dock_says(tr, g, 10.0, (0.09, 0.0, 0.0))
    assert g.on_mux(10.01, (0.09, 0.0, 0.0)).path == "bypass"


def test_float32_values_of_the_exact_limits_still_bypass_but_a_real_excess_does_not(rig):
    import numpy as np
    tr, g = rig
    for v, ok in (((0.0, 0.0, float(np.float32(0.15))), True), ((float(np.float32(0.06)), 0.0, 0.0), True), ((0.0, float(np.float32(0.06)), -float(np.float32(0.15))), True),
                  ((-float(np.float32(0.06)), 0.0, 0.0), True), ((-0.0601, 0.0, 0.0), False),     # undock: a straight reverse at exactly 0.06 (mission_node.run_undock clamps to min(0.06, speed))
                  ((0.0, 0.0, 0.1501), False), ((0.0602, 0.0, 0.0), False)):
        dock_says(tr, g, 10.0, v)
        assert (g.on_mux(10.01, v) is not None) is ok, v
        tr.on_cmd("dock", 20.0, (0.0, 0.0, 0.0)); g.on_mux(20.01, (0.0, 0.0, 0.0))


# ---- scan watchdog (H6c): the monitor ignores a silent scan source, the gate must not ----------------------------------------------------------------------------
@pytest.fixture()
def scan_rig():
    inputs, locks = load_table(yaml.safe_load(CFG.read_text()))
    tr = SourceTracker(inputs, locks)
    tr.on_lock("e_stop", 0.0, False)
    return tr, Gate(tr, require_footprint=True, require_scan=True)


def test_scan_never_heard_or_older_than_a_second_closes_the_monitor_path(scan_rig):
    tr, g = scan_rig
    g.on_footprint(10.0)
    nav_says(tr, 10.0)
    assert g.on_safe(10.01, (0.1, 0.0, 0.0)) is None and "scan" in g.closed_why and "footprint" not in g.closed_why
    g.on_scan(10.02)
    g.on_footprint(10.02)
    assert g.on_safe(10.03, (0.1, 0.0, 0.0)).path == "monitor"
    g.on_footprint(11.0)
    nav_says(tr, 11.05)
    assert g.on_safe(11.05, (0.1, 0.0, 0.0)) is None           # scan 1.03 s old
    z = g.tick(11.06)
    assert z is not None and z.path == "zero" and "scan" in z.why
    g.on_scan(11.1)
    nav_says(tr, 11.11)
    assert g.on_safe(11.11, (0.1, 0.0, 0.0)).path == "monitor"


def test_both_stale_are_named_and_a_scan_closure_counts_toward_the_latch(scan_rig):
    tr, g = scan_rig
    g.on_scan(10.0); g.on_footprint(10.0); g.tick(10.0)
    g.tick(11.5)
    ev = g.pop_events()
    assert [e.kind for e in ev] == ["closed"] and "footprint and scan" in ev[0].why
    g.on_scan(12.0); g.on_footprint(12.0); g.tick(12.0)
    g.tick(13.5)
    g.on_scan(14.0); g.on_footprint(14.0); g.tick(14.0)
    g.tick(15.5)
    g.on_scan(16.0); g.on_footprint(16.0); g.tick(16.0)
    g.tick(17.5)
    assert "estop_latch" in [e.kind for e in g.pop_events()]


def test_the_dock_bypass_does_not_depend_on_the_scan(scan_rig):
    tr, g = scan_rig
    dock_says(tr, g, 10.0)
    assert g.on_mux(10.01, DOCK_V).path == "bypass"


def test_a_fresh_hold_is_the_winner_so_nothing_bypasses_and_the_zero_goes_through_the_monitor_path(rig):
    tr, g = rig
    tr.on_cmd("hold", 10.0, (0.0, 0.0, 0.0))
    tr.on_cmd("nav", 10.0, (0.1, 0.0, 0.0))
    assert g.on_mux(10.01, (0.0, 0.0, 0.0)) is None and "hold" in g.last_why
    assert g.on_safe(10.02, (0.0, 0.0, 0.0)).path == "monitor"
