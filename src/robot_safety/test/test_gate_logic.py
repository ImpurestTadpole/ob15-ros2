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
    dock_says(tr, g, 10.1, (0.06, 0, 0))
    assert g.on_mux(10.11, DOCK_V) is not None                               # the previous of the last 3 dock commands still matches (message race)
    dock_says(tr, g, 10.12, (0.07, 0, 0)); dock_says(tr, g, 10.13, (0.08, 0, 0)); dock_says(tr, g, 10.14, (0.09, 0, 0))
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
