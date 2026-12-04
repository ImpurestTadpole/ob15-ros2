"""The limiter holds the base still when the e-stop is latched, unknown or silent; the launch refuses use_estop without a monitor."""
import pytest

from robot_safety.limiter_logic import estop_gate, launch_conflict


def test_only_a_fresh_clear_estop_lets_commands_through():
    assert estop_gate(True, False, 10.0, 10.2) == (False, "")
    assert estop_gate(True, True, 10.0, 10.2) == (True, "e-stop latched")


def test_unknown_means_stopped_until_the_first_message():
    hold, why = estop_gate(True, False, None, 5.0)
    assert hold and "unknown" in why
    assert estop_gate(True, False, None, 5.0, unknown_stops=False) == (False, "")           # the old behaviour, on request
    assert estop_gate(True, True, None, 5.0, unknown_stops=False)[0] is True


def test_a_silent_estop_topic_stops_the_base_and_a_returning_one_releases_it():
    hold, why = estop_gate(True, False, 10.0, 11.5)
    assert hold and "no /e_stop for 1.5 s" in why
    assert estop_gate(True, False, 10.0, 11.0)[0] is False                                    # exactly the timeout is still fine
    assert estop_gate(True, False, 11.4, 11.5)[0] is False
    assert estop_gate(True, False, 10.0, 99.0, timeout_s=0)[0] is False                       # 0 disables the timeout
    assert estop_gate(True, True, 10.0, 99.0, timeout_s=0) == (True, "e-stop latched")


def test_the_gate_is_off_only_when_use_estop_is_off():
    assert estop_gate(False, True, None, 1.0) == (False, "")


@pytest.mark.parametrize("use_estop,monitor,external,bad", [
    (True, True, False, False), (True, False, False, True), (True, False, True, False),
    (False, False, False, False), (False, True, False, False),
])
def test_launch_refuses_an_estop_gate_with_no_monitor(use_estop, monitor, external, bad):
    err = launch_conflict(use_estop, monitor, external)
    assert bool(err) is bad
    if bad:
        assert "use_safety_monitor" in err and "external_monitor:=true" in err
