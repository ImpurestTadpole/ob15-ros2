"""Driving from Foxglove: the relay's rules (deadman, clamps, e-stop, yielding) and the profile / layout limits (no ROS needed)."""
import json
import math
from pathlib import Path

import pytest

from ob15_foxglove.drive_logic import DriveCore, DriveLimits, EchoFilter, ZERO, clamp
from ob15_foxglove.profiles import (CLIENT_TOPICS_INTERACT, DRIVE_TOPIC, FORBIDDEN_CLIENT_TOPICS, SERVICES_INTERACT, VIEW_TOPICS, bridge_params, matches)

LAYOUTS = Path(__file__).resolve().parents[1] / "layouts"


def core(**kw):
    c = DriveCore(DriveLimits(**kw))
    c.on_estop(False)
    return c


# ── clamps ────────────────────────────────────────────────────────────────────────────────────────────
def test_clamps_to_the_panel_drive_limits():
    assert clamp((1.0, 0.0, 0.0)) == (0.15, 0.0, 0.0)
    assert clamp((-1.0, 0.0, 0.0)) == (-0.08, 0.0, 0.0)
    assert clamp((0.05, 0.0, 2.0)) == (0.05, 0.0, 0.40)
    assert clamp((0.05, 0.0, -2.0)) == (0.05, 0.0, -0.40)
    assert clamp((0.1, 0.3, 0.1)) == (0.1, 0.0, 0.1)                       # no strafe unless allowed
    assert clamp((0.1, 0.3, 0.1), DriveLimits(allow_strafe=True)) == (0.1, 0.10, 0.1)
    assert clamp((0.1, -0.3, 0.1), DriveLimits(allow_strafe=True)) == (0.1, -0.10, 0.1)


@pytest.mark.parametrize("bad", [(math.nan, 0, 0), (0, math.inf, 0), (0.1, 0.0, -math.inf)])
def test_non_finite_commands_become_zero(bad):
    assert clamp(bad, DriveLimits(allow_strafe=True)) == ZERO


# ── deadman ──────────────────────────────────────────────────────────────────────────────────────────
def test_forwards_a_fresh_command_clamped():
    c = core()
    c.on_cmd(10.0, (0.5, 0.2, 0.1))
    assert c.tick(10.05) == (0.15, 0.0, 0.1) and c.status == "driving"


def test_deadman_zeroes_for_one_second_then_goes_quiet():
    c = core()
    c.on_cmd(10.0, (0.1, 0.0, 0.0))
    assert c.tick(10.2) == (0.1, 0.0, 0.0)                                   # still fresh (0.2 s old)
    assert c.tick(10.29) == (0.1, 0.0, 0.0)
    assert c.tick(10.31) == ZERO                                              # older than 0.3 s: the deadman trips
    assert c.tick(11.0) == ZERO and c.tick(11.30) == ZERO                     # zeros for 1 s from the trip
    assert c.tick(11.32) is None and c.tick(12.0) is None                     # then silence: nothing is published
    assert c.status == "idle"


def test_a_new_command_after_the_deadman_drives_again_and_re_arms_it():
    c = core()
    c.on_cmd(10.0, (0.1, 0.0, 0.0))
    c.tick(10.1)
    assert c.tick(10.5) == ZERO
    c.on_cmd(10.6, (0.05, 0.0, 0.0))
    assert c.tick(10.65) == (0.05, 0.0, 0.0)
    assert c.tick(11.0) == ZERO and c.tick(11.9) == ZERO and c.tick(12.1) is None


def test_nothing_is_published_before_the_first_command():
    c = core()
    assert c.tick(1.0) is None and c.tick(100.0) is None


# ── e-stop ───────────────────────────────────────────────────────────────────────────────────────────
def test_no_estop_state_means_not_driving():
    c = DriveCore()
    c.on_cmd(1.0, (0.1, 0.0, 0.0))
    assert c.tick(1.05) is None and "e_stop" in c.status


def test_estop_publishes_one_zero_then_nothing_even_with_fresh_commands():
    c = core()
    c.on_cmd(10.0, (0.1, 0.0, 0.0))
    assert c.tick(10.05) == (0.1, 0.0, 0.0)
    c.on_estop(True)
    c.on_cmd(10.1, (0.1, 0.0, 0.0))
    assert c.tick(10.1) == ZERO                                               # once
    c.on_cmd(10.15, (0.1, 0.0, 0.0))
    assert c.tick(10.15) is None and c.tick(10.2) is None and "e-stop" in c.status
    c.on_estop(False)                                                         # cleared elsewhere: a stale command does not resume by itself
    assert c.tick(12.0) is None
    c.on_cmd(12.1, (0.05, 0.0, 0.0))
    assert c.tick(12.1) == (0.05, 0.0, 0.0)


def test_a_second_estop_gets_its_own_zero():
    c = core()
    c.on_estop(True)
    assert c.tick(1.0) == ZERO and c.tick(1.1) is None
    c.on_estop(False)
    c.tick(1.2)
    c.on_estop(True)
    assert c.tick(1.3) == ZERO


# ── yielding ─────────────────────────────────────────────────────────────────────────────────────────
def test_yields_to_another_driver_and_never_publishes_while_it_is_active():
    c = core()
    c.on_cmd(10.0, (0.1, 0.0, 0.0))
    assert c.tick(10.05) == (0.1, 0.0, 0.0)
    c.on_other(10.1, (0.12, 0.0, 0.0))                                         # a mission publishes on /cmd_vel_raw
    c.on_cmd(10.1, (0.1, 0.0, 0.0))
    assert c.tick(10.12) is None and "yielding" in c.status
    c.on_cmd(10.4, (0.1, 0.0, 0.0))
    c.on_other(10.45, (0.12, 0.0, 0.0))
    assert c.tick(10.5) is None
    c.on_cmd(11.0, (0.1, 0.0, 0.0))                                            # the other driver stopped > 0.5 s ago
    assert c.tick(11.0) == (0.1, 0.0, 0.0)


def test_yielding_does_not_emit_the_deadman_zeros():
    c = core()
    c.on_cmd(10.0, (0.1, 0.0, 0.0))
    c.tick(10.05)
    c.on_other(10.2, (0.2, 0.0, 0.0))
    assert c.tick(10.25) is None
    assert c.tick(10.6) is None and c.tick(10.9) is None                       # command stale, other driver quiet: no zeros either (we yielded)


def test_other_drivers_streaming_zeros_block_unless_configured_otherwise():
    c = core()
    c.on_cmd(10.0, (0.1, 0.0, 0.0))
    c.on_other(10.0, ZERO)
    assert c.tick(10.05) is None
    c2 = core(ignore_other_zero=True)
    c2.on_cmd(10.0, (0.1, 0.0, 0.0))
    c2.on_other(10.0, ZERO)
    assert c2.tick(10.05) == (0.1, 0.0, 0.0)
    c2.on_other(10.1, (0.1, 0.0, 0.3))                                         # but a real command from another driver still blocks it
    assert c2.tick(10.12) is None


def test_the_relays_own_messages_are_not_other_drivers():
    e = EchoFilter()
    e.sent(1.0, (0.1, 0.0, 0.0))
    e.sent(1.05, (0.1, 0.0, 0.0))
    assert e.is_own(1.06, (0.1, 0.0, 0.0)) and e.is_own(1.07, (0.1, 0.0, 0.0))
    assert not e.is_own(1.08, (0.1, 0.0, 0.0))                                 # a third identical message was not ours
    assert not e.is_own(1.1, (0.3, 0.0, 0.0))
    e.sent(2.0, (0.1, 0.0, 0.0))
    assert not e.is_own(3.0, (0.1, 0.0, 0.0))                                  # too old to be an echo


# ── profiles and layouts ───────────────────────────────────────────────────────────────────────────────
def test_drive_adds_exactly_one_client_topic_and_only_under_drive():
    base = bridge_params(interact=True)
    drv = bridge_params(drive=True)
    assert drv["capabilities"] == base["capabilities"]
    assert sorted(drv["client_topic_whitelist"]) == sorted(base["client_topic_whitelist"] + [DRIVE_TOPIC])
    assert DRIVE_TOPIC not in bridge_params()["client_topic_whitelist"] and DRIVE_TOPIC not in base["client_topic_whitelist"]
    assert bridge_params(drive=True, interact=False)["service_whitelist"] == base["service_whitelist"]


@pytest.mark.parametrize("params", [bridge_params(), bridge_params(interact=True), bridge_params(drive=True)])
def test_real_velocity_topics_are_never_reachable_from_a_client(params):
    for bad in FORBIDDEN_CLIENT_TOPICS + ("/cmd_vel_raw", "/cmd_vel_nav_unsmoothed", "/cmd_vel_smoothed"):
        assert not matches(params["client_topic_whitelist"], bad), bad
    assert matches(params["client_topic_whitelist"], "/foxglove/cmd_vel") == (DRIVE_TOPIC in params["client_topic_whitelist"])
    assert not matches(params["client_topic_whitelist"], "/foxglove/cmd_vel_raw") and not matches(params["client_topic_whitelist"], "/foxglove")


def _cfg(name):
    return json.loads((LAYOUTS / name).read_text())["configById"]


def test_the_drive_layout_has_a_teleop_panel_with_the_default_speeds_and_only_it_publishes_velocity():
    cfg = _cfg("ob15_drive.json")
    tele = [c for pid, c in cfg.items() if pid.startswith("Teleop!")]
    assert len(tele) == 1
    t = tele[0]
    assert t["topic"] == "/foxglove/cmd_vel" and 10 <= t["publishRate"] <= 20
    assert t["upButton"] == {"field": "linear-x", "value": 0.08} and t["downButton"] == {"field": "linear-x", "value": -0.08}
    assert abs(t["leftButton"]["value"]) == 0.2 and abs(t["rightButton"]["value"]) == 0.2 and t["leftButton"]["field"] == "angular-z"
    assert t["upButton"]["value"] <= 0.15 and abs(t["downButton"]["value"]) <= 0.08 and abs(t["leftButton"]["value"]) <= 0.40
    assert not any(pid.startswith("Teleop!") for pid in _cfg("ob15_dock.json"))      # the dock layout cannot drive
    for pid, c in cfg.items():
        if pid.startswith("Publish!"):
            assert c["topicName"] != "/foxglove/cmd_vel" and "cmd_vel" not in c["topicName"]


@pytest.mark.parametrize("name", ["ob15_dock.json", "ob15_drive.json"])
def test_both_layouts_only_use_allowed_topics_and_services(name):
    allowed_pub = CLIENT_TOPICS_INTERACT + [DRIVE_TOPIC]
    for pid, c in _cfg(name).items():
        if pid.startswith("3D!"):
            assert all(matches(VIEW_TOPICS, t) for t in c["topics"])
            assert matches(CLIENT_TOPICS_INTERACT, c["publish"]["poseTopic"])
        elif pid.startswith("Publish!"):
            assert matches(CLIENT_TOPICS_INTERACT, c["topicName"])
        elif pid.startswith("CallService!"):
            assert matches(SERVICES_INTERACT, c["serviceName"])
        elif pid.startswith("Teleop!"):
            assert matches(allowed_pub, c["topic"])


def test_both_layouts_place_every_panel_once():
    for name in ("ob15_dock.json", "ob15_drive.json"):
        d = json.loads((LAYOUTS / name).read_text())

        def leaves(n):
            return [n] if isinstance(n, str) else leaves(n["first"]) + leaves(n["second"])
        placed = leaves(d["layout"])
        assert sorted(placed) == sorted(d["configById"]) and len(set(placed)) == len(placed)


def test_launch_defaults_ignore_other_zero_to_true():
    src = (Path(__file__).resolve().parents[1] / "launch" / "foxglove.launch.py").read_text()
    assert 'DeclareLaunchArgument("ignore_other_zero", default_value="true"' in src
    assert '"ignore_other_zero": ignore_zero' in src
