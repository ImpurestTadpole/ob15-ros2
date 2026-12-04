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


# ── GO TO ZONE / SAVE WAYPOINT buttons ──────────────────────────────────────────────────────────────────
def test_zone_and_waypoint_topics_are_interact_only_and_exact():
    from ob15_foxglove.profiles import CLIENT_TOPICS_INTERACT as pub
    assert not matches(bridge_params()["client_topic_whitelist"], "/go_to_zone/goal")
    for prm in (bridge_params(interact=True), bridge_params(drive=True)):
        assert matches(prm["client_topic_whitelist"], "/go_to_zone/goal") and matches(prm["client_topic_whitelist"], "/ob15/waypoint/save")
        assert not matches(prm["client_topic_whitelist"], "/go_to_zone/goal2") and not matches(prm["client_topic_whitelist"], "/go_to_zone/cancel")
        assert matches(prm["service_whitelist"], "/go_to_zone/cancel") and not matches(prm["service_whitelist"], "/go_to_zone/reload")
        assert not matches(prm["service_whitelist"], "/ob15/waypoint/save")
    assert all(matches(VIEW_TOPICS, t) for t in ("/go_to_zone/status", "/go_to_zone/zones", "/ob15/waypoint/saved"))
    assert not matches(VIEW_TOPICS, "/ob15/waypoint/save")


def test_layouts_have_the_zone_and_waypoint_buttons_on_allowed_topics():
    for name in ("ob15_dock.json", "ob15_drive.json"):
        cfg = _cfg(name)
        assert cfg["Publish!goto"]["topicName"] == "/go_to_zone/goal" and cfg["Publish!goto"]["datatype"] == "std_msgs/msg/String"
        assert cfg["Publish!wp"]["topicName"] == "/ob15/waypoint/save" and cfg["Publish!wp"]["advancedView"] is True
        assert cfg["CallService!gocancel"]["serviceName"] == "/go_to_zone/cancel"
        for pid in ("Publish!goto", "Publish!wp"):
            assert "data" in json.loads(cfg[pid]["value"])
        for pid in ("RawMessages!zones", "RawMessages!gostatus", "RawMessages!wpsaved"):
            assert matches(VIEW_TOPICS, cfg[pid]["topicPath"])


def test_waypoint_request_parsing():
    from ob15_foxglove.waypoint_logic import parse_request
    assert parse_request("kitchen_spot", set()) == ("kitchen_spot", False, "")
    assert parse_request("  kitchen_spot ", {"a"})[2] == ""
    assert "already exists" in parse_request("a", {"a"})[2]
    assert parse_request("overwrite:a", {"a"}) == ("a", True, "")
    assert "no waypoint called" in parse_request("overwrite:b", {"a"})[2]
    for bad in ("", "  ", "../x", "a b", "a;b", "-x", "x" * 41, "overwrite:", "a/b", "é"):
        assert parse_request(bad, set())[2], bad


# ── click-to-navigate ───────────────────────────────────────────────────────────────────────────────────
from ob15_foxglove.nav_logic import MapInfo, check_goal, quaternion_yaw     # noqa: E402

Q0 = (0.0, 0.0, 0.0, 1.0)
GRID = MapInfo(-5.0, -3.0, 0.05, 200, 120, [0] * (200 * 120))


def test_goal_pose_is_gone_and_nav_goal_is_interact_only():
    for prm in (bridge_params(interact=True), bridge_params(drive=True)):
        wl = prm["client_topic_whitelist"]
        assert not matches(wl, "/goal_pose") and not matches(wl, "/ob15/nav_goal/status") and not matches(wl, "/ob15/nav_goal/cancel")
        assert matches(wl, "/ob15/nav_goal")
        assert matches(prm["service_whitelist"], "/ob15/nav_goal/cancel") and not matches(prm["service_whitelist"], "/navigate_to_pose")
    assert not matches(bridge_params()["client_topic_whitelist"], "/ob15/nav_goal")
    assert matches(VIEW_TOPICS, "/ob15/nav_goal/status") and not matches(VIEW_TOPICS, "/ob15/nav_goal")


def test_layouts_navigate_by_default_in_the_map_frame_and_have_cancel_nav():
    for name in ("ob15_dock.json", "ob15_drive.json"):
        cfg = _cfg(name)
        assert cfg["3D!ob15"]["followTf"] == "map"                 # the 3D panel publishes poses in its display frame: it must be map
        assert cfg["3D!ob15"]["publish"]["type"] == "pose" and cfg["3D!ob15"]["publish"]["poseTopic"] == "/ob15/nav_goal"
        assert cfg["CallService!navcancel"]["serviceName"] == "/ob15/nav_goal/cancel"
        assert cfg["RawMessages!navstatus"]["topicPath"] == "/ob15/nav_goal/status"


def test_a_good_goal_passes_with_its_yaw():
    ok, why, yaw = check_goal("map", 1.0, 0.5, (0.0, 0.0, 0.7071068, 0.7071068), GRID, False)
    assert ok and why == "" and abs(yaw - math.pi / 2) < 1e-6
    assert check_goal("/map", 1.0, 0.5, Q0, GRID, False)[0]


@pytest.mark.parametrize("frame", ["base_link", "odom", "", "map2"])
def test_goals_in_other_frames_are_refused(frame):
    ok, why, _ = check_goal(frame, 1.0, 0.5, Q0, GRID, False)
    assert not ok and "not 'map'" in why


def test_goals_outside_the_map_or_not_numbers_are_refused():
    for x, y in ((-5.1, 0.0), (5.0, 0.0), (0.0, -3.01), (0.0, 3.0), (100.0, 100.0)):
        assert "outside the loaded map" in check_goal("map", x, y, Q0, GRID, False)[1], (x, y)
    assert check_goal("map", -4.99, -2.99, Q0, GRID, False)[0] and check_goal("map", 4.94, 2.94, Q0, GRID, False)[0]
    assert not check_goal("map", math.nan, 0.0, Q0, GRID, False)[0] and not check_goal("map", 0.0, math.inf, Q0, GRID, False)[0]


def test_bad_quaternions_estop_and_missing_state_are_refused():
    assert "quaternion" in check_goal("map", 0.0, 0.0, (0.0, 0.0, 0.0, 0.0), GRID, False)[1]
    assert not check_goal("map", 0.0, 0.0, (math.nan, 0, 0, 1), GRID, False)[0]
    assert "e-stop is latched" in check_goal("map", 0.0, 0.0, Q0, GRID, True)[1]
    assert "e_stop state" in check_goal("map", 0.0, 0.0, Q0, GRID, None)[1]
    assert "no /map" in check_goal("map", 0.0, 0.0, Q0, None, False)[1]
    assert not check_goal("map", 0.0, 0.0, Q0, MapInfo(0, 0, 0.0, 10, 10), False)[0]
    assert not check_goal("map", 0.0, 0.0, Q0, MapInfo(0, 0, 0.05, 10, 10, origin_yaw=0.5), False)[0]
    assert abs(quaternion_yaw(0, 0, 2.0, 2.0) - math.pi / 2) < 1e-9          # not unit length: normalised


def test_goal_on_a_wall_is_refused_but_unknown_space_is_not():
    cells = [0] * (200 * 120)
    cx, cy = int((1.0 + 5.0) / 0.05), int((0.5 + 3.0) / 0.05)
    cells[cy * 200 + cx] = 100
    cells[cy * 200 + cx + 1] = -1
    m = MapInfo(-5.0, -3.0, 0.05, 200, 120, cells)
    assert "occupied" in check_goal("map", 1.0, 0.5, Q0, m, False)[1]
    assert check_goal("map", 1.0 + 0.07, 0.5, Q0, m, False)[0]


# ── task launcher ─────────────────────────────────────────────────────────────────────────────────────────
from ob15_foxglove.profiles import TASK_TOPIC     # noqa: E402
from ob15_foxglove.task_logic import parse_request   # noqa: E402


def test_task_start_topic_exists_only_under_tasks_and_nothing_else_is_added():
    base = bridge_params(interact=True)
    t = bridge_params(tasks=True)
    assert sorted(t["client_topic_whitelist"]) == sorted(base["client_topic_whitelist"] + [TASK_TOPIC])
    assert t["service_whitelist"] == base["service_whitelist"] and t["capabilities"] == base["capabilities"]
    for prm in (bridge_params(), base, bridge_params(drive=True)):
        assert not matches(prm["client_topic_whitelist"], "/ob15/task/start")
    assert not matches(t["client_topic_whitelist"], "/ob15/task/status") and not matches(t["client_topic_whitelist"], "/ob15/task/start2")
    assert matches(VIEW_TOPICS, "/ob15/task/status") and matches(VIEW_TOPICS, "/ob15/task/list") and not matches(VIEW_TOPICS, "/ob15/task/start")
    for bad in FORBIDDEN_CLIENT_TOPICS:
        assert not matches(t["client_topic_whitelist"], bad)


def test_tasks_layout_defaults_to_plan_only_and_only_it_has_task_panels():
    cfg = _cfg("ob15_tasks.json")
    plan, start = (json.loads(json.loads(cfg[k]["value"])["data"]) for k in ("Publish!taskplan", "Publish!taskstart"))
    assert plan["dry_run"] is True and start["dry_run"] is False and plan["zone"] == start["zone"]
    assert parse_request(json.dumps(plan))[1] == "" and parse_request(json.dumps(start))[1] == ""
    for k in ("Publish!taskplan", "Publish!taskstart"):
        assert cfg[k]["topicName"] == "/ob15/task/start" and cfg[k]["datatype"] == "std_msgs/msg/String" and matches([TASK_TOPIC], cfg[k]["topicName"])
    for name in ("ob15_dock.json", "ob15_drive.json"):
        assert not any("task" in pid.lower() for pid in _cfg(name))
    d = json.loads((LAYOUTS / "ob15_tasks.json").read_text())

    def leaves(n):
        return [n] if isinstance(n, str) else leaves(n["first"]) + leaves(n["second"])
    assert sorted(leaves(d["layout"])) == sorted(d["configById"])


def test_task_request_parsing():
    r, e = parse_request('{"zone": "workroom"}')
    assert e == "" and r["dry_run"] is True and r["relocalize"] is True and "duration_s" not in r        # forgetting dry_run only plans
    r, e = parse_request('{"zone": "office", "station": "desk", "policy": "tidy", "task": "tidy the desk", "duration": 40, "return_to": "start", "dry_run": false, "undock": false}')
    assert e == "" and r == {"zone": "office", "station": "desk", "policy": "tidy", "task": "tidy the desk", "duration_s": 40.0, "return_to": "start",
                             "relocalize": True, "align": True, "undock": False, "dry_run": False}
    for bad in ("", "nope", "[]", "{}", '{"zone": ""}', '{"zone": "a b"}', '{"zone": "../x"}', '{"zone": "z", "extra": 1}', '{"zone": "z", "dry_run": "false"}',
                '{"zone": "z", "dry_run": 0}', '{"zone": "z", "duration": 0}', '{"zone": "z", "duration": 99999}', '{"zone": "z", "duration": true}',
                '{"zone": "z", "duration": "40"}', '{"zone": "z", "duration": NaN}', '{"zone": "z", "task": "a\\u0000b"}', '{"zone": "z", "task": "' + "x" * 201 + '"}',
                '{"zone": "z", "extra_args": ["--x"]}', '{"zone": "z", "command": "rm"}'):
        assert parse_request(bad)[1], bad


# ── the simple operator interface (/ob15/do_task, /ob15/status, /ob15/stop) ───────────────────────────────
from ob15_foxglove.profiles import FORBIDDEN_SERVICES   # noqa: E402
from ob15_foxglove.api_logic import check_zone, merge_status, mission_phase, zone_lists   # noqa: E402


def test_api_topics_and_services_are_where_they_should_be():
    assert matches(VIEW_TOPICS, "/ob15/tasks") and not matches(VIEW_TOPICS, "/ob15/tasks/x") and not matches(bridge_params(tasks=True)["client_topic_whitelist"], "/ob15/tasks")
    assert matches(VIEW_TOPICS, "/ob15/status") and matches(VIEW_TOPICS, "/ob15/zones") and not matches(VIEW_TOPICS, "/ob15/status2")
    assert not matches(bridge_params()["service_whitelist"], "/ob15/do_task") and not matches(bridge_params()["service_whitelist"], "/ob15/stop")
    for prm in (bridge_params(interact=True), bridge_params(drive=True), bridge_params(tasks=True)):
        for svc in ("/ob15/do_task", "/ob15/stop"):
            assert matches(prm["service_whitelist"], svc)
        assert not matches(prm["service_whitelist"], "/ob15/do_task2") and not matches(prm["client_topic_whitelist"], "/ob15/status")
    for bad in FORBIDDEN_SERVICES:
        assert not any(matches(bridge_params(tasks=True)["service_whitelist"], b) for b in (bad,))


def test_zone_names_are_validated():
    assert check_zone("workroom") == "" and check_zone("kitchen_counter") == ""
    for bad in ("", "a b", "../x", "x" * 61, "a;b", "-a"):
        assert check_zone(bad), bad


def test_status_idle_and_estop_flags():
    s = merge_status(None, None, None, None, None)
    assert s["mode"] == "idle" and s["estop_known"] is False and s["last_error"] == "" and math.isnan(s["remaining_m"])
    s = merge_status(True, None, None, None, None)
    assert s["estop"] is True and s["estop_known"] is True


def test_status_follows_the_running_task_then_go_to_zone_then_click_navigation():
    ev = {"status": "running", "subtask": "dock", "backend": "station"}
    s = merge_status(False, {"state": "navigating", "zone": "kitchen", "distance_remaining": 2.0},
                     {"state": "navigating", "remaining_m": 1.0}, {"state": "running", "zone": "workroom", "task": "pass the block"}, ev)
    assert (s["mode"], s["phase"], s["zone"], s["detail"]) == ("task", "dock", "workroom", "pass the block")
    s = merge_status(False, {"state": "navigating", "zone": "kitchen", "distance_remaining": 2.0, "message": "driving to kitchen"}, {"state": "navigating"}, None, None)
    assert (s["mode"], s["phase"], s["zone"]) == ("going_to_zone", "driving", "kitchen") and s["remaining_m"] == 2.0
    s = merge_status(False, None, {"state": "navigating", "remaining_m": 1.5}, None, None)
    assert s["mode"] == "navigating" and s["remaining_m"] == 1.5
    assert merge_status(False, None, None, None, None, stopping=True)["mode"] == "stopping"


def test_status_reports_the_failure_reason_and_keeps_the_last_error():
    s = merge_status(False, None, None, {"state": "refused", "reason": "e-stop is latched", "zone": "workroom"}, None)
    assert s["mode"] == "idle" and "e-stop is latched" in s["last_error"] and s["zone"] == "workroom"
    s = merge_status(False, {"state": "rejected", "zone": "x", "message": "unknown zone 'x'"}, None, None, None)
    assert "unknown zone" in s["last_error"]
    assert merge_status(False, None, None, None, None, last_error="old problem")["last_error"] == "old problem"
    ev = {"status": "failed", "subtask": "dock", "reason": "wheel_slip", "message": "wheel slip or blocked"}
    s = merge_status(False, None, None, {"state": "running", "zone": "w"}, ev)
    assert "wheel_slip" in s["last_error"] and mission_phase(ev) == ("dock", "dock: wheel_slip wheel slip or blocked")


def test_zone_lists_offer_measured_zones_and_runnable_tasks():
    zones = [{"name": "kitchen", "unmeasured": False}, {"name": "bath", "unmeasured": True}, {"name": "workroom"}]
    reg = {"zones": [{"name": "workroom", "stations": ["tbl"]}, {"name": "kitchen", "stations": ["raw"]}],
           "stations": {"tbl": {"taught": True, "predock": True, "policy": "blockpass"}, "raw": {"taught": False, "predock": True, "policy": "x"}}}
    assert zone_lists(zones, reg) == (["kitchen", "workroom"], ["workroom"])
    assert zone_lists(None, None) == ([], [])


# ── task-first: do_task by task name, the typed task list, the status shows the task ──────────────────────
from ob15_foxglove.api_logic import resolve_do_task, task_rows   # noqa: E402


def test_do_task_resolves_a_task_name_before_a_zone():
    names = ["blockpass", "tidy"]
    assert resolve_do_task("blockpass", "", False, names) == ("task", "blockpass", "")
    assert resolve_do_task("", "blockpass", False, names) == ("task", "blockpass", "")          # a plain name: a task wins over a zone
    assert resolve_do_task("", "workroom", False, names) == ("zone", "workroom", "")           # not a task: the zone path as before
    assert resolve_do_task("", "blockpass", True, names) == ("zone", "blockpass", "")          # skip_policy = navigation only: always a zone
    assert resolve_do_task("blockpass", "workroom", False, names)[2] and resolve_do_task("blockpass", "", True, names)[2]
    assert resolve_do_task("", "", False, names)[2] and "task or zone" in resolve_do_task("a b", "", False, names)[2]


def test_task_rows_for_the_typed_topic():
    reg = {"current_map": "wr@1", "task_errors": ["task 'x': name"], "tasks": [
        {"name": "blockpass", "station": "t", "zone": "workroom", "policy": "p", "task": "pass", "duration_s": 60, "runnable": True, "reason": ""},
        {"name": "other", "station": "s", "zone": "", "policy": "p", "duration_s": None, "runnable": False, "reason": "recorded on map a@1, but wr@1 is loaded"}]}
    rows, cur, problems = task_rows(reg)
    assert cur == "wr@1" and problems == ["task 'x': name"] and [r["name"] for r in rows] == ["blockpass", "other"]
    assert rows[0] == {"name": "blockpass", "station": "t", "zone": "workroom", "policy": "p", "task": "pass", "duration_s": 60.0, "runnable": True, "reason": ""}
    assert rows[1]["runnable"] is False and rows[1]["duration_s"] == 0.0 and "loaded" in rows[1]["reason"]
    assert task_rows(None) == ([], "", []) and task_rows({"error": "x"}) == ([], "", [])


def test_status_names_the_task_that_is_running_or_was_last_asked_for():
    s = merge_status(False, None, None, {"state": "running", "zone": "workroom", "task_name": "blockpass", "task": "pass the block"}, {"status": "running", "subtask": "dock"})
    assert s["mode"] == "task" and s["task"] == "blockpass" and s["zone"] == "workroom" and s["detail"] == "pass the block"
    s = merge_status(False, None, None, {"state": "succeeded", "zone": "workroom", "task_name": "blockpass"}, None)
    assert s["mode"] == "idle" and s["task"] == "blockpass"
    assert merge_status(False, {"state": "navigating", "zone": "kitchen"}, None, None, None)["task"] == ""


def test_task_request_by_name():
    r, e = parse_request('{"task_name": "blockpass", "dry_run": false}')
    assert e == "" and r["task_name"] == "blockpass" and r["dry_run"] is False and "zone" not in r
    assert parse_request('{"task_name": "blockpass"}')[0]["dry_run"] is True                  # plan only unless asked
    assert "not both" in parse_request('{"task_name": "a", "zone": "b"}')[1]
    assert "required" in parse_request('{"dry_run": true}')[1] and parse_request('{"task_name": "a b"}')[1]
