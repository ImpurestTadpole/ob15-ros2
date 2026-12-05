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
    c.on_other(10.1, (0.12, 0.0, 0.0))                                         # a mission / Nav2 publishes on /cmd_vel/dock or /cmd_vel/nav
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
    for bad in FORBIDDEN_CLIENT_TOPICS + ("/cmd_vel_raw", "/cmd_vel_mux", "/cmd_vel/teleop_joy", "/cmd_vel/nav", "/cmd_vel_nav_unsmoothed", "/cmd_vel_smoothed"):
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
    assert t["leftButton"]["value"] == 0.4 and t["rightButton"]["value"] == -0.4 and t["leftButton"]["field"] == "angular-z"      # = the relay clamp, never above it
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
from ob15_foxglove.api_logic import check_zone, merge_status, mission_phase, source_line, zone_lists   # noqa: E402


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


# ── ONE Navigate & Tasks page: saved positions, SAVE MAP, z always up, faster turning ─────────────────────────────
import copy   # noqa: E402

from ob15_foxglove.position_logic import check_go_to_position, check_save_map, check_save_position, position_rows   # noqa: E402


def _leaves(n):
    return [n] if isinstance(n, str) else _leaves(n["first"]) + _leaves(n["second"])


class W:                                       # a waypoint as ob15_mission.waypoints.NavPose
    def __init__(self, x, y, yaw, map_id): self.x, self.y, self.yaw, self.map_id = x, y, yaw, map_id


def _check(entry, current):                    # the real rule is ob15_mission.mapid.check; this mirrors its verdicts
    if not entry:
        return "untagged", "no map id recorded"
    if not current:
        return "unknown", "cannot tell which map is loaded"
    return ("ok", "") if entry == current else ("mismatch", f"recorded on map {entry}, but {current} is loaded")


WPS = {"a": W(1.0, 2.0, math.pi / 2, "m@1"), "old": W(0.0, 0.0, 0.0, "n@2"), "raw": W(0.0, 0.0, 0.0, "")}


def test_positions_list_says_which_can_be_used_on_the_loaded_map():
    rows = {r["name"]: r for r in position_rows(WPS, "m@1", _check)}
    assert rows["a"]["usable"] and rows["a"]["yaw_deg"] == 90.0 and rows["a"]["reason"] == ""
    assert not rows["old"]["usable"] and "n@2" in rows["old"]["reason"] and not rows["raw"]["usable"]
    assert not any(r["usable"] for r in position_rows(WPS, None, _check))
    assert [r["name"] for r in position_rows(WPS, "m@1", _check)] == ["a", "old", "raw"]


@pytest.mark.parametrize("kw,text", [
    (dict(name="nope"), "no saved position called 'nope'"),
    (dict(name="a b"), "must be a name"),
    (dict(name="old"), "cannot be used on this map"),
    (dict(name="raw"), "cannot be used on this map"),
    (dict(name="a", cur=None), "cannot tell which map"),
    (dict(name="a", estop=True), "e-stop is latched"),
    (dict(name="a", estop=None), "no /e_stop state"),
    (dict(name="a", mission=True), "mission is running"),
])
def test_go_to_position_refusals_say_why(kw, text):
    kw = {"cur": "m@1", "estop": False, "mission": False, **kw}
    w, why = check_go_to_position(kw["name"], WPS, kw["cur"], kw["estop"], kw["mission"], _check)
    assert w is None and text in why


def test_go_to_position_ok_and_a_dry_run_ignores_the_estop_and_mission():
    assert check_go_to_position("a", WPS, "m@1", False, False, _check) == (WPS["a"], "")
    assert check_go_to_position("a", WPS, "m@1", True, True, _check, dry_run=True) == (WPS["a"], "")
    assert check_go_to_position("old", WPS, "m@1", False, False, _check, dry_run=True)[0] is None          # the map rule applies to a dry run too


def test_save_position_and_save_map_rules():
    assert check_save_position("spot", False, set(), True) == ""
    assert "already exists" in check_save_position("spot", False, {"spot"}, True) and check_save_position("spot", True, {"spot"}, True) == ""
    assert "no position called" in check_save_position("spot", True, set(), True) and "pose" in check_save_position("spot", False, set(), False)
    for bad in ("", "a b", "../x", "x" * 41, "-a", "a.b"):
        assert check_save_position(bad, False, set(), True), bad
        assert check_save_map(bad, False, False, True, False), bad
    assert check_save_map("m1", False, False, True, False) == ""
    assert "already exists" in check_save_map("m1", False, True, True, False) and check_save_map("m1", True, True, True, False) == ""
    assert "no SLAM session running" in check_save_map("m1", False, False, False, True) and "localize mode" in check_save_map("m1", False, False, False, True)
    assert "no SLAM session running" in check_save_map("m1", False, False, False, False) and "slam_toolbox is not up" in check_save_map("m1", False, False, False, False)


def test_do_task_waypoint_requests():
    assert resolve_do_task("", "", False, [], "a") == ("waypoint", "a", "")
    assert resolve_do_task("t", "", False, ["t"], "a")[2] and resolve_do_task("", "z", False, [], "a")[2] and resolve_do_task("", "", True, [], "a")[2]
    assert "position must be" in resolve_do_task("", "", False, [], "a b")[2]
    assert resolve_do_task("", "", False, ["t"], "")[2]


def test_status_names_the_saved_position_being_driven_to():
    nav = {"state": "navigating", "x": 1.0, "y": 2.0, "remaining_m": 1.2}
    s = merge_status(False, None, nav, None, None, waypoint=("a", 1.0, 2.0))
    assert s["mode"] == "navigating" and s["detail"] == "saved position a" and s["remaining_m"] == 1.2
    assert merge_status(False, None, {**nav, "x": 3.0}, None, None, waypoint=("a", 1.0, 2.0))["detail"] == "click-to-navigate goal"        # a new click replaced it
    assert merge_status(False, None, nav, None, None)["detail"] == "click-to-navigate goal"


def test_new_services_and_topics_are_in_the_right_profiles():
    assert matches(VIEW_TOPICS, "/ob15/positions") and not matches(VIEW_TOPICS, "/ob15/positions2")
    assert not matches(bridge_params()["service_whitelist"], "/ob15/save_map") and not matches(bridge_params()["service_whitelist"], "/ob15/save_position")
    for prm in (bridge_params(interact=True), bridge_params(drive=True), bridge_params(tasks=True)):
        for svc in ("/ob15/save_map", "/ob15/save_position"):
            assert matches(prm["service_whitelist"], svc) and not matches(prm["service_whitelist"], svc + "x")
        assert not matches(prm["client_topic_whitelist"], "/ob15/positions")
        for bad in FORBIDDEN_SERVICES + ("/slam_toolbox/save_map", "/slam_toolbox/serialize_map", "/map_server/load_map"):
            assert not matches(prm["service_whitelist"], bad), bad


def test_navigate_and_tasks_is_one_page_with_the_buttons():
    d = json.loads((LAYOUTS / "ob15_all.json").read_text())
    cfg = d["configById"]
    tabs = cfg["Tab!main"]["tabs"]
    assert [t["title"] for t in tabs] == ["Drive", "Navigate & Tasks"]
    nav = _leaves(tabs[1]["layout"])
    assert "3D!ob15" in nav and len(nav) == len(set(nav))
    calls = {pid: c for pid, c in cfg.items() if pid.startswith("CallService!")}
    by_service = {}
    for pid in nav:
        if pid.startswith("CallService!"):
            by_service.setdefault(calls[pid]["serviceName"], []).append(json.loads(calls[pid]["requestPayload"]))
    assert {"/ob15/save_position", "/ob15/save_map", "/ob15/stop"} <= set(by_service) and len(by_service["/ob15/do_task"]) == 3
    assert {"waypoint", "task"} <= {k for p in by_service["/ob15/do_task"] for k in p}
    assert any(p.get("dry_run") is True and "task" in p for p in by_service["/ob15/do_task"])                       # a plan-only button
    assert by_service["/ob15/save_position"][0]["overwrite"] is False and by_service["/ob15/save_map"][0]["overwrite"] is False   # never overwrites by default
    for pid in nav:                                                      # no raw JSON-in-JSON publish panels on the page, and the status panels read the typed topics
        assert not pid.startswith("Publish!")
    topics = {cfg[p]["topicPath"] for p in nav if p.startswith("RawMessages!")}
    assert topics == {"/ob15/status", "/ob15/positions", "/ob15/tasks"}
    for old in ("Publish!goto", "Publish!wp", "Publish!taskplan", "Publish!taskstart", "RawMessages!tasklist"):
        assert old not in cfg


def test_ob15_all_places_every_panel_once_and_only_uses_allowed_names():
    d = json.loads((LAYOUTS / "ob15_all.json").read_text())
    cfg = d["configById"]
    placed = [p for t in cfg["Tab!main"]["tabs"] for p in _leaves(t["layout"])] + [p for p in _leaves(d["layout"]) if p != "Tab!main"]
    assert sorted(placed) == sorted(p for p in cfg if p != "Tab!main") and len(set(placed)) == len(placed)
    prm = bridge_params(drive=True, tasks=True)
    for pid, c in cfg.items():
        if pid.startswith("CallService!"):
            assert matches(prm["service_whitelist"], c["serviceName"]), pid
            json.loads(c["requestPayload"])
        elif pid.startswith("Publish!"):
            assert matches(prm["client_topic_whitelist"], c["topicName"]), pid
        elif pid.startswith("RawMessages!"):
            assert matches(VIEW_TOPICS, c["topicPath"]), pid
        elif pid.startswith("3D!"):
            assert all(matches(VIEW_TOPICS, t) for t in c["topics"]) and matches(prm["client_topic_whitelist"], c["publish"]["poseTopic"])
    assert not any(c.get("serviceName", "").endswith(("reset_estop", "set_estop")) for c in cfg.values())


ALL_LAYOUTS = ["ob15_all.json", "ob15_dock.json", "ob15_drive.json", "ob15_tasks.json"]


@pytest.mark.parametrize("name", ALL_LAYOUTS)
def test_z_is_always_up_no_3d_panel_follows_the_robots_attitude(name):
    n3d = 0
    for pid, c in _cfg(name).items():
        if not pid.startswith("3D!"):
            continue
        n3d += 1
        assert c.get("followMode") in ("follow-position", "follow-none"), (pid, c.get("followMode"))      # never follow-pose / follow-heading
        assert c["cameraState"]["targetOrientation"] == [0, 0, 0, 1]
        phi = c["cameraState"]["phi"]
        assert (30 <= phi <= 60 and c["cameraState"]["perspective"]) or (phi == 0 and not c["cameraState"]["perspective"])   # tilted-down or top-down, z up
        if c["followTf"] != "map":                                            # a view that follows the robot tracks its position only
            assert c["followMode"] == "follow-position" and c["followTf"] == "base_link"
    assert n3d


@pytest.mark.parametrize("name", ALL_LAYOUTS)
def test_the_click_to_navigate_view_displays_in_the_map_frame(name):
    cfg = _cfg(name)
    assert cfg["3D!ob15"]["followTf"] == "map" and cfg["3D!ob15"]["publish"]["poseTopic"] == "/ob15/nav_goal" and cfg["3D!ob15"]["followMode"] == "follow-none"
    if name == "ob15_all.json":
        assert cfg["3D!drive"]["followTf"] == "base_link" and cfg["3D!drive"]["followMode"] == "follow-position"
        assert cfg["3D!ob15"]["cameraState"]["phi"] == 0 and cfg["3D!ob15"]["cameraState"]["perspective"] is False       # top-down for clicking goals


def test_turning_is_faster_but_never_above_the_relay_clamp():
    from ob15_foxglove.drive_logic import DriveLimits
    clamp = DriveLimits().wz_max
    for name in ("ob15_drive.json", "ob15_all.json"):
        t = _cfg(name)["Teleop!drive"]
        assert t["leftButton"]["value"] == 0.4 == -t["rightButton"]["value"] <= clamp + 1e-9, name


def test_status_detail_names_the_velocity_source_only_when_it_matters():
    idle = {"source": "nav", "passes": True, "moving": False}
    assert merge_status(False, None, None, None, None, cmd_source=idle)["detail"] == ""
    assert merge_status(False, None, None, None, None, cmd_source={"source": "teleop_joy", "passes": True, "moving": True})["detail"] == "driving: teleop_joy"
    assert merge_status(True, None, None, None, None, cmd_source={"source": "e_stop", "passes": False, "moving": False})["detail"] == "e-stop locks the base"
    assert source_line({"source": "unknown", "passes": False}).startswith("base arbiter has no e-stop state")
    s = merge_status(False, {"state": "navigating", "zone": "kitchen", "message": "driving to kitchen"}, None, None, None,
                     cmd_source={"source": "nav", "passes": True, "moving": True})
    assert s["detail"] == "driving to kitchen | driving: nav"
    for junk in (None, "x", {}, {"source": "nav"}):
        assert source_line(junk) == ""
