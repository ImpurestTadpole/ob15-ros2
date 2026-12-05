"""Foxglove allowlists and layout: read-only by default, a short interact list, never velocity / clearing the e-stop (no ROS needed)."""
import json
import re
from pathlib import Path

import pytest

from ob15_foxglove.profiles import (BRIDGE_PORT, CAPABILITIES_INTERACT, CAPABILITIES_VIEW, CLIENT_TOPICS_INTERACT, FORBIDDEN_CLIENT_TOPICS,
                                    FORBIDDEN_SERVICES, SERVICES_INTERACT, VIEW_TOPICS, bridge_params, matches)

LAYOUT = Path(__file__).resolve().parents[1] / "layouts" / "ob15_dock.json"


def test_default_profile_is_read_only():
    p = bridge_params()
    assert p["capabilities"] == CAPABILITIES_VIEW
    assert "clientPublish" not in p["capabilities"] and "services" not in p["capabilities"] and "parameters" not in p["capabilities"]
    assert p["client_topic_whitelist"] == ["^$"] and p["service_whitelist"] == ["^$"] and p["param_whitelist"] == ["^$"]
    assert not matches(p["client_topic_whitelist"], "/initialpose") and not matches(p["service_whitelist"], "/ob15/relocalize")


def test_interact_profile_is_a_short_allowlist():
    p = bridge_params(interact=True)
    assert p["capabilities"] == CAPABILITIES_INTERACT and "parameters" not in p["capabilities"]
    assert sorted(p["client_topic_whitelist"]) == sorted(CLIENT_TOPICS_INTERACT) and len(p["client_topic_whitelist"]) <= 6
    assert len(p["service_whitelist"]) <= 9
    for t in ("/initialpose", "/ob15/nav_goal", "/ob15/mission/stop"):
        assert matches(p["client_topic_whitelist"], t)
    for s in ("/ob15/relocalize", "/safety_monitor/trigger_estop"):
        assert matches(p["service_whitelist"], s)


@pytest.mark.parametrize("interact", [False, True])
def test_no_velocity_arm_head_or_estop_clearing_is_reachable_from_a_client(interact):
    p = bridge_params(interact)
    for bad in FORBIDDEN_CLIENT_TOPICS:
        assert not matches(p["client_topic_whitelist"], bad), bad
        assert not matches(p["client_topic_whitelist"], bad + "/x"), bad
    for name in ("/cmd_vel", "/cmd_vel_raw", "/cmd_vel_mux", "/cmd_vel/teleop_joy", "/cmd_vel/teleop_foxglove", "/cmd_vel/dock", "/cmd_vel/policy", "/cmd_vel/nav",
                 "/cmd_vel_nav_unsmoothed", "/e_stop", "/arm_controller/joint_trajectory", "/gantry_controller/commands",
                 "/head_controller/joint_trajectory"):
        assert not matches(p["client_topic_whitelist"], name), name
    for name in ("/safety_monitor/set_estop", "/safety_monitor/reset_estop", "/controller_manager/switch_controller", "/foxglove_bridge/set_parameters",
                 "/ob15_mission/set_parameters"):
        assert not matches(p["service_whitelist"], name), name


def test_every_pattern_is_a_valid_anchored_regex():
    for pats in (VIEW_TOPICS, CLIENT_TOPICS_INTERACT, SERVICES_INTERACT):
        for pat in pats:
            re.compile(pat)
            assert pat.startswith("^") and pat.endswith("$"), pat


def test_the_view_list_has_what_the_panels_need_and_no_command_topics():
    for t in ("/tf", "/tf_static", "/map", "/scan", "/plan", "/odom", "/e_stop", "/ob15/mission/events", "/ob15/station/detected_pose",
              "/camera/camera/color/image_raw/compressed", "/robot_description", "/amcl_pose"):
        assert matches(VIEW_TOPICS, t), t
    for t in ("/cmd_vel", "/cmd_vel_raw", "/initialpose", "/camera/camera/depth/image_rect_raw", "/lerobot/action"):
        assert not matches(VIEW_TOPICS, t), t


def test_the_port_does_not_collide_with_the_inference_panel_or_the_web_ui():
    assert BRIDGE_PORT not in (8765, 8080) and bridge_params()["port"] == BRIDGE_PORT
    assert bridge_params(port=9000)["port"] == 9000


def test_the_send_buffer_is_bounded():
    assert 1_000_000 <= bridge_params()["send_buffer_limit"] <= 100_000_000


# ── the layout only uses what the profiles allow ───────────────────────────────────────────
def _panels():
    d = json.loads(LAYOUT.read_text())
    return d, d["configById"]


def test_layout_is_valid_json_with_every_panel_placed_once():
    d, cfg = _panels()

    def leaves(node):
        return [node] if isinstance(node, str) else leaves(node["first"]) + leaves(node["second"])
    placed = leaves(d["layout"])
    assert sorted(placed) == sorted(cfg) and len(placed) == len(set(placed))


def test_layout_subscribes_only_to_whitelisted_topics():
    _d, cfg = _panels()
    for pid, c in cfg.items():
        if pid.startswith("3D!"):
            for t in c["topics"]:
                assert matches(VIEW_TOPICS, t), t
            assert matches(VIEW_TOPICS, c["layers"]["urdf"]["topic"])
        elif pid.startswith("Image!"):
            assert matches(VIEW_TOPICS, c["cameraTopic"])
        elif pid.startswith("RawMessages!"):
            assert matches(VIEW_TOPICS, c["topicPath"])


def test_layout_publishes_and_calls_only_allowlisted_things():
    _d, cfg = _panels()
    for pid, c in cfg.items():
        if pid.startswith("Publish!"):
            assert matches(CLIENT_TOPICS_INTERACT, c["topicName"]), c["topicName"]
        elif pid.startswith("CallService!"):
            assert matches(SERVICES_INTERACT, c["serviceName"]), c["serviceName"]
        elif pid.startswith("3D!"):
            pub = c["publish"]
            assert pub["type"] == "pose" and pub["poseTopic"] == "/ob15/nav_goal" and matches(CLIENT_TOPICS_INTERACT, pub["poseTopic"])   # the default tool is click-to-navigate
