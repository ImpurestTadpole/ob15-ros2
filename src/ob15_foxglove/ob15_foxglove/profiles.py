"""What a Foxglove client may see and do on the OB15 (pure Python, no ROS: the launch file and the tests both use it).

Two profiles:
  view      (default) read-only: a fixed list of topics, no publishing, no services, no parameters.
  drive     interact + ONE more client topic, /foxglove/cmd_vel, that the drive_relay node clamps and forwards to /cmd_vel/teleop_foxglove (twist_mux).
  tasks     interact + ONE more client topic, /ob15/task/start: start a taught task (go to a zone, dock, run the policy) via task_launcher.
  interact  adds a SHORT allowlist of things a person at a laptop may trigger: set the initial pose, click-to-navigate (checked, then Nav2),
            stop the mission, relocalize, assert the software e-stop, go to a named zone (and cancel it), save the current pose as a waypoint. Never velocity commands, never clearing the e-stop,
            never changing parameters or the arms. (Driving is the separate `drive` profile.)

foxglove_bridge matches these as full-string regular expressions. The bridge has NO authentication: run it on a trusted LAN only.
"""

from __future__ import annotations

import re

BRIDGE_PORT = 8766          # 8765 is the XLeRobot inference panel on the Jetson
WEB_UI_PORT = 8080

# ── what a client can SEE (view and interact) ─────────────────────────────────────────────
VIEW_TOPICS = [
    r"^/tf$", r"^/tf_static$", r"^/robot_description$", r"^/joint_states$", r"^/odom$", r"^/amcl_pose$",
    r"^/map$", r"^/map_updates$", r"^/scan$", r"^/plan$", r"^/local_plan$",
    r"^/(local|global)_costmap/costmap$",
    r"^/e_stop$", r"^/self_collision$", r"^/diagnostics$",
    r"^/ob15/mission/events$", r"^/ob15/station/detected_pose$",
    r"^/ob15/status$", r"^/ob15/zones$", r"^/ob15/tasks$", r"^/ob15/positions$",                                                   # the simple operator interface: one status, the zone names (typed, ob15_interfaces)
    r"^/ob15/task/status$", r"^/ob15/task/list$",                                         # task launcher state and the tasks that can run (read-only)
    r"^/ob15/nav_goal/status$",                                                           # click-to-navigate state (refused / navigating / succeeded ...)
    r"^/go_to_zone/status$", r"^/go_to_zone/zones$", r"^/ob15/waypoint/saved$",          # GO TO ZONE state, the zone names, the last waypoint save result
    r"^/camera/camera/color/image_raw(/compressed)?$",
    r"^/camera/camera/depth/color/points_self_filtered$",      # heavy (the dock's cloud): subscribe only when needed
]

# ── what a client can DO in the interact profile ─────────────────────────────────────────
CLIENT_TOPICS_INTERACT = [
    r"^/initialpose$",          # 3D panel "Set pose estimate" -> AMCL
    r"^/ob15/nav_goal$",        # 3D panel "Publish pose" (PoseStamped, map frame) -> nav_relay checks it (frame, inside the map, not on a wall, not e-stopped) -> Nav2.
                                # /goal_pose itself is NOT reachable: Nav2 would take any pose from it unchecked.
    r"^/ob15/mission/stop$",    # Empty: stops the running mission
    r"^/go_to_zone/goal$",      # String (a zone name from /go_to_zone/zones): go_to_zone_node sends it to Nav2 (refused on another map / unmeasured zones)
    r"^/ob15/waypoint/save$",   # String (a name): waypoint_saver stores the robot's current map pose (never overwrites without "overwrite:name")
]
SERVICES_INTERACT = [
    r"^/ob15/relocalize$",                  # Trigger: scan match on the saved map (publishes /initialpose only when unambiguous)
    r"^/safety_monitor/trigger_estop$",     # Trigger: ASSERT the software e-stop (clearing it stays on the web panel / hardware)
    r"^/go_to_zone/cancel$",                # Trigger: cancel the GO TO ZONE goal
    r"^/ob15/nav_goal/cancel$",             # Trigger: cancel the click-to-navigate goal
    r"^/ob15/do_task$",                     # ob15_interfaces/DoTask: go to a zone (skip_policy) or run its task; a policy only with tasks:=true (checked in ob15_api)
    r"^/ob15/save_position$",               # ob15_interfaces/SavePosition: save the robot's map pose as a named position (waypoints.yaml)
    r"^/ob15/save_map$",                    # ob15_interfaces/SaveMap: save the map being built (SLAM mode only; refuses to overwrite unless asked)
    r"^/ob15/stop$",                        # Trigger: cancel Nav2, the dock and the policy and zero the base
]

# patterns that must never be reachable from a client; the tests enforce it
FORBIDDEN_CLIENT_TOPICS = ("/cmd_vel", "/cmd_vel_raw", "/cmd_vel_mux", "/cmd_vel_safe", "/cmd_vel/teleop_joy", "/cmd_vel/teleop_foxglove", "/cmd_vel/dock", "/cmd_vel/policy", "/cmd_vel/nav", "/cmd_vel_nav", "/e_stop", "/joint_trajectory", "/gantry", "/arm", "/head")
FORBIDDEN_SERVICES = ("set_estop", "reset_estop", "set_parameters", "/lerobot", "/controller_manager")

TASK_TOPIC = r"^/ob15/task/start$"     # tasks profile only: a JSON task request (zone, policy ...) that task_launcher plans (dry_run by default) and may run
DRIVE_TOPIC = r"^/foxglove/cmd_vel$"   # the ONLY velocity topic a client may publish (drive profile); ob15_foxglove's drive_relay forwards a clamped copy

CAPABILITIES_VIEW = ["connectionGraph", "assets"]
CAPABILITIES_INTERACT = ["connectionGraph", "assets", "clientPublish", "services"]


def bridge_params(interact: bool = False, port: int = BRIDGE_PORT, address: str = "0.0.0.0", drive: bool = False, tasks: bool = False) -> dict:
    """The foxglove_bridge node parameters for a profile. drive implies interact and adds only DRIVE_TOPIC to what a client may publish."""
    interact = interact or drive or tasks
    p: dict = {
        "port": int(port),
        "address": address,
        "topic_whitelist": list(VIEW_TOPICS),
        "param_whitelist": ["^$"],                  # parameters are not exposed (the 'parameters' capability is off anyway)
        "capabilities": list(CAPABILITIES_INTERACT if interact else CAPABILITIES_VIEW),
        "client_topic_whitelist": (list(CLIENT_TOPICS_INTERACT) + ([DRIVE_TOPIC] if drive else []) + ([TASK_TOPIC] if tasks else [])) if interact else ["^$"],
        "service_whitelist": list(SERVICES_INTERACT) if interact else ["^$"],
        "send_buffer_limit": 20_000_000,            # bytes per client: a slow laptop drops frames instead of growing the Jetson's memory
        "use_compression": False,
        "min_qos_depth": 1,
        "max_qos_depth": 10,
    }
    return p


def matches(patterns: list[str], name: str) -> bool:
    return any(re.fullmatch(p, name) for p in patterns)
