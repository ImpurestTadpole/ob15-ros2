"""Foxglove bridge for the OB15 (see docs/FOXGLOVE.md).

    ros2 launch ob15_foxglove foxglove.launch.py                   # read-only view
    ros2 launch ob15_foxglove foxglove.launch.py interact:=true    # + initial pose, Nav2 goal, stop mission, relocalize, assert e-stop
    ros2 launch ob15_foxglove foxglove.launch.py drive:=true       # interact + drive from Foxglove's Teleop panel (drive_relay, clamped, deadman)

Needs `sudo apt install ros-humble-foxglove-bridge`. No authentication: trusted LAN only."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from ob15_foxglove.profiles import BRIDGE_PORT, bridge_params


def _bridge(context):
    yes = ("1", "true", "yes", "on")
    drive = LaunchConfiguration("drive").perform(context).strip().lower() in yes
    tasks = LaunchConfiguration("tasks").perform(context).strip().lower() in yes
    interact = drive or tasks or LaunchConfiguration("interact").perform(context).strip().lower() in yes
    strafe = LaunchConfiguration("allow_strafe").perform(context).strip().lower() in yes
    ignore_zero = LaunchConfiguration("ignore_other_zero").perform(context).strip().lower() in yes
    port = int(LaunchConfiguration("port").perform(context))
    address = LaunchConfiguration("address").perform(context)
    mode = "DRIVE (+ interact)" if drive else "INTERACT: initial pose, Nav2 goal, stop mission, relocalize, assert e-stop" if interact else "read-only view"
    actions = [
        LogInfo(msg=f"foxglove_bridge on ws://{address}:{port} ({mode}); no authentication, trusted LAN only"),
        Node(package="foxglove_bridge", executable="foxglove_bridge", name="foxglove_bridge", output="screen",
             parameters=[bridge_params(interact, port, address, drive, tasks)]),
    ]
    if interact:                                    # GO TO ZONE needs nothing of ours; SAVE WAYPOINT and click-to-navigate need their nodes
        actions.append(Node(package="ob15_foxglove", executable="nav_relay", name="foxglove_nav_relay", output="screen"))
        actions.append(Node(package="ob15_foxglove", executable="waypoint_saver", name="foxglove_waypoint_saver", output="screen"))
        actions.append(Node(package="ob15_foxglove", executable="map_saver", name="foxglove_map_saver", output="screen"))   # SAVE MAP (SLAM mode only)
    # the simple operator interface (/ob15/do_task, /ob15/stop, /ob15/status, /ob15/zones): always started; its services are only reachable in interact+ profiles
    actions.append(Node(package="ob15_foxglove", executable="ob15_api", name="ob15_api", output="screen", parameters=[{"allow_policy": tasks}]))
    if tasks:
        actions.append(Node(package="ob15_foxglove", executable="task_launcher", name="foxglove_task_launcher", output="screen"))
    if drive:
        actions.append(Node(package="ob15_foxglove", executable="drive_relay", name="foxglove_drive_relay", output="screen",
                            parameters=[{"allow_strafe": strafe, "ignore_other_zero": ignore_zero}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("interact", default_value="false", description="allow the short interact allowlist (see profiles.py)"),
        DeclareLaunchArgument("drive", default_value="false", description="interact + the Teleop panel's /foxglove/cmd_vel through drive_relay"),
        DeclareLaunchArgument("ignore_other_zero", default_value="true",
                              description="drive: other publishers streaming exact zeros on /cmd_vel_raw (web panel bridge, velocity smoother at idle) do not block driving"),
        DeclareLaunchArgument("tasks", default_value="false", description="interact + start taught tasks (zone, dock, policy) from /ob15/task/start via task_launcher"),
        DeclareLaunchArgument("allow_strafe", default_value="false", description="drive: allow sideways speed (+-0.10 m/s)"),
        DeclareLaunchArgument("port", default_value=str(BRIDGE_PORT), description="websocket port (8765 is the inference panel)"),
        DeclareLaunchArgument("address", default_value="0.0.0.0", description="bind address"),
        OpaqueFunction(function=_bridge),
    ])
