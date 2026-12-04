"""Foxglove bridge for the OB15 (see docs/FOXGLOVE.md).

    ros2 launch ob15_foxglove foxglove.launch.py                   # read-only view
    ros2 launch ob15_foxglove foxglove.launch.py interact:=true    # + initial pose, Nav2 goal, stop mission, relocalize, assert e-stop

Needs `sudo apt install ros-humble-foxglove-bridge`. No authentication: trusted LAN only."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from ob15_foxglove.profiles import BRIDGE_PORT, bridge_params


def _bridge(context):
    interact = LaunchConfiguration("interact").perform(context).strip().lower() in ("1", "true", "yes", "on")
    port = int(LaunchConfiguration("port").perform(context))
    address = LaunchConfiguration("address").perform(context)
    return [
        LogInfo(msg=f"foxglove_bridge on ws://{address}:{port} ({'INTERACT: initial pose, Nav2 goal, stop mission, relocalize, assert e-stop' if interact else 'read-only view'}); no authentication, trusted LAN only"),
        Node(package="foxglove_bridge", executable="foxglove_bridge", name="foxglove_bridge", output="screen",
             parameters=[bridge_params(interact, port, address)]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("interact", default_value="false", description="allow the short interact allowlist (see profiles.py)"),
        DeclareLaunchArgument("port", default_value=str(BRIDGE_PORT), description="websocket port (8765 is the inference panel)"),
        DeclareLaunchArgument("address", default_value="0.0.0.0", description="bind address"),
        OpaqueFunction(function=_bridge),
    ])
