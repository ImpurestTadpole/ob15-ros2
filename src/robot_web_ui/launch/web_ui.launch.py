"""
web_ui.launch.py — start the LAN control panel.

Usage:
  ros2 launch robot_web_ui web_ui.launch.py
  ros2 launch robot_web_ui web_ui.launch.py port:=9000 scripts_dir:=/home/owen/ros2_ws/scripts

Then from any device on the same network:
  http://<robot-hostname-or-ip>:8080

Uses ExecuteProcess rather than launch_ros.actions.Node: web_ui isn't an
rclpy node (it's a plain stdlib http.server), but Node always appends
`--ros-args -r __node:=...` to the command line -- which web_ui's argparse
parser doesn't know about. ExecuteProcess runs the exact argv given,
nothing appended.

ExecuteProcess resolves its cmd[0] via $PATH, same as any subprocess --
but ROS2 ament_python packages install their console_scripts under
install/<pkg>/lib/<pkg>/, which setup.bash does NOT add to $PATH (that's
how `ros2 run` finds them instead: via the ament index, not PATH search).
So a bare "web_ui" here would raise FileNotFoundError. Resolve the full
path with get_package_prefix instead.
"""

import os
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    web_ui_bin = os.path.join(
        get_package_prefix("robot_web_ui"), "lib", "robot_web_ui", "web_ui"
    )

    return LaunchDescription([
        DeclareLaunchArgument("port", default_value="8080"),
        DeclareLaunchArgument(
            "scripts_dir",
            # the mode scripts ship with this package (scripts/*.sh -> share/robot_web_ui/scripts)
            default_value=os.path.join(get_package_share_directory("robot_web_ui"), "scripts"),
        ),
        DeclareLaunchArgument(
            "maps_dir",
            default_value=str(Path.home() / "maps"),   # slam_toolbox saves here (e.g. workroom_v1.yaml)
        ),
        ExecuteProcess(
            cmd=[
                web_ui_bin,
                "--port", LaunchConfiguration("port"),
                "--scripts-dir", LaunchConfiguration("scripts_dir"),
                "--maps-dir", LaunchConfiguration("maps_dir"),
            ],
            name="robot_web_ui",
            output="screen",
        ),
    ])
