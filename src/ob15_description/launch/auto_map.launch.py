"""auto_map.launch.py — starts auto_map_wander.py for unattended forward/strafe
mapping. Run this in a SECOND terminal after nav_bringup.launch.py is already
up with map_mode:=slam -- this launch file does not start sensors/SLAM itself,
only the wander behavior, so it composes cleanly with whatever bringup you
already have running.

Usage:
  ros2 launch ob15_description auto_map.launch.py
  ros2 launch ob15_description auto_map.launch.py max_duration_s:=300.0
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    args = [
        DeclareLaunchArgument("forward_speed", default_value="0.12"),
        DeclareLaunchArgument("strafe_speed", default_value="0.10"),
        DeclareLaunchArgument("rotate_speed", default_value="0.4"),
        DeclareLaunchArgument("slow_dist_m", default_value="0.6"),
        DeclareLaunchArgument("stop_dist_m", default_value="0.35"),
        DeclareLaunchArgument(
            "max_duration_s",
            default_value="300.0",
            description="Auto-stop after this many seconds regardless of state (default 5 min).",
        ),
    ]

    node = Node(
        package="ob15_description",
        executable="auto_map_wander.py",
        name="auto_map_wander",
        output="screen",
        parameters=[
            {
                "forward_speed": ParameterValue(LaunchConfiguration("forward_speed"), value_type=float),
                "strafe_speed": ParameterValue(LaunchConfiguration("strafe_speed"), value_type=float),
                "rotate_speed": ParameterValue(LaunchConfiguration("rotate_speed"), value_type=float),
                "slow_dist_m": ParameterValue(LaunchConfiguration("slow_dist_m"), value_type=float),
                "stop_dist_m": ParameterValue(LaunchConfiguration("stop_dist_m"), value_type=float),
                "max_duration_s": ParameterValue(LaunchConfiguration("max_duration_s"), value_type=float),
            }
        ],
    )

    return LaunchDescription(args + [node])
