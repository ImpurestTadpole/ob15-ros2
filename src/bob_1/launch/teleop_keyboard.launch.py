"""
teleop_keyboard.launch.py  –  Holonomic keyboard teleoperation for Bob-1

Starts Bob-1's custom holonomic_teleop_key node which exposes all three
degrees of freedom (forward/back, strafe left/right, rotate) independently
from the keyboard — unlike standard teleop_twist_keyboard which only gives
vx + wz.

Key layout:
  w / s             forward / backward
  Shift+A / Shift+D strafe left / right
  a / q / d / e     rotate CCW / CW
  +/- ]  [    speed up/down (linear / angular)
  k  Space    STOP
  Ctrl-C      quit
Releasing drive keys stops motion after a short idle (see stop_after_idle_sec).

Usage:
  ros2 launch bob_1 teleop_keyboard.launch.py
  ros2 launch bob_1 teleop_keyboard.launch.py linear_speed:=0.3

Runs in this terminal (good for SSH). For a separate local window use xterm:
  xterm -e ros2 run bob_1 holonomic_teleop_key.py
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "linear_speed",
            default_value="0.2",
            description="Base linear speed in m/s (adjust for floor conditions)",
        ),
        DeclareLaunchArgument(
            "angular_speed",
            default_value="1.0",
            description="Base angular speed in rad/s",
        ),
        DeclareLaunchArgument(
            "cmd_topic",
            default_value="/cmd_vel",
            description="Twist topic to publish to",
        ),
        DeclareLaunchArgument(
            "stop_after_idle_sec",
            default_value="0.55",
            description="Publish zero cmd_vel after no movement key for this long (release-to-stop). "
                        "Must be > key-repeat initial delay (~500 ms on Linux).",
        ),
        DeclareLaunchArgument(
            "poll_sec",
            default_value="0.04",
            description="Keyboard poll period; lower = snappier stop, slightly more CPU",
        ),
        Node(
            package="bob_1",
            executable="holonomic_teleop_key.py",
            name="holonomic_teleop_key",
            output="screen",
            parameters=[{
                "linear_speed":        LaunchConfiguration("linear_speed"),
                "angular_speed":     LaunchConfiguration("angular_speed"),
                "cmd_topic":         LaunchConfiguration("cmd_topic"),
                "stop_after_idle_sec": LaunchConfiguration("stop_after_idle_sec"),
                "poll_sec":          LaunchConfiguration("poll_sec"),
            }],
        ),
    ])
