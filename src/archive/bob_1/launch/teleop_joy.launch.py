"""
teleop_joy.launch.py  –  Gamepad (joystick) teleoperation for Bob-1

Maps a PS4 / DualSense / Xbox controller to holonomic motion:

  Left  stick  Y  →  linear.x   (forward / backward)
  Left  stick  X  →  linear.y   (strafe  left / right)  ← holonomic!
  Right stick  X  →  angular.z  (rotate  CCW / CW)

  R1 / RB  =  dead-man switch (must be held to move)
  L1 / LB  =  turbo (hold together with dead-man for higher speeds)

Dependencies:
  sudo apt install ros-humble-joy ros-humble-teleop-twist-joy

Usage:
  ros2 launch bob_1 teleop_joy.launch.py
  ros2 launch bob_1 teleop_joy.launch.py joy_dev:=/dev/input/js1
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    joy_config = os.path.join(
        get_package_share_directory("bob_1"),
        "config", "joy_config.yaml",
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "joy_dev",
            default_value="/dev/input/js0",
            description="Joystick device node (ls /dev/input/js* to find yours)",
        ),
        DeclareLaunchArgument(
            "joy_config",
            default_value=joy_config,
            description="Path to joy_config.yaml",
        ),

        # ── joy driver ────────────────────────────────────────────────────
        Node(
            package="joy",
            executable="joy_node",
            name="joy_node",
            output="screen",
            parameters=[{
                "device_name": LaunchConfiguration("joy_dev"),
                "deadzone": 0.05,
                "autorepeat_rate": 20.0,
            }],
        ),

        # ── teleop_twist_joy (joy → Twist) ────────────────────────────────
        Node(
            package="teleop_twist_joy",
            executable="teleop_node",
            name="teleop_twist_joy_node",
            output="screen",
            parameters=[LaunchConfiguration("joy_config")],
            remappings=[("cmd_vel", "/cmd_vel")],
        ),
    ])
