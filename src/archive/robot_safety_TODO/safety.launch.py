"""
safety.launch.py — Brings up cmd_vel_limiter and (optionally) safety_monitor.

Usage (during bob_1 development):
  ros2 launch robot_safety safety.launch.py

Usage (integrated with bob_1 bringup):
  # Add this to bob_1's bringup.launch.py as an included launch
  # OR launch it in its own terminal alongside bringup

Topic flow with safety enabled:
  Nav2 → /cmd_vel_nav ──┐
                        ├─→ [cmd_vel_limiter] → /cmd_vel → kiwi_drive_node
  Bridge → /cmd_vel_raw ─┘

  (Adjust bob_1's existing wiring to publish to /cmd_vel_raw instead of /cmd_vel,
   OR remap Nav2's /cmd_vel topic to /cmd_vel_raw.)

The simplest migration: change Nav2's output remap to /cmd_vel_raw, then
this limiter takes over as the single publisher on /cmd_vel.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_estop', default_value='true',
            description='Subscribe to /e_stop and gate output on it',
        ),
        DeclareLaunchArgument(
            'use_safety_monitor', default_value='false',
            description='Start safety_monitor node (IMU impact detection)',
        ),
        DeclareLaunchArgument(
            'max_linear_vel', default_value='0.3',
            description='m/s — base linear velocity limit',
        ),
        DeclareLaunchArgument(
            'max_angular_vel', default_value='1.0',
            description='rad/s — base angular velocity limit',
        ),
        Node(
            package='robot_safety',
            executable='cmd_vel_limiter',
            name='cmd_vel_limiter',
            output='screen',
            parameters=[{
                'max_linear_vel': LaunchConfiguration('max_linear_vel'),
                'max_angular_vel': LaunchConfiguration('max_angular_vel'),
                'use_estop': LaunchConfiguration('use_estop'),
            }],
        ),
        Node(
            package='robot_safety',
            executable='safety_monitor',
            name='safety_monitor',
            output='screen',
            condition=None,  # TODO: wire to use_safety_monitor when needed
        ),
    ])
