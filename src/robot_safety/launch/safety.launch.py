"""
safety.launch.py — Brings up cmd_vel_limiter and (optionally) safety_monitor.

Usage (standalone during bob_1 development):
  ros2 launch robot_safety safety.launch.py

Usage (integrated — add to bob_1's bringup.launch.py):
  from launch.actions import IncludeLaunchDescription
  from launch.launch_description_sources import PythonLaunchDescriptionSource
  from ament_index_python.packages import get_package_share_directory
  import os
  safety_launch = IncludeLaunchDescription(
      PythonLaunchDescriptionSource(
          os.path.join(get_package_share_directory('robot_safety'), 'launch', 'safety.launch.py')
      )
  )

Topic flow with safety enabled:
  Nav2 → /cmd_vel_raw ──► [cmd_vel_limiter] ──► /cmd_vel ──► kiwi_drive_node

Migration: change Nav2's cmd_vel output remap to /cmd_vel_raw so the limiter
becomes the single authoritative publisher on /cmd_vel.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_estop', default_value='true',
            description='Subscribe to /e_stop and gate output on it',
        ),
        DeclareLaunchArgument(
            'use_safety_monitor', default_value='true',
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
            condition=IfCondition(LaunchConfiguration('use_safety_monitor')),
        ),
    ])
