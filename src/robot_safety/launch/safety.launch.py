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
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from robot_safety.limiter_logic import launch_conflict


def _check_args(context, *args, **kwargs):
    """Refuse a launch that would leave the limiter waiting for an /e_stop nobody publishes (the robot would silently never move)."""
    yes = ('1', 'true', 'yes', 'on')
    err = launch_conflict(
        LaunchConfiguration('use_estop').perform(context).strip().lower() in yes,
        LaunchConfiguration('use_safety_monitor').perform(context).strip().lower() in yes,
        LaunchConfiguration('external_monitor').perform(context).strip().lower() in yes,
    )
    if err:
        raise RuntimeError(f'robot_safety: {err}')     # aborts the whole launch: nothing starts, the message is the error
    return []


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
            'external_monitor', default_value='false',
            description='true = safety_monitor runs outside this launch (so use_safety_monitor:=false with use_estop:=true is intended)',
        ),
        DeclareLaunchArgument(
            'max_linear_vel', default_value='0.3',
            description='m/s — base linear velocity limit',
        ),
        DeclareLaunchArgument(
            'max_angular_vel', default_value='1.0',
            description='rad/s — base angular velocity limit',
        ),
        DeclareLaunchArgument(
            'imu_topic', default_value='/imu',
            description='safety_monitor IMU source -- must match the actual IMU driver '
                         'topic (e.g. /bno055/imu), not the plain /imu default, or the '
                         'stale-IMU fail-safe will permanently E-stop the robot.',
        ),
        DeclareLaunchArgument(
            'imu_target_frame', default_value='',
            description="Rotate IMU accel into this frame before impact detection "
                        "(e.g. base_link for the head RealSense); empty = IMU's own axes",
        ),
        DeclareLaunchArgument(
            'require_imu', default_value='true',
            description='false = no IMU available: disable the stale-IMU fail-safe',
        ),
        DeclareLaunchArgument(
            'startup_grace_s', default_value='10.0',
            description='Seconds before a never-seen IMU counts as stale',
        ),

        DeclareLaunchArgument(
            'estop_startup_policy', default_value='persist',
            description="persist: a restarted safety_monitor restores the e-stop it had (latched stays latched; no saved state = latched). "
                        "latched: always start latched. clear: old behaviour (not recommended)",
        ),
        DeclareLaunchArgument(
            'estop_latch_file', default_value='~/.ros/ob15_estop_latch.json',
            description='where safety_monitor saves the e-stop latch',
        ),

        OpaqueFunction(function=_check_args),     # after the arguments are declared

        Node(
            package='robot_safety',
            executable='cmd_vel_limiter',
            name='cmd_vel_limiter',
            output='screen',
            parameters=[{
                'max_linear_vel': LaunchConfiguration('max_linear_vel'),
                'max_angular_vel': LaunchConfiguration('max_angular_vel'),
                # Tip-over limit (OB15 tipped over 2026-12-02; see nav2_params.yaml).
                'max_linear_accel': 0.25,
                'max_angular_accel': 0.6,
                'use_estop': LaunchConfiguration('use_estop'),
            }],
        ),

        Node(
            package='robot_safety',
            executable='safety_monitor',
            name='safety_monitor',
            output='screen',
            parameters=[{
                'imu_topic': LaunchConfiguration('imu_topic'),
                'imu_target_frame': ParameterValue(
                    LaunchConfiguration('imu_target_frame'), value_type=str
                ),
                'require_imu': ParameterValue(
                    LaunchConfiguration('require_imu'), value_type=bool
                ),
                'startup_grace_s': ParameterValue(
                    LaunchConfiguration('startup_grace_s'), value_type=float
                ),
                'estop_startup_policy': ParameterValue(LaunchConfiguration('estop_startup_policy'), value_type=str),
                'estop_latch_file': ParameterValue(LaunchConfiguration('estop_latch_file'), value_type=str),
            }],
            condition=IfCondition(LaunchConfiguration('use_safety_monitor')),
        ),
    ])
