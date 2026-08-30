"""
imu_bno055.launch.py — BNO055 + robot_localization EKF for OB15 navigation.

BNO055 publishes fused orientation on /bno055/imu (NDOF mode). EKF fuses that
with wheel /odom into odom→base_link.

Prerequisites:
  sudo apt install python3-smbus   # only when connection_type:=i2c
  colcon build --packages-select bno055 ob15_description

Usage:
  ros2 launch ob15_description imu_bno055.launch.py
  ros2 launch ob15_description imu_bno055.launch.py bno055_params_file:=/path/to.yaml
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    ob15_share = get_package_share_directory("ob15_description")
    default_bno_params = os.path.join(ob15_share, "config", "bno055_params.yaml")
    default_rl = os.path.join(ob15_share, "config", "robot_localization.yaml")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "bno055_params_file",
                default_value=default_bno_params,
                description="BNO055 driver parameters (uart_port or i2c_bus)",
            ),
            DeclareLaunchArgument(
                "robot_localization_config",
                default_value=default_rl,
                description="EKF YAML (imu0 topic must match BNO055 output)",
            ),
            Node(
                package="bno055",
                executable="bno055",
                name="bno055",
                output="screen",
                parameters=[LaunchConfiguration("bno055_params_file")],
            ),
            Node(
                package="robot_localization",
                executable="ekf_node",
                name="ekf_filter_node",
                output="screen",
                parameters=[LaunchConfiguration("robot_localization_config")],
            ),
        ]
    )
