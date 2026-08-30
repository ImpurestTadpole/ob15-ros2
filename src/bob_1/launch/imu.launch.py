"""
imu.launch.py  –  ICM20948 (norlab driver) + Madgwick + robot_localization EKF

Data path:
  ros2_icm20948 → /imu/data_raw, /imu/mag_raw
  imu_filter_madgwick → /imu  (orientation + gravity-filtered angular rates)
  ekf_filter_node → TF odom→base_link (fuses /odom + /imu)

Prerequisites:
  • Clone/build https://github.com/norlab-ulaval/ros2_icm20948 in the same workspace.
  • pip3 install sparkfun-qwiic-icm20948
  • sudo apt install ros-humble-imu-filter-madgwick ros-humble-robot-localization
  • User in group i2c; IMU visible as 0x68 or 0x69 on i2cdetect.

SparkFun Qwiic defaults to Linux I2C bus 1 (/dev/i2c-1). If your wiring uses
another bus, fix permissions / device node or check sparkfun_qwiic_i2c docs — the
norlab node does not expose bus number; only i2c_address + frame_id + pub_rate.

── ONE-LAUNCH OPTION ───────────────────────────────────────────────────────────
  ros2 launch bob_1 bringup.launch.py use_lidar:=true lidar_port:=/dev/ttyTHS1 imu_i2c_bus:=7 imu_i2c_address:=104
  # IMU+EKF are included by robot.launch by default (use_imu:=true).
  # Optional: imu_use_mag:=true only if magnetometer is calibrated (metal chassis → leave false)

── TWO-TERMINAL OPTION ────────────────────────────────────────────────────────
  ros2 launch bob_1 bringup.launch.py use_lidar:=true lidar_port:=/dev/ttyTHS1 publish_kiwi_tf:=false
  ros2 launch bob_1 imu.launch.py
  ros2 launch bob_1 slam.launch.py

── I2C address ────────────────────────────────────────────────────────────────
  AD0 → GND : 0x68  →  i2c_address:=104
  AD0 → 3V3 : 0x69  →  i2c_address:=105   (norlab upstream default)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    rl_config = os.path.join(
        get_package_share_directory("bob_1"),
        "config",
        "robot_localization.yaml",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "i2c_bus",
                default_value="7",
                description="Linux I2C bus index (Orin Nano header SDA/SCL → often 7; verify with i2cdetect)",
            ),
            DeclareLaunchArgument(
                "i2c_address",
                default_value="104",
                description="Decimal I2C addr: 104=0x68 (AD0→GND), 105=0x69 (AD0→3V3)",
            ),
            DeclareLaunchArgument(
                "frame_id",
                default_value="IMU_Link",
                description="Must match URDF link name for sensor_msgs/Imu header",
            ),
            DeclareLaunchArgument(
                "pub_rate",
                default_value="50",
                description="IMU publish rate (Hz)",
            ),
            DeclareLaunchArgument(
                "use_mag",
                default_value="false",
                description="Madgwick magnetometer fusion — false recommended on metal robot (reduces map drift); true for outdoor / calibrated mag",
            ),
            # ── norlab ICM20948 → /imu/data_raw  +  /imu/mag_raw ─────────────
            Node(
                package="ros2_icm20948",
                executable="icm20948_node",
                name="icm20948_node",
                output="screen",
                parameters=[
                    {
                        "i2c_bus": ParameterValue(
                            LaunchConfiguration("i2c_bus"),
                            value_type=int,
                        ),
                        "i2c_address": ParameterValue(
                            LaunchConfiguration("i2c_address"),
                            value_type=int,
                        ),
                        "frame_id": LaunchConfiguration("frame_id"),
                        "pub_rate": ParameterValue(
                            LaunchConfiguration("pub_rate"),
                            value_type=int,
                        ),
                    },
                ],
            ),
            # ── Madgwick: fuse raw IMU + mag → /imu (EKF input) ────────────────
            # Default subscriptions: imu/data_raw, imu/mag — norlab uses …/mag_raw.
            Node(
                package="imu_filter_madgwick",
                executable="imu_filter_madgwick_node",
                name="imu_filter",
                output="screen",
                parameters=[
                    {
                        "use_mag": ParameterValue(
                            LaunchConfiguration("use_mag"),
                            value_type=bool,
                        ),
                        "publish_tf": False,
                        "world_frame": "enu",
                        "gain": 0.1,
                    },
                ],
                remappings=[
                    ("imu/data", "imu"),
                    ("imu/mag", "imu/mag_raw"),
                ],
            ),
            # ── EKF: wheel odom + filtered IMU → odom→base_link TF ─────────────
            Node(
                package="robot_localization",
                executable="ekf_node",
                name="ekf_filter_node",
                output="screen",
                parameters=[rl_config],
            ),
        ]
    )
