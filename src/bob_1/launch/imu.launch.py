"""
imu.launch.py  –  BNO055 (I2C, NDOF fusion) + robot_localization EKF

Data path:
  bno055 node → /imu  (fused orientation + gyro + accel, computed on-chip)
  ekf_filter_node → TF odom→base_link (fuses /odom + /imu)

Prerequisites:
  • ros-humble-bno055 (or the flynneva/bno055 source checkout already in this
    workspace at ~/ros2_ws/src/bno055).
  • sudo apt install ros-humble-robot-localization
  • IMU visible at the configured i2c_bus/i2c_addr via `i2cdetect -y -r <bus>`.

CHANGED from the original ICM-20948 config: the sensor actually wired to this
robot is a Bosch BNO055, not an ICM-20948 — confirmed live by reading register
0x00 (CHIP_ID) on i2c bus 7 addr 0x28 and getting 0xA0, the BNO055's signature
(ICM-20948 would answer at 0x68/0x69 and was not present on any bus). The
BNO055 fuses orientation on-chip (operation_mode 0x0C = NDOF), so there is no
separate Madgwick step here — its /imu output already carries a valid
angular_velocity.z, which is the only field robot_localization.yaml's imu0
config actually uses (see that file's comments).

── ONE-LAUNCH OPTION ───────────────────────────────────────────────────────────
  ros2 launch bob_1 bringup.launch.py use_lidar:=true lidar_port:=/dev/ttyTHS1 imu_i2c_bus:=7 imu_i2c_address:=0x28
  # IMU+EKF are included by robot.launch by default (use_imu:=true).

── TWO-TERMINAL OPTION ────────────────────────────────────────────────────────
  ros2 launch bob_1 bringup.launch.py use_lidar:=true lidar_port:=/dev/ttyTHS1 publish_kiwi_tf:=false
  ros2 launch bob_1 imu.launch.py
  ros2 launch bob_1 slam.launch.py

── I2C address ────────────────────────────────────────────────────────────────
  Confirmed live on this robot: bus 7, address 0x28 (40 decimal).
  If the sensor is ever re-wired, re-verify with `i2cdetect -y -r 7` and reading
  register 0x00 (CHIP_ID) — 0xA0 confirms a BNO055 at that address.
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
                description="Linux I2C bus index — confirmed 7 on this robot via i2cdetect",
            ),
            DeclareLaunchArgument(
                "i2c_address",
                default_value="40",
                description="Decimal I2C addr: 40=0x28 — confirmed live via CHIP_ID readback",
            ),
            DeclareLaunchArgument(
                "frame_id",
                default_value="IMU_Link",
                description="Must match URDF link name (bob_1.urdf) for sensor_msgs/Imu header",
            ),
            DeclareLaunchArgument(
                "data_query_frequency",
                default_value="50",
                description="IMU publish rate (Hz), matches the old pub_rate default",
            ),
            # ── flynneva/bno055 → /imu, /mag, /temp, /calib_status ───────────
            # operation_mode 0x0C = NDOF: on-chip sensor fusion, absolute orientation.
            Node(
                package="bno055",
                executable="bno055",
                name="bno055",
                output="screen",
                parameters=[
                    {
                        "connection_type": "i2c",
                        "i2c_bus": ParameterValue(
                            LaunchConfiguration("i2c_bus"),
                            value_type=int,
                        ),
                        "i2c_addr": ParameterValue(
                            LaunchConfiguration("i2c_address"),
                            value_type=int,
                        ),
                        "frame_id": LaunchConfiguration("frame_id"),
                        "data_query_frequency": ParameterValue(
                            LaunchConfiguration("data_query_frequency"),
                            value_type=int,
                        ),
                        "calib_status_frequency": 0.1,
                        "operation_mode": 0x0C,
                        "placement_axis_remap": "P2",
                        "set_offsets": False,
                    },
                ],
                remappings=[
                    ("bno055/imu", "imu"),
                ],
            ),
            # ── EKF: wheel odom + IMU gyro → odom→base_link TF ─────────────────
            Node(
                package="robot_localization",
                executable="ekf_node",
                name="ekf_filter_node",
                output="screen",
                parameters=[rl_config],
            ),
        ]
    )
