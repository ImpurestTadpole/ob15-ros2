"""
slam.launch.py  –  slam_toolbox alone, OR robot + RealSense + Nav2 (SLAM mode)

Modes
-----
1) Default (with_robot_and_nav:=false) — **slam_toolbox only**
   Requires an already-running robot stack (/scan, /odom, /tf). **Start order matters:**

     # Jetson T1 — wait until lidar is publishing, then:
     # Jetson T2 — after ~5 s:
     ros2 launch bob_1 slam.launch.py

   Typical split (bringup **before** slam, never the reverse):

     ros2 launch bob_1 bringup.launch.py launch_navigation:=false
     ros2 launch bob_1 slam.launch.py

   Do **not** also run bringup with launch_navigation:=true (two SLAM nodes → TF chaos).

2) Full stack (with_robot_and_nav:=true) — **same sensors + Nav2 as bringup**, one process
   Starts: robot.launch.py (LD06, RealSense, **IMU+EKF in robot.launch by default**), then
   navigation.launch.py with map_mode:=slam (slam_toolbox + delayed Nav2 core).
   Use when you want SLAM + navigation **without** bringup:

     ros2 launch bob_1 slam.launch.py with_robot_and_nav:=true

   Do **not** run bringup on the same ROS_DOMAIN_ID while this is active.

RealSense vs SLAM
-----------------
slam_toolbox is configured for **2D LaserScan /scan only** (see config/slam_toolbox.yaml).
It does **not** ingest PointCloud2.    RealSense still matters: **Nav2** uses /depth_scan (local costmap), and with
   realsense_pointcloud:=true the driver publishes **/camera/camera/depth/color/points**
   (textured) for Nav2 / RViz. RGB: **/camera/camera/color/image_raw**.

Optional RViz on the **same machine as the robot** (Jetson with monitor, or all-in-one sim):

  ros2 launch bob_1 slam.launch.py rviz:=true

**Do not** run `slam.launch.py rviz:=true` on a remote laptop while the robot runs on the Jetson —
that starts **slam_toolbox on the laptop**, so `/scan` timestamps (Jetson) disagree with the
laptop TF cache → empty / broken `/map` and TF extrapolation errors. On PC1 use **only**:

  ros2 launch bob_1 rviz_slam.launch.py

Full stack on one machine:

  ros2 launch bob_1 slam.launch.py with_robot_and_nav:=true rviz:=true

Save map:  ros2 run nav2_map_server map_saver_cli -f ~/maps/my_map
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _slam_setup(context, *args, **kwargs):
    bob1_share = get_package_share_directory("bob_1")
    rviz_config = os.path.join(bob1_share, "config", "bob_1_slam.rviz")
    robot_launch = os.path.join(bob1_share, "launch", "robot.launch.py")
    navigation_launch = os.path.join(bob1_share, "launch", "navigation.launch.py")

    full = LaunchConfiguration("with_robot_and_nav").perform(context).strip().lower() in (
        "true",
        "1",
        "yes",
    )
    rviz_on = LaunchConfiguration("rviz").perform(context).strip().lower() in (
        "true",
        "1",
        "yes",
    )
    use_sim = LaunchConfiguration("use_sim_time").perform(context)

    actions = []

    if not full:
        actions.append(
            LogInfo(
                msg=(
                    "[bob_1] Start bringup.launch.py FIRST, wait ~5 s until /scan + /odom TF run "
                    "(e.g. ros2 topic hz /scan on Jetson), then leave bringup up while this SLAM runs. "
                    "If slam_toolbox starts before lidar/odom, scans drop ('earlier than transform cache') "
                    "and /map may not publish to RViz on PC1."
                )
            )
        )

    if (not full) and rviz_on:
        actions.append(
            LogInfo(
                msg=(
                    "[bob_1] WARNING: slam.launch.py rviz:=true starts slam_toolbox AND rviz2 "
                    "on THIS host. If the robot + lidar run on a Jetson and you are on a remote PC, "
                    "STOP — use: ros2 launch bob_1 rviz_slam.launch.py   (RViz only; SLAM stays on Jetson). "
                    "Otherwise /map stays blank and you get TF extrapolation / dropped LaserScan."
                )
            )
        )

    if full:
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(robot_launch),
                launch_arguments={
                    "motors_config": LaunchConfiguration("motors_config"),
                    "kinematics_config": LaunchConfiguration("kinematics_config"),
                    "publish_kiwi_tf": LaunchConfiguration("publish_kiwi_tf"),
                    "use_imu": LaunchConfiguration("use_imu"),
                    "imu_i2c_bus": LaunchConfiguration("imu_i2c_bus"),
                    "imu_i2c_address": LaunchConfiguration("imu_i2c_address"),
                    "imu_frame_id": LaunchConfiguration("imu_frame_id"),
                    "imu_pub_rate": LaunchConfiguration("imu_pub_rate"),
                    "imu_use_mag": LaunchConfiguration("imu_use_mag"),
                    "use_lidar": LaunchConfiguration("use_lidar"),
                    "lidar_port": LaunchConfiguration("lidar_port"),
                    "laser_scan_dir": LaunchConfiguration("laser_scan_dir"),
                    "use_realsense": LaunchConfiguration("use_realsense"),
                    "realsense_serial": LaunchConfiguration("realsense_serial"),
                    "realsense_pointcloud": LaunchConfiguration("realsense_pointcloud"),
                }.items(),
            )
        )
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(navigation_launch),
                launch_arguments={
                    "map_mode": LaunchConfiguration("map_mode"),
                    "map": LaunchConfiguration("map"),
                    "nav2_params_file": LaunchConfiguration("nav2_params_file"),
                    "use_sim_time": LaunchConfiguration("use_sim_time"),
                    "amcl_set_initial_pose": LaunchConfiguration("amcl_set_initial_pose"),
                    "amcl_initial_x": LaunchConfiguration("amcl_initial_x"),
                    "amcl_initial_y": LaunchConfiguration("amcl_initial_y"),
                    "amcl_initial_yaw": LaunchConfiguration("amcl_initial_yaw"),
                    "initial_pose_robot_time_bridge": LaunchConfiguration(
                        "initial_pose_robot_time_bridge"
                    ),
                    "use_realsense": LaunchConfiguration("use_realsense"),
                }.items(),
            )
        )
    else:
        actions.append(
            Node(
                package="slam_toolbox",
                executable="async_slam_toolbox_node",
                name="slam_toolbox",
                output="screen",
                parameters=[
                    LaunchConfiguration("slam_params_file"),
                    {"use_sim_time": use_sim == "true"},
                ],
            )
        )

    if rviz_on:
        actions.append(
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                output="screen",
                arguments=["-d", rviz_config],
                parameters=[{"use_sim_time": use_sim == "true"}],
            )
        )

    return actions


def generate_launch_description():
    bob1_share = get_package_share_directory("bob_1")
    slam_config = os.path.join(bob1_share, "config", "slam_toolbox.yaml")
    default_motors = os.path.join(bob1_share, "config", "motors.yaml")
    default_kin = os.path.join(bob1_share, "config", "kinematics.yaml")
    default_nav2 = os.path.join(bob1_share, "config", "nav2_params.yaml")

    return LaunchDescription(
        [
            LogInfo(
                msg=(
                    "[bob_1] slam.launch.py — default: slam_toolbox only (needs /scan + /odom). "
                    "with_robot_and_nav:=true includes robot (RealSense + /depth_scan) + "
                    "navigation.launch.py (slam_toolbox + Nav2). RealSense PointCloud2 feeds "
                    "RViz/inspection; slam_toolbox still maps from /scan; Nav2 uses /scan + /depth_scan."
                )
            ),
            DeclareLaunchArgument(
                "with_robot_and_nav",
                default_value="false",
                description=(
                    "If true, start robot.launch.py (includes IMU by default) + navigation.launch.py "
                    "(map_mode forward) instead of a standalone slam_toolbox node. "
                    "Do not run bringup with launch_navigation:=true at the same time."
                ),
            ),
            DeclareLaunchArgument(
                "slam_params_file",
                default_value=slam_config,
                description="Full path to slam_toolbox.yaml (standalone mode only)",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Use simulation clock",
            ),
            DeclareLaunchArgument(
                "rviz",
                default_value="false",
                description="If true, start RViz2 with config/bob_1_slam.rviz",
            ),
            # ── Forwarded when with_robot_and_nav:=true (same semantics as bringup) ──
            DeclareLaunchArgument(
                "motors_config",
                default_value=default_motors,
                description="Path to motors.yaml (full-stack mode)",
            ),
            DeclareLaunchArgument(
                "kinematics_config",
                default_value=default_kin,
                description="Path to kinematics.yaml (full-stack mode)",
            ),
            DeclareLaunchArgument(
                "publish_kiwi_tf",
                default_value="true",
                description="kiwi TF (ignored when use_imu:=true in full-stack mode)",
            ),
            DeclareLaunchArgument(
                "use_imu",
                default_value="true",
                description="Forwarded to robot.launch: IMU+EKF (default true).",
            ),
            DeclareLaunchArgument(
                "imu_i2c_bus",
                default_value="7",
                description="I2C bus for ICM20948 (full-stack mode)",
            ),
            DeclareLaunchArgument(
                "imu_i2c_address",
                default_value="104",
                description="I2C address decimal (full-stack mode)",
            ),
            DeclareLaunchArgument(
                "imu_frame_id",
                default_value="IMU_Link",
                description="IMU frame_id (full-stack mode)",
            ),
            DeclareLaunchArgument(
                "imu_pub_rate",
                default_value="50",
                description="IMU rate Hz (full-stack mode)",
            ),
            DeclareLaunchArgument(
                "imu_use_mag",
                default_value="false",
                description="Madgwick magnetometer (full-stack mode)",
            ),
            DeclareLaunchArgument(
                "use_lidar",
                default_value="true",
                description="Start LD06 in full-stack mode",
            ),
            DeclareLaunchArgument(
                "lidar_port",
                default_value="/dev/ttyTHS1",
                description="LD06 serial port (full-stack mode)",
            ),
            DeclareLaunchArgument(
                "laser_scan_dir",
                default_value="true",
                description="LD06 scan direction (full-stack mode)",
            ),
            DeclareLaunchArgument(
                "use_realsense",
                default_value="true",
                description="Start RealSense in full-stack mode",
            ),
            DeclareLaunchArgument(
                "realsense_serial",
                default_value="",
                description="RealSense serial (empty = first camera, full-stack mode)",
            ),
            DeclareLaunchArgument(
                "realsense_pointcloud",
                default_value="true",
                description="Enable PointCloud2 /camera/camera/depth/color/points (full-stack mode)",
            ),
            DeclareLaunchArgument(
                "map_mode",
                default_value="slam",
                description="Forwarded to navigation.launch.py in full-stack mode (slam | localize)",
            ),
            DeclareLaunchArgument(
                "map",
                default_value="",
                description="Saved map .yaml when map_mode:=localize (full-stack mode)",
            ),
            DeclareLaunchArgument(
                "nav2_params_file",
                default_value=default_nav2,
                description="Nav2 params YAML (full-stack mode)",
            ),
            DeclareLaunchArgument(
                "amcl_set_initial_pose",
                default_value="true",
                description="Forwarded to navigation when localize (full-stack mode)",
            ),
            DeclareLaunchArgument(
                "amcl_initial_x",
                default_value="0.0",
                description="AMCL seed x (full-stack localize mode)",
            ),
            DeclareLaunchArgument(
                "amcl_initial_y",
                default_value="0.0",
                description="AMCL seed y (full-stack localize mode)",
            ),
            DeclareLaunchArgument(
                "amcl_initial_yaw",
                default_value="0.0",
                description="AMCL seed yaw (full-stack localize mode)",
            ),
            DeclareLaunchArgument(
                "initial_pose_robot_time_bridge",
                default_value="true",
                description="Forwarded to navigation when localize (full-stack mode)",
            ),
            OpaqueFunction(function=_slam_setup),
        ]
    )
