"""
bringup.launch.py  –  Main Bob-1 robot bringup (full perception + optional Nav2)

See launch/README.txt for command cheatsheet and AMCL vs slam_toolbox notes.

Starts: robot description, wheel motors, kiwi kinematics, and (by default) all
sensors used for state estimation and mapping:

  • LD06 → /scan
  • RealSense D435i → depth + RGB + optional PointCloud2 + /depth_scan; see config/realsense_pc_*.yaml
  • ICM-20948 + Madgwick + EKF are started by **robot.launch.py** when **use_imu:=true** (default).
    They fuse wheel /odom + IMU into odom→base_link. Requires ros2_icm20948 on the robot (Jetson).
    Only use **use_imu:=false** on a dev PC without the driver, or special bench setups.

By default `launch_navigation:=true` also starts Nav2 (map_mode:=slam) so you
get online SLAM + planning in one launch. For motors/sensors only:
  launch_navigation:=false

RTAB-Map 3D mapping (optional):  use_rtabmap:=true
  • Starts rtabmap_mapping.launch.py (needs: apt install ros-humble-rtabmap-launch ros-humble-rtabmap-ros)
  • Cannot run together with Nav2 **SLAM** (slam_toolbox): both publish map→odom. When use_rtabmap:=true and
    map_mode:=slam with no saved map, navigation.launch is skipped automatically. Use map_mode:=localize map:=...
    to add Nav2 on top of a finished map, or set use_rtabmap:=false for classic slam_toolbox.
  • **rtabmap_map_keepalive** (default true): local subscriber so `/rtabmap/cloud_map` + `/rtabmap/map` publish even when RViz runs on another PC without DDS subscription visibility.
  • rtabmap_sync_realsense:=true (default): forces realsense_pointcloud:=true so RealSense uses realsense_pc_on.yaml
    (RGB + aligned depth + NEON cloud; rgbd message off in yaml to help point cloud publish). Set false to keep your realsense_pointcloud choice.
  • rtabmap_start_delay (default 2.0 s): defers RTAB-Map so EKF can publish odom→base_link before scans/images sync (avoids startup TF extrapolation / laser conversion errors).

Usage:
  # Full stack (default): all sensors + SLAM + Nav2
  ros2 launch bob_1 bringup.launch.py

  # Same as typical Jetson wiring (explicit ports / saved-map navigation)
  ros2 launch bob_1 bringup.launch.py lidar_port:=/dev/ttyTHS1 \
    launch_navigation:=true map_mode:=localize map:=$HOME/maps/my_map.yaml

  # Laptop / no ICM driver / Nav later in second terminal
  ros2 launch bob_1 bringup.launch.py use_imu:=false launch_navigation:=false

  # RTAB-Map mapping session (robot + lidar + camera + RTAB-Map; Nav2 SLAM skipped)
  ros2 launch bob_1 bringup.launch.py use_rtabmap:=true rtabmap_viz:=false

  # IMU + EKF are included by robot.launch.py (default use_imu:=true). For two-terminal IMU tests:
  # use_imu:=false on bringup and run imu.launch.py separately (set publish_kiwi_tf:=false on robot).
"""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bob1_share = get_package_share_directory("bob_1")
    safety_share = get_package_share_directory("robot_safety")
    default_rtab_db = str(Path.home() / "ros_maps" / "rtabmap_bob1.db")
    robot_launch = os.path.join(bob1_share, "launch", "robot.launch.py")
    navigation_launch = os.path.join(bob1_share, "launch", "navigation.launch.py")
    safety_launch = os.path.join(safety_share, "launch", "safety.launch.py")

    default_motors = os.path.join(bob1_share, "config", "motors.yaml")
    default_kin = os.path.join(bob1_share, "config", "kinematics.yaml")
    default_nav2 = os.path.join(bob1_share, "config", "nav2_params.yaml")

    def launch_setup(context, *args, **kwargs):
        use_imu = LaunchConfiguration("use_imu").perform(context).lower() == "true"

        use_rtabmap = LaunchConfiguration("use_rtabmap").perform(context).strip().lower() in (
            "true",
            "1",
            "yes",
        )
        rtabmap_sync_rs = LaunchConfiguration("rtabmap_sync_realsense").perform(context).strip().lower() in (
            "true",
            "1",
            "yes",
        )
        realsense_pc = LaunchConfiguration("realsense_pointcloud").perform(context).strip()
        if use_rtabmap and rtabmap_sync_rs:
            realsense_pc = "true"

        actions = []
        if not use_imu:
            actions.append(
                LogInfo(
                    msg=(
                        "[bob_1] bringup: use_imu:=false — ICM/EKF fusion disabled "
                        "(wheel odometry only). Default use_imu:=true for deployment."
                    ),
                ),
            )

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
                    "realsense_pointcloud": realsense_pc,
                }.items(),
            ),
        )

        if use_rtabmap:
            rtabmap_launch_py = os.path.join(bob1_share, "launch", "rtabmap_mapping.launch.py")
            wait_imu_rtab = "true" if use_imu else "false"
            actions.append(
                TimerAction(
                    period=LaunchConfiguration("rtabmap_start_delay"),
                    actions=[
                        IncludeLaunchDescription(
                            PythonLaunchDescriptionSource(rtabmap_launch_py),
                            launch_arguments={
                                "database_path": LaunchConfiguration("rtabmap_database_path"),
                                "rtabmap_args": LaunchConfiguration("rtabmap_args"),
                                "rtabmap_viz": LaunchConfiguration("rtabmap_viz"),
                                "wait_imu_to_init": wait_imu_rtab,
                                "imu_topic": "/imu",
                                "frame_id": LaunchConfiguration("rtabmap_frame_id"),
                                "wait_for_transform": LaunchConfiguration(
                                    "rtabmap_wait_for_transform"
                                ),
                            }.items(),
                        )
                    ],
                )
            )
            keep_map = LaunchConfiguration("rtabmap_map_keepalive").perform(context).strip().lower() in (
                "true",
                "1",
                "yes",
            )
            if keep_map:
                actions.append(
                    Node(
                        package="bob_1",
                        executable="rtabmap_map_keepalive.py",
                        name="rtabmap_map_keepalive",
                        output="log",
                    )
                )

        use_safety = LaunchConfiguration("use_safety").perform(context).strip().lower() in ("true", "1", "yes")
        if use_safety:
            actions.append(
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(safety_launch),
                    launch_arguments={
                        "use_estop": LaunchConfiguration("use_estop"),
                        "use_safety_monitor": LaunchConfiguration("use_safety_monitor"),
                        "max_linear_vel": LaunchConfiguration("safety_max_linear_vel"),
                        "max_angular_vel": LaunchConfiguration("safety_max_angular_vel"),
                    }.items(),
                )
            )

        launch_nav = LaunchConfiguration("launch_navigation").perform(context).strip().lower() == "true"
        map_mode = LaunchConfiguration("map_mode").perform(context).strip()
        map_file = LaunchConfiguration("map").perform(context).strip()
        # slam_toolbox (map_mode slam, no saved map) conflicts with RTAB-Map map→odom
        skip_nav_slam_conflict = (
            use_rtabmap and launch_nav and map_mode == "slam" and not map_file
        )
        if skip_nav_slam_conflict:
            print(
                "[bob_1] use_rtabmap:=true: skipping navigation.launch (slam_toolbox would conflict with RTAB-Map). "
                "After mapping, run bringup with use_rtabmap:=false map_mode:=localize map:=...",
                flush=True,
            )

        if launch_nav and not skip_nav_slam_conflict:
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
        return actions

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "motors_config",
                default_value=default_motors,
                # Default targets the base wheels on their current shared bus (see
                # bob_1/config/motors.yaml). Once the base is rewired onto its own
                # dedicated adapter, override with:
                #   motors_config:=<ws>/src/ob15_description/config/ob15_base_only_motors.yaml
                description="Path to motors.yaml for sts3215_node",
            ),
            DeclareLaunchArgument(
                "kinematics_config",
                default_value=default_kin,
                description="Path to kinematics.yaml for kiwi_drive_node",
            ),
            DeclareLaunchArgument(
                "publish_kiwi_tf",
                default_value="true",
                description="kiwi TF (ignored when use_imu:=true — EKF publishes odom→base_link)",
            ),
            DeclareLaunchArgument(
                "use_imu",
                default_value="true",
                description="Forwarded to robot.launch: include IMU+EKF (default true; required for fused odometry on hardware).",
            ),
            DeclareLaunchArgument(
                "imu_i2c_bus",
                default_value="7",
                description="I2C bus index for ICM-20948 (Orin header often 7)",
            ),
            DeclareLaunchArgument(
                "imu_i2c_address",
                default_value="104",
                description="Decimal I2C address: 104=0x68, 105=0x69",
            ),
            DeclareLaunchArgument(
                "imu_frame_id",
                default_value="IMU_Link",
                description="sensor_msgs/Imu header frame_id (must match URDF)",
            ),
            DeclareLaunchArgument(
                "imu_pub_rate",
                default_value="50",
                description="IMU publish rate (Hz)",
            ),
            DeclareLaunchArgument(
                "imu_use_mag",
                default_value="false",
                description="Madgwick uses magnetometer (usually worsens drift on metal). Forwarded to imu.launch as use_mag.",
            ),
            DeclareLaunchArgument(
                "use_lidar",
                default_value="true",
                description="Start LD06 LiDAR driver (/scan). Set false if hardware disconnected.",
            ),
            DeclareLaunchArgument(
                "lidar_port",
                default_value="/dev/ttyTHS1",
                description="Serial port for LD06 (Jetson UART often ttyTHS1; USB adapters often ttyUSB0)",
            ),
            DeclareLaunchArgument(
                "laser_scan_dir",
                default_value="true",
                description="LD06 laser_scan_dir (vendor CCW=true); false=CW if mirrored",
            ),
            DeclareLaunchArgument(
                "use_realsense",
                default_value="true",
                description="Start Intel RealSense D435i; RGB + depth; PointCloud2 if realsense_pointcloud:=true (see config/realsense_pc_on.yaml).",
            ),
            DeclareLaunchArgument(
                "realsense_serial",
                default_value="",
                description="RealSense serial number (empty = first camera found)",
            ),
            DeclareLaunchArgument(
                "realsense_pointcloud",
                default_value="true",
                description="Full PointCloud2 /camera/camera/depth/color/points (LibRealSense NEON; realsense_pc_on.yaml) — false saves USB/CPU; RGB image topic stays on.",
            ),
            DeclareLaunchArgument(
                "use_rtabmap",
                default_value="false",
                description="Include RTAB-Map 3D SLAM (apt: ros-humble-rtabmap-launch). Skips Nav2 SLAM when map_mode:=slam (conflict).",
            ),
            DeclareLaunchArgument(
                "rtabmap_database_path",
                default_value=default_rtab_db,
                description="SQLite DB path for RTAB-Map (mkdir -p ~/ros_maps)",
            ),
            DeclareLaunchArgument(
                "rtabmap_args",
                default_value="",
                description="Extra RTAB-Map CLI flags, e.g. --delete_db_on_start",
            ),
            DeclareLaunchArgument(
                "rtabmap_viz",
                default_value="false",
                description="RTAB-Map Qt GUI (needs DISPLAY; false for headless Jetson)",
            ),
            DeclareLaunchArgument(
                "rtabmap_frame_id",
                default_value="base_link",
                description="Robot base TF for RTAB-Map (must be base_link; never IMU_Link — causes map crash/distortion)",
            ),
            DeclareLaunchArgument(
                "rtabmap_map_keepalive",
                default_value="true",
                description="When use_rtabmap:=true, run local subscriber so /rtabmap/cloud_map and /rtabmap/map publish without remote RViz DDS match",
            ),
            DeclareLaunchArgument(
                "rtabmap_sync_realsense",
                default_value="true",
                description="When use_rtabmap:=true, force realsense_pointcloud:=true (realsense_pc_on.yaml: NEON cloud)",
            ),
            DeclareLaunchArgument(
                "rtabmap_start_delay",
                default_value="2.0",
                description="Seconds to wait after robot stack before starting RTAB-Map (EKF odom→base_link before scan sync)",
            ),
            DeclareLaunchArgument(
                "rtabmap_wait_for_transform",
                default_value="1.0",
                description="Forwarded to RTAB-Map wait_for_transform (seconds) for odom/base_link TF lookups",
            ),
            DeclareLaunchArgument(
                "launch_navigation",
                default_value="true",
                description="Include navigation.launch.py (SLAM or localize nav stack — requires sensors above for best results)",
            ),
            DeclareLaunchArgument(
                "map_mode",
                default_value="slam",
                description="Forwarded to navigation: slam | localize",
            ),
            DeclareLaunchArgument(
                "map",
                default_value="",
                description="Forwarded to navigation: saved map .yaml when map_mode:=localize",
            ),
            DeclareLaunchArgument(
                "nav2_params_file",
                default_value=default_nav2,
                description="Forwarded to navigation: Nav2 params YAML",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Forwarded to navigation / sim stacks",
            ),
            DeclareLaunchArgument(
                "amcl_set_initial_pose",
                default_value="true",
                description="Forwarded to navigation when localize: seed AMCL from YAML/launch",
            ),
            DeclareLaunchArgument(
                "amcl_initial_x",
                default_value="0.0",
                description="Forwarded to navigation when localize",
            ),
            DeclareLaunchArgument(
                "amcl_initial_y",
                default_value="0.0",
                description="Forwarded to navigation when localize",
            ),
            DeclareLaunchArgument(
                "amcl_initial_yaw",
                default_value="0.0",
                description="Forwarded to navigation when localize",
            ),
            DeclareLaunchArgument(
                "initial_pose_robot_time_bridge",
                default_value="true",
                description="Forwarded to navigation when localize: stamp RViz /initialpose with robot clock",
            ),
            DeclareLaunchArgument(
                "use_safety",
                default_value="true",
                description="Include robot_safety cmd_vel_limiter between Nav2 and kiwi_drive_node",
            ),
            DeclareLaunchArgument(
                "use_estop",
                default_value="true",
                description="Forwarded to robot_safety: subscribe to /e_stop and gate output",
            ),
            DeclareLaunchArgument(
                "use_safety_monitor",
                default_value="false",
                description="Forwarded to robot_safety: start IMU impact detection node",
            ),
            DeclareLaunchArgument(
                "safety_max_linear_vel",
                default_value="0.3",
                description="Forwarded to robot_safety: m/s linear velocity ceiling during navigation",
            ),
            DeclareLaunchArgument(
                "safety_max_angular_vel",
                default_value="1.0",
                description="Forwarded to robot_safety: rad/s angular velocity ceiling during navigation",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
