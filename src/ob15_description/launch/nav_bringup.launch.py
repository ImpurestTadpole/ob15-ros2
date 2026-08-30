"""
nav_bringup.launch.py — OB15 autonomous navigation

Starts: ob15.xacro TF, sts3215 wheels, kiwi drive, LD06, BNO055+EKF (default),
RealSense, optional Nav2 (SLAM or AMCL), robot_safety limiter.

Supersedes the archived bob_1's bringup.launch.py.
Arm/gantry ros2_control is NOT started here (see bringup.launch.py for that).
Run both together for the full robot.

Usage:
  # Full stack: SLAM + Nav2 + sensors (default)
  ros2 launch ob15_description nav_bringup.launch.py

  # Jetson wiring + saved map
  ros2 launch ob15_description nav_bringup.launch.py \\
    lidar_port:=/dev/ttyTHS1 map_mode:=localize map:=$HOME/maps/room_2d.yaml

  # Sensors only (no Nav2)
  ros2 launch ob15_description nav_bringup.launch.py launch_navigation:=false

  # Wheel odom only (no IMU)
  ros2 launch ob15_description nav_bringup.launch.py imu_type:=none

  # UART BNO055 on CP2104 (when /dev/ttyUSB* appears)
  ros2 launch ob15_description nav_bringup.launch.py \\
    bno055_params_file:=$(ros2 pkg prefix ob15_description)/share/ob15_description/config/bno055_uart.yaml

PC1 (RViz only):
  ros2 launch ob15_description display.launch.py
  # (bob_1's rviz_slam.launch.py is archived; use display.launch.py, or restore it
  # from archive/bob_1 if you need its remote-RViz preset specifically.)
"""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    ob15_share = get_package_share_directory("ob15_description")
    safety_share = get_package_share_directory("robot_safety")

    default_rtab_db = str(Path.home() / "ros_maps" / "rtabmap_ob15.db")
    robot_launch = os.path.join(ob15_share, "launch", "robot_nav.launch.py")
    navigation_launch = os.path.join(ob15_share, "launch", "navigation.launch.py")
    safety_launch = os.path.join(safety_share, "launch", "safety.launch.py")
    default_nav2 = os.path.join(ob15_share, "config", "nav2_params.yaml")
    default_bno = os.path.join(ob15_share, "config", "bno055_params.yaml")
    default_rl = os.path.join(ob15_share, "config", "robot_localization.yaml")
    default_motors = os.path.join(ob15_share, "config", "ob15_motors.yaml")
    default_kin = os.path.join(ob15_share, "config", "ob15_kinematics.yaml")
    default_home_pose = os.path.join(ob15_share, "config", "home_pose.yaml")

    def launch_setup(context, *args, **kwargs):
        imu_type = LaunchConfiguration("imu_type").perform(context).strip().lower()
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
        if imu_type in ("none", "false", "0", "no", ""):
            actions.append(
                LogInfo(
                    msg="[ob15] nav_bringup: imu_type:=none — wheel odometry only.",
                ),
            )
        elif imu_type == "bno055":
            actions.append(
                LogInfo(
                    msg="[ob15] nav_bringup: BNO055 + EKF (default for OB15 hardware).",
                ),
            )

        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(robot_launch),
                launch_arguments={
                    "use_mock_arm_hardware": LaunchConfiguration("use_mock_arm_hardware"),
                    "use_mock_gripper_hardware": LaunchConfiguration("use_mock_gripper_hardware"),
                    "finger_mesh_variant": LaunchConfiguration("finger_mesh_variant"),
                    "motors_config": LaunchConfiguration("motors_config"),
                    "kinematics_config": LaunchConfiguration("kinematics_config"),
                    "publish_kiwi_tf": LaunchConfiguration("publish_kiwi_tf"),
                    "imu_type": LaunchConfiguration("imu_type"),
                    "wheel_odom_only": LaunchConfiguration("wheel_odom_only"),
                    "lidar_frame_id": LaunchConfiguration("lidar_frame_id"),
                    "bno055_params_file": LaunchConfiguration("bno055_params_file"),
                    "robot_localization_config": LaunchConfiguration("robot_localization_config"),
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
            rtabmap_launch_py = os.path.join(ob15_share, "launch", "rtabmap_mapping.launch.py")
            wait_imu_rtab = "true" if imu_type not in ("none", "false", "0", "no", "") else "false"
            imu_topic = "/bno055/imu" if imu_type == "bno055" else "/imu"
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
                                "imu_topic": imu_topic,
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
                        package="ob15_description",
                        executable="rtabmap_map_keepalive.py",
                        name="rtabmap_map_keepalive",
                        output="log",
                    )
                )

        use_safety = LaunchConfiguration("use_safety").perform(context).strip().lower() in (
            "true",
            "1",
            "yes",
        )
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
        skip_nav_slam_conflict = use_rtabmap and launch_nav and map_mode == "slam" and not map_file
        if skip_nav_slam_conflict:
            print(
                "[ob15] use_rtabmap:=true: skipping navigation.launch (slam_toolbox conflicts with RTAB-Map).",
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

            use_go_home = LaunchConfiguration("use_go_home").perform(context).strip().lower() in (
                "true",
                "1",
                "yes",
            )
            if use_go_home:
                actions.append(
                    Node(
                        package="ob15_description",
                        executable="go_home_node.py",
                        name="go_home_node",
                        output="log",
                        parameters=[{"home_pose_file": LaunchConfiguration("home_pose_file")}],
                    )
                )
        return actions

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_mock_arm_hardware",
                default_value="true",
                description="Passed through to ob15.xacro via robot_nav.launch.py -- keep "
                "true (see bringup.launch.py)",
            ),
            DeclareLaunchArgument(
                "use_mock_gripper_hardware",
                default_value="true",
                description="Passed through to ob15.xacro via robot_nav.launch.py",
            ),
            DeclareLaunchArgument(
                "finger_mesh_variant",
                default_value="detailed",
                description="Passed through to ob15.xacro: detailed | simple | new",
            ),
            DeclareLaunchArgument("motors_config", default_value=default_motors),
            DeclareLaunchArgument("kinematics_config", default_value=default_kin),
            DeclareLaunchArgument("publish_kiwi_tf", default_value="true"),
            DeclareLaunchArgument(
                "imu_type",
                default_value="bno055",
                description="bno055 (OB15 default) | icm20948 | none",
            ),
            DeclareLaunchArgument(
                "wheel_odom_only",
                default_value="false",
                description="Skip BNO055/EKF; use kiwi wheel odom TF only",
            ),
            DeclareLaunchArgument(
                "lidar_frame_id",
                default_value="lidar",
                description="LD06 scan frame_id (must match ob15.xacro's lidar <link> name)",
            ),
            DeclareLaunchArgument("bno055_params_file", default_value=default_bno),
            DeclareLaunchArgument("robot_localization_config", default_value=default_rl),
            DeclareLaunchArgument("imu_i2c_bus", default_value="7"),
            DeclareLaunchArgument("imu_i2c_address", default_value="104"),
            DeclareLaunchArgument("imu_frame_id", default_value="imu"),
            DeclareLaunchArgument("imu_pub_rate", default_value="50"),
            DeclareLaunchArgument("imu_use_mag", default_value="false"),
            DeclareLaunchArgument("use_lidar", default_value="true"),
            DeclareLaunchArgument("lidar_port", default_value="/dev/ttyTHS1"),
            DeclareLaunchArgument("laser_scan_dir", default_value="true"),
            DeclareLaunchArgument("use_realsense", default_value="true"),
            DeclareLaunchArgument("realsense_serial", default_value=""),
            DeclareLaunchArgument("realsense_pointcloud", default_value="true"),
            DeclareLaunchArgument("use_rtabmap", default_value="false"),
            DeclareLaunchArgument("rtabmap_database_path", default_value=default_rtab_db),
            DeclareLaunchArgument("rtabmap_args", default_value=""),
            DeclareLaunchArgument("rtabmap_viz", default_value="false"),
            DeclareLaunchArgument("rtabmap_frame_id", default_value="base_link"),
            DeclareLaunchArgument("rtabmap_map_keepalive", default_value="true"),
            DeclareLaunchArgument("rtabmap_sync_realsense", default_value="true"),
            DeclareLaunchArgument("rtabmap_start_delay", default_value="2.0"),
            DeclareLaunchArgument("rtabmap_wait_for_transform", default_value="1.0"),
            DeclareLaunchArgument("launch_navigation", default_value="true"),
            DeclareLaunchArgument("map_mode", default_value="slam"),
            DeclareLaunchArgument("map", default_value=""),
            DeclareLaunchArgument("nav2_params_file", default_value=default_nav2),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument("amcl_set_initial_pose", default_value="true"),
            DeclareLaunchArgument("amcl_initial_x", default_value="0.0"),
            DeclareLaunchArgument("amcl_initial_y", default_value="0.0"),
            DeclareLaunchArgument("amcl_initial_yaw", default_value="0.0"),
            DeclareLaunchArgument("initial_pose_robot_time_bridge", default_value="true"),
            DeclareLaunchArgument(
                "use_go_home",
                default_value="true",
                description="Start go_home_node (~/go_home, ~/cancel Trigger services "
                "that send Nav2 to config/home_pose.yaml). Only started when "
                "launch_navigation:=true.",
            ),
            DeclareLaunchArgument("home_pose_file", default_value=default_home_pose),
            DeclareLaunchArgument("use_safety", default_value="true"),
            DeclareLaunchArgument("use_estop", default_value="true"),
            DeclareLaunchArgument("use_safety_monitor", default_value="false"),
            DeclareLaunchArgument("safety_max_linear_vel", default_value="0.3"),
            DeclareLaunchArgument("safety_max_angular_vel", default_value="1.0"),
            OpaqueFunction(function=launch_setup),
        ]
    )
