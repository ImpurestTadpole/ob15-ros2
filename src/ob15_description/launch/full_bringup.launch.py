"""
full_bringup.launch.py — OB15 complete robot: base/nav/sensors + arms/grippers.

Single entry point combining nav_bringup.launch.py (wheels, LiDAR, IMU+EKF,
RealSense, Nav2, robot_safety) and bringup.launch.py (arms/head/gantry/grippers
ros2_control) into one command -- this is the OB15 equivalent of what the archived
bob_1's bringup.launch.py used to do as a single launch.

Only one robot_state_publisher is started (from nav_bringup.launch.py); bringup.launch.py
is included with start_robot_state_publisher:=false so both halves publish TF/joint
state from the exact same ob15.xacro instance instead of two competing nodes.

For most day-to-day work you may still prefer the two-terminal form (easier to
Ctrl-C and restart just one half without losing the other):
  ros2 launch ob15_description nav_bringup.launch.py
  ros2 launch ob15_description bringup.launch.py

Usage:
  # Full stack, mock arms/grippers (safe default -- desktop testing, RViz, MoveIt preview)
  ros2 launch ob15_description full_bringup.launch.py

  # Full stack, real hardware: real wheels/nav (always real via sts3215_node) +
  # real grippers. Arms/head/gantry stay mock -- no real ros2_control plugin exists
  # for them yet (see ob15.xacro); LeRobot drives them directly for policy execution.
  ros2 launch ob15_description full_bringup.launch.py \\
    use_mock_gripper_hardware:=false \\
    left_gripper_port:=/dev/pinc-gripper-left \\
    right_gripper_port:=/dev/pinc-gripper-right

  # Navigation-only, no arm/gripper ros2_control at all
  ros2 launch ob15_description full_bringup.launch.py start_arms:=false

  # Jetson wiring + saved map, RTAB-Map mapping session
  ros2 launch ob15_description full_bringup.launch.py \\
    lidar_port:=/dev/ttyTHS1 map_mode:=localize map:=$HOME/maps/room_2d.yaml
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    ob15_share = get_package_share_directory("ob15_description")
    nav_bringup_launch = os.path.join(ob15_share, "launch", "nav_bringup.launch.py")
    arms_bringup_launch = os.path.join(ob15_share, "launch", "bringup.launch.py")

    # When start_arms:=true, bringup.launch.py's joint_state_broadcaster already
    # publishes real /joint_states for head_pan/head_tilt/arms/grippers -- nav_bringup's
    # fallback joint_state_publisher (see robot_nav.launch.py) must stay off then, or the
    # two would double-publish /joint_states. When start_arms:=false, nothing else
    # provides those joint states, so the fallback is required to keep the TF chain from
    # base_link out to head_camera/RealSense connected (see robot_nav.launch.py's
    # publish_default_joint_states docstring for the full "unconnected TF trees" story).
    publish_default_joint_states = PythonExpression(
        ["'false' if '", LaunchConfiguration("start_arms"), "' == 'true' else 'true'"]
    )

    nav_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav_bringup_launch),
        launch_arguments={
            "use_mock_arm_hardware": LaunchConfiguration("use_mock_arm_hardware"),
            "use_mock_gripper_hardware": LaunchConfiguration("use_mock_gripper_hardware"),
            "finger_mesh_variant": LaunchConfiguration("finger_mesh_variant"),
            "publish_default_joint_states": publish_default_joint_states,
            # Real head feedback conflicts with bringup.launch.py's ros2_control the same way
            # the default-joint-states fallback does (double /joint_states publishers) --
            # same start_arms-derived condition applies.
            "publish_real_head_joint_states": publish_default_joint_states,
            "imu_type": LaunchConfiguration("imu_type"),
            "lidar_port": LaunchConfiguration("lidar_port"),
            "use_realsense": LaunchConfiguration("use_realsense"),
            "use_rtabmap": LaunchConfiguration("use_rtabmap"),
            "launch_navigation": LaunchConfiguration("launch_navigation"),
            "map_mode": LaunchConfiguration("map_mode"),
            "map": LaunchConfiguration("map"),
            "use_safety": LaunchConfiguration("use_safety"),
        }.items(),
    )

    arms_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(arms_bringup_launch),
        launch_arguments={
            "use_mock_arm_hardware": LaunchConfiguration("use_mock_arm_hardware"),
            "use_mock_gripper_hardware": LaunchConfiguration("use_mock_gripper_hardware"),
            "left_gripper_port": LaunchConfiguration("left_gripper_port"),
            "right_gripper_port": LaunchConfiguration("right_gripper_port"),
            "left_gripper_servo_id": LaunchConfiguration("left_gripper_servo_id"),
            "right_gripper_servo_id": LaunchConfiguration("right_gripper_servo_id"),
            "finger_mesh_variant": LaunchConfiguration("finger_mesh_variant"),
            "gripper_open_position": LaunchConfiguration("gripper_open_position"),
            # nav_bringup already started the one robot_state_publisher for this xacro.
            "start_robot_state_publisher": "false",
        }.items(),
        condition=IfCondition(LaunchConfiguration("start_arms")),
    )

    head_scan_on_recovery = Node(
        package="ob15_description",
        executable="head_scan_on_recovery.py",
        name="head_scan_on_recovery",
        output="log",
        # Needs head_controller (from bringup.launch.py) and Nav2's spin/backup/wait
        # behavior servers (from nav_bringup.launch.py) both up, hence gated on
        # both start_arms and launch_navigation.
        condition=IfCondition(LaunchConfiguration("use_head_scan_on_recovery")),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "start_arms",
                default_value="true",
                description="Include bringup.launch.py (arms/head/gantry/gripper "
                "ros2_control). false = navigation-only.",
            ),
            DeclareLaunchArgument(
                "use_mock_arm_hardware",
                default_value="true",
                description="See bringup.launch.py -- no real plugin exists, leave true",
            ),
            DeclareLaunchArgument(
                "use_mock_gripper_hardware",
                default_value="true",
                description="false = real pinc_open_driver/PincOpenDriver for both grippers",
            ),
            DeclareLaunchArgument("left_gripper_port", default_value="/dev/pinc-gripper-left"),
            DeclareLaunchArgument("right_gripper_port", default_value="/dev/pinc-gripper-right"),
            DeclareLaunchArgument("left_gripper_servo_id", default_value="6"),
            DeclareLaunchArgument("right_gripper_servo_id", default_value="7"),
            DeclareLaunchArgument("finger_mesh_variant", default_value="detailed"),
            DeclareLaunchArgument("gripper_open_position", default_value="-2.44"),
            DeclareLaunchArgument(
                "imu_type",
                default_value="bno055",
                description="bno055 (OB15 default) | icm20948 | none",
            ),
            DeclareLaunchArgument("lidar_port", default_value="/dev/ttyTHS1"),
            DeclareLaunchArgument("use_realsense", default_value="true"),
            DeclareLaunchArgument("use_rtabmap", default_value="false"),
            DeclareLaunchArgument("launch_navigation", default_value="true"),
            DeclareLaunchArgument("map_mode", default_value="slam"),
            DeclareLaunchArgument("map", default_value=""),
            DeclareLaunchArgument("use_safety", default_value="true"),
            DeclareLaunchArgument(
                "use_head_scan_on_recovery",
                default_value="true",
                description="Sweep head_tilt toward the floor when a Nav2 recovery "
                "behavior (spin/backup/wait) fires, so depth_cloud gets a fresh look "
                "at low obstacles (e.g. table legs) outside the fixed nav FOV. "
                "Requires start_arms:=true and launch_navigation:=true.",
            ),
            nav_bringup,
            arms_bringup,
            head_scan_on_recovery,
        ]
    )
