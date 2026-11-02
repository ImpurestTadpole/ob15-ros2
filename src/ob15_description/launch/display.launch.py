"""
display.launch.py  —  OB15 URDF visualisation (no hardware)

Starts:
  • robot_state_publisher  — publishes TF from xacro-generated URDF
  • joint_state_publisher_gui — slider GUI for all joints
  • rviz2 — pre-configured for RobotModel + TF + Grid

For desktop URDF/mesh preview ONLY -- do not run this alongside nav_bringup.launch.py
(locally or from another machine on the same ROS_DOMAIN_ID). Its robot_state_publisher
+ joint_state_publisher_gui both publish to the same unnamespaced /tf,
/robot_description, and /joint_states as the real robot's own nodes, and two
robot_state_publisher instances racing each other (especially across two machines'
clocks) is what produces symptoms like RViz's "Message Filter dropping message ...
queue is full" and "Lookup would require extrapolation into the future". For viewing
the real running robot from another machine, use rviz_only.launch.py instead.

Usage:
  ros2 launch ob15_description display.launch.py
  ros2 launch ob15_description display.launch.py use_mock_hardware:=false
"""

import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory("ob15_description")
    xacro_file = os.path.join(pkg_share, "urdf", "ob15.xacro")
    rviz_config = os.path.join(pkg_share, "config", "ob15.rviz")

    # ── Args ──────────────────────────────────────────────────────────────
    use_mock_hardware_arg = DeclareLaunchArgument(
        "use_mock_hardware",
        default_value="true",
        description="Use mock_components/GenericSystem for all hardware interfaces",
    )
    left_gripper_port_arg = DeclareLaunchArgument(
        "left_gripper_port",
        default_value="/dev/pinc-gripper-left",
        description="Serial port for left PincOpen gripper",
    )
    right_gripper_port_arg = DeclareLaunchArgument(
        "right_gripper_port",
        default_value="/dev/pinc-gripper-right",
        description="Serial port for right PincOpen gripper",
    )
    left_servo_id_arg = DeclareLaunchArgument(
        "left_gripper_servo_id",
        default_value="6",
        description="Servo ID for left PincOpen gripper",
    )
    right_servo_id_arg = DeclareLaunchArgument(
        "right_gripper_servo_id",
        default_value="7",
        description="Servo ID for right PincOpen gripper",
    )
    left_gripper_offset_xyz_arg = DeclareLaunchArgument(
        "left_gripper_kinematic_offset_xyz",
        default_value="0 0 0",
        description="Left: fine-tune PincOpen base_link in mount frame (metres)",
    )
    right_gripper_offset_xyz_arg = DeclareLaunchArgument(
        "right_gripper_kinematic_offset_xyz",
        default_value="0 0 0",
        description="Right: fine-tune PincOpen base_link in mount frame (metres)",
    )
    left_gripper_offset_rpy_arg = DeclareLaunchArgument(
        "left_gripper_kinematic_offset_rpy",
        default_value="0 0 0",
        description="Left: rotation offset mount → PincOpen base_link (rad)",
    )
    right_gripper_offset_rpy_arg = DeclareLaunchArgument(
        "right_gripper_kinematic_offset_rpy",
        default_value="0 0 0",
        description="Right: rotation offset mount → PincOpen base_link (rad)",
    )
    finger_mesh_variant_arg = DeclareLaunchArgument(
        "finger_mesh_variant",
        default_value="detailed",
        description="PincOpen finger visuals: detailed | simple | new",
    )
    gripper_open_position_arg = DeclareLaunchArgument(
        "gripper_open_position",
        default_value="-2.44",
        description="Default gripper joint (rad): -2.44 = open, 0 = closed",
    )

    # ── robot_description from xacro ─────────────────────────────────────
    robot_description_content = Command([
        "xacro ", xacro_file,
        " use_mock_hardware:=",      LaunchConfiguration("use_mock_hardware"),
        " left_gripper_port:=",      LaunchConfiguration("left_gripper_port"),
        " right_gripper_port:=",     LaunchConfiguration("right_gripper_port"),
        " left_gripper_servo_id:=",  LaunchConfiguration("left_gripper_servo_id"),
        " right_gripper_servo_id:=", LaunchConfiguration("right_gripper_servo_id"),
        " left_gripper_kinematic_offset_xyz:='", LaunchConfiguration("left_gripper_kinematic_offset_xyz"), "'",
        " right_gripper_kinematic_offset_xyz:='", LaunchConfiguration("right_gripper_kinematic_offset_xyz"), "'",
        " left_gripper_kinematic_offset_rpy:='", LaunchConfiguration("left_gripper_kinematic_offset_rpy"), "'",
        " right_gripper_kinematic_offset_rpy:='", LaunchConfiguration("right_gripper_kinematic_offset_rpy"), "'",
        " finger_mesh_variant:=", LaunchConfiguration("finger_mesh_variant"),
        " gripper_open_position:=", LaunchConfiguration("gripper_open_position"),
    ])
    robot_description = {
        "robot_description": ParameterValue(robot_description_content, value_type=str)
    }

    # ── Nodes ─────────────────────────────────────────────────────────────
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[robot_description],
    )

    joint_state_publisher_gui_node = Node(
        package="joint_state_publisher_gui",
        executable="joint_state_publisher_gui",
        name="joint_state_publisher_gui",
        output="screen",
        parameters=[
            robot_description,
            {
                "zeros": {
                    "left_pinc_open_gripper": -2.44,
                    "right_pinc_open_gripper": -2.44,
                }
            },
        ],
    )

    rviz2_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        # Use ob15.rviz if it exists, otherwise fall back to default
        arguments=["-d", rviz_config] if os.path.isfile(rviz_config) else [],
    )

    return LaunchDescription([
        use_mock_hardware_arg,
        left_gripper_port_arg,
        right_gripper_port_arg,
        left_servo_id_arg,
        right_servo_id_arg,
        left_gripper_offset_xyz_arg,
        right_gripper_offset_xyz_arg,
        left_gripper_offset_rpy_arg,
        right_gripper_offset_rpy_arg,
        finger_mesh_variant_arg,
        gripper_open_position_arg,
        robot_state_publisher_node,
        joint_state_publisher_gui_node,
        rviz2_node,
    ])
