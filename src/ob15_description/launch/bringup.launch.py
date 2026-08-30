"""
bringup.launch.py  —  OB15 arms / lift / grippers (ros2_control only)

For autonomous navigation (LiDAR, BNO055, Nav2, real wheels) use
nav_bringup.launch.py instead -- run both together for the full robot:
  ros2 launch ob15_description nav_bringup.launch.py
  ros2 launch ob15_description bringup.launch.py

Starts:
  • robot_state_publisher  — publishes TF from xacro URDF
  • ros2_control_node      — loads hardware interfaces (mock or real)
  • controller spawners:
      joint_state_broadcaster    (always active)
      left_arm_controller        (active on start)
      right_arm_controller       (active on start)
      left_gripper_controller    (active on start)
      right_gripper_controller   (active on start)
      head_controller            (active on start)
      gantry_controller          (active on start)

No wheel controller here -- real wheels are driven by sts3215_control's standalone
sts3215_node via nav_bringup.launch.py/robot_nav.launch.py, not ros2_control (see
ob15_controllers.yaml). Arms/head/gantry have no real ros2_control plugin either
(use_mock_arm_hardware should stay true); the real robot's arms/head/gantry are
driven directly by LeRobot. Only the gripper has a real plugin (pinc_open_driver).

Usage:
  # Mock hardware (default — safe for desktop testing)
  ros2 launch ob15_description bringup.launch.py

  # Real gripper hardware, arms still mock (arms have no real plugin -- see above)
  ros2 launch ob15_description bringup.launch.py \\
    use_mock_gripper_hardware:=false \\
    left_gripper_port:=/dev/pinc-gripper-left \\
    right_gripper_port:=/dev/pinc-gripper-right \\
    left_gripper_servo_id:=6 \\
    right_gripper_servo_id:=7
"""

import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory("ob15_description")
    xacro_file      = os.path.join(pkg_share, "urdf",   "ob15.xacro")
    controllers_file = os.path.join(pkg_share, "config", "ob15_controllers.yaml")

    # ── Args ──────────────────────────────────────────────────────────────
    # Arms/gantry/head/wheels have no real ros2_control plugin (see ob15.xacro) --
    # this should stay true; it exists for RViz/MoveIt preview only. The real
    # arms/head/gantry are driven directly by LeRobot, real wheels by sts3215_node.
    use_mock_arm_hardware_arg = DeclareLaunchArgument(
        "use_mock_arm_hardware",
        default_value="true",
        description="Use mock_components/GenericSystem for arms/gantry/head/wheels "
        "(no real plugin exists -- leave true; see ob15.xacro)",
    )
    # PincOpen DOES have a real plugin (pinc_open_driver/PincOpenDriver) -- independent
    # of use_mock_arm_hardware, so the gripper can run for real while arms stay mock.
    use_mock_gripper_hardware_arg = DeclareLaunchArgument(
        "use_mock_gripper_hardware",
        default_value="true",
        description="false = real pinc_open_driver/PincOpenDriver plugin for both grippers",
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
    ob15_hardware_plugin_arg = DeclareLaunchArgument(
        "ob15_hardware_plugin",
        default_value="ob15_hardware/Ob15SystemHardware",
        description="ros2_control plugin for arms/gantry/head/wheels when "
        "use_mock_arm_hardware:=false (does not exist yet -- see ob15.xacro)",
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
    start_robot_state_publisher_arg = DeclareLaunchArgument(
        "start_robot_state_publisher",
        default_value="true",
        description="Set false when composing under full_bringup.launch.py, which already "
        "starts one robot_state_publisher from the same xacro (avoids two nodes named "
        "'robot_state_publisher' publishing TF/robot_description at once)",
    )

    # ── robot_description from xacro ─────────────────────────────────────
    robot_description_content = Command([
        "xacro ", xacro_file,
        " use_mock_arm_hardware:=",     LaunchConfiguration("use_mock_arm_hardware"),
        " use_mock_gripper_hardware:=", LaunchConfiguration("use_mock_gripper_hardware"),
        " ob15_hardware_plugin:=",   LaunchConfiguration("ob15_hardware_plugin"),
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
    robot_description_param = {
        "robot_description": ParameterValue(robot_description_content, value_type=str)
    }

    # ── robot_state_publisher ─────────────────────────────────────────────
    # Conditional: see start_robot_state_publisher_arg above.
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[robot_description_param],
        condition=IfCondition(LaunchConfiguration("start_robot_state_publisher")),
    )

    # ── ros2_control_node ─────────────────────────────────────────────────
    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        name="controller_manager",
        output="screen",
        parameters=[
            robot_description_param,
            controllers_file,
        ],
    )

    # ── Controller spawner helper ─────────────────────────────────────────
    def spawner(controller_name, *, active=True):
        args = [controller_name]
        if not active:
            args += ["--inactive"]
        return Node(
            package="controller_manager",
            executable="spawner",
            arguments=args,
            output="screen",
        )

    # Broadcaster must be first — arms/head/grippers depend on joint states
    joint_state_broadcaster_spawner = spawner("joint_state_broadcaster")

    # Arm, gripper, head, gantry controllers (no wheel controller -- see ob15_controllers.yaml)
    left_arm_spawner          = spawner("left_arm_controller")
    right_arm_spawner         = spawner("right_arm_controller")
    left_gripper_spawner      = spawner("left_gripper_controller")
    right_gripper_spawner     = spawner("right_gripper_controller")
    head_spawner              = spawner("head_controller")
    gantry_spawner            = spawner("gantry_controller")

    # Spawn arm/gripper/head controllers only after joint_state_broadcaster spawner exits
    delay_controllers = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[
                left_arm_spawner,
                right_arm_spawner,
                left_gripper_spawner,
                right_gripper_spawner,
                head_spawner,
                gantry_spawner,
            ],
        )
    )

    return LaunchDescription([
        use_mock_arm_hardware_arg,
        use_mock_gripper_hardware_arg,
        left_gripper_port_arg,
        right_gripper_port_arg,
        left_servo_id_arg,
        right_servo_id_arg,
        left_gripper_offset_xyz_arg,
        right_gripper_offset_xyz_arg,
        left_gripper_offset_rpy_arg,
        right_gripper_offset_rpy_arg,
        ob15_hardware_plugin_arg,
        finger_mesh_variant_arg,
        gripper_open_position_arg,
        start_robot_state_publisher_arg,
        robot_state_publisher_node,
        ros2_control_node,
        joint_state_broadcaster_spawner,
        delay_controllers,
    ])
