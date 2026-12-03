"""
moveit_live.launch.py — OB15 MoveIt2 view against the REAL, already-running robot.

demo.launch.py is a self-contained sandbox: it starts its OWN robot_state_publisher
and mock ros2_control hardware, so its RViz always shows whatever MoveIt last
commanded -- never the physical robot. This launch file is the opposite: it starts
NOTHING that publishes robot_description/TF/joint_states itself. It only starts
move_group + RViz, and lets them subscribe to the /joint_states and /tf that the
REAL robot's own launch files (nav_bringup.launch.py for wheels/head, bringup.launch.py
for grippers) are already publishing.

Why this needs to exist (found live on this robot 2026-09-28): running
display.launch.py or demo.launch.py AT THE SAME TIME as nav_bringup.launch.py puts
TWO independent robot_state_publisher nodes (and, for display.launch.py, a
joint_state_publisher_gui too) on the same unnamespaced /tf and /joint_states as the
real robot's own robot_state_publisher. tf2 only tolerates one publisher per parent
frame -- with two robot_state_publisher instances both broadcasting base_link's
subtree, RViz's displayed pose becomes an unpredictable mix of the real feedback and
whatever the second instance's fallback/GUI-slider joint values are. This is the most
likely explanation for "RViz doesn't match the real robot": there wasn't one MoveIt
bug to fix, there were two robot models fighting over one TF tree.

Real-feedback coverage today (2026-09-28): head_pan_joint/head_tilt_joint only, via
head_feedback_node (see robot_nav.launch.py, config/ob15_head_feedback_motors.yaml).
Left/right arm, gripper, and gantry joints have NO real feedback source yet -- they
still fall back to plain joint_state_publisher's static defaults (0.0), so this
launch file's RViz will correctly track head motion but will NOT reflect real arm
position until an analogous feedback node exists for the arm buses. Extending
sts3215_node to publish read-only feedback for motors sharing a bus that's already in
a different operating_mode (e.g. left arm IDs 1-6 sharing ttyACM0 with the wheels'
"wheel"-mode IDs 7-9) needs a driver change, not just a new config -- out of scope
here. The right arm (ttyACM1, alongside the head) could be added today by widening
ob15_head_feedback_motors.yaml's motor_ids/joint_names/operating_mode="servo" list to
include right_arm_joint_1..5 + right_pinc_open_gripper + gantry_axis (ID 9) in that
same sts3215_node instance, since all of those are already "servo" mode on that bus.

Usage (run alongside an already-running real robot -- do NOT also run demo.launch.py
or display.launch.py at the same time, see above):
  ros2 launch ob15_description nav_bringup.launch.py
  # once that's up:
  ros2 launch ob15_moveit_config moveit_live.launch.py

The xacro args below MUST match whatever nav_bringup.launch.py/bringup.launch.py were
actually started with (use_mock_arm_hardware, use_mock_gripper_hardware,
finger_mesh_variant, ...) -- robot_description here is a SEPARATE xacro evaluation
from the live robot_state_publisher's, only kept in sync by both sides receiving the
same launch args. A mismatch (e.g. different finger_mesh_variant) won't break TF, but
will make MoveIt's collision/planning model disagree with what's rendered from the
real robot's own robot_state_publisher.
"""

import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, UnsetEnvironmentVariable
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# See demo.launch.py for why these are unset (VS Code snap sandbox env leaks that
# crash any Qt/GTK process, e.g. rviz2, if left set).
_SNAP_ENV_LEAKS = [
    "GTK_PATH", "GTK_EXE_PREFIX", "LOCPATH", "GSETTINGS_SCHEMA_DIR",
    "GIO_MODULE_DIR", "GTK_IM_MODULE_FILE", "XDG_DATA_HOME", "XDG_DATA_DIRS",
]

import yaml


def load_yaml(package_name, file_path):
    path = os.path.join(get_package_share_directory(package_name), file_path)
    with open(path) as f:
        return yaml.safe_load(f)


def load_ros_params_yaml(package_name, file_path, node_name=None):
    """See demo.launch.py for the full explanation -- flattens a standard ROS2
    params-file yaml (top-level ros__parameters wrapper) for passing directly as
    a Node's parameters=[...] entry."""
    raw = load_yaml(package_name, file_path)
    out = {}
    for key, val in raw.items():
        if isinstance(val, dict) and "ros__parameters" in val:
            params = val["ros__parameters"]
            if key in ("/**", node_name, f"/{node_name}"):
                out.update(params)
            else:
                out[key] = params
        else:
            out[key] = val
    return out


def generate_launch_description():
    ob15_share = get_package_share_directory("ob15_description")
    moveit_share = get_package_share_directory("ob15_moveit_config")
    xacro_file = os.path.join(ob15_share, "urdf", "ob15.xacro")

    use_mock_arm_hardware_arg = DeclareLaunchArgument(
        "use_mock_arm_hardware", default_value="true",
        description="Must match the value nav_bringup.launch.py/bringup.launch.py "
        "were started with -- see module docstring",
    )
    use_mock_gripper_hardware_arg = DeclareLaunchArgument(
        "use_mock_gripper_hardware", default_value="true",
        description="Must match the value bringup.launch.py was started with",
    )
    finger_mesh_variant_arg = DeclareLaunchArgument(
        "finger_mesh_variant", default_value="detailed",
        description="Must match the value the real robot's launch was started with",
    )
    # No world frame to publish: ob15.srdf's virtual_joint floats base_link under
    # "odom" and move_group reads it from the live odom->base_link TF (EKF). The old
    # fixed world->base_link joint plus a static world frame put the robot model at
    # the origin while TF-placed obstacles (octomap) landed at the robot's real pose.
    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz", default_value="true",
        description="false = move_group only, no RViz -- for running move_group on the "
        "Jetson (see README's 'Running on the Jetson Orin Nano Super') while pointing a "
        "separately-launched RViz at it from a dev PC on the same ROS_DOMAIN_ID, or for "
        "headless testing on a machine with no display.",
    )
    execute_arg = DeclareLaunchArgument(
        "execute", default_value="false",
        description="true = MoveIt Execute moves the REAL arms/head (starts "
        "ob15_trajectory_controller). Needs nav_bringup running (it owns the servo buses).",
    )
    goal_tolerance_arg = DeclareLaunchArgument(
        "goal_tolerance", default_value="0.08",
        description="rad; ob15_trajectory_controller succeeds once every joint is this close "
        "to the final point (servo steady-state error under load is ~0.05 rad)",
    )
    use_octomap_arg = DeclareLaunchArgument(
        "use_octomap", default_value="true",
        description="Feed the head RealSense cloud into MoveIt's octomap (config/sensors_3d.yaml)",
    )
    octomap_frame_arg = DeclareLaunchArgument(
        "octomap_frame", default_value="odom",
        description="World-fixed frame the octomap is stored in. Must not be base_link "
        "(the map would move with the robot and smear while driving).",
    )
    octomap_resolution_arg = DeclareLaunchArgument(
        "octomap_resolution", default_value="0.02",
        description="Octomap voxel size in m (arm-scale obstacles; Nav2's voxel layer uses 0.10)",
    )

    # ── robot_description (planning/visual model only -- NOT published as TF here) ──
    robot_description_content = Command([
        "xacro ", xacro_file,
        " use_mock_arm_hardware:=", LaunchConfiguration("use_mock_arm_hardware"),
        " use_mock_gripper_hardware:=", LaunchConfiguration("use_mock_gripper_hardware"),
        " finger_mesh_variant:=", LaunchConfiguration("finger_mesh_variant"),
    ])
    robot_description = {
        "robot_description": ParameterValue(robot_description_content, value_type=str)
    }

    robot_description_semantic = {
        "robot_description_semantic": ParameterValue(
            open(os.path.join(moveit_share, "config", "ob15.srdf")).read(),
            value_type=str,
        )
    }

    kinematics_yaml = load_yaml("ob15_moveit_config", "config/kinematics.yaml")
    ompl_yaml = load_yaml("ob15_moveit_config", "config/ompl_planning.yaml")
    joint_limits_yaml = load_yaml("ob15_moveit_config", "config/joint_limits.yaml")
    moveit_controllers_params = load_ros_params_yaml(
        "ob15_moveit_config", "config/moveit_controllers.yaml", node_name="move_group"
    )

    planning_pipeline_config = {
        "planning_pipelines": ["ompl"],
        "default_planning_pipeline": "ompl",
        "ompl": ompl_yaml,
    }

    # Real execution: with execute:=true, scripts/ob15_trajectory_controller.py serves
    # left_arm_controller/right_arm_controller/head_controller by streaming targets to
    # the sts3215_node instances that own the buses. With execute:=false (default)
    # nothing serves those actions and Execute fails cleanly without moving anything.
    # Start tolerance 0.05 rad: arm feedback is 10 Hz and ~0.1 deg quantised, 0.01 rad
    # rejected good trajectories. Goal margin 4.0 s covers the controller's own settle
    # window (goal_time_tolerance 3.0) so MoveIt doesn't cancel a converging move.
    trajectory_execution = {
        "moveit_manage_controllers": True,
        "trajectory_execution.allowed_execution_duration_scaling": 1.2,
        "trajectory_execution.allowed_goal_duration_margin": 4.0,
        "trajectory_execution.allowed_start_tolerance": 0.05,
    }

    trajectory_controller_node = Node(
        package="ob15_moveit_config",
        executable="ob15_trajectory_controller.py",
        name="ob15_trajectory_controller",
        output="screen",
        # 0.05 rad was tighter than the STS3215 elbow sag under gravity (left elbow
        # settled 0.05 rad short on 2026-12-02) -- match start_tolerance (0.08).
        parameters=[{"goal_tolerance": ParameterValue(
            LaunchConfiguration("goal_tolerance"), value_type=float)}],
        condition=IfCondition(LaunchConfiguration("execute")),
    )

    planning_scene_monitor_parameters = {
        "publish_planning_scene": True,
        "publish_geometry_updates": True,
        "publish_state_updates": True,
        "publish_transforms_updates": True,
    }


    octomap_params = {
        "octomap_frame": LaunchConfiguration("octomap_frame"),
        "octomap_resolution": ParameterValue(
            LaunchConfiguration("octomap_resolution"), value_type=float
        ),
    }

    def make_move_group(sensors):
        return Node(
            package="moveit_ros_move_group",
            executable="move_group",
            output="screen",
            parameters=[
                robot_description,
                robot_description_semantic,
                kinematics_yaml,
                planning_pipeline_config,
                trajectory_execution,
                moveit_controllers_params,
                planning_scene_monitor_parameters,
                {"robot_description_planning": joint_limits_yaml},
                octomap_params,
                *sensors,
            ],
            condition=IfCondition(PythonExpression(
                ["'", LaunchConfiguration("use_octomap"), "' == '" + ("true" if sensors else "false") + "'"]
            )),
        )

    sensors_yaml = load_yaml("ob15_moveit_config", "config/sensors_3d.yaml")
    move_group_nodes = [make_move_group([sensors_yaml]), make_move_group([])]

    rviz_config = os.path.join(moveit_share, "config", "moveit.rviz")
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        output="screen",
        arguments=["-d", rviz_config] if os.path.isfile(rviz_config) else [],
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics_yaml,
            planning_pipeline_config,
        ],
        condition=IfCondition(LaunchConfiguration("use_rviz")),
    )

    return LaunchDescription([
        *[UnsetEnvironmentVariable(name) for name in _SNAP_ENV_LEAKS],
        use_mock_arm_hardware_arg,
        use_mock_gripper_hardware_arg,
        finger_mesh_variant_arg,
        use_rviz_arg,
        execute_arg,
        goal_tolerance_arg,
        use_octomap_arg,
        trajectory_controller_node,
        octomap_frame_arg,
        octomap_resolution_arg,
        *move_group_nodes,
        rviz_node,
    ])
