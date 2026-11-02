"""
demo.launch.py — OB15 MoveIt2 demo (no real hardware)

Starts:
  robot_state_publisher — TF from ob15_description's ob15.xacro
  move_group            — MoveIt planning/execution node
  rviz2                 — pre-configured with the MotionPlanning display
  ros2_control_node      — controller_manager using ob15's mock hardware
                            (use_mock_arm_hardware:=true, the ob15.xacro
                            default) + spawners for the controllers MoveIt
                            can execute through (left_arm_controller,
                            right_arm_controller, head_controller,
                            joint_state_broadcaster) plus the position-topic
                            gripper/gantry controllers for completeness.

This mirrors ob15_description/launch/bringup.launch.py's controller set
(ob15_controllers.yaml) but adds move_group + the MoveIt-flavoured RViz
config on top, so you can drag the interactive markers and hit Plan/Execute
against the mock arms.

Usage:
  ros2 launch ob15_moveit_config demo.launch.py
"""

import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, UnsetEnvironmentVariable
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# VS Code's snap sandbox leaks GTK_PATH/LOCPATH/etc into any shell launched
# from an integrated terminal (or a session started under it, like this
# one). Those point at snap's bundled libs, which drag in a libpthread built
# against a different glibc than the system one -- any Qt/GTK process
# (rviz2, joint_state_publisher_gui) started with them set dies immediately
# with "symbol lookup error: ... undefined symbol: __libc_pthread_init".
# Unsetting them here means `ros2 launch ob15_moveit_config demo.launch.py`
# works regardless of what shell it's run from, instead of requiring the
# caller to `unset` these first.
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
    """Load a standard ROS2 params-file-formatted yaml (top-level keys are
    node names or "/**", each wrapping a ros__parameters block) into a flat
    dict suitable for passing directly as a Node's `parameters=[...]` entry.

    Passing such a file's *path* would let rclcpp do this stripping itself,
    but rclcpp's strict parser rejects any top-level key that ISN'T a
    ros__parameters-wrapped node name (see moveit_controllers.yaml's
    trailing /** block, needed for exactly this reason). Passing the raw
    yaml.safe_load() dict, unstripped, leaves the "ros__parameters" layer in
    place as a literal (wrong) parameter name segment. This does the same
    stripping rclcpp's file loader does, so the result works either way.
    """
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

    use_mock_hardware_arg = DeclareLaunchArgument(
        "use_mock_arm_hardware", default_value="true",
        description="See ob15.xacro -- must stay true until a real ob15_hardware plugin exists",
    )
    # false = headless (move_group only). Run RViz on PC1 instead of the Jetson;
    # moveit-ros-visualization isn't even installed on the Jetson.
    use_rviz_arg = DeclareLaunchArgument("use_rviz", default_value="true")

    # ── robot_description ────────────────────────────────────────────────
    robot_description_content = Command([
        "xacro ", xacro_file,
        " use_mock_arm_hardware:=", LaunchConfiguration("use_mock_arm_hardware"),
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

    trajectory_execution = {
        "moveit_manage_controllers": True,
        "trajectory_execution.allowed_execution_duration_scaling": 1.2,
        "trajectory_execution.allowed_goal_duration_margin": 0.5,
        "trajectory_execution.allowed_start_tolerance": 0.01,
    }

    planning_scene_monitor_parameters = {
        "publish_planning_scene": True,
        "publish_geometry_updates": True,
        "publish_state_updates": True,
        "publish_transforms_updates": True,
    }

    # ── nodes ─────────────────────────────────────────────────────────────
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[robot_description],
    )

    # ob15.srdf's virtual_joint floats base_link under "odom", read from TF. On the
    # real robot the EKF publishes odom->base_link; this sandbox has no base, so
    # pin it at the odom origin.
    static_world_tf_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        arguments=["--frame-id", "odom", "--child-frame-id", "base_link"],
    )

    move_group_node = Node(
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
        ],
    )

    rviz_config = os.path.join(moveit_share, "config", "moveit.rviz")
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        output="screen",
        arguments=["-d", rviz_config] if os.path.isfile(rviz_config) else [],
        condition=IfCondition(LaunchConfiguration("use_rviz")),
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics_yaml,
            planning_pipeline_config,
        ],
    )

    controller_manager_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[
            robot_description,
            os.path.join(ob15_share, "config", "ob15_controllers.yaml"),
        ],
        output="screen",
    )

    def spawner(name):
        return Node(
            package="controller_manager",
            executable="spawner",
            arguments=[name],
            output="screen",
        )

    # Spawners must run strictly one at a time, not just "not concurrently
    # with joint_state_broadcaster": any two spawner processes hammering
    # controller_manager's load_controller/configure_controller services at
    # the same moment causes service response timeouts and spurious "Failed
    # loading controller" errors (seen with 6 spawned together off a single
    # OnProcessExit -- only serializing against joint_state_broadcaster
    # wasn't enough). Chain the whole sequence one exit-handler at a time.
    controller_order = [
        "joint_state_broadcaster",
        "left_arm_controller",
        "right_arm_controller",
        "head_controller",
        "gantry_controller",
        "left_gripper_controller",
        "right_gripper_controller",
    ]

    first_spawner = spawner(controller_order[0])
    chained_actions = [first_spawner]
    previous = first_spawner
    for name in controller_order[1:]:
        next_spawner = spawner(name)
        chained_actions.append(
            RegisterEventHandler(
                OnProcessExit(target_action=previous, on_exit=[next_spawner])
            )
        )
        previous = next_spawner

    return LaunchDescription([
        *[UnsetEnvironmentVariable(name) for name in _SNAP_ENV_LEAKS],
        use_mock_hardware_arg,
        use_rviz_arg,
        robot_state_publisher_node,
        static_world_tf_node,
        controller_manager_node,
        *chained_actions,
        move_group_node,
        rviz_node,
    ])
