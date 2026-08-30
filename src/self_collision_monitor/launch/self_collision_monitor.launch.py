"""
self_collision_monitor.launch.py — standalone launch for the self-collision
checker, for use during normal bringup (not just the MoveIt RViz demo).

Loads robot_description (from ob15_description's xacro) and
robot_description_semantic (from ob15_moveit_config's SRDF) the same way
ob15_moveit_config/launch/demo.launch.py does, but without move_group/RViz
-- this is meant to run continuously alongside robot_safety's
safety_monitor, not as an interactive planning tool.

Usage:
  ros2 launch self_collision_monitor self_collision_monitor.launch.py

Add to bringup.launch.py once arms are attached (see robot_safety's own
safety_monitor.py docstring for the same "add when arms are attached"
guidance).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    ob15_share = get_package_share_directory("ob15_description")
    moveit_share = get_package_share_directory("ob15_moveit_config")
    xacro_file = os.path.join(ob15_share, "urdf", "ob15.xacro")

    use_mock_hardware_arg = DeclareLaunchArgument(
        "use_mock_arm_hardware", default_value="true",
        description="See ob15.xacro -- must stay true until a real ob15_hardware plugin exists",
    )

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

    self_collision_monitor_node = Node(
        package="self_collision_monitor",
        executable="self_collision_monitor_node",
        name="self_collision_monitor",
        output="screen",
        parameters=[robot_description, robot_description_semantic],
    )

    return LaunchDescription([
        use_mock_hardware_arg,
        self_collision_monitor_node,
    ])
