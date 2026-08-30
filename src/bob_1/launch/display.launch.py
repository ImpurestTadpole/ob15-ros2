"""
display.launch.py  –  Visualise Bob-1 in RViz2

Starts:
  • robot_state_publisher   – publishes TF from the URDF
  • joint_state_publisher_gui – GUI sliders to move the wheel joints
  • rviz2                   – 3-D visualisation

Usage:
  ros2 launch bob_1 display.launch.py
  ros2 launch bob_1 display.launch.py headless:=true   # SSH / no monitor (no Qt apps)

When headless:=true, only robot_state_publisher and joint_state_publisher run (no RViz,
no GUI). RViz can run on another machine with the same ROS_DOMAIN_ID.

SLAM / mapping: this launch loads config/bob_1.rviz whose Fixed Frame is base_link (robot-centric).
For slam_toolbox + Map + LaserScan use rviz_slam.launch.py instead so Fixed Frame
is map (world-fixed grid; robot moves on the map — TurtleBot-style).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("bob_1")
    urdf_path = os.path.join(pkg_share, "urdf", "bob_1.urdf")
    rviz_cfg = os.path.join(pkg_share, "config", "bob_1.rviz")

    with open(urdf_path, "r") as f:
        robot_description = f.read()

    headless_expr = PythonExpression(
        ["'", LaunchConfiguration("headless"), "' == 'true'"]
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "headless",
            default_value="false",
            description="If true, skip RViz and joint_state_publisher_gui (for SSH without display)",
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": robot_description}],
        ),
        Node(
            package="joint_state_publisher_gui",
            executable="joint_state_publisher_gui",
            name="joint_state_publisher_gui",
            output="screen",
            parameters=[{"robot_description": robot_description}],
            condition=UnlessCondition(headless_expr),
        ),
        Node(
            package="joint_state_publisher",
            executable="joint_state_publisher",
            name="joint_state_publisher",
            output="screen",
            parameters=[{"robot_description": robot_description}],
            condition=IfCondition(headless_expr),
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            arguments=["-d", rviz_cfg],
            condition=UnlessCondition(headless_expr),
        ),
    ])
