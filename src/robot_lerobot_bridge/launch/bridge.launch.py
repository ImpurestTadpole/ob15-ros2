"""
bridge.launch.py — launch the LeRobot ZMQ bridge node.

Typically included by skill_executor or called independently when the
full system is running (bob_1/bringup.launch.py already up).

Example:
    ros2 launch robot_lerobot_bridge bridge.launch.py
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory("robot_lerobot_bridge")
    params = os.path.join(pkg, "config", "bridge_params.yaml")

    bridge_node = Node(
        package="robot_lerobot_bridge",
        executable="bridge_node",
        name="lerobot_bridge_node",
        parameters=[params],
        output="screen",
    )

    return LaunchDescription([bridge_node])
