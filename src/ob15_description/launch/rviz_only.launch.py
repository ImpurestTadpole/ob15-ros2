"""
rviz_only.launch.py — RViz viewer for PC1, with NOTHING that competes with the
real robot's own TF/robot_description/joint_states.

This replaces display.launch.py for the "PC1 (RViz only)" workflow that
nav_bringup.launch.py's docstring used to point at. display.launch.py is NOT
RViz-only despite its name and intended use here -- it starts its own
robot_state_publisher (re-evaluating the xacro locally) and a
joint_state_publisher_gui, both of which publish to the same unnamespaced
/tf, /robot_description, and /joint_states that the real robot's own
nav_bringup.launch.py is already publishing on the Jetson. Two
robot_state_publisher instances on one DDS domain, each on a different
machine with its own clock, is what produced the observed PC1 symptoms:
"Message Filter dropping message ... discarding message because the queue is
full" and "Lookup would require extrapolation into the future" -- both
classic signs of two TF/robot_description sources racing each other with
mismatched clocks, not a real network or Jetson-side robot bug.

This launch file starts ONLY rviz2. It works because ob15.rviz's RobotModel
display is already configured with Description Source: Topic (not File), so
it reads /robot_description over the network from the Jetson's own
robot_state_publisher (transient-local QoS -- rviz2 gets the current value
immediately on connect, same as a late-joining subscriber always does for
that topic) instead of needing a local xacro evaluation of its own. Requires
matching ROS_DOMAIN_ID between PC1 and the Jetson, and reasonably
synchronized clocks between the two machines (see below) since TF lookups
are timestamp-sensitive.

If you still see "extrapolation into the future" after switching to this
launch file, that's very likely PC1/Jetson clock skew (no shared NTP/chrony
source) rather than anything in this package -- sync both machines' clocks
before assuming a code bug.

Usage (on PC1, with nav_bringup.launch.py already running on the Jetson,
same ROS_DOMAIN_ID):
  ros2 launch ob15_description rviz_only.launch.py
"""

import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("ob15_description")
    rviz_config = os.path.join(pkg_share, "config", "ob15.rviz")

    rviz2_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config] if os.path.isfile(rviz_config) else [],
    )

    return LaunchDescription([rviz2_node])
