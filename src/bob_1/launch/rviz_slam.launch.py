"""
RViz for viewing slam_toolbox mapping from a second machine (e.g. PC1).

Requires the same ROS_DOMAIN_ID as the Jetson running bringup + slam.

Remote RViz notes:
  • Config uses Fixed Frame **map** so the Map display does not need TF map→odom at an old
    latched stamp (avoids "timestamp ... earlier than all data in transform cache").
  • **Clock sync is mandatory** when RViz runs on a different host than the robot: run chrony
    on Jetson + PC so offset stays sub‑ms (`chronyc tracking`). Without this, TF extrapolation
    and LaserScan ↔ map misalignment get worse during motion.
  • **Live** RealSense `/camera/.../points` is **disabled by default** in `bob_1_slam.rviz` for
    remote PCs (avoids Message Filter errors when clocks or DDS lag). Enable that display after
    chrony is good; use **RTAB-Map cloud_map** for the global 3D map.
  • Wired Ethernet reduces DDS jitter vs Wi‑Fi.
  • If /scan still shows extrapolation after clocks match, check ROS_DOMAIN_ID and that slam
    / Nav2 stay running on the Jetson.
  • RViz **Global Options → Fixed Frame** must stay **map** (saved in bob_1_slam.rviz). If you use
    **base_link** / **lidar_Link**, the map is drawn in the robot frame and appears to **spin with
    the robot** — same convention as TurtleBot mapping (world-fixed map frame).
  • Do not use display.launch.py + bob_1.rviz for SLAM; that preset is fixed to base_link.

Usage (use a real integer for the domain — do not paste angle brackets):
  export ROS_DOMAIN_ID=0
  source /opt/ros/humble/setup.bash
  source ~/ros2_ws/install/setup.bash
  ros2 launch bob_1 rviz_slam.launch.py

Shows slam /map plus Nav2 costmaps/plans when Jetson runs bringup + navigation.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory("bob_1")
    default_rviz = os.path.join(pkg, "config", "bob_1_slam.rviz")

    return LaunchDescription([
        LogInfo(
            msg=(
                "[bob_1] Remote RViz: PC clock must match the Jetson (sub-ms). Same ROS_DOMAIN_ID, "
                "wired LAN. Otherwise: TF extrapolation (lidar_Link→map), PointCloud2 queue full, or "
                "'timestamp … earlier than transform cache' on camera_depth_optical_frame (live cloud "
                "arrives stale vs TF). Fix chrony; preset disables live RealSense cloud by default — "
                "use RTAB-Map cloud_map + Map (RTAB-Map) for mapping view."
            )
        ),
        LogInfo(
            msg=(
                "[bob_1] chrony: Jetson `sudo apt install chrony` (sync to internet or LAN). "
                "On PC1 add `server <JETSON_IP> iburst` to /etc/chrony/chrony.conf (or both use "
                "the same pool NTP), `sudo systemctl restart chrony`, then `chronyc tracking` "
                "until System time / RMS offset ≪ 1 ms; compare `date +%s.%N` on both hosts."
            )
        ),
        DeclareLaunchArgument(
            "rviz_config",
            default_value=default_rviz,
            description="Path to RViz2 config (.rviz)",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            arguments=["-d", LaunchConfiguration("rviz_config")],
        ),
    ])
