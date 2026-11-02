"""
RTAB-Map 3D RGB-D SLAM for OB15 + Intel RealSense D435i.

Requires apt packages (Jetson / PC):
  sudo apt install ros-humble-rtabmap-launch ros-humble-rtabmap-ros

Uses topics aligned with realsense2_camera + ob15_description robot_nav.launch.py:
  • RGB:        /camera/camera/color/image_raw
  • Depth:      /camera/camera/aligned_depth_to_color/image_raw  (needs align_depth + sync on camera)
  • CameraInfo: /camera/camera/color/camera_info
  • Odometry:   /odom  (wheel encoders from kiwi_drive_node — visual odometry disabled)
  • LiDAR:      /scan  (LD06, fused by RTAB-Map for loop closure)

Run **after** the robot stack is up with RealSense publishing aligned depth.

**Integrated:**  ros2 launch ob15_description nav_bringup.launch.py use_rtabmap:=true rtabmap_viz:=false

**Standalone:** with bringup `launch_navigation:=false`, then:

  ros2 launch ob15_description rtabmap_mapping.launch.py

Optional: fresh DB each run:
  ros2 launch ob15_description rtabmap_mapping.launch.py rtabmap_args:='--delete_db_on_start'

Graph optimizer defaults to **g2o** (`rtabmap_optimizer_strategy:=1`). RTAB-Map uses
**0=TORO, 1=g2o, 2=GTSAM** — do not use 0 here (TORO ignores gravity/prior links from IMU and spams
OptimizerTORO warnings). GTSAM can still fail on ill-conditioned graphs; try g2o first.

Registration defaults to **planar motion** (`--Reg/Force3DoF true`): without this, RGB-D can optimize
full 6DoF and tilt **`map`**, so **`/scan` and `/rtabmap/cloud_map` look “vertical” in RViz** even when
the LD06 is mounted correctly. Override in `rtabmap_args` if you need 6DoF (e.g. drones).

Save 2D occupancy for Nav2 (grid from RTAB-Map). Two things that look right but aren't,
confirmed the hard way on real hardware:
  - The topic is /rtabmap/map, NOT /rtabmap/grid_map -- that name doesn't exist in this
    RTAB-Map version (check `ros2 topic list | grep -i map` if this ever drifts again).
  - save_map_timeout is typed double -- passing a bare integer (5000) is rejected outright
    ("is of type {double}, setting it to {integer} is not allowed"); it must be 5000.0.
  ros2 run nav2_map_server map_saver_cli -f ~/maps/rtabmap_2d -t /rtabmap/map \\
    --ros-args -p save_map_timeout:=5000.0

Shutdown RTAB-Map cleanly so ~/.ros or database_path is flushed.

See Intel RealSense × RTAB-Map notes in src/realsense-ros/guide.md (same workspace).

Do **not** run slam_toolbox + this launch together — both publish map→odom.
"""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import GroupAction
from launch.actions import IncludeLaunchDescription
from launch.actions import OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.substitutions import TextSubstitution
from launch_ros.actions import SetParametersFromFile


def _include_rtabmap_upstream(context, *args, **kwargs):
    """Merge user rtabmap_args with defaults: g2o optimizer + Reg/Force3DoF (planar robot)."""
    rtab_share = get_package_share_directory("rtabmap_launch")
    rtab_launch = os.path.join(rtab_share, "launch", "rtabmap.launch.py")

    user_args = LaunchConfiguration("rtabmap_args").perform(context).strip()
    opt = LaunchConfiguration("rtabmap_optimizer_strategy").perform(context).strip() or "1"

    merged = user_args
    if "Optimizer/Strategy" not in user_args:
        suffix = f"--Optimizer/Strategy {opt}"
        merged = f"{merged} {suffix}".strip() if merged else suffix
    # Ground robot: keep registration + graph in x,y,yaw so map Z stays “up” (avoids vertical scans).
    if "Reg/Force3DoF" not in user_args:
        merged = f"{merged} --Reg/Force3DoF true".strip()

    forwarded = {
        "rgb_topic": LaunchConfiguration("rgb_topic"),
        "depth_topic": LaunchConfiguration("depth_topic"),
        "camera_info_topic": LaunchConfiguration("camera_info_topic"),
        "frame_id": LaunchConfiguration("frame_id"),
        "odom_topic": LaunchConfiguration("odom_topic"),
        "visual_odometry": LaunchConfiguration("visual_odometry"),
        "subscribe_scan": LaunchConfiguration("subscribe_scan"),
        "scan_topic": LaunchConfiguration("scan_topic"),
        "database_path": LaunchConfiguration("database_path"),
        "approx_sync": LaunchConfiguration("approx_sync"),
        "approx_sync_max_interval": LaunchConfiguration("approx_sync_max_interval"),
        "qos": LaunchConfiguration("qos"),
        "qos_image": LaunchConfiguration("qos_image"),
        "qos_camera_info": LaunchConfiguration("qos_camera_info"),
        "qos_odom": LaunchConfiguration("qos_odom"),
        "qos_scan": LaunchConfiguration("qos_scan"),
        "wait_imu_to_init": LaunchConfiguration("wait_imu_to_init"),
        "odom_sensor_sync": LaunchConfiguration("odom_sensor_sync"),
        "wait_for_transform": LaunchConfiguration("wait_for_transform"),
        "rtabmap_viz": LaunchConfiguration("rtabmap_viz"),
        "rviz": LaunchConfiguration("rviz"),
        "localization": LaunchConfiguration("localization"),
        "rtabmap_args": TextSubstitution(text=merged),
        "imu_topic": LaunchConfiguration("imu_topic"),
    }

    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(rtab_launch),
            launch_arguments=forwarded.items(),
        )
    ]


def generate_launch_description():
    default_db = str(Path.home() / "ros_maps" / "rtabmap_ob15.db")
    ob15_share = get_package_share_directory("ob15_description")
    rtabmap_ros_params = os.path.join(ob15_share, "config", "rtabmap_ob15_ros_params.yaml")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "database_path",
                default_value=default_db,
                description="RTAB-Map SQLite database (3D map + graph); parent dir should exist",
            ),
            DeclareLaunchArgument(
                "rgb_topic",
                default_value="/camera/camera/color/image_raw",
                description="RGB image (RealSense color sensor)",
            ),
            DeclareLaunchArgument(
                "depth_topic",
                default_value="/camera/camera/aligned_depth_to_color/image_raw",
                description="Depth aligned to color (requires align_depth.enable on camera)",
            ),
            DeclareLaunchArgument(
                "camera_info_topic",
                default_value="/camera/camera/color/camera_info",
            ),
            DeclareLaunchArgument(
                "frame_id",
                default_value="base_link",
                description="Robot base frame (matches /odom → base_link from wheel odometry)",
            ),
            DeclareLaunchArgument(
                "odom_topic",
                default_value="/odom",
                description="Wheel odometry topic (rgbd_odometry node is off)",
            ),
            DeclareLaunchArgument(
                "visual_odometry",
                default_value="false",
                description="If true, starts rgbd_odometry (conflicts with wheel /odom TF — keep false for OB15)",
            ),
            DeclareLaunchArgument(
                "subscribe_scan",
                default_value="true",
                description="Fuse LD06 /scan for loop closure",
            ),
            DeclareLaunchArgument(
                "scan_topic",
                default_value="/scan",
            ),
            DeclareLaunchArgument(
                "approx_sync",
                default_value="true",
            ),
            DeclareLaunchArgument(
                "approx_sync_max_interval",
                default_value="0.05",
            ),
            DeclareLaunchArgument(
                "qos",
                default_value="2",
                description="0=default, 1=reliable, 2=best effort (matches camera)",
            ),
            DeclareLaunchArgument(
                "qos_image",
                default_value="2",
            ),
            DeclareLaunchArgument(
                "qos_camera_info",
                default_value="2",
            ),
            DeclareLaunchArgument(
                "qos_odom",
                default_value="2",
            ),
            DeclareLaunchArgument(
                "qos_scan",
                default_value="2",
            ),
            DeclareLaunchArgument(
                "wait_imu_to_init",
                default_value="true",
                description="Wait for IMU before RTAB-Map starts (Madgwick publishes /imu). Set false if running without IMU.",
            ),
            DeclareLaunchArgument(
                "imu_topic",
                default_value="/imu",
                description="Filtered IMU topic from imu_filter_madgwick (remapped from imu/data)",
            ),
            DeclareLaunchArgument(
                "odom_sensor_sync",
                default_value="true",
            ),
            DeclareLaunchArgument(
                "wait_for_transform",
                default_value="1.0",
                description="Seconds to wait for odom→base_link TF when converting sensor data (upstream default 0.2 is tight after EKF startup)",
            ),
            DeclareLaunchArgument(
                "rtabmap_viz",
                default_value="true",
                description="RTAB-Map standalone GUI",
            ),
            DeclareLaunchArgument(
                "rviz",
                default_value="false",
                description="Upstream RViz preset (see display.launch.py or bob_1 rviz_slam.launch.py (archived) on PC1 instead)",
            ),
            DeclareLaunchArgument(
                "localization",
                default_value="false",
                description="Load database_path for localization only (after mapping)",
            ),
            DeclareLaunchArgument(
                "rtabmap_args",
                default_value="",
                description='Extra RTAB-Map flags, e.g. --delete_db_on_start (Optimizer/Strategy + Reg/Force3DoF merged unless overridden)',
            ),
            DeclareLaunchArgument(
                "rtabmap_optimizer_strategy",
                default_value="1",
                description="RTAB-Map Optimizer/Strategy: 0=TORO, 1=g2o (default), 2=GTSAM",
            ),
            GroupAction(
                actions=[
                    SetParametersFromFile(rtabmap_ros_params),
                    OpaqueFunction(function=_include_rtabmap_upstream),
                ],
            ),
        ]
    )
