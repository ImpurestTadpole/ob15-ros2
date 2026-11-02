"""
robot.launch.py  –  Bob-1 robot hardware stack

Always starts:
  • robot_state_publisher   – publishes TF from URDF
  • sts3215_node            – Feetech STS3215 wheel motor driver
  • kiwi_drive_node         – 3-wheel holonomic kinematics (/cmd_vel → wheels, /odom, /tf if EKF off)

By default (use_imu:=true, **required for deployment-grade odometry**):
  • imu.launch.py  – BNO055 (on-chip NDOF fusion) + EKF fusing wheel /odom + IMU into odom→base_link
  • kiwi publish_tf is forced false (EKF owns odom→base_link). Set use_imu:=false only for
    bench / simulation without the bno055 driver, or when running imu.launch.py in a second terminal
    (then set publish_kiwi_tf:=false yourself).

Conditionally starts (pass use_<sensor>:=true, both default to true):
  • LD06 LiDAR   → /scan
  • RealSense D435i (realsense2_camera rs_launch.py) when use_realsense:=true
      → /camera/camera/color/image_raw  (RGB, 424x240 @ 15 Hz)
      → /camera/camera/depth/image_rect_raw, /depth_scan (2D scan for Nav2)
      If realsense_pointcloud:=true (default): also
      → /camera/camera/depth/color/points  (textured PointCloud2, LibRealSense NEON)
      (realsense_pc_on.yaml keeps enable_rgbd false so this topic is more likely to publish.)
      YAML: config/realsense_pc_on.yaml or realsense_pc_off.yaml (see below).

Usage:
  ros2 launch bob_1 robot.launch.py
  ros2 launch bob_1 robot.launch.py use_lidar:=false use_realsense:=false
  ros2 launch bob_1 robot.launch.py lidar_port:=/dev/ttyUSB0 realsense_pointcloud:=false
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


# ── OpaqueFunction: nodes that need runtime URDF / path resolution ────────────
def _build_robot_nodes(context, *args, **kwargs):
    pkg_share = get_package_share_directory("bob_1")

    urdf_path = os.path.join(pkg_share, "urdf", "bob_1.urdf")
    with open(urdf_path, "r") as f:
        robot_description = f.read()

    default_motors = os.path.join(pkg_share, "config", "motors.yaml")
    motors_config = LaunchConfiguration("motors_config").perform(context)
    if not os.path.isfile(motors_config):
        print(f"\n[bob_1] WARNING: motors_config not found, falling back to {default_motors}\n")
        motors_config = default_motors

    default_kin = os.path.join(pkg_share, "config", "kinematics.yaml")
    kin_config = LaunchConfiguration("kinematics_config").perform(context)
    if not os.path.isfile(kin_config):
        kin_config = default_kin

    lsd_raw = LaunchConfiguration("laser_scan_dir").perform(context).strip().lower()
    laser_scan_dir_bool = lsd_raw in ("1", "true", "yes")

    use_imu = LaunchConfiguration("use_imu").perform(context).lower() in ("1", "true", "yes")
    pk_raw = LaunchConfiguration("publish_kiwi_tf").perform(context).strip().lower()
    publish_kiwi_tf = pk_raw in ("1", "true", "yes")
    if use_imu:
        publish_kiwi_tf = False

    nodes = []
    if not use_imu:
        nodes.append(
            LogInfo(
                msg=(
                    "[bob_1] robot.launch.py: use_imu:=false — wheel odometry only "
                    "(EKF/IMU disabled). Default use_imu:=true for fused odometry on hardware."
                ),
            ),
        )

    nodes.extend([
        # ── URDF / TF ─────────────────────────────────────────────────────
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": robot_description}],
        ),

        # ── Wheel motors ──────────────────────────────────────────────────
        Node(
            package="sts3215_control",
            executable="sts3215_node",
            name="sts3215_node",
            output="screen",
            parameters=[motors_config],
            remappings=[("~/joint_states", "/joint_states")],
        ),

        # ── Kiwi-drive kinematics ─────────────────────────────────────────
        Node(
            package="bob_1",
            executable="kiwi_drive_node.py",
            name="kiwi_drive_node",
            output="screen",
            parameters=[
                kin_config,
                {"publish_tf": publish_kiwi_tf},
            ],
        ),

        # ── LD06 LiDAR ────────────────────────────────────────────────────
        Node(
            package="ldlidar_stl_ros2",
            executable="ldlidar_stl_ros2_node",
            name="ldlidar",
            output="screen",
            parameters=[{
                "product_name": "LDLiDAR_LD06",
                "topic_name": "scan",
                "port_name": ParameterValue(LaunchConfiguration("lidar_port"), value_type=str),
                "port_baudrate": 230400,
                "laser_scan_dir": laser_scan_dir_bool,
                "enable_angle_crop_func": False,
                "frame_id": "lidar_Link",
            }],
            condition=IfCondition(LaunchConfiguration("use_lidar")),
        ),
    ])

    if use_imu:
        imu_launch = os.path.join(pkg_share, "launch", "imu.launch.py")
        nodes.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(imu_launch),
                launch_arguments={
                    "i2c_bus": LaunchConfiguration("imu_i2c_bus"),
                    "i2c_address": LaunchConfiguration("imu_i2c_address"),
                    "frame_id": LaunchConfiguration("imu_frame_id"),
                    "data_query_frequency": LaunchConfiguration("imu_pub_rate"),
                    # imu_use_mag is no longer forwarded: the BNO055 fuses its
                    # magnetometer on-chip in NDOF mode (imu.launch.py sets
                    # operation_mode 0x0C) — there's no separate Madgwick step
                    # left to toggle mag use on. The imu_use_mag CLI arg is kept
                    # declared below for backward compatibility but is a no-op.
                }.items(),
            ),
        )

    return nodes


def _build_realsense_nodes(context, *args, **kwargs):
    """Build RealSense launch actions with auto-respawn.

    IncludeLaunchDescription does not support respawn, so we use ExecuteProcess
    (ros2 launch …) which does.  On a USB disconnect / xioctl error the driver
    process exits; respawn=True restarts it automatically after respawn_delay.
    The static TF publisher for realsense_Link→camera_link is a long-lived Node
    (no need to respawn; TF is latched/static).

    LibRealSense 2.57+ registers the point cloud as pointcloud__neon_*; rs_launch
    still lists pointcloud.enable — we pass both plus config/realsense_pc_*.yaml
    so NEON enable + RGB texture match robot defaults (rgbd ROS message off in pc_on).
    """
    use_rs = LaunchConfiguration("use_realsense").perform(context).strip().lower()
    if use_rs not in ("true", "1", "yes"):
        return []

    pkg_share = get_package_share_directory("bob_1")
    serial = LaunchConfiguration("realsense_serial").perform(context).strip()
    pc_raw = LaunchConfiguration("realsense_pointcloud").perform(context).strip().lower()
    # rs_launch only accepts explicit "true"/"false" for pointcloud.enable (YAML bools break here).
    if pc_raw in ("false", "0", "no"):
        pc_en = "false"
    else:
        pc_en = "true"
    cfg_name = "realsense_pc_on.yaml" if pc_en == "true" else "realsense_pc_off.yaml"
    config_path = os.path.join(pkg_share, "config", cfg_name)
    print(
        f"[bob_1] RealSense pointcloud.enable:={pc_en} config_file:={config_path}",
        flush=True,
    )

    rs_launch_pkg = get_package_share_directory("realsense2_camera")
    rs_launch_file = os.path.join(rs_launch_pkg, "launch", "rs_launch.py")

    launch_args = [
        "camera_name:=camera",
        "camera_namespace:=camera",
        "enable_color:=true",
        "enable_depth:=true",
        "enable_gyro:=false",
        "enable_accel:=false",
        "unite_imu_method:=0",
        # 424x240 — lower USB/CPU than 640×480; match RGB + depth FPS @ 15 Hz.
        "depth_module.depth_profile:=424x240x15",
        "rgb_camera.color_profile:=424x240x15",
        f"pointcloud.enable:={pc_en}",
        f"config_file:={config_path}",
        "publish_tf:=true",
    ]
    if serial:
        launch_args.append(f"serial_no:={serial}")

    return [
        # RealSense driver — respawns automatically after USB disconnect.
        ExecuteProcess(
            cmd=["ros2", "launch", rs_launch_file] + launch_args,
            output="screen",
            respawn=True,
            respawn_delay=3.0,
        ),

        # Connects URDF realsense_Link to driver TF root (camera_link):
        #   base_link → realsense_Link → camera_link → camera_depth_optical_frame
        # New-style tf2 arguments (avoids deprecation warning).
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="realsense_link_to_camera_link",
            arguments=[
                "--frame-id", "realsense_Link",
                "--child-frame-id", "camera_link",
                "--x", "0", "--y", "0", "--z", "0",
                "--roll", "0", "--pitch", "0", "--yaw", "0",
            ],
        ),

        # Convert depth image → LaserScan at obstacle height.
        #
        # The D435i is mounted at z=0.113 m from base_link (URDF: realsense_d435i joint).
        # depthimage_to_laserscan samples scan_height rows centred on the image midline
        # and reports the closest range in each column — effectively a horizontal slice.
        #
        # Output topic /depth_scan (camera_depth_optical_frame) gives Nav2 costmaps a
        # lightweight 2D view of what the depth camera sees (424 points @ 15 Hz vs
        # 101 760 PointCloud2 points).  It is also visible as a second laser scan in RViz.
        Node(
            package="depthimage_to_laserscan",
            executable="depthimage_to_laserscan_node",
            name="depth_to_scan",
            output="screen",
            parameters=[{
                "scan_height":      5,     # pixel rows to collapse per column
                "range_min":        0.2,   # D435i reliable minimum (m)
                "range_max":        4.0,   # practical obstacle range (m)
                "output_frame_id":  "camera_depth_optical_frame",
            }],
            remappings=[
                ("image",       "/camera/camera/depth/image_rect_raw"),
                ("camera_info", "/camera/camera/depth/camera_info"),
                ("scan",        "/depth_scan"),
            ],
        ),
    ]


def generate_launch_description():
    pkg_share  = get_package_share_directory("bob_1")
    default_motors = os.path.join(pkg_share, "config", "motors.yaml")
    default_kin    = os.path.join(pkg_share, "config", "kinematics.yaml")

    return LaunchDescription([
        # ── Args ─────────────────────────────────────────────────────────
        DeclareLaunchArgument("motors_config",    default_value=default_motors),
        DeclareLaunchArgument("kinematics_config", default_value=default_kin),
        DeclareLaunchArgument(
            "publish_kiwi_tf", default_value="true",
            description="When use_imu:=true, forced false (EKF owns odom→base_link).",
        ),
        DeclareLaunchArgument(
            "use_imu",
            default_value="true",
            description="Start imu.launch.py (BNO055 NDOF fusion + EKF). Set false only without driver.",
        ),
        DeclareLaunchArgument(
            "imu_i2c_bus",
            default_value="7",
            description="Linux I2C bus index for the BNO055 (confirmed 7 on this robot via i2cdetect)",
        ),
        DeclareLaunchArgument(
            "imu_i2c_address",
            default_value="40",
            description="Decimal I2C address: 40=0x28 (confirmed live via CHIP_ID readback)",
        ),
        DeclareLaunchArgument(
            "imu_frame_id",
            default_value="IMU_Link",
            description="sensor_msgs/Imu frame_id (must match URDF)",
        ),
        DeclareLaunchArgument(
            "imu_pub_rate",
            default_value="50",
            description="IMU publish rate (Hz)",
        ),
        DeclareLaunchArgument(
            "imu_use_mag",
            default_value="false",
            description="No-op: the BNO055 always fuses its magnetometer on-chip in NDOF mode. "
            "Kept declared only for backward compatibility with existing CLI invocations.",
        ),
        DeclareLaunchArgument(
            "use_lidar", default_value="true",
            description="Start LD06 LiDAR driver",
        ),
        DeclareLaunchArgument(
            "lidar_port", default_value="/dev/ttyTHS1",
            description="LD06 serial port (ttyTHS1 = Jetson UART, ttyUSB0 = USB adapter)",
        ),
        DeclareLaunchArgument(
            "laser_scan_dir", default_value="true",
            description="LD06 CCW=true; set false if scan is mirrored",
        ),
        DeclareLaunchArgument(
            "use_realsense", default_value="true",
            description="Start RealSense D435i (depth + point cloud for Nav2)",
        ),
        DeclareLaunchArgument(
            "realsense_serial", default_value="",
            description="RealSense serial number (empty = first camera found)",
        ),
        DeclareLaunchArgument(
            "realsense_pointcloud", default_value="true",
            description="NEON PointCloud2 (config/realsense_pc_on.yaml); false uses realsense_pc_off.yaml",
        ),

        # ── Robot nodes (URDF-dependent, resolved at runtime) ─────────────
        OpaqueFunction(function=_build_robot_nodes),

        # ── RealSense (rs_launch.py + config/realsense_pc_{on,off}.yaml) ───
        OpaqueFunction(function=_build_realsense_nodes),
    ])
