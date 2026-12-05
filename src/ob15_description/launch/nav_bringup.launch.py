"""
nav_bringup.launch.py — OB15 autonomous navigation

Starts: ob15.xacro TF, sts3215 wheels, kiwi drive, LD06, RealSense, Nav2, robot_safety.
Supersedes the archived bob_1's bringup.launch.py. See launch/README.md for every launch file.
Arm/gantry ros2_control is NOT started here (see bringup.launch.py for that).
Run both together for the full robot.

Usage:
  # Working default: AMCL on the robot_zones apartment map + full-height planning
  # map + keepout/speed masks, imu_type:=none (BNO055 faulty -> RealSense IMU for safety)
  ros2 launch ob15_description nav_bringup.launch.py
  ros2 run ob15_description check_stack.py     # verify everything is publishing

  # Build a new map (slam_toolbox) instead
  ros2 launch ob15_description nav_bringup.launch.py map_mode:=slam

  # Different saved map (full path; costmap masks only line up with the apartment map)
  ros2 launch ob15_description nav_bringup.launch.py \\
    map:=$HOME/maps/room_2d.yaml static_map:=none use_costmap_filters:=false

  # Sensors only (no Nav2)
  ros2 launch ob15_description nav_bringup.launch.py launch_navigation:=false

  # BNO055 + EKF (once the BNO055 is back on the I2C bus)
  ros2 launch ob15_description nav_bringup.launch.py imu_type:=bno055

  # UART BNO055 on CP2104 (when /dev/ttyUSB* appears)
  ros2 launch ob15_description nav_bringup.launch.py \\
    bno055_params_file:=$(ros2 pkg prefix ob15_description)/share/ob15_description/config/bno055_uart.yaml

PC1 (RViz only):
  ros2 launch ob15_description rviz_only.launch.py
  # NOT display.launch.py -- that starts its own robot_state_publisher +
  # joint_state_publisher_gui, which collide with this launch file's real ones over
  # the network (two robot_state_publishers, two clocks, one /tf).
"""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def relocalize_actions(map_mode, map_file, enabled, package_present):
    """The /ob15/relocalize service (lidar scan against the loaded map) that do_task, the panel's AUTO-LOCALIZE and the dock's seed rely on.
    Started with the nav stack in localize mode, on the same map file; it publishes /initialpose only for a trusted match."""
    if not enabled or map_mode != "localize" or not map_file:
        return []
    if not package_present:
        return [LogInfo(msg="[ob15] ob15_mission is not installed: /ob15/relocalize is NOT started (do_task and AUTO-LOCALIZE need it)")]
    return [Node(package="ob15_mission", executable="relocalize", name="relocalize", output="log",
                 parameters=[{"map_yaml": map_file, "publish": True}])]


def collision_monitor_actions(enabled, params_file, mux_params_file, use_cloud, monitor_present, safety_present):
    """collision_monitor (+ its lifecycle manager) and the fail-closed cmd_vel_gate: /cmd_vel_mux -> monitor -> /cmd_vel_safe -> gate -> /cmd_vel_raw.
    Asked for but a package missing = REFUSE the whole launch: silently dropping the monitor would remove a safety layer without anyone noticing."""
    if not enabled:
        return []
    missing = [n for n, ok in (("nav2_collision_monitor", monitor_present), ("robot_safety", safety_present)) if not ok]
    if missing:
        raise RuntimeError(f"use_collision_monitor:=true but package(s) not installed: {missing}. Install them or launch with use_collision_monitor:=false "
                           "(then the mux feeds /cmd_vel_raw directly, with no monitor and no gate).")
    sources = ["scan", "depth_cloud"] if use_cloud else ["scan"]
    return [
        Node(package="nav2_collision_monitor", executable="collision_monitor", name="collision_monitor", output="log",
             parameters=[params_file, {"observation_sources": sources}]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_collision_monitor", output="log",
             parameters=[{"autostart": True, "node_names": ["collision_monitor"], "bond_timeout": 4.0}]),
        # /scan -> /scan_filtered (own-body return removed): the monitor's scan source. No filter output = the gate closes the monitor path (Humble ignores a silent source)
        Node(package="robot_safety", executable="scan_self_filter", name="scan_self_filter", output="log", respawn=True, respawn_delay=2.0),
        Node(package="robot_safety", executable="cmd_vel_gate", name="cmd_vel_gate", output="log", parameters=[{"mux_config": mux_params_file}]),
        # the footprint the monitor's approach polygon reads (+1 cm ring from the same yaml): without it the approach rule never fires
        Node(package="robot_safety", executable="footprint_pub", name="footprint_pub", output="log", parameters=[{"monitor_config": params_file}],
             respawn=True, respawn_delay=2.0),
    ]


def twist_mux_actions(enabled, params_file, package_present, source_present=True, output="/cmd_vel_raw", watch_footprint=False):
    """The velocity arbiter (config/twist_mux.yaml): inputs /cmd_vel/*, /e_stop lock, output /cmd_vel_raw (the collision monitor is inserted by a later task),
    plus cmd_vel_source (robot_safety), which publishes /ob15/cmd_vel_source from the same table (listens only)."""
    if not enabled:
        return []
    if not package_present:
        return [LogInfo(msg="[ob15] twist_mux is not installed (sudo apt install ros-humble-twist-mux): NO velocity arbitration")]
    acts = [Node(package="twist_mux", executable="twist_mux", name="twist_mux", output="log", parameters=[params_file],
                 remappings=[("cmd_vel_out", output)])]
    if source_present:
        acts.append(Node(package="robot_safety", executable="cmd_vel_source", name="cmd_vel_source", output="log", parameters=[{"mux_config": params_file, "watch_footprint": bool(watch_footprint)}]))
    else:
        acts.append(LogInfo(msg="[ob15] robot_safety has no cmd_vel_source: /ob15/cmd_vel_source is NOT published"))
    return acts


def _package_present(name):
    try:
        get_package_share_directory(name)
        return True
    except Exception:
        return False


def generate_launch_description():
    ob15_share = get_package_share_directory("ob15_description")
    safety_share = get_package_share_directory("robot_safety")

    default_rtab_db = str(Path.home() / "ros_maps" / "rtabmap_ob15.db")
    robot_launch = os.path.join(ob15_share, "launch", "robot_nav.launch.py")
    navigation_launch = os.path.join(ob15_share, "launch", "navigation.launch.py")
    safety_launch = os.path.join(safety_share, "launch", "safety.launch.py")
    default_nav2 = os.path.join(ob15_share, "config", "nav2_params.yaml")
    default_bno = os.path.join(ob15_share, "config", "bno055_params.yaml")
    default_rl = os.path.join(ob15_share, "config", "robot_localization.yaml")
    default_motors = os.path.join(ob15_share, "config", "ob15_motors.yaml")
    default_kin = os.path.join(ob15_share, "config", "ob15_kinematics.yaml")
    default_home_pose = os.path.join(ob15_share, "config", "home_pose.yaml")
    # Apartment map the zones (robot_zones/config/apartment_zones.yaml) are defined on.
    zones_maps = os.path.join(get_package_share_directory("robot_zones"), "maps")
    default_map = os.path.join(zones_maps, "apartment_lidar.yaml")
    default_static_map = os.path.join(zones_maps, "apartment.yaml")

    def launch_setup(context, *args, **kwargs):
        imu_type = LaunchConfiguration("imu_type").perform(context).strip().lower()
        use_rtabmap = LaunchConfiguration("use_rtabmap").perform(context).strip().lower() in (
            "true",
            "1",
            "yes",
        )
        rtabmap_sync_rs = LaunchConfiguration("rtabmap_sync_realsense").perform(context).strip().lower() in (
            "true",
            "1",
            "yes",
        )
        realsense_pc = LaunchConfiguration("realsense_pointcloud").perform(context).strip()
        if use_rtabmap and rtabmap_sync_rs:
            realsense_pc = "true"

        actions = []
        if imu_type in ("none", "false", "0", "no", ""):
            actions.append(
                LogInfo(
                    msg="[ob15] nav_bringup: imu_type:=none — wheel odometry only.",
                ),
            )
        elif imu_type == "bno055":
            actions.append(
                LogInfo(
                    msg="[ob15] nav_bringup: BNO055 + EKF (default for OB15 hardware).",
                ),
            )

        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(robot_launch),
                launch_arguments={
                    "use_mock_arm_hardware": LaunchConfiguration("use_mock_arm_hardware"),
                    "use_mock_gripper_hardware": LaunchConfiguration("use_mock_gripper_hardware"),
                    "finger_mesh_variant": LaunchConfiguration("finger_mesh_variant"),
                    "publish_default_joint_states": LaunchConfiguration(
                        "publish_default_joint_states"
                    ),
                    "publish_real_head_joint_states": LaunchConfiguration(
                        "publish_real_head_joint_states"
                    ),
                    "motors_config": LaunchConfiguration("motors_config"),
                    "kinematics_config": LaunchConfiguration("kinematics_config"),
                    "publish_kiwi_tf": LaunchConfiguration("publish_kiwi_tf"),
                    "imu_type": LaunchConfiguration("imu_type"),
                    "wheel_odom_only": LaunchConfiguration("wheel_odom_only"),
                    "lidar_frame_id": LaunchConfiguration("lidar_frame_id"),
                    "bno055_params_file": LaunchConfiguration("bno055_params_file"),
                    "robot_localization_config": LaunchConfiguration("robot_localization_config"),
                    "imu_i2c_bus": LaunchConfiguration("imu_i2c_bus"),
                    "imu_i2c_address": LaunchConfiguration("imu_i2c_address"),
                    "imu_frame_id": LaunchConfiguration("imu_frame_id"),
                    "imu_pub_rate": LaunchConfiguration("imu_pub_rate"),
                    "imu_use_mag": LaunchConfiguration("imu_use_mag"),
                    "use_lidar": LaunchConfiguration("use_lidar"),
                    "lidar_port": LaunchConfiguration("lidar_port"),
                    "laser_scan_dir": LaunchConfiguration("laser_scan_dir"),
                    "lidar_enable_angle_crop": LaunchConfiguration("lidar_enable_angle_crop"),
                    "lidar_angle_crop_min": LaunchConfiguration("lidar_angle_crop_min"),
                    "lidar_angle_crop_max": LaunchConfiguration("lidar_angle_crop_max"),
                    "use_realsense": LaunchConfiguration("use_realsense"),
                    "realsense_serial": LaunchConfiguration("realsense_serial"),
                    "realsense_pointcloud": realsense_pc,
                    # RTAB-Map needs aligned depth; plain Nav2 (STVL, depth_scan) doesn't.
                    "realsense_align_depth": "true" if use_rtabmap else "false",
                }.items(),
            ),
        )

        if use_rtabmap:
            rtabmap_launch_py = os.path.join(ob15_share, "launch", "rtabmap_mapping.launch.py")
            wait_imu_rtab = "true" if imu_type not in ("none", "false", "0", "no", "") else "false"
            imu_topic = "/bno055/imu" if imu_type == "bno055" else "/imu"
            actions.append(
                TimerAction(
                    period=LaunchConfiguration("rtabmap_start_delay"),
                    actions=[
                        IncludeLaunchDescription(
                            PythonLaunchDescriptionSource(rtabmap_launch_py),
                            launch_arguments={
                                "database_path": LaunchConfiguration("rtabmap_database_path"),
                                "rtabmap_args": LaunchConfiguration("rtabmap_args"),
                                "rtabmap_viz": LaunchConfiguration("rtabmap_viz"),
                                "wait_imu_to_init": wait_imu_rtab,
                                "imu_topic": imu_topic,
                                "frame_id": LaunchConfiguration("rtabmap_frame_id"),
                                "wait_for_transform": LaunchConfiguration(
                                    "rtabmap_wait_for_transform"
                                ),
                            }.items(),
                        )
                    ],
                )
            )
            keep_map = LaunchConfiguration("rtabmap_map_keepalive").perform(context).strip().lower() in (
                "true",
                "1",
                "yes",
            )
            if keep_map:
                actions.append(
                    Node(
                        package="ob15_description",
                        executable="rtabmap_map_keepalive.py",
                        name="rtabmap_map_keepalive",
                        output="log",
                    )
                )

        use_safety = LaunchConfiguration("use_safety").perform(context).strip().lower() in (
            "true",
            "1",
            "yes",
        )
        if use_safety:
            # safety_monitor's IMU must be one that's actually publishing, or its stale-IMU
            # fail-safe latches E-stop ~startup_grace_s after launch and the wheels never move.
            #   bno055 -> /bno055/imu; icm20948 -> /imu (madgwick output)
            #   no body IMU (imu_type:=none / wheel_odom_only) -> the head RealSense's IMU,
            #     rotated into base_link via TF (optical frame, and the head tilts), with a
            #     longer grace period since the camera can take a while to come up
            #   no IMU at all -> require_imu:=false (impact detection off; limiter and
            #     manual E-stop still work)
            # safety_imu_topic:=<topic> overrides the automatic choice.
            wheel_only = LaunchConfiguration("wheel_odom_only").perform(context).strip().lower() in (
                "true",
                "1",
                "yes",
            )
            use_rs = LaunchConfiguration("use_realsense").perform(context).strip().lower() in (
                "true",
                "1",
                "yes",
            )
            rs_imu_topic = "/camera/camera/imu"
            safety_imu_topic = LaunchConfiguration("safety_imu_topic").perform(context).strip()
            if safety_imu_topic in ("", "auto"):
                if imu_type == "bno055" and not wheel_only:
                    safety_imu_topic = "/bno055/imu"
                elif imu_type == "icm20948" and not wheel_only:
                    safety_imu_topic = "/imu"
                elif use_rs:
                    safety_imu_topic = rs_imu_topic
                else:
                    safety_imu_topic = "none"
            safety_imu_args = {
                "imu_topic": safety_imu_topic,
                "imu_target_frame": "",
                "require_imu": "true",
                "startup_grace_s": "10.0",
            }
            if safety_imu_topic == rs_imu_topic:
                safety_imu_args.update(imu_target_frame="base_link", startup_grace_s="30.0")
            elif safety_imu_topic == "none":
                safety_imu_args.update(imu_topic="/imu", require_imu="false")
            actions.append(
                LogInfo(
                    msg=f"[ob15] safety_monitor IMU: {safety_imu_topic}"
                    + (" (rotated into base_link)" if safety_imu_args["imu_target_frame"] else "")
                    + (" -- IMU impact detection and stale-IMU fail-safe OFF"
                       if safety_imu_topic == "none" else ""),
                )
            )
            actions.append(
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(safety_launch),
                    launch_arguments={
                        "use_estop": LaunchConfiguration("use_estop"),
                        "use_safety_monitor": LaunchConfiguration("use_safety_monitor"),
                        "max_linear_vel": LaunchConfiguration("safety_max_linear_vel"),
                        "max_angular_vel": LaunchConfiguration("safety_max_angular_vel"),
                        **safety_imu_args,
                    }.items(),
                )
            )

        use_rs_cloud = LaunchConfiguration("use_realsense").perform(context).strip().lower() in ("true", "1", "yes")      # the cloud source needs the camera
        use_mux = LaunchConfiguration("use_twist_mux").perform(context).strip().lower() in ("true", "1", "yes")
        use_monitor = use_mux and LaunchConfiguration("use_collision_monitor").perform(context).strip().lower() in ("true", "1", "yes")
        actions.extend(twist_mux_actions(
            use_mux,
            LaunchConfiguration("twist_mux_params").perform(context).strip(),
            _package_present("twist_mux"),
            _package_present("robot_safety"),
            output="/cmd_vel_mux" if use_monitor else "/cmd_vel_raw",
            watch_footprint=use_monitor,
        ))
        actions.extend(collision_monitor_actions(
            use_monitor,
            LaunchConfiguration("collision_monitor_params").perform(context).strip(),
            LaunchConfiguration("twist_mux_params").perform(context).strip(),
            use_rs_cloud,
            _package_present("nav2_collision_monitor"),
            _package_present("robot_safety"),
        ))

        launch_nav = LaunchConfiguration("launch_navigation").perform(context).strip().lower() == "true"
        map_mode = LaunchConfiguration("map_mode").perform(context).strip()
        map_file = LaunchConfiguration("map").perform(context).strip()
        static_map = LaunchConfiguration("static_map").perform(context).strip()
        # ros2 launch rejects an empty CLI value (static_map:= is "malformed"); none = no separate static map
        if static_map.lower() in ("none", "''", '""'):
            static_map = ""
        use_filters = LaunchConfiguration("use_costmap_filters").perform(context).strip()
        if map_mode == "slam":
            # The map/static_map/filter defaults point at the apartment map; they mean
            # nothing while building a new map, and navigation.launch.py would otherwise
            # switch back to localize because a map path is set.
            map_file, static_map, use_filters = "", "", "false"
        elif launch_nav:
            for label, path in (("map", map_file), ("static_map", static_map)):
                if path and not os.path.isfile(path):
                    raise RuntimeError(
                        f"[ob15] nav_bringup: {label}:={path} does not exist. If you used "
                        f"$Z/..., $Z is unset in this shell -- leave {label} at its default "
                        f"(robot_zones apartment map) or pass a full path."
                    )
        skip_nav_slam_conflict = use_rtabmap and launch_nav and map_mode == "slam" and not map_file
        if skip_nav_slam_conflict:
            print(
                "[ob15] use_rtabmap:=true: skipping navigation.launch (slam_toolbox conflicts with RTAB-Map).",
                flush=True,
            )

        if launch_nav and not skip_nav_slam_conflict:
            actions.append(
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(navigation_launch),
                    launch_arguments={
                        "map_mode": map_mode,
                        "map": map_file,
                        "nav2_params_file": LaunchConfiguration("nav2_params_file"),
                        "use_sim_time": LaunchConfiguration("use_sim_time"),
                        "amcl_set_initial_pose": LaunchConfiguration("amcl_set_initial_pose"),
                        "amcl_initial_x": LaunchConfiguration("amcl_initial_x"),
                        "amcl_initial_y": LaunchConfiguration("amcl_initial_y"),
                        "amcl_initial_yaw": LaunchConfiguration("amcl_initial_yaw"),
                        "initial_pose_robot_time_bridge": LaunchConfiguration(
                            "initial_pose_robot_time_bridge"
                        ),
                        "use_realsense": LaunchConfiguration("use_realsense"),
                        "local_costmap_3d": LaunchConfiguration("local_costmap_3d"),
                        "use_costmap_filters": use_filters,
                        "static_map": static_map,
                        "slam_params": LaunchConfiguration("slam_params"),
                    }.items(),
                )
            )

            actions.extend(relocalize_actions(
                map_mode, map_file, LaunchConfiguration("use_relocalize").perform(context).strip().lower() in ("true", "1", "yes"),
                _package_present("ob15_mission")))

            use_go_home = LaunchConfiguration("use_go_home").perform(context).strip().lower() in (
                "true",
                "1",
                "yes",
            )
            if use_go_home:
                actions.append(
                    Node(
                        package="ob15_description",
                        executable="go_home_node.py",
                        name="go_home_node",
                        output="log",
                        parameters=[{"home_pose_file": LaunchConfiguration("home_pose_file")}],
                    )
                )

            use_go_to_zone = LaunchConfiguration("use_go_to_zone").perform(context).strip().lower() in (
                "true",
                "1",
                "yes",
            )
            if use_go_to_zone:
                # Named-place navigation ("go to kitchen") from robot_zones' zones file, for
                # the go_to CLI and the web UI. Its map check compares the live /map with the
                # map passed here, so in slam mode (map_file empty) every goal is refused --
                # zone poses only mean something on the map they were drawn on.
                actions.append(
                    Node(
                        package="ob15_description",
                        executable="go_to_zone_node.py",
                        name="go_to_zone",
                        output="log",
                        parameters=[{
                            "expected_map_yaml": map_file or "/nonexistent-slam-mode-map.yaml",
                        }],
                    )
                )
        return actions

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_mock_arm_hardware",
                default_value="true",
                description="Passed through to ob15.xacro via robot_nav.launch.py -- keep "
                "true (see bringup.launch.py)",
            ),
            DeclareLaunchArgument(
                "use_mock_gripper_hardware",
                default_value="true",
                description="Passed through to ob15.xacro via robot_nav.launch.py",
            ),
            DeclareLaunchArgument(
                "finger_mesh_variant",
                default_value="detailed",
                description="Passed through to ob15.xacro: detailed | simple | new",
            ),
            DeclareLaunchArgument("motors_config", default_value=default_motors),
            DeclareLaunchArgument("kinematics_config", default_value=default_kin),
            DeclareLaunchArgument(
                "publish_default_joint_states",
                default_value="true",
                description="See robot_nav.launch.py -- set false if bringup.launch.py "
                "(arms/head ros2_control) is ALSO running, to avoid double-publishing "
                "/joint_states. full_bringup.launch.py sets this automatically from "
                "start_arms; only override directly when launching nav_bringup.launch.py "
                "and bringup.launch.py separately yourself.",
            ),
            DeclareLaunchArgument(
                "publish_real_head_joint_states",
                default_value="true",
                description="See robot_nav.launch.py -- real head_pan/head_tilt servo "
                "feedback instead of a static 0.0. Same false-when-bringup.launch.py-is-"
                "running rule as publish_default_joint_states; also false whenever "
                "LeRobot's ob15_host might be holding the same serial port.",
            ),
            DeclareLaunchArgument("publish_kiwi_tf", default_value="true"),
            DeclareLaunchArgument(
                "imu_type",
                # none while the BNO055 is off the I2C bus (hardware fault, 2026-11-02);
                # safety_monitor then uses the RealSense IMU. Back to bno055 once fixed.
                default_value="none",
                description="none (current default: BNO055 faulty) | bno055 | icm20948",
            ),
            DeclareLaunchArgument(
                "wheel_odom_only",
                default_value="false",
                description="Skip BNO055/EKF; use kiwi wheel odom TF only",
            ),
            DeclareLaunchArgument(
                "lidar_frame_id",
                default_value="lidar",
                description="LD06 scan frame_id (must match ob15.xacro's lidar <link> name)",
            ),
            DeclareLaunchArgument("bno055_params_file", default_value=default_bno),
            DeclareLaunchArgument("robot_localization_config", default_value=default_rl),
            DeclareLaunchArgument("imu_i2c_bus", default_value="7"),
            DeclareLaunchArgument("imu_i2c_address", default_value="104"),
            DeclareLaunchArgument("imu_frame_id", default_value="imu"),
            DeclareLaunchArgument("imu_pub_rate", default_value="50"),
            DeclareLaunchArgument("imu_use_mag", default_value="false"),
            DeclareLaunchArgument("use_lidar", default_value="true"),
            DeclareLaunchArgument("lidar_port", default_value="/dev/ttyTHS1"),
            DeclareLaunchArgument("laser_scan_dir", default_value="true"),
            DeclareLaunchArgument(
                "lidar_enable_angle_crop",
                default_value="true",
                description="Mask the LD06's rear arc (false = raw 360-degree scan)",
            ),
            DeclareLaunchArgument(
                "lidar_angle_crop_min",
                default_value="90.0",
                description="Masked arc start (deg, 0 = LD06 forward arrow). 90/270 keeps "
                "the front 180 degrees -- see robot_nav.launch.py",
            ),
            DeclareLaunchArgument("lidar_angle_crop_max", default_value="270.0"),
            DeclareLaunchArgument("use_realsense", default_value="true"),
            DeclareLaunchArgument("realsense_serial", default_value=""),
            DeclareLaunchArgument("realsense_pointcloud", default_value="true"),
            DeclareLaunchArgument("use_rtabmap", default_value="false"),
            DeclareLaunchArgument("rtabmap_database_path", default_value=default_rtab_db),
            DeclareLaunchArgument("rtabmap_args", default_value=""),
            DeclareLaunchArgument("rtabmap_viz", default_value="false"),
            DeclareLaunchArgument("rtabmap_frame_id", default_value="base_link"),
            DeclareLaunchArgument("rtabmap_map_keepalive", default_value="true"),
            DeclareLaunchArgument("rtabmap_sync_realsense", default_value="true"),
            DeclareLaunchArgument("rtabmap_start_delay", default_value="2.0"),
            DeclareLaunchArgument("rtabmap_wait_for_transform", default_value="1.0"),
            DeclareLaunchArgument("launch_navigation", default_value="true"),
            DeclareLaunchArgument(
                "use_relocalize",
                default_value="true",
                description="localize mode: also start ob15_mission's relocalize node (/ob15/relocalize) on the same map",
            ),
            DeclareLaunchArgument(
                "slam_params",
                default_value="",
                description="slam_toolbox parameters for map_mode:=slam: a path or a bare name in config/ "
                "(slam_toolbox_mapping.yaml = tuned for mapping a new room). Empty = slam_toolbox.yaml.",
            ),
            DeclareLaunchArgument(
                "map_mode",
                default_value="localize",
                description="localize (AMCL on the apartment map, default) | slam (build a new map)",
            ),
            DeclareLaunchArgument(
                "map",
                default_value=default_map,
                description="AMCL map .yaml (localize mode). Default: robot_zones apartment_lidar.yaml",
            ),
            DeclareLaunchArgument("nav2_params_file", default_value=default_nav2),
            DeclareLaunchArgument(
                "use_costmap_filters",
                default_value="true",
                description="Keepout + speed masks from robot_zones (localize mode on "
                "robot_zones' map only) -- see navigation.launch.py",
            ),
            DeclareLaunchArgument(
                "static_map",
                default_value=default_static_map,
                description="Optional full-height map for the global static layer "
                "(localize mode) -- see navigation.launch.py",
            ),
            DeclareLaunchArgument(
                "local_costmap_3d",
                default_value="stvl",
                description="stvl | voxel -- see navigation.launch.py",
            ),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument("amcl_set_initial_pose", default_value="true"),
            DeclareLaunchArgument("amcl_initial_x", default_value="0.0"),
            DeclareLaunchArgument("amcl_initial_y", default_value="0.0"),
            DeclareLaunchArgument("amcl_initial_yaw", default_value="0.0"),
            DeclareLaunchArgument("initial_pose_robot_time_bridge", default_value="true"),
            DeclareLaunchArgument(
                "use_go_home",
                default_value="true",
                description="Start go_home_node (~/go_home, ~/cancel Trigger services "
                "that send Nav2 to config/home_pose.yaml). Only started when "
                "launch_navigation:=true.",
            ),
            DeclareLaunchArgument("home_pose_file", default_value=default_home_pose),
            DeclareLaunchArgument(
                "use_go_to_zone",
                default_value="true",
                description="Start go_to_zone (drive to named places from robot_zones; "
                "go_to CLI + web UI 'Go to'). Only started when launch_navigation:=true.",
            ),
            DeclareLaunchArgument("use_twist_mux", default_value="true",
                                  description="Velocity arbitration: highest-priority live source drives, /e_stop locks all (config/twist_mux.yaml)"),
            DeclareLaunchArgument("twist_mux_params", default_value=os.path.join(ob15_share, "config", "twist_mux.yaml")),
            DeclareLaunchArgument("use_collision_monitor", default_value="true",
                                  description="Collision monitor + fail-closed gate between the mux and the limiter (config/collision_monitor.yaml); false = mux straight to /cmd_vel_raw"),
            DeclareLaunchArgument("collision_monitor_params", default_value=os.path.join(ob15_share, "config", "collision_monitor.yaml")),
            DeclareLaunchArgument("use_safety", default_value="true"),
            DeclareLaunchArgument("use_estop", default_value="true"),
            DeclareLaunchArgument("use_safety_monitor", default_value="true"),
            DeclareLaunchArgument(
                "safety_imu_topic",
                default_value="auto",
                description="safety_monitor IMU: auto (BNO055/ICM if running, else the "
                "RealSense IMU, else none) | none | an explicit sensor_msgs/Imu topic",
            ),
            DeclareLaunchArgument("safety_max_linear_vel", default_value="0.3"),
            DeclareLaunchArgument("safety_max_angular_vel", default_value="1.0"),
            OpaqueFunction(function=launch_setup),
        ]
    )
