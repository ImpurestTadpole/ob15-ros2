"""
navigation.launch.py  –  Nav2 stack for OB15 (slam_toolbox XOR AMCL + planner + controller + BT)

map_mode:=slam (default)
    slam_toolbox publishes map→odom and /map. AMCL is NOT used — particle SLAM replaces it.

map_mode:=localize
    map_server + AMCL publish map→odom on a fixed saved map. Requires map:=/path/map.yaml

Both modes always run:
    planner_server (global plan on global_costmap + static map),
    controller_server (local plan / DWB on local_costmap — “the movement”).

Prefer starting via nav_bringup.launch.py (includes this when launch_navigation:=true).

Assumes robot hardware /scan + /odom already running unless sim.

Usage:
  ros2 launch ob15_description navigation.launch.py
  ros2 launch ob15_description navigation.launch.py map_mode:=localize map:=$HOME/maps/my_map.yaml

If you pass map:=<path.yaml> while map_mode defaults to slam, navigation switches to localize
(map_server + AMCL) automatically. Use map_mode:=slam explicitly for online SLAM only.
"""

import os
import tempfile
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _strip_realsense_sources(params_path: str) -> str:
    """Load nav2_params yaml, remove RealSense observation sources (depth_scan, depth_cloud)
    from obstacle_layer and voxel_layer so Nav2 doesn't stall when use_realsense:=false."""
    _REALSENSE_SOURCES = {"depth_cloud", "depth_scan"}
    with open(params_path, "r") as fh:
        data = yaml.safe_load(fh)
    for costmap_key in ("local_costmap", "global_costmap"):
        try:
            rp = data[costmap_key][costmap_key]["ros__parameters"]
            for layer_name in ("obstacle_layer", "voxel_layer"):
                obs = rp.get(layer_name)
                if not isinstance(obs, dict):
                    continue
                sources_str = obs.get("observation_sources", "")
                if isinstance(sources_str, str):
                    kept = [
                        s for s in sources_str.split()
                        if s not in _REALSENSE_SOURCES
                    ]
                    obs["observation_sources"] = " ".join(kept)
                for src in _REALSENSE_SOURCES:
                    obs.pop(src, None)
        except (KeyError, TypeError):
            pass
    tmp = tempfile.NamedTemporaryFile(
        mode="w", suffix="_lidar_only.yaml", delete=False
    )
    yaml.dump(data, tmp)
    tmp.close()
    return tmp.name


def _nav2_nodes(context, *args, **kwargs):
    pkg_bringup = get_package_share_directory("ob15_description")

    nav2_params   = LaunchConfiguration("nav2_params_file").perform(context)
    use_realsense = LaunchConfiguration("use_realsense").perform(context).strip().lower()
    if use_realsense not in ("true", "1", "yes"):
        nav2_params = _strip_realsense_sources(nav2_params)

    map_file    = LaunchConfiguration("map").perform(context).strip()
    map_mode    = LaunchConfiguration("map_mode").perform(context)
    pose_bridge = LaunchConfiguration("initial_pose_robot_time_bridge").perform(context)
    # Footgun fix: saved-map users often pass map:=… but forget map_mode:=localize (default is slam).
    if map_file and map_mode == "slam":
        print(
            "[ob15_description navigation] map path set but map_mode was slam → using localize "
            "(map_server + AMCL). Pass map_mode:=slam explicitly to force online SLAM."
        )
        map_mode = "localize"
    use_sim     = LaunchConfiguration("use_sim_time").perform(context)
    amcl_seed   = LaunchConfiguration("amcl_set_initial_pose").perform(context)
    amcl_ix     = LaunchConfiguration("amcl_initial_x").perform(context)
    amcl_iy     = LaunchConfiguration("amcl_initial_y").perform(context)
    amcl_iyaw   = LaunchConfiguration("amcl_initial_yaw").perform(context)

    actions = []
    nav2_core_actions = []

    # ── SLAM mode ─────────────────────────────────────────────────────────
    if map_mode == "slam":
        actions.append(
            LogInfo(
                msg=(
                    "[ob15_description] map_mode:=slam — this stack owns slam_toolbox (/map, map→odom). "
                    "Never run slam.launch.py on the same ROS_DOMAIN_ID at the same time: "
                    "global_costmap will alternate map sizes (e.g. 115×100 vs 80×78) and "
                    "RViz will show map/scan/costmaps tearing apart."
                )
            )
        )
        slam_config = os.path.join(pkg_bringup, "config", "slam_toolbox.yaml")
        # Defer SLAM until wheel odom + base_link→lidar_Link TF are up (avoids scan drops at boot).
        actions.append(
            TimerAction(
                period=3.0,
                actions=[
                    Node(
                        package="slam_toolbox",
                        executable="async_slam_toolbox_node",
                        name="slam_toolbox",
                        output="screen",
                        parameters=[
                            slam_config,
                            {"use_sim_time": use_sim == "true"},
                        ],
                    )
                ],
            )
        )
        # Nav2 global_costmap needs TF map→base_link. slam_toolbox only publishes map→odom
        # after laser scans arrive — starting planner_server in the same instant races and
        # spams "frame map does not exist". Defer Nav2 core until SLAM can publish map.

    # ── Localisation mode (saved map) ─────────────────────────────────────
    elif map_mode == "localize":
        if not map_file:
            raise ValueError(
                "[navigation.launch.py] map_mode:=localize requires map:=<path.yaml>"
            )
        # Map server
        actions.append(
            Node(
                package="nav2_map_server",
                executable="map_server",
                name="map_server",
                output="screen",
                parameters=[
                    nav2_params,
                    {"yaml_filename": map_file,
                     "use_sim_time": use_sim == "true"},
                ],
            )
        )
        # AMCL — optional launch overrides for seeded pose (defaults in nav2_params.yaml)
        amcl_extra = {
            "use_sim_time": use_sim == "true",
            "set_initial_pose": amcl_seed == "true",
            "initial_pose": {
                "x": float(amcl_ix),
                "y": float(amcl_iy),
                "z": 0.0,
                "yaw": float(amcl_iyaw),
            },
        }
        # RViz on another machine stamps /initialpose with PC time → AMCL TF lookup can
        # extrapolate "into the future" vs Jetson odom. Bridge republishes with robot time.
        amcl_remappings = []
        if pose_bridge == "true":
            actions.append(
                Node(
                    package="ob15_description",
                    executable="initial_pose_robot_time_bridge.py",
                    name="initial_pose_robot_time_bridge",
                    output="log",
                )
            )
            amcl_remappings = [("initialpose", "initialpose_robot")]
        actions.append(
            Node(
                package="nav2_amcl",
                executable="amcl",
                name="amcl",
                output="screen",
                parameters=[
                    nav2_params,
                    amcl_extra,
                ],
                remappings=amcl_remappings,
            )
        )
        # Lifecycle manager for localisation nodes
        actions.append(
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_localization",
                output="screen",
                parameters=[{
                    "use_sim_time": use_sim == "true",
                    "autostart":    True,
                    "bond_timeout": 4.0,
                    "node_names":   ["map_server", "amcl"],
                }],
            )
        )

    # ── Nav2 core (planner + controller + recoveries + BT) ───────────────
    nav2_core_actions.append(
        Node(
            package="nav2_planner",
            executable="planner_server",
            name="planner_server",
            output="screen",
            parameters=[
                nav2_params,
                {"use_sim_time": use_sim == "true"},
            ],
        )
    )
    nav2_core_actions.append(
        Node(
            package="nav2_controller",
            executable="controller_server",
            name="controller_server",
            output="screen",
            parameters=[
                nav2_params,
                {"use_sim_time": use_sim == "true"},
            ],
            remappings=[("cmd_vel", "/cmd_vel_raw")],  # routed through robot_safety cmd_vel_limiter
        )
    )
    nav2_core_actions.append(
        Node(
            package="nav2_behaviors",
            executable="behavior_server",
            name="behavior_server",
            output="screen",
            parameters=[
                nav2_params,
                {"use_sim_time": use_sim == "true"},
            ],
        )
    )
    nav2_core_actions.append(
        Node(
            package="nav2_bt_navigator",
            executable="bt_navigator",
            name="bt_navigator",
            output="screen",
            parameters=[
                nav2_params,
                {"use_sim_time": use_sim == "true"},
            ],
        )
    )
    nav2_core_actions.append(
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_navigation",
            output="screen",
            parameters=[{
                "use_sim_time": use_sim == "true",
                "autostart":    True,
                # Jetson with DWB + slam_toolbox: controller_server takes ~1.5 s to load
                # all critics.  Default service_call_timeout_sec=1.0 fires before the
                # response arrives → lifecycle aborts bringup → controller never active →
                # robot does not move despite /cmd_vel.  Raise to 10 s (generous for Jetson).
                "service_call_timeout_sec": 10.0,
                "bond_timeout": 10.0,
                # Reconnect automatically if a node crashes and restarts (e.g. slam_toolbox
                # transient kill or realsense respawn waking up).
                "attempt_respawn_reconnection": True,
                "node_names": [
                    "planner_server",
                    "controller_server",
                    "behavior_server",
                    "bt_navigator",
                ],
            }],
        )
    )

    if map_mode == "slam":
        actions.append(
            TimerAction(
                period=4.0,
                actions=nav2_core_actions,
            )
        )
    else:
        actions.extend(nav2_core_actions)

    return actions


def generate_launch_description():
    pkg_bringup = get_package_share_directory("ob15_description")
    default_nav2 = os.path.join(pkg_bringup, "config", "nav2_params.yaml")

    return LaunchDescription([
        DeclareLaunchArgument(
            "map_mode",
            default_value="slam",
            description="'slam' = online mapping, 'localize' = use saved map",
        ),
        DeclareLaunchArgument(
            "map",
            default_value="",
            description="Path to saved map .yaml (required when map_mode:=localize)",
        ),
        DeclareLaunchArgument(
            "nav2_params_file",
            default_value=default_nav2,
            description="Full path to nav2_params.yaml",
        ),
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Use simulation clock",
        ),
        DeclareLaunchArgument(
            "amcl_set_initial_pose",
            default_value="true",
            description="When map_mode:=localize, seed AMCL from initial_pose (false = RViz only)",
        ),
        DeclareLaunchArgument(
            "amcl_initial_x",
            default_value="0.0",
            description="Map-frame seed pose x (meters) for AMCL when localize",
        ),
        DeclareLaunchArgument(
            "amcl_initial_y",
            default_value="0.0",
            description="Map-frame seed pose y (meters) for AMCL when localize",
        ),
        DeclareLaunchArgument(
            "amcl_initial_yaw",
            default_value="0.0",
            description="Map-frame seed yaw (rad) for AMCL when localize",
        ),
        DeclareLaunchArgument(
            "initial_pose_robot_time_bridge",
            default_value="true",
            description="When map_mode:=localize, republish /initialpose with robot clock for AMCL "
            "(fixes RViz-on-PC TF warnings; set false only if AMCL must listen to raw /initialpose)",
        ),
        DeclareLaunchArgument(
            "use_realsense",
            default_value="true",
            description="When false, strips depth_cloud from Nav2 costmap observation_sources "
            "so costmaps don't stall waiting for a PointCloud2 that never arrives.",
        ),
        OpaqueFunction(function=_nav2_nodes),
    ])
