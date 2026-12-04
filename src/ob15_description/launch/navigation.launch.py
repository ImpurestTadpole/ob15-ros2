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
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


_STVL_PLUGIN = "spatio_temporal_voxel_layer/SpatioTemporalVoxelLayer"


def _robot_zones_map(name: str) -> str:
    try:
        return os.path.join(get_package_share_directory("robot_zones"), "maps", name)
    except PackageNotFoundError:
        return ""


def _stvl_installed() -> bool:
    try:
        get_package_share_directory("spatio_temporal_voxel_layer")
        return True
    except PackageNotFoundError:
        return False


def _prepare_nav2_params(
    params_path: str,
    use_realsense: bool,
    local_costmap_3d: str,
    use_filters: bool = False,
    static_map_topic: str = "",
    global_rolling_window: bool = False,
):
    """Return (params_path, log_messages) after applying launch-time choices to nav2_params.

    - local_costmap_3d:=voxel, or STVL not installed: local costmap plugins become
      [voxel_layer, inflation_layer] (the pre-STVL setup).
    - use_realsense:=false: remove RealSense observation sources (depth_cloud, depth_scan)
      and drop stvl_layer, so costmaps don't stall waiting for camera data.
    - use_filters false: drop the costmap `filters` lists (keepout/speed masks).
    - static_map_topic: point the global static_layer at a second map_server's topic.
    - global_rolling_window (slam mode): make the global costmap a 10x10 m window centred on
      the robot. slam_toolbox's /map only covers what the lidar has seen, and the LD06's rear
      arc is cropped, so at startup base_link sits just outside the map; a map-sized global
      costmap then has the robot "out of bounds" and SmacPlanner2D segfaults (2026-12-02).
    Writes a temp copy only if something changed.
    """
    with open(params_path, "r") as fh:
        data = yaml.safe_load(fh)
    msgs = []
    changed = False

    try:
        local = data["local_costmap"]["local_costmap"]["ros__parameters"]
    except (KeyError, TypeError):
        local = None
    if local is not None and "stvl_layer" in local.get("plugins", []):
        fallback = None
        if local_costmap_3d == "voxel":
            fallback = "local_costmap_3d:=voxel"
        elif not _stvl_installed():
            fallback = (
                "spatio_temporal_voxel_layer is not installed "
                "(sudo apt install ros-humble-spatio-temporal-voxel-layer)"
            )
        if fallback:
            local["plugins"] = ["voxel_layer", "inflation_layer"]
            msgs.append(f"[ob15 navigation] local costmap: nav2 VoxelLayer ({fallback}).")
            changed = True
        elif not use_realsense:
            local["plugins"] = [p for p in local["plugins"] if p != "stvl_layer"]
            msgs.append("[ob15 navigation] local costmap: use_realsense:=false, dropping stvl_layer.")
            changed = True
        else:
            msgs.append("[ob15 navigation] local costmap: obstacle_layer (/scan) + STVL (RealSense).")

    for costmap_key in ("local_costmap", "global_costmap"):
        try:
            rp = data[costmap_key][costmap_key]["ros__parameters"]
        except (KeyError, TypeError):
            continue
        if not use_filters and rp.pop("filters", None) is not None:
            changed = True
        if costmap_key == "global_costmap" and global_rolling_window:
            rp.update({"rolling_window": True, "width": 10, "height": 10})
            msgs.append("[ob15 navigation] slam mode: global costmap is a 10x10 m rolling window.")
            changed = True
        if costmap_key == "global_costmap" and static_map_topic:
            rp.setdefault("static_layer", {})["map_topic"] = static_map_topic
            changed = True

    if not use_realsense:
        realsense_sources = {"depth_cloud", "depth_scan"}
        for costmap_key in ("local_costmap", "global_costmap"):
            try:
                rp = data[costmap_key][costmap_key]["ros__parameters"]
            except (KeyError, TypeError):
                continue
            for layer_name in ("obstacle_layer", "voxel_layer"):
                obs = rp.get(layer_name)
                if not isinstance(obs, dict):
                    continue
                sources_str = obs.get("observation_sources", "")
                if isinstance(sources_str, str):
                    kept = [s for s in sources_str.split() if s not in realsense_sources]
                    obs["observation_sources"] = " ".join(kept)
                for src in realsense_sources:
                    obs.pop(src, None)
        changed = True

    if not changed:
        return params_path, msgs
    tmp = tempfile.NamedTemporaryFile(mode="w", suffix="_nav2_params.yaml", delete=False)
    yaml.dump(data, tmp)
    tmp.close()
    return tmp.name, msgs


def resolve_slam_params(arg: str, pkg_share: str) -> str:
    """slam_toolbox parameter file for slam mode: `slam_params:=` (a path, or a bare name in the package's config/), default slam_toolbox.yaml.
    A name that does not exist is an error, not a silent fallback: mapping with the wrong tuning looks like a SLAM bug."""
    arg = (arg or "").strip()
    if not arg:
        return os.path.join(pkg_share, "config", "slam_toolbox.yaml")
    cand = arg if os.sep in arg or arg.startswith("~") else os.path.join(pkg_share, "config", arg)
    cand = os.path.expanduser(cand)
    if not os.path.isfile(cand):
        raise RuntimeError(f"slam_params:={arg!r}: no such file ({cand})")
    return cand


def _nav2_nodes(context, *args, **kwargs):
    pkg_bringup = get_package_share_directory("ob15_description")

    use_realsense = LaunchConfiguration("use_realsense").perform(context).strip().lower()
    local_3d      = LaunchConfiguration("local_costmap_3d").perform(context).strip().lower()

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

    # Costmap filters (keepout + speed masks) are drawn in one specific map's frame, so
    # they're only allowed on a saved map. In slam mode the map frame starts wherever the
    # robot booted and the masks would land in the wrong place.
    use_filters = LaunchConfiguration("use_costmap_filters").perform(context).strip().lower() in (
        "true", "1", "yes",
    )
    filter_msgs = []
    if use_filters and map_mode != "localize":
        filter_msgs.append(
            "[ob15 navigation] use_costmap_filters ignored: masks need map_mode:=localize "
            "on the map they were drawn for."
        )
        use_filters = False
    static_map = LaunchConfiguration("static_map").perform(context).strip()
    if static_map and map_mode != "localize":
        filter_msgs.append("[ob15 navigation] static_map ignored outside map_mode:=localize.")
        static_map = ""

    nav2_params, param_msgs = _prepare_nav2_params(
        LaunchConfiguration("nav2_params_file").perform(context),
        use_realsense in ("true", "1", "yes"),
        local_3d,
        use_filters=use_filters,
        static_map_topic="/map_static" if static_map else "",
        global_rolling_window=(map_mode == "slam"),
    )
    param_msgs = filter_msgs + param_msgs
    amcl_seed   = LaunchConfiguration("amcl_set_initial_pose").perform(context)
    amcl_ix     = LaunchConfiguration("amcl_initial_x").perform(context)
    amcl_iy     = LaunchConfiguration("amcl_initial_y").perform(context)
    amcl_iyaw   = LaunchConfiguration("amcl_initial_yaw").perform(context)

    actions = [LogInfo(msg=m) for m in param_msgs]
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
        slam_config = resolve_slam_params(LaunchConfiguration("slam_params").perform(context), pkg_bringup)
        actions.append(LogInfo(msg=f"[ob15_description] slam_toolbox parameters: {slam_config}"))
        # Defer SLAM until wheel odom + base_link→lidar_Link TF are up (avoids scan drops at boot).
        # 3.0s wasn't quite enough on Jetson -- "Message Filter dropping message: timestamp
        # earlier than all data in transform cache" fired once at startup (self-recovered,
        # but loses ~1s of scans every launch). 5.0s gives real margin.
        actions.append(
            TimerAction(
                period=5.0,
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
        # Optional second map for the global static layer (e.g. robot_zones' full-height
        # furniture map) while AMCL localizes against the lidar-plane map on /map.
        loc_nodes = ["map_server", "amcl"]
        if static_map:
            actions.append(
                Node(
                    package="nav2_map_server",
                    executable="map_server",
                    name="static_map_server",
                    output="screen",
                    parameters=[{
                        "yaml_filename": static_map,
                        "topic_name": "/map_static",
                        "frame_id": "map",
                        "use_sim_time": use_sim == "true",
                    }],
                )
            )
            loc_nodes.append("static_map_server")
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
                    "node_names":   loc_nodes,
                }],
            )
        )

    # ── Costmap filter servers (keepout + speed masks) ─────────────────────
    if use_filters:
        keepout_mask = LaunchConfiguration("keepout_mask").perform(context).strip()
        speed_mask = LaunchConfiguration("speed_mask").perform(context).strip()
        for path in (keepout_mask, speed_mask):
            if not os.path.isfile(path):
                raise FileNotFoundError(f"[navigation.launch.py] costmap filter mask not found: {path}")
        filter_nodes = []
        # (name prefix, mask yaml, filter_info type, base, multiplier) -- type/base/multiplier
        # match robot_zones/config/costmap_filters.yaml: keepout type 0 (base 0, x1); speed
        # type 1 = percent, speed% = 100 - mask.
        for prefix, mask, ftype, base, mult, info_topic in (
            ("keepout", keepout_mask, 0, 0.0, 1.0, "/costmap_filter_info"),
            ("speed", speed_mask, 1, 100.0, -1.0, "/speed_filter_info"),
        ):
            actions.append(
                Node(
                    package="nav2_map_server",
                    executable="map_server",
                    name=f"{prefix}_mask_server",
                    output="screen",
                    parameters=[{
                        "yaml_filename": mask,
                        "topic_name": f"/{prefix}_filter_mask",
                        "frame_id": "map",
                        "use_sim_time": use_sim == "true",
                    }],
                )
            )
            actions.append(
                Node(
                    package="nav2_map_server",
                    executable="costmap_filter_info_server",
                    name=f"{prefix}_filter_info_server",
                    output="screen",
                    parameters=[{
                        "type": ftype,
                        "filter_info_topic": info_topic,
                        "mask_topic": f"/{prefix}_filter_mask",
                        "base": base,
                        "multiplier": mult,
                        "use_sim_time": use_sim == "true",
                    }],
                )
            )
            filter_nodes += [f"{prefix}_mask_server", f"{prefix}_filter_info_server"]
        actions.append(
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_costmap_filters",
                output="screen",
                parameters=[{
                    "use_sim_time": use_sim == "true",
                    "autostart": True,
                    "bond_timeout": 4.0,
                    "node_names": filter_nodes,
                }],
            )
        )
        actions.append(LogInfo(msg=f"[ob15 navigation] costmap filters ON: {keepout_mask}, {speed_mask}"))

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
    # 2026-12-02: strip the robot's own arms from the head-camera cloud before STVL marks it.
    nav2_core_actions.append(
        Node(
            package="ob15_description",
            executable="cloud_self_filter.py",
            name="cloud_self_filter",
            output="screen",
            parameters=[{"use_sim_time": use_sim == "true"}],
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
            # Routed through velocity_smoother before it reaches the shared /cmd_vel_raw
            # topic (see nav2_params.yaml's velocity_smoother block for the full chain).
            remappings=[("cmd_vel", "/cmd_vel_nav_unsmoothed")],
        )
    )
    nav2_core_actions.append(
        Node(
            package="nav2_velocity_smoother",
            executable="velocity_smoother",
            name="velocity_smoother",
            output="screen",
            parameters=[
                nav2_params,
                {"use_sim_time": use_sim == "true"},
            ],
            remappings=[
                ("cmd_vel", "/cmd_vel_nav_unsmoothed"),
                ("cmd_vel_smoothed", "/cmd_vel_raw"),  # shared with xbox_teleop_node -- see
                # nav2_params.yaml's velocity_smoother comment for why this isn't arbitration
            ],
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
            # Without this, spin/backup publish straight to /cmd_vel, which
            # cmd_vel_limiter ALSO publishes to unconditionally at 30Hz -- with nothing
            # arriving on /cmd_vel_raw during a recovery, its 0.5s watchdog fires and it
            # publishes zero every ~33ms, so kiwi_drive sees roughly 3 zero Twists per
            # real recovery Twist and the base barely moves -> spin/backup time out.
            # Worse, it's a safety bypass -- recovery motion skipped the limiter's
            # clipping/slew AND the E-stop gate entirely. Route through the same path as
            # controller_server -> velocity_smoother -> /cmd_vel_raw -> cmd_vel_limiter
            # -> /cmd_vel.
            remappings=[("cmd_vel", "/cmd_vel_nav_unsmoothed")],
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
                {
                    "use_sim_time": use_sim == "true",
                    # Stock Nav2 trees minus BackUp (no rear sensing; see the XML headers).
                    # Absolute paths, so set here rather than in nav2_params.yaml.
                    "default_nav_to_pose_bt_xml": os.path.join(
                        pkg_bringup, "behavior_trees",
                        "navigate_to_pose_w_replanning_and_recovery.xml",
                    ),
                    "default_nav_through_poses_bt_xml": os.path.join(
                        pkg_bringup, "behavior_trees",
                        "navigate_through_poses_w_replanning_and_recovery.xml",
                    ),
                },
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
                    "velocity_smoother",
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
        DeclareLaunchArgument(
            "use_costmap_filters",
            default_value="false",
            description="Keepout + speed-limit masks from robot_zones. Only honoured with "
            "map_mode:=localize on the map the masks were drawn for (robot_zones/maps/).",
        ),
        DeclareLaunchArgument(
            "keepout_mask",
            default_value=_robot_zones_map("keepout_mask.yaml"),
        ),
        DeclareLaunchArgument(
            "speed_mask",
            default_value=_robot_zones_map("speed_mask.yaml"),
        ),
        DeclareLaunchArgument(
            "slam_params",
            default_value="",
            description="slam_toolbox parameter file for map_mode:=slam: a path, or a bare file name looked up in this package's "
            "config/ (e.g. slam_toolbox_mapping.yaml for mapping a new room). Empty = config/slam_toolbox.yaml.",
        ),
        DeclareLaunchArgument(
            "static_map",
            default_value="",
            description="Optional second map for the global static layer (served on "
            "/map_static), e.g. robot_zones/maps/apartment.yaml while AMCL uses the "
            "lidar-plane map passed as map:=. localize mode only.",
        ),
        DeclareLaunchArgument(
            "local_costmap_3d",
            default_value="stvl",
            description="'stvl' = obstacle_layer (/scan) + Spatio-Temporal Voxel Layer "
            "(RealSense cloud); 'voxel' = single nav2 VoxelLayer. Falls back to 'voxel' "
            "automatically if spatio_temporal_voxel_layer isn't installed.",
        ),
        OpaqueFunction(function=_nav2_nodes),
    ])
