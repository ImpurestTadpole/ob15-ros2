# ob15_description launch files

**Start here:** `nav_bringup.launch.py` (Jetson). With no arguments it brings up the
current working configuration:

```bash
ros2 launch ob15_description nav_bringup.launch.py
ros2 run ob15_description check_stack.py      # ~40 s later, in a second terminal
```

Default = wheels + LD06 + RealSense + Nav2 in **localize** mode (AMCL) on the apartment
map from `robot_zones/maps/`, full-height planning map, keepout + speed masks,
`imu_type:=none` (BNO055 is off the I2C bus; safety_monitor uses the RealSense IMU).
AMCL starts at (0, 0) -- set the real pose with RViz **2D Pose Estimate** (Fixed Frame `map`).
Also starts `go_to_zone` (named places: `ros2 run ob15_description go_to kitchen`, or the
web UI's GO TO card).

## Navigate on the apartment map with obstacle avoidance

The default launch, spelled out:

```bash
Z=$(ros2 pkg prefix robot_zones)/share/robot_zones/maps
ros2 launch ob15_description nav_bringup.launch.py \
  map_mode:=localize map:=$Z/apartment_lidar.yaml static_map:=$Z/apartment.yaml \
  use_costmap_filters:=true use_realsense:=true local_costmap_3d:=stvl
```

Then set the starting pose with RViz **2D Pose Estimate** and send goals (RViz Nav2 Goal,
`ros2 run ob15_description go_to kitchen`, or the web UI's GO TO card).

What each part does:
- `map:=…apartment_lidar.yaml`: AMCL localizes against the apartment scan (`/map`).
- `static_map:=…apartment.yaml`: full-height furniture map for global planning (`/map_static`).
- **Obstacle avoidance is live** on top of the saved map. The local costmap marks anything
  the sensors see right now: the LD06 lidar (front 180°) in a 2D layer, and the RealSense
  depth cloud in STVL, which catches table tops, chair seats and other things above the
  lidar plane. The global costmap adds live lidar obstacles too, so routes replan around a
  blocked doorway. People, moved chairs and boxes are avoided even though they aren't in
  the saved map.
- `use_costmap_filters:=true`: closet keepout + speed limits (doorways 40%, bathroom 50%,
  kitchen/dining 70%).

**Why not SLAM on top of the apartment map?** slam_toolbox can only continue mapping from
its own saved pose graph (`.posegraph`/`.data`). The apartment map exists only as an
image map (`.pgm`/`.yaml`) from the PC2 scan, so SLAM can't start from it. Live obstacles
don't need SLAM (see above); SLAM would only make *permanent* changes to the saved map.
`map_mode:=slam` builds a new map from scratch in a new frame instead. The zones, masks
and go-to places are only valid on the apartment map, so in SLAM mode the costmap filters
and go-to are switched off automatically.

## Entry points (run these)

| File | Where | What |
|---|---|---|
| `nav_bringup.launch.py` | Jetson | **Base + sensors + Nav2 + safety.** The working default. |
| `bringup.launch.py` | Jetson | Arms / head / gantry / grippers (ros2_control). Run alongside nav_bringup. |
| `full_bringup.launch.py` | Jetson | nav_bringup + bringup in one command. Every nav_bringup argument passes straight through, with nav_bringup's defaults (nothing re-declared). |
| `rviz_only.launch.py` | PC | RViz viewer for the running robot. Starts nothing else. |
| `teleop_joy.launch.py` | Jetson | Wired Xbox controller (through the safety limiter). |
| `auto_map.launch.py` | Jetson | Unattended wander for mapping; needs nav_bringup `map_mode:=slam` running. |
| `display.launch.py` | PC | URDF/mesh preview with sliders. **Never** while the real robot is running -- it publishes its own `/tf` and `/joint_states`. |

## Included by the above (don't run directly)

| File | Included by |
|---|---|
| `robot_nav.launch.py` | nav_bringup, full_bringup, rtabmap_mapping, moveit_live -- wheels, lidar, RealSense, IMU/EKF, TF |
| `navigation.launch.py` | nav_bringup -- map_server/AMCL or slam_toolbox, planner, controller, BT, costmap filters |
| `imu_bno055.launch.py`, `imu_icm20948.launch.py` | robot_nav (`imu_type:=bno055` / `icm20948`) |
| `rtabmap_mapping.launch.py` | nav_bringup `use_rtabmap:=true` |

## Velocity arbitration (autonomy plan, phase 1)

`nav_bringup` starts `twist_mux` (`config/twist_mux.yaml`, `use_twist_mux:=true`): the highest-priority source that is still alive drives the base, and
`/e_stop` locks all of them. Inputs: `/cmd_vel/teleop_joy` 100, `/cmd_vel/teleop_foxglove` 90, `/cmd_vel/dock` 60, `/cmd_vel/policy` 50 (no publisher: during a
policy the base is driven on the motor bus, outside this chain), `/cmd_vel/nav` 10. Output: `/cmd_vel_raw` -> `cmd_vel_limiter` -> `/cmd_vel`.
A source must publish only while it wants to drive (and one zero when it lets go): idle zeros would hold its priority.
`cmd_vel_source` (robot_safety, listens only) publishes which input the mux is passing on `/ob15/cmd_vel_source` (JSON; `unknown` until it has heard `/e_stop`, `e_stop` while locked), and `/ob15/status.detail` shows `driving: <source>` while a source is moving the base. Its rule is `robot_safety/velocity_source.py`, tested against `config/twist_mux.yaml`.

**Collision monitor and gate** (`use_collision_monitor:=true`, default): the mux output goes to `/cmd_vel_mux`, `nav2_collision_monitor`
(`config/collision_monitor.yaml`: `FootprintApproach` = the footprint + 1 cm, velocity projected 1 s ahead including rotation, so a move toward an obstacle slows to a stop at contact while a reverse or a turn away passes (its shape comes from `footprint_pub` on `/ob15/collision_footprint`: Humble approach polygons ignore `points`; Humble keeps the last footprint forever, so a dead `footprint_pub` leaves the rule on, a never-started one leaves it off; launch respawns it after 2 s and `/ob15/status` detail says "collision monitor: no footprint" while it is not arriving). **Fail closed (H6b): `cmd_vel_gate` also watches `/ob15/collision_footprint`: with no message for 1 s (or never since start) the monitor path is closed, i.e. the equivalent of a full stop zone: nothing from the monitor reaches the limiter (one zero is said), and it reopens by itself when the footprint is back. No e-stop is latched: the dock bypass is unaffected, nothing needs clearing.**; `PolygonStop` = an emergency ring at footprint + 1 cm that stops every direction; slowdown zone = footprint + 15 cm at 50 %, sources `/scan` and the self-filtered depth cloud, the cloud only with
`use_realsense:=true`) writes `/cmd_vel_safe`, and `cmd_vel_gate` (robot_safety, the only publisher of `/cmd_vel_raw`) forwards it to the limiter ONLY while its own copy of
the source tracker names a source. Unknown (`/e_stop` never heard), nobody fresh, or the e-stop lock = nothing is forwarded (one zero is said when passing stops).
**The dock skips the monitor** (it approaches a table inside the footprint margins and enforces its own stop rules) but not the mux, the limiter or the gate: the bypass needs
all of (1) the tracker says dock is the winner, (2) no higher-priority input is fresh, (3) the mux output equals a recent `/cmd_vel/dock` message; otherwise the command goes
through the monitor. A source silent for `source_timeout` (1 s) makes the monitor stop the base. An obstacle already inside the + 1 cm ring (more than 3 scan points) still stops every direction, also the way out: Humble cannot tell directions apart there.
`use_collision_monitor:=false` feeds the mux straight to `/cmd_vel_raw` (no monitor, no gate). A missing package with the monitor enabled aborts the launch with the reason.

## Common variations

```bash
# Build a new map instead of using the apartment map
ros2 launch ob15_description nav_bringup.launch.py map_mode:=slam
# Sensors only, no Nav2
ros2 launch ob15_description nav_bringup.launch.py launch_navigation:=false
# BNO055 back on the bus
ros2 launch ob15_description nav_bringup.launch.py imu_type:=bno055
# ICM20948 fallback IMU (only if one is wired; driver in src/archive/ros2_icm20948)
ros2 launch ob15_description nav_bringup.launch.py imu_type:=icm20948
# No IMU at all (camera unplugged): disables the stale-IMU E-stop
ros2 launch ob15_description nav_bringup.launch.py use_realsense:=false
# Clear a latched E-stop
ros2 service call /safety_monitor/reset_estop std_srvs/srv/Trigger
```

Map paths must be full paths; a missing file now stops the launch with an error
instead of starting Nav2 without a map.

Archived: ROS 1 XML `display.launch` / `gazebo.launch` (referenced a non-existent
`ob15_v3.4.0` package) are in `../archive/launch_ros1/`.
