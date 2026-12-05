# OB15 Navigation Runbook

How to bring up the OB15 base, map while navigating, save and reuse a map, and command
the robot through Nav2, from the RViz panel, the CLI, or Python.

Commands assume the Jetson (`~/ros2_ws`) unless marked **PC1** (remote RViz machine).

---

## 0. One-time setup

```bash
# STVL for the 3D local costmap (falls back to nav2 VoxelLayer if absent)
sudo apt install ros-humble-spatio-temporal-voxel-layer

# Build (symlink install: later config/launch edits are live without rebuilding,
# but NEW files need a rebuild)
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

Add to `~/.bashrc` on **both** the Jetson and PC1:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=<same number on both machines>
```

Sync clocks between the Jetson and PC1 (chrony/NTP to the same source). Most "TF lookup
would require extrapolation into the future" errors in RViz are clock skew, not robot bugs.

---

## 1. Pre-flight hardware check (robot on the floor, wheels clear)

```bash
~/ros2_ws/src/ob15_description/scripts/verify_sensors.sh   # LD06 + BNO055 + serial ports
i2cdetect -y -r 7          # BNO055 must show 28
rs-enumerate-devices -s    # RealSense must be listed (USB3 port/cable if not)
ls /dev/ttyTHS1 /dev/ttyACM*   # lidar UART + servo buses
```

If the RealSense isn't detected, you can still run with `use_realsense:=false` (lidar-only
costmaps). Do **not** launch with `use_realsense:=true` and no camera: the local costmap
will wait for a cloud that never comes.

Make sure LeRobot's `ob15_host` isn't running. It holds the same servo serial ports.

---

## 2. Bring up (default: apartment map, AMCL, zones + costmap masks)

```bash
ros2 launch ob15_description nav_bringup.launch.py
ros2 run ob15_description check_stack.py      # ~40 s later: PASS/WARN/FAIL per component
```

With no arguments this starts: URDF/TF, STS3215 wheel driver, kiwi-drive odometry, LD06
`/scan`, RealSense (+ `/depth_scan`, point cloud for STVL), map_server + AMCL on
`robot_zones/maps/apartment_lidar.yaml` (`/map`, `map→odom`), the full-height
`apartment.yaml` on `/map_static` for global planning, keepout + speed costmap filters,
Nav2 (planner, controller, smoother, behaviors, BT navigator), `robot_safety`
(cmd_vel_limiter + safety_monitor), and `go_home_node`.

`imu_type` defaults to `none` while the BNO055 is off the I2C bus: odometry is wheels
only and safety_monitor watches the RealSense IMU (`/camera/camera/imu`). Pass
`imu_type:=bno055` once it is fixed. A map path that doesn't exist now aborts the launch
(previously an empty `$Z` silently started Nav2 with no map and no `map` frame).

AMCL starts at (0, 0); set the real pose with **2D Pose Estimate** (see §6).
To build a new map instead: `map_mode:=slam` (drops the apartment map, masks and static map).
Every launch file and what it is for: `launch/README.md`.

Useful variants:

| Need | Add |
|---|---|
| No RealSense | `use_realsense:=false` |
| Old single VoxelLayer instead of STVL | `local_costmap_3d:=voxel` |
| Sensors/base only, no Nav2 | `launch_navigation:=false` |
| BNO055 working again: BNO055 + EKF fused odometry | `imu_type:=bno055` |
| No IMU at all (BNO055 broken **and** no RealSense) | `use_realsense:=false` (IMU impact detection off) |
| Build a new map (slam_toolbox, navigate while mapping) | `map_mode:=slam` |
| Change lidar field of view (default: front 180°, rear 90°–270° masked) | `lidar_angle_crop_min:=… lidar_angle_crop_max:=…`, or `lidar_enable_angle_crop:=false` for raw 360° |
| Arms/grippers too | use `full_bringup.launch.py` instead (same args) |

Startup is staged: slam_toolbox starts at about 5 s, Nav2 core at about 4 s after the
include. Give it about 15 s.

### Check it's healthy (second terminal)

```bash
ros2 topic hz /scan                  # ~10 Hz
ros2 topic hz /odom                  # wheel odom
ros2 topic hz /bno055/imu            # ~50 Hz
ros2 topic hz /odometry/filtered     # EKF, ~50 Hz
ros2 topic hz /camera/camera/depth/color/points   # ~15 Hz (if RealSense)
ros2 run tf2_ros tf2_echo map base_link           # must resolve: full TF chain is up
ros2 lifecycle get /controller_server             # active [3]
ros2 lifecycle get /bt_navigator                  # active [3]
```

The launch log also prints which IMU the safety monitor watches, e.g.
`[ob15] safety_monitor IMU: /bno055/imu`. That IMU **must** be publishing: if it goes
silent, `safety_monitor` latches the E-stop (10 s after launch for the BNO055, 30 s for the
RealSense) and the wheels won't move. Check with `ros2 topic hz /bno055/imu` or
`ros2 topic hz /camera/camera/imu`, and clear a latched stop with
`ros2 service call /safety_monitor/reset_estop std_srvs/srv/Trigger`.

Look for one of these in the launch log so you know which local costmap you got:
- `local costmap: obstacle_layer (/scan) + STVL (RealSense)` (what you want)
- `local costmap: nav2 VoxelLayer (spatio_temporal_voxel_layer is not installed ...)`

Quick odometry sanity check: drive 1 m forward with the joystick and confirm
`ros2 topic echo /odometry/filtered --field pose.pose.position` moves about 1.0 in x.
Then rotate 360° in place and confirm yaw returns near its start. If yaw drifts a lot,
fix that before trusting any navigation.

---

## 3. Watch it from PC1

```bash
# PC1
ros2 launch ob15_description rviz_only.launch.py
```

Use `rviz_only`, **not** `display.launch.py` (that starts a second robot_state_publisher
and corrupts TF). In RViz:

- Fixed Frame: `map` (already the default in `ob15.rviz`).
- Add **Panels → Add New Panel → nav2_rviz_plugins → Navigation 2** (pause/resume/cancel,
  BT status).
- Useful displays: `Map /map`, `Map /global_costmap/costmap`, `Map /local_costmap/costmap`,
  `Path /plan`, `Path /local_plan`, `LaserScan /scan`,
  `PointCloud2 /local_costmap/voxel_grid` (STVL voxels; only published with `publish_voxel_map: true` in `nav2_params.yaml`, off by default to save CPU).

---

## 4. Build the first map

Start in SLAM mode (the default is now localize on the apartment map):

```bash
ros2 launch ob15_description nav_bringup.launch.py map_mode:=slam
```

You can send Nav2 goals straight away (unknown space is plannable,
`allow_unknown: true`), but the first pass is easiest with the joystick:

```bash
ros2 launch ob15_description teleop_joy.launch.py
```

| Xbox | Action |
|---|---|
| **A** | activate (starts inactive) |
| **B** | stop + deactivate |
| Left stick | drive / strafe |
| Right stick X | rotate |
| LB / RB | speed down / up |
| **Y** / **X** | pause / resume mapping |

Mapping tips for slam_toolbox with the LD06:
- Drive slowly. Rotate slowly (fast spins smear scans and slip kiwi wheels).
- Close loops: come back past where you started so loop closure can correct drift.
- Pause mapping (Y) when people walk around or while you reposition it by hand.

---

## 5. Save the map

```bash
mkdir -p ~/maps
# 2D occupancy grid for map_server/AMCL (.pgm + .yaml)
ros2 run nav2_map_server map_saver_cli -f ~/maps/apartment -t /map \
  --ros-args -p save_map_timeout:=5000.0

# slam_toolbox pose graph, to continue mapping later or for slam_toolbox localization
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '/home/jetson/maps/apartment'}"
```

---

## 6. Navigate on a saved map (AMCL)

The apartment map is the default (§2) -- no arguments needed:

```bash
ros2 launch ob15_description nav_bringup.launch.py
```

- `map` (default `robot_zones/maps/apartment_lidar.yaml`): lidar-plane slice; AMCL localizes against this (`/map`).
- `static_map` (default `apartment.yaml`): full-height furniture map for global planning (`/map_static`).
- `use_costmap_filters` (default `true`): closet keepout + speed limits (doorways 40%,
  bathroom 50%, kitchen/dining 70%). Ignored in SLAM mode, since the masks would land in
  the wrong place. The zone poses in `robot_zones/config/apartment_zones.yaml` are only
  valid on this map.

A different saved map (full path; the masks only fit the apartment map):

```bash
ros2 launch ob15_description nav_bringup.launch.py \
  map:=$HOME/maps/other.yaml static_map:= use_costmap_filters:=false
```

Then set the initial pose: in RViz, use **2D Pose Estimate** and drag where the robot
actually is. Or seed it at launch with `amcl_initial_x:=… amcl_initial_y:=… amcl_initial_yaw:=…`
if the robot always starts from the same spot. Drive a little and watch the laser scan
snap onto the map walls before sending goals.

Use **SLAM mode** while the space is still changing or unmapped. Use **localize mode**
for day-to-day operation once the map is good. It's more repeatable, and the zone and
home poses stay valid.

---

## 7. Controlling the robot through Nav2

### How commands reach the wheels

```
Nav2 controller_server ─► /cmd_vel_nav_unsmoothed ─► velocity_smoother ─┐
Nav2 behavior_server (spin/wait) ─► /cmd_vel_nav_unsmoothed ────────────┤
  (velocity_smoother output = /cmd_vel/nav, priority 10)                  │
xbox_teleop_node (/cmd_vel/teleop_joy 100), Foxglove/web drive (/cmd_vel/teleop_foxglove 90),
ob15_mission dock/undock (/cmd_vel/dock 60) ────────────────────────────┼─► twist_mux ─► /cmd_vel_raw
(policy base motion is NOT on this path: the base is driven on the motor bus) ┘        │
                                       cmd_vel_limiter (clip, slew, watchdog, E-stop)
                                                                                 ▼
                                                     /cmd_vel ─► ob15_kiwi_drive_node ─► wheels
```

Rules that follow from this:
- **Everything goes through `cmd_vel_limiter`**. Never publish to `/cmd_vel` directly.
- **`twist_mux` arbitrates** (config/twist_mux.yaml): joystick 100 > Foxglove/web drive 90 > dock 60 > nav 10, and `/e_stop` locks all inputs.
  Moving the joystick overrides a running Nav2 goal; the goal is not cancelled and resumes when the stick is released (0.3 s). Nothing may publish
  `/cmd_vel_raw` directly (`test_cmd_vel_publishers.py`).
- **Nav2 never drives backwards.** The lidar only covers the front 180° and the camera
  faces forward, so `min_vel_x` is 0 and the BackUp recovery is removed (custom BTs in
  `behavior_trees/`). Nav2 still strafes and rotates in place. To get out of a dead end
  it rotates, then strafes or drives forward. If it's truly boxed in, cancel and reverse
  it by joystick (manual teleop can still reverse, so check behind first).
- Speed caps stack. DWB and the smoother allow 0.20 m/s and 0.40 rad/s; the limiter caps
  at 0.3 m/s and 1.0 rad/s. To go faster, raise `FollowPath` max_vel_*, then
  `velocity_smoother` max_velocity/min_velocity to match, then `safety_max_linear_vel` /
  `safety_max_angular_vel` if needed.

### Emergency stop (software)

```bash
ros2 service call /cmd_vel_limiter/set_active std_srvs/srv/SetBool "{data: false}"  # wheels forced to 0
ros2 service call /cmd_vel_limiter/set_active std_srvs/srv/SetBool "{data: true}"   # re-enable
ros2 service call /safety_monitor/reset_estop std_srvs/srv/Trigger                  # clear a latched E-stop
```

Xbox **B** also stops teleop input. Keep a hand near the physical power cut for early runs.

### Named places ("go to the kitchen")

`nav_bringup` starts `go_to_zone`, which drives to any zone in
`robot_zones/config/apartment_zones.yaml`. Rooms go to their pose; work surfaces go to
their `approach_pose` (0.30 m back). It only works on the apartment map (the default
localize setup) after the starting pose is set. In SLAM mode, or on another map, every
request is refused, because the zone poses would point at the wrong spots.

```bash
ros2 run ob15_description go_to --list          # places
ros2 run ob15_description go_to kitchen         # drive there; Ctrl-C cancels
ros2 run ob15_description go_to --cancel
```

**From PC2 or a phone:** start the web panel on the Jetson, then open
`http://<jetson-ip>:8080` on the other device. The **GO TO**
card (under E-STOP, on every tab) lists rooms and work surfaces, with GO, CANCEL and live
distance remaining.

```bash
ros2 launch robot_web_ui web_ui.launch.py     # on the Jetson, in a sourced shell
```

Places still at the 0,0,0 placeholder (currently `packing_station`) are listed but
greyed out and refused. Work-surface poses were generated from the scan; measure them
at the real demo spots before relying on them for manipulation.

### A) RViz (interactive)
- **Nav2 Goal** tool: click and drag a goal pose on the map.
- Navigation 2 panel: **Waypoint / Nav Through Poses mode** queues several poses, then
  start; **Cancel** aborts.

### B) CLI

```bash
# Go to (x=1.5, y=0.5) facing +90° (quaternion z=sin(yaw/2), w=cos(yaw/2))
ros2 action send_goal --feedback /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 1.5, y: 0.5}, \
   orientation: {z: 0.7071, w: 0.7071}}}}"

# Several poses in one plan
ros2 action send_goal /navigate_through_poses nav2_msgs/action/NavigateThroughPoses \
  "{poses: [{header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.0}, orientation: {w: 1.0}}}, \
            {header: {frame_id: map}, pose: {position: {x: 2.0, y: 1.0}, orientation: {w: 1.0}}}]}"

# Home pose (config/home_pose.yaml) and cancel
ros2 service call /go_home_node/go_home std_srvs/srv/Trigger
ros2 service call /go_home_node/cancel  std_srvs/srv/Trigger
ros2 topic echo /go_home_node/status

# Clear stale obstacles if the robot thinks it's boxed in
ros2 service call /local_costmap/clear_entirely_local_costmap nav2_msgs/srv/ClearEntireCostmap
ros2 service call /global_costmap/clear_entirely_global_costmap nav2_msgs/srv/ClearEntireCostmap
```

Ctrl-C on `ros2 action send_goal` cancels the goal.

### C) Python (`nav2_simple_commander`): the best option for scripted tasks

```python
#!/usr/bin/env python3
import math
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


def pose(nav, x, y, yaw):
    p = PoseStamped()
    p.header.frame_id = "map"
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x, p.pose.position.y = x, y
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return p


rclpy.init()
nav = BasicNavigator()
# SLAM mode: slam_toolbox isn't a lifecycle node, so don't let it wait on 'amcl'.
# Localize mode: use the default (localizer='amcl'), which also waits for an initial pose.
nav.waitUntilNav2Active(localizer="bt_navigator")

nav.goToPose(pose(nav, 1.5, 0.5, math.pi / 2))
while not nav.isTaskComplete():
    fb = nav.getFeedback()
    if fb and fb.navigation_time.sec > 120:
        nav.cancelTask()

print({TaskResult.SUCCEEDED: "arrived", TaskResult.CANCELED: "canceled",
       TaskResult.FAILED: "failed"}[nav.getResult()])

# Multi-stop: nav.goThroughPoses([pose(...), pose(...)])
# (followWaypoints() needs waypoint_follower, which this stack doesn't launch yet.)
rclpy.shutdown()
```

### D) Named places (zones) and skills
- `robot_zones/config/apartment_zones.yaml` holds parking poses per zone. To calibrate,
  drive to each spot (localize mode) and copy the pose from
  `ros2 run tf2_ros tf2_echo map base_link`. Also set `home_pose.yaml` the same way.
- `ros2 run robot_zones zone_server` serves GetZone / GetZoneAt / ListZones.
- `ros2 run skill_executor skill_executor` exposes the `~/execute_skill` action
  (RunPolicy): navigate to the zone, preset the lift, hand off to a LeRobot policy via
  `robot_lerobot_bridge` (`ros2 launch robot_lerobot_bridge bridge.launch.py`).
  Nav2 is idle while the policy runs; the base still goes through `cmd_vel_limiter`.

### Getting good autonomous behaviour (recommended order)
1. **Odometry first.** The 1 m and 360° checks in §2 must pass. Bad odom shows up as
   SLAM smearing, AMCL jumps, and "Failed to make progress".
2. **Map in SLAM mode, then operate in localize mode.**
3. **Keep the head still while navigating.** The RealSense frustum and STVL assume the
   camera pose is known from `/joint_states`. Head sweeps during recoveries are fine;
   arbitrary head motion while driving degrades the costmap.
4. **Tune with RViz open:** if it hugs walls, raise `BaseObstacle.scale` or local
   `inflation_radius`. If it stalls in doorways, lower them. If goals end with oscillation,
   loosen `xy_goal_tolerance` / `yaw_goal_tolerance`.
5. **Raise speeds only after several clean runs** (three places, see above).
6. Next upgrades: `twist_mux` (proper joystick-over-Nav2 priority),
   `nav2_collision_monitor` (last-moment stop in front of the limiter), waypoint_follower,
   MPPI controller (Omni motion model), and VIO.

---

## 8. Troubleshooting

| Symptom | Likely cause / fix |
|---|---|
| `frame map does not exist` at startup | slam_toolbox not up yet. Wait; if it persists, check `/scan` is publishing |
| Robot won't move, goal accepted | `ros2 topic echo /cmd_vel_raw` (Nav2 output?) → `/cmd_vel` (limiter output?). Check `/e_stop` is false and `set_active` is true, and the controller is `active` |
| Local costmap never updates | RealSense missing while `use_realsense:=true`. Use `use_realsense:=false` |
| `Sensor origin ... out of map bounds` | camera outside local window; local costmap is 7×7 m, fine unless resized smaller |
| "Failed to make progress" / recovery loops | wheel slip or odom scale. Check §2 odom test; `progress_checker` is already loose |
| Spin doesn't move the base | should be fixed (behavior_server now routed via limiter). Check the remap is in `navigation.launch.py` |
| bt_navigator fails: `"backup" action server not available` | it loaded a stock Nav2 BT. Check the `default_nav_*_bt_xml` overrides in `navigation.launch.py` and rebuild so `behavior_trees/` is installed |
| Robot stuck facing a wall, won't reverse | by design (no rear sensing). Cancel, check behind, reverse with the joystick |
| planner_server dies (exit -11) | Known on early SLAM maps with SmacPlanner2D. Fallback: set `GridBased.plugin: "nav2_navfn_planner/NavfnPlanner"` |
| RViz on PC1: extrapolation / queue full | Clock skew, or `display.launch.py` running. Use `rviz_only` and sync clocks |
| Map tearing / two map sizes alternating | Two slam_toolbox instances on the same `ROS_DOMAIN_ID`. Run only one |
| Yaw drifts while head moves | Should not happen now; RealSense IMU is no longer fused in the EKF |

## 9. Shutdown

Cancel any goal, press Xbox **B**, then Ctrl-C the launch. Wait for the servo nodes to
exit (they can take ~5 s). Save the map **before** shutting down if you mapped.
