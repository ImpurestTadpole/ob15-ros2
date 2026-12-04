# OB15 ROS 2 workspace

Ground truth for the OB15 robot's ROS 2 stack. The robot is a mobile bimanual manipulator: two arms, a three-wheel
holonomic (kiwi) base, a pan/tilt head, a lift and PincOpen grippers. It runs ROS 2 Humble on a Jetson Orin Nano,
with an LD06 lidar, a RealSense D435i and a BNO055 IMU. ROS handles navigation, mapping, safety and docking at a station.
LeRobot policies handle the manipulation, and `ob15_mission` hands the hardware back and forth between the two.

The robot's own repository (`~/ros2_ws` on the Jetson) is the source of truth. This repository is a mirror of its `main`
branch; see [Syncing](#syncing). History starts on 2026-08-30. What happened on 2026-12-03/04 is told in
[docs/HISTORY.md](docs/HISTORY.md).

## Package map (`src/`)

| Package | What it is |
|---|---|
| `ob15_description` | Canonical bring-up: URDF/xacro, ros2_control, launch files, Nav2 / EKF / SLAM parameters, kiwi drive node, `cloud_self_filter`, `selftest`, udev rules. Start with `ARCHITECTURE.md` and `docs/NAV_RUNBOOK.md`. |
| `ob15_mission` | Missions on top of Nav2: `mission_runner` (task graphs), `teach_station`, the `station` docking backend (shape matching, strafe assist), `relocalize`, `explore` (frontier mapping), `do_task` (zone, station, policy). See [src/ob15_mission/README.md](src/ob15_mission/README.md). |
| `robot_web_ui` | Browser panel (port 8080): drive, map, missions, body, system, self-test. See [src/robot_web_ui/docs/OPERATOR.md](src/robot_web_ui/docs/OPERATOR.md). |
| `robot_safety` | `safety_monitor` with the latching software e-stop, and `cmd_vel_limiter`. |
| `robot_zones`, `robot_zones_msgs` | Zone definitions, costmap filter masks and queries; the apartment map. |
| `skill_executor`, `skill_msgs`, `robot_lerobot_bridge` | Older skill sequencing and the ZMQ bridge to LeRobot. `ob15_mission` is the current path. |
| `sts3215_control` | Feetech STS3215 servo node (wheels, lift, head). |
| `self_collision_monitor` | Arm self-collision checks. |
| `ob15_moveit_config` | MoveIt configuration for the arms. |
| `bob_1`, `archive/` | The predecessor robot and retired drafts. Kept for reference. |

Not in this repository, but needed to build: `bno055`, `ldlidar_stl_ros2`, `realsense-ros`, `pinc_open_driver`, `SCServo_Linux`,
`ros2_icm20948`. See [docs/DEPENDENCIES.md](docs/DEPENDENCIES.md) and `scripts/fetch_deps.sh`.

## Maps

Maps are specific to a site and are not in this repository. Build one with SLAM (the panel's SYSTEM tab starts SLAM with the
mapping tuning, or `map_mode:=slam`), save it to `~/maps`, then localize on it. Without a map argument `nav_bringup` looks for the
original apartment map in `robot_zones/maps`, which a public checkout does not have, and stops with `map:=... does not exist`. So always pass your own map:

```bash
ros2 launch ob15_description nav_bringup.launch.py imu_type:=bno055 map_mode:=localize \
    map:=$HOME/maps/NAME.yaml static_map:=none use_costmap_filters:=false
```

The same default applies to `navigation.launch.py` (keepout and speed masks, used only with `use_costmap_filters:=true`) and to
`go_to_zone_node.py` (`expected_map_yaml`). `robot_zones/config/apartment_zones.yaml` describes the original apartment; redraw zones on your own map
(panel EDIT ZONE, saved to `~/ob15_missions/zones.yaml`).

## Build

```bash
source /opt/ros/humble/setup.bash
scripts/fetch_deps.sh                 # third-party drivers (once)
colcon build --symlink-install
source install/setup.bash
```

## Bring up

Everything that moves the robot needs a person at the hardware e-stop. The software e-stop only stops the base: the arms and
lift are driven directly by the LeRobot rollout.

```bash
# the panel (it never starts the nav stack by itself)
setsid nohup ros2 launch robot_web_ui web_ui.launch.py >> ~/web_ui.log 2>&1 &     # http://<jetson-ip>:8080

# or by hand: navigation on a saved map
ros2 launch ob15_description nav_bringup.launch.py imu_type:=bno055 map_mode:=localize map:=$HOME/maps/<map>.yaml
```

Set the pose (panel: DRIVE > AUTO-LOCALIZE or SET AS INITIAL POSE) and wait for the readiness banner to go green.
`ob15_description/docs/NAV_RUNBOOK.md` has the full procedure, and the panel runbook is below.

## Map a new area

Start the stack with `map_mode:=slam` (the panel's SYSTEM tab does it with the mapping tuning,
`config/slam_toolbox_mapping.yaml`), then either drive with the DRIVE tab or run `ros2 run ob15_mission explore`
(geofenced frontier exploration, MISSIONS > MAPPING). Save the map from the panel (SAVE MAP NOW); a saved map has an
id of the form `name@hash`, and landmarks (waypoints, station predocks, zones) are tagged with it. Details:
[OPERATOR.md](src/robot_web_ui/docs/OPERATOR.md) section 2, [ob15_mission/README.md](src/ob15_mission/README.md) "Autonomous mapping".

## Teach a station

1. Place the robot by hand at the exact pose the policy was recorded at (arms as in the recording).
2. `ros2 run ob15_mission teach_station NAME` (nothing moves). It saves the table's lidar and depth signature.
3. Put the robot about 0.7 m straight back, then press SET PREDOCK FROM HERE in the panel (or `ros2 run ob15_mission set_predock NAME`).

## Do a task

`ros2 run ob15_mission do_task ZONE [--dry-run]`, or MISSIONS > DO TASK in the panel. The plan is: preflight, relocalize (if AMCL is
unsure), Nav2 to the predock, relocalize again at the predock if needed, dock at the station, run the policy, undock, optionally drive back.
Failure reasons and what to do about each are in the OPERATOR.md table.

## Tests

```bash
source /opt/ros/humble/setup.bash
cd src/ob15_mission && python3 -m pytest test -q            # 193 at f1bdc59
cd src/robot_web_ui && python3 -m pytest test -q            # 59 at fb508fa
cd src/ob15_description && python3 -m pytest test -q        # 42 at fb508fa
```

ROS-graph tests set `ROS_LOCALHOST_ONLY=1` and a private `ROS_DOMAIN_ID`, so they never reach the robot. The tests that use a
real rclpy graph need the Humble packages sourced. One timing test in `ob15_mission/test/test_relocalize.py` is flaky under load.

## Syncing

The Jetson holds the repository. After commits on the Jetson, `~/ob15_ros_tools/sync_github.sh` on PC1 pulls from it and pushes to GitHub.
Do not commit on GitHub: the next sync would refuse or overwrite it.

## Network addresses

`10.0.0.79` (Jetson) and `10.0.0.122` (the policy server) appear in docs and config. They are DHCP addresses on one LAN and may change.
