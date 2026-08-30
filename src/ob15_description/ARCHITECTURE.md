# OB15 Architecture: Wiring, URDF/Control, Navigation, and LeRobot Interplay

*(Moved here from `archive/bob_1/ARCHITECTURE.md` -- `ob15_description` is now the
canonical bringup package; `bob_1` is archived. See `full_bringup.launch.py` for the
single-command entry point, or `nav_bringup.launch.py` + `bringup.launch.py` for the
two-terminal form.)*

This document covers: (1) the per-limb serial bus wiring and how to migrate it
incrementally, (2) the URDF/xacro and ros2_control architecture (including where the
PincOpen gripper fits as the end effector), (3) how Nav2/SLAM/the lidar work today, (4)
how that navigation stack interacts with LeRobot policy execution -- including a real
gap around localization continuity, and (5) what's needed on each side of the
ROS2↔LeRobot bridge.

## 1. Serial bus wiring

### Current wiring (2 physical Feetech USB adapters)

| Bus | Device | Motors |
| --- | --- | --- |
| bus1 | `/dev/ttyACM1` (`/dev/ob15_bus1` once udev is set up) | left arm (IDs 1-6) + base wheels (IDs 7-9) |
| bus2 | `/dev/ttyACM0` (`/dev/ob15_bus2`) | right arm (IDs 1-6) + head (IDs 7-8) + lift (ID 9) |

This is why Nav2 and LeRobot policy execution can never run at the same time today:
whichever process holds the serial port for bus1 owns the left arm *and* the wheels
together, so releasing the wheels to Nav2 means releasing the left arm too (and vice
versa for bus2's right arm / head / lift).

### Migrating to per-limb ports

Every limb can move to its own dedicated USB-serial adapter independently -- there's no
all-or-nothing requirement. Two places need to agree on the port for a given limb:

- **LeRobot side**: `OB15Config.left_arm_port` / `right_arm_port` / `base_port` /
  `head_port` / `lift_port` (`lerobot/robots/ob15/config_ob15.py`). Ports that resolve to
  the same string are automatically merged onto one physical bus -- this is what makes
  the split incremental. Defaults reproduce the current 2-bus wiring exactly.
- **ROS2 side**: only the **base** and (optionally) the **lift** are ever driven for real
  by a ROS2 node (`sts3215_control`'s `sts3215_node`) -- the arms and head have no real
  ros2_control hardware backend today (`ob15_hardware`, referenced by
  `ob15_description/launch/bringup.launch.py`, doesn't exist in this workspace; arms/head
  are LeRobot's domain exclusively). So splitting the **arms** or **head** onto their own
  port is a LeRobot-only config change. Splitting the **base** also needs a ROS2-side
  motors.yaml pointed at the new port -- use
  `ob15_description/config/ob15_base_only_motors.yaml` and override
  `bringup.launch.py`'s `motors_config` argument to point at it.

**Recommended first split: the base.** This is the highest-value single change --
it lets Nav2/`sts3215_node` keep the base bus *permanently*, with no lifecycle handoff
needed at all for the base. `robot_lerobot_bridge/bridge_node.py`'s handoff would then
only need to release the **arm** buses for policy execution, not the base -- meaningful
if you want future arm-only skills (no base motion) to run without tearing down Nav2 at
all (this still needs a lighter bridge action that skips the Nav2-cancel step; see
§3 below, that part isn't built yet).

Once a limb is physically rewired:
1. Fill in its `ATTRS{serial}` in `ob15_description/config/99-ob15.rules` (see the
   "FUTURE WIRING" section there) and re-run
   `ob15_description/scripts/setup_udev.sh --install`.
2. Point `OB15Config.<limb>_port` at the new stable `/dev/ob15_<limb>` symlink.
3. If it's the base: override `bringup.launch.py`'s `motors_config` argument to
   `ob15_description/config/ob15_base_only_motors.yaml` (and update its `port:` to match
   your udev symlink if you didn't use the default).

**⚠ Fixed while doing this work**: `bob_1/config/motors.yaml` -- the file
`bringup.launch.py`/`robot.launch.py` default `motors_config` to -- previously pointed
`sts3215_node` at `/dev/ttyACM0` IDs `[1,2,3]` in wheel/velocity mode. On the real wiring
those are the **right arm's** shoulder_pan/shoulder_lift/elbow_flex servos, not wheels.
A default `ros2 launch bob_1 bringup.launch.py` would have sent continuous
velocity-mode writes to those arm servos. Fixed to match the verified-correct
`ob15_description/config/ob15_motors.yaml` content. If you've run bringup with the old
file, double check those three right-arm servos still calibrate/move normally.

## 2. Navigation & mapping data flow (today, unchanged by the wiring work)

```
LD06 lidar (/scan, frame lidar_Link)  ──┐
RealSense depth/points                 ─┼─▶ EKF (robot_localization) ◀── IMU (/imu, Madgwick)
kiwi_drive_node (/odom, wheel-only)    ─┘         │
                                          odom→base_link TF (15 Hz)
                                                   │
                    ┌──────────────────────────────┴───────────────────────────┐
                    ▼                                                          ▼
        slam_toolbox (lidar /scan only)                          Nav2 costmaps
        → map→odom TF + /map                                     global: lidar-only (static+obstacle+inflation)
                                                                   local: lidar + RealSense depth (voxel+inflation)
                                                                          │
                                                          planner_server (NavFn) → controller_server (DWB, holonomic)
                                                                          │
                                                                  /cmd_vel_raw
                                                                          │
                                                      robot_safety/cmd_vel_limiter (watchdog, E-stop, slew limit)
                                                                          │
                                                                     /cmd_vel
                                                                          │
                                                                 kiwi_drive_node (IK) → sts3215_node → wheels
```

Two mutually-exclusive mapping backends (`bringup.launch.py` picks one, never both):
**slam_toolbox** (default, 2D lidar-only, `async_slam_toolbox_node`, `mapping` mode,
0.05 m/cell) for day-to-day Nav2 SLAM, or **RTAB-Map** (`use_rtabmap:=true`, RGB-D 3D
mapping fusing RealSense + lidar loop closure) for a dedicated mapping session whose
output can be saved as a 2D map for `map_mode:=localize` (AMCL) afterward. AMCL is only
used in `localize` mode; slam_toolbox mode doesn't run AMCL.

## 3. Policy-mode handoff, and a real localization gap

`robot_lerobot_bridge/bridge_node.py`'s `RunPolicy` handoff sequence: cancel Nav2 goal →
lifecycle-deactivate `sts3215_node` → spawn `ob15_host` (LeRobot ZMQ host, owns whichever
buses are configured) → spawn inference → on completion, kill both → reactivate
`sts3215_node`. See `robot_lerobot_bridge/BRIDGE_RUNDOWN.md` for the full
`skill_executor` → bridge → `ob15_host`/inference chain, what each side needs installed,
and two concrete bugs found there (the inference subprocess targets a script/CLI that
doesn't match this codebase, and `zone_server`'s remote zone lookup can't actually work
as wired — cross-node `set_parameters` doesn't do what its comments assume).

**What this does NOT do**: touch `lifecycle_manager_navigation` (planner/controller/
bt_navigator), slam_toolbox, or the EKF. Those all stay "active" throughout policy mode.
But `kiwi_drive_node`'s `/odom` (and the EKF's `odom→base_link` TF that's fused from it)
goes stale the moment `sts3215_node` is deactivated, because there's no fresh wheel
velocity/joint-state feedback to publish from. **If the policy's action space includes
base motion** (`RunPolicy.action`'s 15D space explicitly does: 12 arm joints + 3 base
velocity) **and the robot actually moves during the policy**, `odom→base_link` will be
wrong by the time `sts3215_node` reactivates -- frozen at wherever the robot was when the
bus was released, not where it physically ended up. Nav2 resumes believing the robot is
somewhere it isn't.

Whether this is silently self-correcting depends on slam_toolbox's scan-matching being
robust enough to the resulting large `map→odom` correction on the next few scans (it
uses odom as a matching *prior*, so a badly-wrong prior can hurt convergence, not just
delay it) -- this hasn't been characterized and shouldn't be assumed safe, especially for
a policy that drives any meaningful distance.

**Recommendation** (not yet implemented -- flagging, not building, since it needs
bench validation): after `bridge_node.py` reactivates `sts3215_node` and before it
reports the `RunPolicy` goal as complete, add a short "resync" step -- e.g. drive the
base briefly (or just wait a couple of lidar scan periods stationary) while watching
slam_toolbox's pose covariance, or explicitly call slam_toolbox's
`/slam_toolbox/pause_new_measurements` + a manual pose reset service if the discrepancy
is large. If policies for a given zone/skill never move the base (arm-only
manipulation), this whole class of gap doesn't apply to them -- worth encoding as a
per-zone flag (see `robot_zones/config/apartment_zones.yaml`) so the bridge can skip the
resync for base-motion-free skills.

## 4. Apartment-specific task/zone content

See `robot_zones/config/apartment_zones.yaml` (and the identical copy in
`bob_1/config/`) for the zone schema `skill_executor` consumes. A generic 700 sq ft 1BR
template following that exact schema is at
`robot_zones/config/apartment_zones_1br_template.yaml` -- placeholder `parking_pose`
coordinates only, to be filled in from a real SLAM walkthrough (see that file's header
for the procedure).
