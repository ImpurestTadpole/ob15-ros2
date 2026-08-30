# Workspace Assessment: bob_1 → XLerobot Build Path

Assessment of the current `~/ros2_ws/` state as a foundation for the full XLerobot apartment robot build. **The good news**: bob_1 is far further along than the change_list documents assumed. **The honest news**: bob_1 is a holonomic *base* — to get to the full XLerobot you still need arms, lift, and the bridge layer.

> **Read this before adding any new packages.** Several change_list documents need adjusting because bob_1's choices differ in small but important ways.

---

## What's Already Built and Working

The workspace at `~/ros2_ws/` contains six packages, all building cleanly:

| Package | What it does | Status |
|---|---|---|
| `bob_1` | Robot platform: URDF, bringup, navigation, SLAM, teleop | **Mature** |
| `sts3215_control` | Feetech STS3215 driver (wheel + servo modes) | **Mature, supports both modes** |
| `SCServo_Linux` | Feetech SDK (C++) | Built |
| `ldlidar_stl_ros2` | LD06 lidar driver | Built |
| `realsense-ros` | RealSense D435i driver (built from source for CUDA) | Built |
| `ros2_icm20948` | IMU driver (norlab fork) | Built |

The bob_1 package itself is the impressive part:

- **11 launch files** covering bringup, robot, IMU, navigation, SLAM, RTAB-Map mapping, teleop variants, display, RViz
- **9 YAML configs** for motors, kinematics, Nav2, robot_localization, slam_toolbox, RealSense (two profiles), RViz layouts, joy
- **6 Python scripts** including the kiwi drive node, teleop, wheel radius calibration, RTAB-Map keepalive, Nav2 waypoint follower, time bridge for cross-PC RViz
- **Working RTAB-Map 3D mapping** with Nav2-compatible 2D export
- **EKF fusion** of wheel odometry + ICM-20948 IMU
- **Detailed SETUP.md and RUNNING.md** that capture operational knowledge

Build log from `build_2026-05-12_18-00-55` shows everything compiled successfully.

This is a complete holonomic mobile base, ready for navigation. It's a strong foundation.

---

## The Architecture Translation: bob_1 ↔ Change_list

bob_1 made some specific choices that differ from what the change_list documents assume. None are wrong — they're just different. Here's the translation:

### 1. Drive Type: Kiwi vs Holonomic-Mecanum

**bob_1**: 3-wheel kiwi drive (three omni wheels at 120°). Uses `kiwi_drive_node.py`.

**change_list assumed**: 4-wheel mecanum/holonomic base. References "holonomic_base" in URDF and structure docs.

**Implication**: kiwi is a valid holonomic configuration; the kinematic math differs but the velocity-command interface (`/cmd_vel`) is identical. The bridge architecture doesn't care which kinematic implementation drives the wheels. **No real conflict** — just update references in `structure.md` and `pincopen_urdf.md` from "holonomic_base" to "kiwi_base" (or keep "holonomic_base" as a generic term encompassing kiwi).

### 2. URDF: Flat SolidWorks Export

**bob_1**: `bob_1.urdf` is a 364-line flat SolidWorks export. Not xacro-ized.

**change_list (`pincopen_urdf.md`)**: describes refactoring SolidWorks exports into xacro macros for swappable grippers/cameras.

**Implication**: bob_1's URDF works for the base, but when arms are added, the refactor must happen. **Don't refactor it preemptively** — wait until you need swappable subsystems. The current flat URDF is fine for base-only operation.

### 3. Motor Driver: `sts3215_control`

**bob_1**: custom C++ driver (`sts3215_node.cpp`) using SCServo SDK directly. Supports both `wheel` (velocity) and `servo` (position) modes — verified at line 161-163 of `sts3215_node.cpp`. Has `~/set_zero_offset` service, `scan_motors` utility, udev rules.

**change_list (`sensor_calibration.md`)**: described using `lerobot-calibrate` for motor calibration via LeRobot.

**Important conflict**: bob_1's `sts3215_control` is independent of LeRobot. It calibrates via its own `SetZeroOffset` service, not via LeRobot's `MotorCalibration` system. When the arms are added, you have two options:

**Option A**: Use `sts3215_control` for both wheels AND arms. LeRobot's arm control goes through ROS2 topics (`~/position_cmd`) instead of directly through LeRobot's `FeetechMotorsBus`. This keeps motor control unified but means LeRobot doesn't manage its own calibration.

**Option B**: Use `sts3215_control` only for wheels. Use LeRobot's `FeetechMotorsBus` for the arms (via the bridge wrapper). Two drivers on different serial ports.

**Recommendation: Option B.** Reasons:

- LeRobot's calibration produces `MotorCalibration` records that drive dataset normalization (see `sensor_calibration.md` section 1). If you bypass this, your recorded datasets won't have correct normalization.
- The arm motors are accessed via the LeRobot bridge process (Python 3.12), not via ROS2 topics. Putting them on a separate bus avoids contention.
- bob_1's wheels can keep using `sts3215_control` — they don't need LeRobot's calibration machinery (they're velocity-mode, not position-mode with ranges).

This means **two Feetech buses** at runtime:

- **Bus 1** (`/dev/ttyACM0` or `/dev/sts_servos`): wheels — owned by `sts3215_control` (ROS2)
- **Bus 2** (`/dev/ttyACM1`): left arm + base wheels? No, separate physical bus for arms — owned by LeRobot's `FeetechMotorsBus` (Python 3.12)

Wait — actually, the existing xlerobot architecture uses 2 buses: bus1 = left arm + base, bus2 = right arm + head + lift. That conflicts with this plan. Let me re-think.

**Revised recommendation**: 

Actually, the cleanest is **three buses total**:
- **Bus 1**: wheels only (sts3215_control, ROS2)
- **Bus 2**: left arm + head_pan + head_tilt + lift (LeRobot)
- **Bus 3**: right arm (LeRobot)

This is more buses than xlerobot upstream, but it cleanly separates concerns. If you want to keep xlerobot's 2-bus layout (left arm + base, right arm + head + lift), then `sts3215_control` and LeRobot's FeetechMotorsBus would share bus 1 — which is dangerous (two drivers writing to the same physical bus, racing).

**Decision needed**: which bus topology will the apartment robot use? See section 6 below.

### 4. Frame Naming

**bob_1**: uses `base_link` (no `base_footprint`), `IMU_Link` (capital L), `lidar_Link`, `realsense_Link`.

**change_list**: assumes `base_footprint` → `base_link`, lowercase `_link` suffixes.

**Implication**: bob_1's `base_link` IS the ground projection — there's no separate `base_footprint`. This is a simpler but less standard approach. For navigation purposes it works fine. The arms will mount to `base_link` once added.

**Recommendation**: keep bob_1's naming. Don't restructure existing working frames. Add new frames (lift_link, arm_left_base_link, etc.) following the established lowercase_link convention with consistency over correctness.

### 5. Realsense Wiring

**bob_1**: realsense topics are under `/camera/camera/...` namespace (e.g., `/camera/camera/color/image_raw`). This is the standard `realsense2_camera` rs_launch.py namespace.

**change_list (`ros_lerobot_bridge.md`)**: assumed camera topics like `/camera_head/color/image_raw`.

**Implication**: the bridge node's camera_topics parameter must match what bob_1 publishes. Update `ros_lerobot_bridge.md` defaults to `/camera/camera/color/image_raw` for the head camera. The "head" name in the policy observation stays the same — that's the canonical name the policy expects. Only the ROS2 topic source name changes.

### 6. IMU Frame and Configuration

**bob_1**: ICM-20948 on I²C bus 7, address 0x68 (104 decimal), frame `IMU_Link`, 50Hz publish rate, magnetometer disabled by default.

**change_list (`hardware_decisions.md` and `sensor_calibration.md`)**: described ICM-20948 generally but didn't specify bus 7 or 0x68 specifically.

**Implication**: bob_1 has already done the work to identify the right I²C bus and address for the Orin Nano. Take these as authoritative defaults.

### 7. Map Storage

**bob_1**: maps at `~/maps/*.yaml` (Nav2 2D) and `~/ros_maps/rtabmap_bob1.db` (RTAB-Map 3D database).

**change_list (`structure.md`)**: assumed `~/robot/maps/apartment/...`.

**Implication**: bob_1's locations are more conventional. Keep them. Update `structure.md` references.

---

## What Bob_1 Already Provides For The Architecture

Mapping the change_list's "what needs to be built" to bob_1's "already built":

| change_list expectation | bob_1 reality |
|---|---|
| `robot_description` package with URDF | `bob_1` package contains URDF |
| `robot_bringup` with launch + config | `bob_1` package serves this role |
| `base_driver` for holonomic base | `sts3215_control` + `kiwi_drive_node.py` |
| `lift_driver` package | **Not yet built** (no lift hardware yet) |
| `pan_tilt_driver` | **Not yet built** (no head yet) |
| `feetech_bus_driver` package | `sts3215_control` is this driver |
| `icm20948_driver` | `ros2_icm20948` (norlab fork) installed |
| `robot_perception` (pointcloud, workspace_check) | **Not yet built** |
| `robot_navigation` with Nav2 config | bob_1's `navigation.launch.py` + `nav2_params.yaml` |
| `robot_zones` (zone server) | **Not yet built** |
| `skill_executor` (BT) | **Not yet built** |
| `robot_lerobot_bridge` | **Not yet built** |
| `voice_interface` | **Not yet built** |
| `robot_safety` | **Not yet built** |

The **base platform infrastructure is done.** What remains is the manipulation, intelligence, and human-interface layers.

---

## Updated Architecture Reflecting bob_1's Choices

Given bob_1's existing structure, here's the updated workspace layout for the full robot:

```
~/ros2_ws/                                   # Existing — keep
├── src/
│   # ── Already built ──────────────────────────────────────────
│   ├── bob_1/                               # Base platform (renamed later? See note)
│   ├── sts3215_control/                     # Feetech driver
│   ├── SCServo_Linux/                       # Feetech SDK
│   ├── ldlidar_stl_ros2/                    # LD06
│   ├── realsense-ros/                       # RealSense (CUDA build)
│   ├── ros2_icm20948/                       # IMU driver
│   │
│   # ── To add (in roughly this order) ─────────────────────────
│   ├── bob_1_description/                   # Refactored xacro URDFs (when arms added)
│   ├── lift_driver/                         # Lift axis (three-zone controller)
│   ├── pan_tilt_driver/                     # Head pan/tilt
│   ├── robot_safety/                        # Velocity limiter, E-stop, watchdog
│   ├── robot_perception/                    # Pointcloud filter, workspace check
│   ├── robot_zones/                         # Zone server + workspace check service
│   ├── robot_zones_msgs/                    # Zone-related msg/srv definitions
│   ├── skill_msgs/                          # ExecuteSkill, ExecuteTask actions
│   ├── skill_executor/                      # BT runner with BT leaves
│   ├── robot_lerobot_bridge/                # The bridge node (Phase 4)
│   ├── apriltag_dock/                       # AprilTag-based charger dock (when added)
│   ├── voice_interface/                     # Phase 6
│   ├── voice_interface_msgs/
│   ├── web_interface/                       # Phase 7
│   ├── robot_lights/                        # Phase 7 (optional)
│   ├── power_monitor/                       # Battery + charge status
│   └── charger_driver/                      # Charging hardware interface
│
~/code/lerobot/                              # Sibling — clone your fork here
└── (LeRobot fork)

~/lerobot_runtime/                           # Bridge wrapper (Python 3.12)
└── wrapper_server.py
```

### Why Keep the bob_1 Name

Three reasons not to rename `bob_1` to something like `xlerobot_description`:

1. Renaming a built package means rebuilding everything that depends on it and rewriting all the launch files
2. "bob_1" is descriptive of the platform — it's the first iteration of "bob"
3. Internal naming doesn't affect external behavior; what matters is the topics, services, frames

You can later add `bob_2_description` for the next iteration with arms, or fold arm additions into `bob_1` as a v2.0.0 release.

---

## What Needs To Be Updated in the Change_List Docs

### Critical Updates (must apply before Phase 4)

**`structure.md`**: 
- Update directory tree to match `~/ros2_ws/` (not the speculative `~/robot_ws/`)
- Reference existing packages (`bob_1`, `sts3215_control`) instead of fictional `base_driver`, `robot_description`
- Update map paths to `~/maps/` and `~/ros_maps/`

**`ros_lerobot_bridge.md`**:
- Update default camera topics to bob_1's `/camera/camera/color/image_raw` style
- Update default joint state topic to whatever sts3215_node publishes (likely `/joint_states`)
- Update default frame ID from `base_footprint` to `base_link`

**`sensor_calibration.md`**:
- Add a section noting wheel motors use `sts3215_control`'s `~/set_zero_offset` service (NOT `lerobot-calibrate`) because they're in wheel/velocity mode and don't need LeRobot's calibration system
- Add IMU specifics: I²C bus 7, address 0x68, frame `IMU_Link`, 50Hz, magnetometer disabled

**`pincopen_urdf.md`**:
- Note that the SolidWorks export from bob_1 (`bob_1.urdf`) is the starting point — refactor it when adding arms
- The frame conventions are `base_link` (no `base_footprint`), `IMU_Link`/`lidar_Link` capitalization

### Minor Updates (apply when relevant)

**`navigation.md`**:
- Confirm RTAB-Map config matches bob_1's `rtabmap_bob1_ros_params.yaml`
- Note that bob_1 publishes to `/rtabmap/map` and `/rtabmap/cloud_map` topics

**`build_sequence.md`**:
- Phase 1 (robot build) and Phase 2 (ROS2 foundation) are already done — bob_1 represents this
- Start at Phase 3 (navigation) which is also largely done in bob_1
- Real work begins at Phase 4 (first policy + bridge)

**`zone_control.md`**:
- The `apartment_zones.yaml` will reference bob_1's existing frames

**`hardware_decisions.md`**:
- Update wireless charging detection to use bob_1's existing topic conventions

---

## Recommended Next Steps for Continuing the Build

In order, do these:

### Step 1: Document the Current State

Before adding anything, take a snapshot of what bob_1 currently does well:

```bash
cd ~/ros2_ws
git init  # if not already
git add -A
git commit -m "bob_1 base platform working: bringup, nav, RTAB-Map, EKF"
```

This is your fallback if subsequent work breaks the base. The bob_1 README and SETUP/RUNNING docs are excellent — keep them.

### Step 2: Add the Apartment-Specific Configuration

bob_1 is a generic platform. To turn it into the apartment robot, you need:

1. Run the `calibrate_wheel_radius.py` script (it's already in bob_1/scripts/) and update `kinematics.yaml`
2. Run gyro bias calibration via the IMU driver's auto-cal feature
3. Map your actual apartment with RTAB-Map (Option B in RUNNING.md)
4. Define apartment zones in `apartment_zones.yaml` — this file doesn't exist yet; you'll create it when you build the `robot_zones` package

### Step 3: Add Robot Safety Package (Recommended)

Before adding any new motion-commanding subsystem, add `robot_safety/`:

```python
# robot_safety/robot_safety/cmd_vel_limiter.py
# Subscribes to /cmd_vel_raw, publishes to /cmd_vel after clipping
# Provides a watchdog: if /cmd_vel_raw stops publishing, stop the robot
```

This becomes the safety floor for everything: bridge commands, Nav2 commands, voice commands all go through it. Adding it now (before the bridge) means the bridge doesn't need to implement its own limits.

### Step 4: Add Arm Hardware One Side at a Time

Don't bring both arms up simultaneously. Procedure for left arm:

1. Physically mount left arm
2. Assign motor IDs via `lerobot-setup-motors` (motors must be daisy-chained on a NEW bus, not bob_1's wheel bus)
3. udev rules: add `/dev/feetech_left_arm` symlink
4. Calibrate via `lerobot-calibrate --robot.type=xlerobot --robot.port2=/dev/feetech_left_arm ...`
5. Test arm teleop via LeRobot's CLI (`lerobot-teleoperate`) — completely outside ROS2 at first
6. Once arm works under LeRobot's direct control, integrate via the bridge

This stages the work: hardware verification, then LeRobot integration, then ROS2 integration.

### Step 5: Build the Bridge

This is `ros_lerobot_bridge.md` work. Doesn't happen until arms are working under LeRobot direct control.

### Step 6: Skill Executor and Zone Server

Once the bridge works, build the orchestration layer per `zone_control.md`.

---

## Things to Decide Before Phase 4

Lock these decisions in now, before adding the bridge:

| Decision | Default recommendation |
|---|---|
| Bus topology | 3 buses: wheels (sts3215_control), left arm+head+lift (LeRobot), right arm (LeRobot) |
| URDF refactor timing | Refactor when first arm is added, not before |
| Frame naming | Keep bob_1's `base_link` + capital `_Link` for new components |
| Map locations | Keep bob_1's `~/maps/` and `~/ros_maps/` |
| Calibration storage | `sensor_calibration.md` proposes `~/.cache/huggingface/lerobot/calibration/` (LeRobot default); use that for arms; wheel offsets stay in `motors.yaml` per bob_1's pattern |
| Topic namespacing | Keep bob_1's existing topic names; new subsystems follow same prose-style namespacing |

---

## Specific Files to Update Right Now

Two updates worth making to the existing change_list documents to align with bob_1:

### Update 1: structure.md

Replace the speculative directory tree with the actual `~/ros2_ws/` layout. The recommended workspace structure above is your new authoritative source.

### Update 2: ros_lerobot_bridge.md

Update the bridge node's default parameters to match bob_1's actual topic and frame names:

```yaml
# Updated defaults reflecting bob_1's reality
expected_joint_order: [...]   # 14 arm/head joints (same)
camera_topics:
  - /camera/camera/color/image_raw      # was: /camera_head/color/image_raw
  - /camera_left_wrist/image_raw        # to add when ELP cams wired
  - /camera_right_wrist/image_raw       # to add when ELP cams wired
joint_state_topic: /joint_states        # bob_1 publishes here
arm_command_topic: /arms/joint_trajectory  # to add when arms wired
cmd_vel_topic: /cmd_vel                 # bob_1 already uses this
lift_action_server: /lift/set_height    # to add when lift wired
max_base_linear_vel: 0.3                # bob_1's kinematics.yaml: max_linear_speed: 0.5
max_base_angular_vel: 1.0               # bob_1's kinematics.yaml: max_angular_speed: 2.0
```

Note: bob_1's current `max_linear_speed: 0.5` is higher than the bridge's `max_base_linear_vel: 0.3`. The bridge will clip to the lower value during policy execution. For navigation (non-policy), bob_1's higher limit applies. This is fine.

---

## Honest Assessment of the Project State

**Where you are**: a working holonomic mobile base with navigation, SLAM, and IMU fusion. Probably ~30-40% of total build effort, but the most thankless 30-40% — drivers, calibration, integration testing. The hard infrastructure debugging is done.

**What's ahead**: arms, lift, head, bridge, policy training, voice, charging, web interface. Each is its own substantial chunk. Roughly Phases 4-7 from `build_sequence.md`.

**Time estimate from here**: 4-6 months part-time to first end-to-end demo (drive → pick → place). Another 2-4 months for the polish (voice, web, charging, multiple skills, whole-body skill).

**The biggest remaining risk**: the bridge. It's the architectural piece that connects two Python worlds and has the most surface area for bugs. Plan extra time for it (the `ros_lerobot_bridge.md` 3-week estimate is realistic if everything goes smoothly; budget 4-5 weeks).

**The smallest remaining risk**: navigation. bob_1 has this working. As long as you preserve the working state, navigation isn't going to bite you in Phase 4+.

---

## Files To Create Now

I am going to create three things that should join the workspace immediately:

1. **`apartment_zones.yaml`** template (empty zones, ready to fill in once you map your apartment)
2. **`robot_safety/`** package skeleton (cmd_vel limiter + watchdog)
3. **A migration plan from the existing change_list to the actual workspace**

The other change_list updates can wait until you actually need them — premature updates create maintenance burden.

See the companion file `bob1_migration_notes.md` for the specific file edits to apply to the change_list documents.
