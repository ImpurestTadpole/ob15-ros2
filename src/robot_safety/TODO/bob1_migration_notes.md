# bob_1 → Change_list Migration Notes

Specific edits to apply to the change_list documents to align them with the actual `~/ros2_ws/` state. Companion to `workspace_assessment.md`.

These are targeted patches — apply when you're working on the affected document, not all at once.

---

## structure.md

### Update 1: Replace the speculative `~/robot_ws/` tree

Find the section showing the directory layout. Replace with the layout from `workspace_assessment.md` section "Updated Architecture Reflecting bob_1's Choices".

### Update 2: Package names

Replace these naming patterns throughout:

| Old | New |
|---|---|
| `~/robot_ws/` | `~/ros2_ws/` |
| `robot_description` (separate package) | URDF lives in `bob_1/urdf/` for now |
| `robot_bringup` (separate package) | bringup launches live in `bob_1/launch/` |
| `base_driver` package | `sts3215_control` (for motors) + `bob_1/scripts/kiwi_drive_node.py` (for kinematics) |
| `feetech_bus_driver` package | `sts3215_control` |
| `~/maps/apartment/` | `~/maps/` (Nav2 2D) + `~/ros_maps/` (RTAB-Map 3D) |
| `holonomic_base.urdf.xacro` | Currently in flat `bob_1.urdf` (refactor when adding arms) |

### Update 3: Note already-installed packages

Add a section near the top documenting which packages are already in the workspace and not to be re-created:

```
~/ros2_ws/src/    # Existing packages — DO NOT recreate
├── bob_1                  # Base platform: URDF, bringup, nav, slam
├── sts3215_control        # Feetech driver (wheel + servo modes)
├── SCServo_Linux          # Feetech SDK
├── ldlidar_stl_ros2       # LD06 driver
├── realsense-ros          # RealSense (CUDA build)
└── ros2_icm20948          # IMU driver
```

---

## ros_lerobot_bridge.md

### Update 1: Camera topic defaults

Find the `camera_topics` parameter in the bridge node config. Change defaults to match bob_1's actual topic names:

```python
self.declare_parameter('camera_topics', [
    '/camera/camera/color/image_raw',         # bob_1 publishes here (head)
    '/camera_left_wrist/image_raw',           # to add when ELP cams wired
    '/camera_right_wrist/image_raw',          # to add when ELP cams wired
])
```

The canonical observation key names (`head`, `left_wrist`, `right_wrist`) stay the same — that's what the policy expects. Only the ROS2 source topic changes.

### Update 2: Frame ID

Find the `expected_joint_order` and other frame references. Use bob_1's frame conventions:

- `base_link` (not `base_footprint`)
- Joint state topic: `/joint_states`
- Arm trajectory: `/arms/joint_trajectory` (to add when arms wired; doesn't exist yet)

### Update 3: cmd_vel topic

The bridge's `cmd_vel_topic` parameter should publish to `/cmd_vel_raw` (the limiter input from `robot_safety`), not `/cmd_vel` directly.

Find:
```python
self.declare_parameter('cmd_vel_topic', '/cmd_vel')
```

Change to:
```python
self.declare_parameter('cmd_vel_topic', '/cmd_vel_raw')  # routed through robot_safety limiter
```

### Update 4: Bridge initialization no longer needs to enforce velocity limits

The change_list bridge node implements its own velocity clipping. With `robot_safety` installed, the bridge can publish raw commands and the limiter handles clipping.

**Two valid options**:

**Option A** (defense in depth): keep the bridge's own clipping. Limiter is a backup. Slightly redundant but safer.

**Option B** (single source of truth): remove the bridge's clipping. Limiter is authoritative.

Recommend Option A. Two layers of clipping isn't harmful, but a single layer breaking is.

---

## sensor_calibration.md

### Update 1: Wheel motors don't use `lerobot-calibrate`

Add a section at the beginning of Part 1 (Motor Calibration):

> **bob_1 wheels use a different calibration path than the arms.** The three wheel motors (STS3215 in wheel/velocity mode) are managed by the `sts3215_control` package and calibrate via that package's `~/set_zero_offset` service. They don't go through `lerobot-calibrate` because they're velocity-mode motors without position range limits.
>
> The arms (when added) DO use `lerobot-calibrate` because they're position-mode motors whose `range_min/range_max` drive dataset normalization.
>
> ```bash
> # Wheel motors — use sts3215_control's calibration
> ros2 service call /sts3215_node/set_zero_offset \
>     sts3215_control/srv/SetZeroOffset "{motors: [0, 1, 2]}"
> # Paste the printed values into bob_1/config/motors.yaml under joint_offsets
> 
> # Arm motors (when added) — use lerobot-calibrate
> lerobot-calibrate --robot.type=xlerobot --robot.id=apartment_v1 ...
> ```

### Update 2: IMU specifics

Find the IMU calibration section. Add bob_1's known-good defaults:

> **Confirmed working defaults for ICM-20948 on Jetson Orin Nano** (from bob_1):
> - I²C bus: 7 (Orin Nano header SDA/SCL)
> - I²C address: 0x68 (decimal 104) — AD0 tied to GND
> - Frame ID: `IMU_Link` (matches URDF)
> - Publish rate: 50 Hz
> - Magnetometer: disabled (`use_mag: false` in imu_filter_madgwick)
> - Driver: `ros2_icm20948` (norlab fork) with `imu_filter_madgwick` for orientation, then `robot_localization` EKF for fusion
>
> Bringup with these defaults: `ros2 launch bob_1 bringup.launch.py use_imu:=true imu_i2c_bus:=7 imu_i2c_address:=104`

### Update 3: Wheel encoder calibration

The doc describes wheel calibration manually. bob_1 has a script for this:

```bash
ros2 run bob_1 calibrate_wheel_radius.py
```

Add a note pointing to this. Drive the robot a measured distance, the script computes the correction factor.

---

## pincopen_urdf.md

### Update 1: Starting state

Add at the beginning:

> **Starting point**: bob_1 currently has a flat SolidWorks-exported URDF at `bob_1/urdf/bob_1.urdf`. It describes the base, three wheels, lidar mount, RealSense mount, and IMU mount. **This URDF works as-is for base-only operation** — don't refactor it until arms are added.
>
> When you add the first arm, that's the trigger to refactor into xacro macros following the pattern in this document. The base, lidar, RealSense, and IMU macros come out of the existing URDF; the arm and gripper macros are new additions.

### Update 2: Frame naming

bob_1 uses `base_link`, `IMU_Link`, `lidar_Link`, `realsense_Link` (capital `_Link` suffix). New components should match. Don't introduce `base_footprint` — bob_1's `base_link` IS the ground projection.

---

## build_sequence.md

### Update 1: Adjust phase entry points

Add a section at the top:

> **For builders starting from a working bob_1 platform**: Phases 1 (robot build) and most of Phase 2 (ROS2 foundation) are complete. Phase 3 (navigation) is also operational. **Resume at the navigation calibration polish in Phase 3** (apartment mapping, zone definition), then continue to Phase 4 (first policy + bridge).

### Update 2: Phase 3 specifics

The original Phase 3 assumed building navigation from scratch. With bob_1, Phase 3 becomes:

- **Day 1-2**: calibrate bob_1's wheel radius via `calibrate_wheel_radius.py`
- **Day 3-4**: tune EKF weights against measured ground truth (drive 5m square, measure error)
- **Day 5-7**: map your actual apartment with RTAB-Map (RUNNING.md Option B), save outputs
- **Day 8-10**: define apartment zones in `apartment_zones.yaml`
- **Day 11-14**: test navigation reliability: 9/10 successful navigations between zones

That's roughly 2 weeks instead of the original 4-week Phase 3 estimate.

### Update 3: Add robot_safety to Phase 3

Add a step:

- Install `robot_safety` package and integrate `cmd_vel_limiter` between Nav2 and wheel driver. This is the safety floor before adding arms.

---

## hardware_decisions.md

### Update 1: USB port budget

bob_1 currently uses (verified from its config files):

- 1 port: Feetech wheel bus
- 1 port: LD06 lidar (often UART `/dev/ttyTHS1` on Jetson; check yours)
- 1 USB 3.0 port: RealSense D435i

That's 2-3 ports already in use depending on lidar wiring. The doc's USB analysis still stands; just note bob_1's current usage as the baseline.

### Update 2: Bus topology

Add the decision from `workspace_assessment.md`:

> **Confirmed bus topology**: three Feetech buses total.
> - **Bus 1**: wheels — owned by `sts3215_control` (existing bob_1 config)
> - **Bus 2**: left arm + head + lift — owned by LeRobot (to add)
> - **Bus 3**: right arm — owned by LeRobot (to add)
>
> This separates ROS2-driven motors (wheels, velocity mode) from LeRobot-driven motors (arms, position mode with calibration-driven normalization). No bus is shared between drivers.

---

## navigation.md

### Update 1: bob_1 RTAB-Map config is the working version

bob_1's RTAB-Map setup is more sophisticated than the doc describes. Note:

- Optimizer strategy 1 (g2o) by default — `rtabmap_args:='--Optimizer/Strategy 1'`
- `--Reg/Force3DoF true` to keep maps planar (robot doesn't fly)
- The `rtabmap_map_keepalive.py` script is critical — without it, `/rtabmap/cloud_map` and `/rtabmap/map` don't publish when no remote subscriber is visible

The doc's RTAB-Map config section can be simplified to "see bob_1/config/rtabmap_bob1_ros_params.yaml and bob_1/launch/rtabmap_mapping.launch.py for the working config".

### Update 2: Daily navigation launch

The doc's `full_system.launch.py` is hypothetical. The real launch is:

```bash
ros2 launch bob_1 bringup.launch.py use_rtabmap:=false map_mode:=localize map:=$HOME/maps/apartment.yaml
```

---

## zone_control.md

### Update 1: Frame reference

Update zone definitions to use `base_link` (not `base_footprint`):

```yaml
# In apartment_zones.yaml
zones:
  - name: kitchen_counter
    parking_pose:
      # ... in map frame, which transforms through map → odom → base_link
```

The zone server's pose lookups use whatever frame transforms exist; doesn't matter that there's no `base_footprint`.

### Update 2: Workspace check uses bob_1's pointcloud topic

The workspace_check_node subscribes to RTAB-Map's pointcloud. With bob_1:

```python
self.create_subscription(
    PointCloud2, '/rtabmap/cloud_map',  # not '/rtabmap/cloud_map' might differ
    self._on_cloud, 1,
)
```

Verify topic name against `ros2 topic list` during a real run.

---

## What NOT to Change (Yet)

Some doc updates are tempting but premature:

### Don't refactor bob_1.urdf yet

The flat SolidWorks export works for base-only operation. Don't break it before you need to. Refactor when adding arms.

### Don't rename bob_1

The name "bob_1" is fine. Renaming a built package cascades through every launch file, every dependency. Keep the name; the platform is "bob" series.

### Don't create separate `robot_description`, `robot_bringup`, `robot_drivers` packages

Bob_1 fills all three roles. Splitting them later is fine; doing it preemptively just moves files around without value.

### Don't switch from sts3215_control to LeRobot for wheels

Wheels are velocity-mode motors that don't benefit from LeRobot's calibration system. Keep sts3215_control for the wheels. Add LeRobot's FeetechMotorsBus only for the arms.

---

## Summary

The change_list documents are mostly correct but were written without knowing bob_1's specific implementation choices. The architecture is the same; the exact package names, topic names, frame names, and file paths need to be aligned with bob_1's reality.

**Highest priority updates** (do these before Phase 4):
1. `ros_lerobot_bridge.md` — camera topic defaults, cmd_vel routing through limiter
2. `sensor_calibration.md` — separate wheel calibration (sts3215_control) from arm calibration (LeRobot)
3. `structure.md` — actual directory tree

**Medium priority**:
4. `build_sequence.md` — adjust phase entry points
5. `pincopen_urdf.md` — note the starting state

**Low priority** (apply when working on the relevant area):
6. `navigation.md` — reference bob_1's config files
7. `zone_control.md` — frame names
8. `hardware_decisions.md` — bus topology

Don't update everything at once. Apply each patch when you're actually working in that area.
