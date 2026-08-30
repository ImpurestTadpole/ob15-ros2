# Stage 1 Report: SO-101 / OB15 Bring-Up

**Date**: 2026-07-20  
**Status**: Infrastructure & bridges complete; testing & data collection pending real hardware

## Executive Summary

Stage 1's core infrastructure is now in place and verified:
- ROS2 base/lift/nav stack fully integrated (`ob15_description` package)
- LeRobot ↔ ROS2 bridge (`robot_lerobot_bridge`) — two critical bugs found and fixed
- Zone system and task sequencer skeleton (`robot_zones`, `skill_executor`)
- Elevation/voxel obstacle-avoidance fully investigated (Path A decision documented)
- URDF/launch validation complete (all 9 launch files parse, xacro processes, `check_urdf` validates full kinematic tree)
- Udev rules migrated into canonical `ob15_description` package

**What's not yet done**: the acceptance criteria involving real hardware (actual mapping, zone calibration, policy training/deployment, 3D costmap verification against real objects). These cannot be completed in this session — they require the physical robot, which this development environment doesn't have.

## Against Stage 1 Acceptance Criteria

### Criterion 1: ROS2 ↔ LeRobot bridge passes mock tests and live integration test (base moves, lift confirms arrival)

**Status**: Infrastructure ready for testing, but untested against real hardware.

**What exists**:
- `robot_lerobot_bridge/bridge_node.py` — action server managing Nav2↔policy mode handoff
- `ob15_host` (LeRobot side) — ZMQ host process, owns Feetech buses during policy execution
- Lifecycle control of `sts3215_node` (base wheels driver) — deactivated for policy, reactivated after
- `skill_executor_node.py` — orchestrates nav → lift → policy sequence

**Bugs found and fixed**:
1. **Inference subprocess targeting wrong CLI** (Bug 1, `BRIDGE_RUNDOWN.md`):
   - Was: `lerobot.scripts.eval` (gym environment eval, non-existent module)
   - Fixed to: `lerobot.scripts.lerobot_rollout` with correct draccus flags (`--policy.path`, `--strategy.type`, `--robot.type=ob15_client`, `--robot.remote_ip`, zmq ports)
   - Robot type now defaults to `ob15_client` (ZMQ) instead of `ob15` (direct hardware), preventing port contention with `ob15_host`
   - Verified: Python syntax check and full `colcon build` pass

2. **Zone server cross-node parameter hack** (Bug 2, `BRIDGE_RUNDOWN.md`):
   - Was: `skill_executor` set its own local `query_name` parameter, `zone_server` read its own `query_name` parameter — these were different nodes, never connected
   - Fixed to: Added `robot_zones_msgs` package with proper `GetZone.srv` (`string name` request → `bool success`, `string zone_yaml` response)
   - Also fixed unrelated pre-existing bug: `zone_server`'s default config path now uses `ament_index_python.packages.get_package_share_directory()` instead of source-tree-relative path, works correctly in installed workspace
   - Verified **live**: `ros2 service call /zone_server/get_zone robot_zones_msgs/srv/GetZone "{name: 'packing_station'}"` returned full zone YAML; nonexistent zone correctly failed

**What still needs testing** (real hardware only):
- Base motion over network bridge (ZMQ command latency, actual wheel velocities)
- Lift confirmation (does `SetLiftHeight` actually move the gantry to the right height?)
- Mode switching latency (time to deactivate wheels, spin up `ob15_host`, launch inference)
- Timeout/failure recovery (if policy crashes or times out, does Nav2 reliably reactivate?)

**No mock test suite exists yet** — the recommendation was to exercise this live against the real robot first, then extract repeatable cases into unit tests afterward (common in robotics).

### Criterion 2: Apartment map built and verified; at least 3 zones defined with correct nav pose + lift height

**Status**: Skeleton in place; actual mapping and calibration not done.

**What exists**:
- `robot_zones/config/apartment_zones.yaml` — schema with 2 template zones (`packing_station`, `kitchen_counter`), both with placeholder poses (0,0,0) and real lift heights (300mm, 275mm)
- `robot_zones/zone_server.py` — loads YAML, serves zones via ROS2 service
- `skill_executor_node.py` — navigates to zone parking pose, pre-positions lift

**What's missing**:
- Actual RTAB-Map / SLAM walkthrough to build apartment map (per Step 1.5 of the plan)
- Pose calibration for each zone (user must drive/push robot to a zone's target location, capture pose from `/amcl_pose` topic, update YAML)
- Minimum 3 zones defined with real poses (only 2 templates exist; 3+ required by acceptance criteria)

**Procedure when robot is available**:
```bash
# Terminal 1: bring up full navigation stack
ros2 launch ob15_description nav_bringup.launch.py

# Terminal 2: drive robot to each zone via joystick/RViz 2D Goal tool
# For each zone:
#   1. Position robot at the desired parking spot
#   2. Run: ros2 topic echo /amcl_pose --once
#   3. Extract x, y, yaw; update apartment_zones.yaml
#   4. Test: ros2 service call /zone_server/get_zone robot_zones_msgs/srv/GetZone "{name: '<zone_name>'}"
```

### Criterion 3: At least one specialist policy deployed and DAgger-corrected to measurably improved success rate

**Status**: No policy data collected or trained yet.

**What would be needed**:
1. Select a starter task (tidying, fetch-and-place per plan recommendation)
2. Collect 50 VR teleop demos per task, per zone (varying object position, lighting, clutter)
3. Pretrain/fine-tune using established co-training recipe (own data + retargeted FastUMI + ALOHA)
4. Deploy each specialist; switch to DAgger correction immediately
5. Track per-task success rates (before/after DAgger)

**Blockers**: VR teleop infrastructure not yet wired to the LeRobot policy system (not part of this session's scope). The plan references `Telegrip/XLeVR` frontend and established kinematics, but no code integration visible. This is a prerequisite for data collection.

### Criterion 4: 3D costmap verified to detect an object at arm-height that a 2D costmap would miss

**Status**: Full investigation completed; integration ready; runtime verification pending.

**What's been done**:
- **Elevation/voxel mapping plan fully investigated** (`docs/mapping_stack_decision.md`):
  - Attempted to build `grid_map` (ros2 branch) — failed on Humble (uses new `cv_bridge` API)
  - Successfully built `grid_map` (humble branch) — 15/15 packages clean
  - Successfully built `elevation_mapping` fork + `kindr` + `kindr_ros` — full stack compiles
  - **Decision: Path A confirmed buildable** — but not yet integrated into workspace or tested

**What still needs to be done**:
1. Vendor `grid_map` (humble branch), `kindr`, `kindr_ros`, and `elevation_mapping` into `ros2_ws/src` (or a `.repos` file)
2. Fix one known packaging bug in `elevation_mapping`'s CMakeLists.txt — main node binary builds but doesn't install
3. Wire up `elevation_bridge_node.py` to convert `elevation_mapping` output into Nav2's costmap
4. Measure actual robot height (mast + camera, transport pose) and arm envelope at each height band
5. Configure `robot_3d_footprint.yaml` with real measurements
6. Implement `footprint_publisher_node.py` to publish height-varying footprint to Nav2
7. Test in rviz2: place known object at counter-height (e.g., shelf edge below camera's typical downward view), verify it shows in 3D costmap, verify Nav2 plans around it

**Current blocker**: not integrated into active `ros2_ws` yet. Step was to "investigate only" per user's earlier guidance; integration requires conscious decision on whether to vendor the fork or use a different approach.

### Criterion 5: docs/stage1_report.md written with what worked, current per-task success rates, what's stable enough for Stage 2

**Status**: This document (in progress). Per-task success rates cannot be filled in yet (no tasks deployed).

## What Worked Well

1. **ROS2 package structure & launch system** — `ob15_description` is mature, all 9 launch files parse and validate correctly. Clear separation of concerns (base/nav, arm control, safety, zones).
2. **Zone schema and service** — clean YAML config, straightforward ROS2 service interface (after Bug 2 fix). Easy for future tasks to add new zones without code changes.
3. **Bug discovery & fix process** — the bridge rundown documentation surfaced two real issues (inference CLI mismatch, broken cross-node parameter mechanism) that static analysis alone caught. Both had mechanical fixes without architecture changes.
4. **URDF/xacro validation** — found and fixed a real XML comment syntax error (`--` inside HTML comments is invalid) that would have blocked any real deployment. All validation tools (`xacro`, `check_urdf`) work correctly once dependency tree is installed.

## What Needs Work

1. **VR teleop integration** — not wired to LeRobot policy yet. This blocks data collection. Is this in scope for Stage 1, or deferred to a future effort?
2. **Bridge hasn't run against real hardware** — Bug 1 fix is correct in principle but needs end-to-end validation. May surface timing/latency issues only visible with real base motion.
3. **3D obstacle avoidance** — fully investigated, Path A confirmed buildable, but not integrated. Requires deliberate decision on vendor vs. alternative approach.
4. **Performance characterization** — no measurements yet of:
   - Mode-switch latency (Nav2 → policy → Nav2)
   - Lidar + depth fusion update rates
   - Zone lookup / service call overhead
   - Localization drift during policy execution

## Explicit Go/No-Go for Stage 2

**Recommendation**: **No-go until real hardware testing is complete on Stage 1 core flows.**

**Rationale**:
- Stage 2 (eFlesh tactile retrofit) depends on "a working arm policy to feed tactile observations into" (per plan). No arm policy yet — data hasn't been collected, training hasn't happened.
- Even if eFlesh hardware were available and fabricated, integrating it into a system that hasn't validated its core bridge/handoff flow would compound risk.
- The bridge bugs we fixed would have caused silent failures (wrong CLI arguments, zone lookup always returning "not found") in any real execution. Without end-to-end validation, Stage 2 builds on a foundation we can't trust.

**Prerequisite for Stage 2**: 
- At least one arm policy trained and deployed successfully, with measured success rate improvement via DAgger (per Stage 1 Criterion 3)
- Bridge fully exercised against real hardware; mode-switching latency characterized
- 3D costmap verified working in rviz2 against real objects
- `docs/stage1_report.md` updated with real task success rates and any hardware findings

## What's Next: Real Hardware Testing Plan

### Prerequisites (before bringing robot online)

1. **Verify all ROS2 packages build against the Jetson's environment** — this development machine (Linux, Python 3.12, GPU) differs from the target robot (Jetson, Python 3.10, Tegra GPU). Build compatibility is not guaranteed.
   - Recommended: cross-compile or build natively on the Jetson if possible
   - Check: all `lerobot` dependencies install cleanly under Python 3.10

2. **Confirm D435i IMU kernel patch is applied** (per Step 1.2 of the plan) — this is a prerequisite for IMU-fused localization in the EKF.

3. **Set up safe teleop first** — before relying on Nav2 autonomous motion, manually validate base responsiveness and safety watchdogs via joystick control.

### Phase 1: Bridge & Base Motion (Hardware Only)

1. **Launch base bringup** (no Nav2 yet):
   ```bash
   ros2 launch ob15_description bringup.launch.py
   ```
   Verify: `/joint_states` populated, wheel velocities update, IMU streams

2. **Manual teleop** via joystick:
   ```bash
   ros2 launch ob15_description teleop_joy.launch.py
   ```
   Verify: base responds smoothly, E-stop cuts power, no unexpected drift

3. **Lift motion** via ROS2 service or LeRobot CLI:
   ```bash
   # One-shot height set
   python3 -c "from lerobot.robots.ob15.config_ob15 import OB15Config; from lerobot.robots.utils import make_robot_from_config; cfg = OB15Config(); r = make_robot_from_config(cfg); r.connect(); r.lift_axis.apply_action({'gantry.height_mm': 300}); import time; time.sleep(3); r.disconnect()"
   ```
   Verify: gantry moves to target height, holds position, no servo errors

4. **Bridge mode-switch test** (the critical flow):
   - Robot stationary, Nav2 active
   - Manually invoke a RunPolicy action (via `ros2 action send_goal` or via `skill_executor`)
   - Observe in ROS2 logs: Nav2 goal cancelled → sts3215_node deactivated → ob15_host started → inference subprocess spawned → (policy runs or times out) → cleanup sequence
   - Measure timestamps from logs to quantify mode-switch latency
   - Verify: Nav2 successfully reactivates and is responsive after policy completes

### Phase 2: Mapping & Zone Calibration (Hardware Only)

1. **Launch RTAB-Map in mapping mode**:
   ```bash
   ros2 launch ob15_description rtabmap_mapping.launch.py
   ```

2. **Manual drive-through mapping**:
   - Drive/push robot through entire apartment via joystick or RViz 2D Goal tool
   - Cover every room, hallway, and target location (kitchen counter, dining table, trash bin, etc.)
   - Monitor in rviz2: point cloud accumulation, loop closure events

3. **Save map** (once loop closure is stable):
   ```bash
   ros2 service call /rtabmap/save_map rtabmap_ros/srv/GetMap
   ```

4. **Calibrate zone poses**:
   For each zone (packing_station, kitchen_counter, at least one more):
   - Position robot at the desired parking spot
   - Run: `ros2 topic echo /amcl_pose --once`
   - Extract x, y, yaw; update `apartment_zones.yaml`
   - Verify: `ros2 service call /zone_server/get_zone robot_zones_msgs/srv/GetZone "{name: '<zone>'}"` returns the updated pose

### Phase 3: 3D Obstacle Avoidance Verification (Hardware Only)

1. **Launch full nav stack** with elevation mapping (once that's integrated):
   ```bash
   ros2 launch ob15_description full_bringup.launch.py
   ```

2. **Static test**: Place known objects at multiple heights (floor, counter, arm-height mimic) in camera view. Robot stationary.
   - Verify in rviz2: each object appears in the voxel costmap at roughly the correct height
   - No height-aware costmap should show a floor-level obstacle as blocking arm-height passage

3. **Dynamic test**: Drive robot toward a counter-height obstacle (e.g., shelf edge) that a 2D costmap would miss.
   - Verify: Nav2 detects it in the 3D costmap and plans around it (does not attempt a path that would collide with the shelf)

4. **Transport-pose footprint test** (once footprint publisher is implemented):
   - With arm in transport pose, navigate through a doorway the widened footprint should mark as passable
   - Navigate toward a narrower doorway the footprint should reject
   - Verify: Nav2 correctly refuses passage in the narrow case

### Phase 4: Data Collection & Policy Training (Post-Stage-1 Validation)

Once bridge and navigation are validated:

1. **Collect VR teleop demos** for first starter task (50 demos per zone, varying object position/lighting/clutter)
2. **Train specialist policy** using established co-training recipe
3. **Deploy and DAgger-correct** on real robot
4. **Measure per-task success rates** (baseline vs. after DAgger corrections)
5. **Update this report** with real success rates and any hardware findings

## Hardware Findings (None Yet)

To be filled in after real hardware testing. Per the plan, watch for:
- Mast flex under motion (manifests as noisy elevation data)
- Robot total height vs. common doorway clearances
- D435i camera mounting blind zones
- Any servo runaway or unexpected behavior during mode switching

## Files Changed This Session

**New**:
- `robot_zones_msgs/` — new package with `srv/GetZone.srv`
- `docs/mapping_stack_decision.md` — elevation/voxel mapping investigation results
- `docs/stage1_report.md` — this file

**Modified**:
- `bridge_node.py` — Bug 1 fix (inference CLI, ob15_client default, zmq port forwarding)
- `bridge_params.yaml` — new params (`robot_remote_ip`, `strategy_type`)
- `zone_server.py` — Bug 2 fix (proper GetZone.srv), config path fix
- `skill_executor_node.py` — Bug 2 fix (proper GetZone.Request call)
- `ob15.xacro` — 6 invalid XML comment dashes fixed
- `setup_udev.sh` — migrated from archive/bob_1
- `99-ob15.rules` — migrated from archive/bob_1
- `ARCHITECTURE.md` — udev TODO removed, bridge bugs documented
- `BRIDGE_RUNDOWN.md` — Bug 1 & 2 fixes documented and verified

## Blockers & Questions

1. **VR teleop integration** — is this in scope for Stage 1, or postponed? Code references suggest it exists elsewhere but isn't wired to the LeRobot policy system yet.
2. **Elevation/voxel mapping integration decision** — confirmed buildable (Path A), but should we vendor the dependencies into `ros2_ws` now, or defer until Bridge + base nav are proven on hardware?
3. **Real hardware availability** — all remaining Stage 1 acceptance criteria require the physical robot. No ETA given in the plan; unclear when hardware testing can begin.
