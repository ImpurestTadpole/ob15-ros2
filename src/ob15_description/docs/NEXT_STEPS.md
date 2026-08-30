# Next Steps: From Stage 1 Infrastructure to Real Robot Testing

**Last updated**: 2026-07-20  
**Current state**: All software infrastructure built and validated; zero hardware testing done yet

## The Critical Path

```
Stage 1 Infrastructure (✓ Done)
  ├─ ROS2 base/nav/lift/zone system (✓ Built, not yet tested on hardware)
  ├─ LeRobot ↔ ROS2 bridge (✓ Fixed 2 bugs, not yet exercised against real robot)
  ├─ 3D obstacle avoidance investigation (✓ Path A confirmed buildable, not yet integrated)
  └─ URDF/launch validation (✓ Passing all tests)

Stage 1 Real Hardware Testing (✗ Not started)
  ├─ Phase 1: Bridge & base motion (teleop, lift, mode-switching)
  ├─ Phase 2: Mapping & zone calibration (SLAM walkthrough, pose collection)
  ├─ Phase 3: 3D obstacle avoidance verification (voxel costmap with real objects)
  └─ Phase 4: Data collection & policy training (VR teleop, training, DAgger)

Stage 2 Decision Gate
  └─ IF Stage 1 Phase 4 succeeds: at least one arm policy deployed, measured improvements
     THEN: can proceed to eFlesh tactile retrofit

Stage 3 Decision Gate  
  └─ IF measured SO-101 limitation discovered in Stage 1 Phase 4
     THEN: fill in stage3_justification.md with evidence
     THEN: can proceed to GEM integration
```

## Immediate Next Steps (No Hardware Required)

1. **Elevation mapping integration** (optional, but recommended):
   - Vendor `grid_map` (humble branch), `kindr`, `kindr_ros`, `elevation_mapping` into `ros2_ws/src`
   - Write `elevation_bridge_node.py` to wire elevation output into Nav2 costmap
   - Implement `robot_3d_footprint.yaml` and `footprint_publisher_node.py`
   - Rationale: this is a slow, low-risk integration that can happen while waiting for hardware time

2. **VR teleop integration audit**:
   - Trace how `Telegrip/XLeVR` frontend talks to LeRobot policy system today
   - Confirm kinematics wiring, control-frame conventions, joystick bindings
   - Identify gaps between existing VR setup and what's needed for this robot
   - Rationale: this blocks data collection, must be understood before hardware testing

3. **Dependency pinning for Jetson**:
   - Test LeRobot installation on Jetson (Python 3.10, Tegra GPU)
   - Identify any packages that fail to install or have Jetson-specific quirks
   - Update `pyproject.toml` or Jetson-specific requirements file
   - Rationale: dependency hell on embedded systems is a common blocker

## Hardware Testing Sequence (When Robot Is Available)

### Phase 1: Bridge & Base Motion Safety (Est. 2-4 hours)
**Goal**: Confirm mode-switching works, base responds correctly, nothing explodes

**Prerequisite**: 
- ROS2 packages built on Jetson
- D435i IMU kernel patch applied
- Safety watchdogs (`robot_safety` node) running

**Steps** (from `stage1_report.md` Phase 1):
1. Launch bringup, verify `/joint_states` stream
2. Manual joystick teleop, verify base response & E-stop
3. Lift motion test via LeRobot CLI
4. Mode-switch test: invoke RunPolicy action, observe full lifecycle in logs
5. Measure mode-switch latency, verify Nav2 reactivation

**Success criteria**:
- Mode-switch cycle time < 30 seconds (arbitrary but reasonable target)
- Nav2 reliably reactivates and accepts new goals after policy completes
- Lift reaches commanded heights without servo errors
- No unexpected crashes or port-access conflicts

### Phase 2: Mapping & Zone Calibration (Est. 4-8 hours)
**Goal**: Build SLAM map, define 3+ zones with real poses

**Steps** (from `stage1_report.md` Phase 2):
1. Launch RTAB-Map in mapping mode
2. Drive through apartment, close loops
3. Save map
4. Calibrate 3+ zone parking poses via `/amcl_pose` echoing
5. Verify zone_server service returns correct poses for each

**Success criteria**:
- SLAM map shows apartment layout recognizably
- At least 3 zones with real (non-placeholder) poses
- `ros2 service call` returns correct zone data for each

### Phase 3: 3D Obstacle Avoidance (Est. 3-6 hours, if elevation_mapping is integrated)
**Goal**: Verify voxel costmap detects arm-height obstacles

**Prerequisites**:
- Elevation mapping fully integrated (grid_map, elevation_mapping, bridge node, footprint publisher)
- 3D footprint measurements recorded (actual robot height, arm transport-pose width)

**Steps** (from `stage1_report.md` Phase 3):
1. Launch full nav stack with voxel layer enabled
2. Static test: place objects at floor/counter/arm-height in camera view, verify in rviz2 3D voxel costmap
3. Dynamic test: drive toward counter-height obstacle, verify Nav2 detects and plans around it
4. Transport-pose footprint test: narrow vs. passable doorways

**Success criteria**:
- Voxel costmap shows obstacles at correct heights (not just floor-level)
- Nav2 avoids arm-height obstacles without collision
- Footprint publisher correctly swaps between transport and working poses (if implemented)

**If elevation_mapping isn't integrated**: skip Phase 3 for now, note as "deferred" in Stage 1 report

### Phase 4: Data Collection & Policy Training (Est. 2-4 weeks)
**Goal**: Train first arm policy, DAgger-correct to measurable improvement

**Prerequisites**:
- Phases 1-3 all passing
- VR teleop fully integrated and wired to LeRobot
- LeRobot training pipeline set up on a GPU PC

**Steps**:
1. Select starter task (tidying, fetch-and-place per plan)
2. Collect 50 VR teleop demos per zone, varying object position/lighting/clutter
3. Pretrain generalist + zone specialists using co-training recipe
4. Deploy first specialist to robot
5. Run DAgger corrections (human teleoperation for failure cases)
6. Measure per-task success rate (baseline vs. after DAgger)

**Success criteria**:
- At least one deployed policy with >60% success rate (arbitrary floor for "working")
- Measurable improvement after DAgger (>10% delta typical)
- Stage 1 report updated with real success numbers

## Decision Gates & Explicit Go/No-Go

### After Phase 1 (Bridge & Base Motion):
- **Go to Phase 2** if: mode-switch works, base responds, no unexpected crashes
- **No-go** if: port conflicts, serial timeouts, or safety watchdog issues
  - Remediation: debug logs, hardware-level checks (USB stability, servo errors)

### After Phase 2 (Mapping & Zone Calibration):
- **Go to Phase 3** if: SLAM map is usable, zones are well-calibrated
- **No-go** if: SLAM diverges, poses are inconsistent, or lidar/depth sync issues
  - Remediation: tune SLAM parameters, check sensor hardware (sync cable, USB bandwidth)

### After Phase 3 (3D Obstacle Avoidance):
- **Go to Phase 4 / data collection** if: voxel costmap working, arm-height obstacles detected
- **Deferrable** if: elevation_mapping isn't integrated — note as "Phase 3 deferred" in Stage 1 report, proceed with data collection on 2D costmap (less safe but workable)
- **No-go** if: costmap is noisy/unreliable, arm extensions not visible — remediation: check camera mount/extrinsics, tune voxel layer params

### After Phase 4 (Policy Training):
- **Stage 1 acceptance**: all criteria met (per stage1_report.md)
- **Stage 2 decision**: proceed to eFlesh tactile retrofit (if hardware available)
  - This is an independent track — can start while Stage 1 Phase 4 is ongoing if eFlesh gear is ready
- **Stage 3 decision**: fill in stage3_justification.md based on measured SO-101 limitations
  - If no limitations found (all tasks succeed with SO-101), document that and defer Stage 3 indefinitely
  - If limitations found (e.g. "payload > 400g fails"), document and proceed to justification

## Parallel Work (While Waiting for Hardware)

- **Elevation mapping integration** (low risk, high value)
- **VR teleop audit & gap closure** (prerequisite for data collection)
- **Jetson dependency testing** (find surprises early)
- **eFlesh hardware preparation** (if Stage 2 is time-critical)
  - Confirm printer can reliably print TPU 95A
  - Source magnets & magnetometer PCBs
  - Source QT Py microcontroller
  - Test eFlesh reference repo environment

## Estimated Timeline (Rough, Assuming Weekly Hardware Access)

- **Week 1**: Phase 1 (bridge & base motion safety) + Phase 2 (mapping & calibration)
- **Week 2**: Phase 3 (3D obstacle avoidance, if integrated) + begin Phase 4 (data collection)
- **Weeks 3-6**: Phase 4 (data collection & training), ongoing DAgger corrections
- **After Week 6**: Stage 1 acceptance decision + Stage 2/3 gates

**Actual timeline depends heavily on hardware availability and how many bugs surface in real operation.**

## What Could Go Wrong (Preemptive Checks)

1. **USB contention**: D435i, Feetech adapters, realsense2_camera all on same bus
   - Mitigation: monitor `lsusb` bandwidth, consider powered hub or USB3 extension

2. **Localization drift during policy mode** (flagged in ARCHITECTURE.md):
   - Robot moves during policy execution, odometry goes stale, SLAM corrects wrong
   - Mitigation: add post-policy "resync" step (brief motion + covariance check) before reactivating Nav2
   - Complexity: needs task-specific handling (arm-only skills don't need resync)

3. **Mast flex under motion** (flagged in plan):
   - Tall slender mast may flex, causing elevation data noise
   - Early warning sign: elevation map shows vertical noise correlated with base acceleration
   - Mitigation: cross-check against IMU divergence, note for mechanical redesign

4. **Camera blind zones**:
   - D435i downward-angled view may miss objects at counter-height
   - Early warning: elevation phase detects no obstacles where arm can reach
   - Mitigation: accept limitation (not fixable in software), plan for future adjustable mount

5. **VR teleop latency** (if phase 4 doesn't start):
   - ZMQ bridge adds latency, VR may feel sluggish or impossible to control
   - Early warning: user can't teleop smoothly during first data collection attempt
   - Mitigation: tune ZMQ send buffer, reduce frame rate, or add prediction/anticipation

## Success Metric for "Stage 1 Complete"

All five acceptance criteria from stage1_report.md are met:
1. Bridge passes live integration test (base moves, lift confirms)
2. Apartment map built, 3+ zones calibrated
3. ≥1 arm policy trained and DAgger-corrected with measurable improvement
4. 3D costmap verified (if elevation_mapping integrated; otherwise deferred)
5. This report filled in with real success rates and hardware findings

At that point, an explicit "go/no-go for Stage 2" decision is made in the report.
