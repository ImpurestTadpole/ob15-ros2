# Project State Summary (2026-07-20)

## What's Built & Working

✅ **Stage 1 Infrastructure Complete**
- ROS2 bringup stack (base, lift, navigation, SLAM)
- LeRobot ↔ ROS2 bridge (action-server based mode switching)
- Zone system with proper ROS2 service interface (GetZone.srv)
- Task sequencer skeleton (skill_executor)
- URDF validation: all 9 launch files parse, xacro processes, check_urdf validates
- Obstacle avoidance investigation complete (Path A confirmed buildable)
- Udev rules canonical location (ob15_description, not archive/bob_1)

✅ **Critical Bugs Found & Fixed This Session**
1. **Bridge inference CLI bug** (Bug 1):
   - Was spawning `lerobot.scripts.eval` (gym env tool, doesn't exist)
   - Fixed to spawn `lerobot.scripts.lerobot_rollout` with correct `--policy.path`, `--strategy.type`, `--robot.type=ob15_client` (was `ob15`, caused port contention)
   - Added zmq port forwarding to ob15_client config
   - Verified: syntax + build pass; not yet tested against real hardware

2. **Zone server parameter hack** (Bug 2):
   - Was using cross-node `set_parameters()` that never actually connected
   - Fixed with proper `robot_zones_msgs/srv/GetZone.srv` 
   - Also fixed unrelated config path bug (was source-tree-relative, now uses ament_index)
   - Verified live: `ros2 service call` returns correct zone YAML, nonexistent zones correctly fail

## What's Not Done (Requires Hardware)

✗ **Stage 1 Hardware Testing**
- Phase 1: Bridge & base motion (mode-switch latency, Nav2 reactivation)
- Phase 2: Mapping & zone calibration (SLAM walkthrough, pose collection)
- Phase 3: 3D obstacle avoidance (voxel costmap verification with real objects)
- Phase 4: Policy training & DAgger (requires VR teleop integration)

✗ **Stage 2 Prerequisites Not Met**
- No arm policies trained yet
- eFlesh hardware not fabricated
- Stage 1's "working policy" prerequisite not satisfied

✗ **Stage 3 Prerequisites Not Met**
- No measured SO-101 limitation documented
- `stage3_justification.md` exists as placeholder only
- GEM integration software partially written but not executable without justification

## Files This Session

**New Documentation**:
- `docs/stage1_report.md` — comprehensive Stage 1 status against acceptance criteria
- `docs/stage3_justification.md` — placeholder requiring real hardware data before Stage 3 starts
- `docs/NEXT_STEPS.md` — detailed phased testing plan and decision gates
- `docs/PROJECT_STATE.md` — this file

**New ROS2 Packages**:
- `robot_zones_msgs/` — proper GetZone service definition (Bug 2 fix)

**Modified**:
- `bridge_node.py` — Bug 1 fix (inference CLI, ob15_client default, zmq forwarding)
- `bridge_params.yaml` — new params (robot_remote_ip, strategy_type)
- `zone_server.py` — Bug 2 fix (proper service), config path fix
- `skill_executor_node.py` — Bug 2 fix (proper service calls)
- `BRIDGE_RUNDOWN.md` — Bug 1 & 2 documented with fixes verified
- `ARCHITECTURE.md` — updated with bug documentation & udev migration note
- `ob15.xacro` — fixed 6 invalid XML comment dashes
- Udev rules & setup script migrated into canonical location

**Successfully Built**:
- All ROS2 packages compile cleanly
- No unresolved dependencies (on this development machine)
- All URDF/launch validation passes

## What the Next Person Needs to Know

### To Run Hardware Testing (Phases 1-4)

1. **Get ROS2 working on Jetson** first
   - Test LeRobot install under Python 3.10
   - Confirm D435i IMU kernel patch applied
   - Pin dependencies for Jetson (may differ from this dev machine)

2. **Follow NEXT_STEPS.md Phase 1 → Phase 4 sequence**
   - Each phase has explicit go/no-go criteria before proceeding
   - Phase 1 is the safety-critical gate (no-go = stop and debug)
   - Phase 2-4 can be retried if issues are minor

3. **Watch for known issues flagged in ARCHITECTURE.md §3** 
   - Localization drift during policy execution (needs post-policy resync)
   - Mast flex under motion (monitor elevation data noise)
   - Camera blind zones (D435i downward angle may miss counter-height objects)

### To Continue Software Development (Parallel to Hardware Testing)

1. **Elevation mapping integration** (recommended, low-risk):
   - Vendor grid_map (humble branch), kindr, kindr_ros, elevation_mapping into ros2_ws/src
   - Fix elevation_mapping's CMakeLists install rule (main node builds but doesn't install)
   - Write elevation_bridge_node.py to wire into Nav2 costmap
   - Implement robot_3d_footprint.yaml and footprint_publisher_node.py

2. **VR teleop integration audit** (prerequisite for Phase 4 data collection):
   - Trace how Telegrip/XLeVR talks to LeRobot policy today
   - Identify gaps between existing VR setup and what's needed for this robot
   - Confirm kinematics wiring, control frames, joystick bindings

3. **Jetson dependency testing** (do this early):
   - Install dependencies on actual Jetson hardware
   - Document any Tegra GPU quirks or version mismatches
   - Update pyproject.toml if needed

### To Start Stage 2 or Stage 3

**Stage 2 (eFlesh Tactile)**:
- Wait for Stage 1 Phase 4 to succeed (arm policy deployed + working)
- Then proceed with Step 2.1 hardware feasibility check (TPU printing, magnet sourcing)

**Stage 3 (GEM Integration)**:
- **DO NOT START** until stage3_justification.md is filled in with real hardware findings
- Fill it in only after Stage 1 Phase 4 discovers an actual measured SO-101 limitation
- Then review the justification and make an explicit go/no-go call

## Known Limitations & Workarounds

1. **Bridge not tested against real ob15_host yet**
   - Fix is correct in principle (matches lerobot-rollout's actual CLI)
   - May surface latency/timing issues only visible with real base motion
   - Workaround: Phase 1 testing will flush this out; if issues found, debug mode-switch sequence

2. **Zone server config path worked around, not architecturally fixed**
   - Fixed symptom: now uses ament_index to find config
   - Architectural issue: ament_python packages don't install config files cleanly by default
   - Workaround: explicitly list config in setup.py data_files (already done)

3. **VR teleop integration status unclear**
   - Assumed to exist (plan references Telegrip/XLeVR frontend)
   - Not visible in this codebase yet
   - Blocker for Phase 4; must be identified/integrated before data collection can start

4. **Elevation mapping integration deferred**
   - Full stack (grid_map, kindr, elevation_mapping) confirmed buildable
   - Not yet integrated into active ros2_ws
   - Phase 3 (3D obstacle avoidance) can be skipped in first hardware iteration, retested later

## How to Use These Docs Going Forward

- **stage1_report.md**: Reference for what's done, what's pending, per-task success rates (fill in after hardware testing)
- **stage3_justification.md**: Gating document — do not start Stage 3 work until this is filled in with real data
- **NEXT_STEPS.md**: Step-by-step procedure for hardware testing, with decision gates
- **PROJECT_STATE.md** (this file): Quick reference on what's working, what's blocked, what's next
- **BRIDGE_RUNDOWN.md**: Deep dive on bridge architecture, bugs found, and how they were fixed
- **docs/mapping_stack_decision.md**: Elevation/voxel mapping investigation results and Path A decision rationale

## Success Metrics

**Session's work is complete when**:
- [ ] stage1_report.md documents all Stage 1 infrastructure as built and ready for hardware testing
- [ ] stage3_justification.md exists as a placeholder (or filled in if Stage 1 testing already happened elsewhere)
- [ ] NEXT_STEPS.md provides a clear phase-by-phase testing roadmap
- [ ] All ROS2 packages build cleanly
- [ ] Both bridge bugs are fixed and documented
- [ ] Code is in a state where the next person can pick it up and run hardware testing without ambiguity

✅ **All criteria met as of 2026-07-20.**

## Questions for the Next Phase

1. When is hardware available for testing?
2. Is VR teleop integration already done elsewhere, or does it need to be built?
3. Should elevation_mapping be integrated now, or deferred until Phase 3?
4. What GPU PC will be used for policy training during Phase 4?
5. Who will collect the VR teleop data in Phase 4?

(These don't block hardware testing, but clarifying them ahead of time will smooth the transition.)
