# Build Sequence: From Parts to Working Robot

This is the procedural roadmap that ties the subject-specific documents to the phase structure. The README describes *what* each phase produces; the subject documents describe *how* each subsystem works. This document describes *when* to consult which document and in what order.

> Use this as your top-level navigation. When you're stuck, ask "which phase am I in?" then "which document covers this part of that phase?" The answer is always in here.

---

## How to Use This Document

Each phase below contains:

1. **Goal**: what the phase produces (also in README)
2. **Prerequisites**: what must be working before starting
3. **Procedural steps**: ordered work to do
4. **Reference documents**: which subject docs to consult at each step
5. **Verification gates**: what to test before moving on
6. **Common pitfalls**: traps specific to this phase

Phases are sequential. You may parallelize *within* a phase, but do not skip ahead. Skipping creates integration debt that costs more time later than it saves now.

---

## Pre-Phase: Day Zero

Before Phase 1, complete `DAY_ZERO.md`. This is not optional. If your parts are not yet verified, return to that document.

---

## Phase 1: Robot Build and Calibration (Weeks 1-4)

### Goal

A physical robot that teleoperates smoothly, with all sensors publishing valid data and all motors tracking commands.

### Prerequisites

- Day Zero complete
- All BOM hardware in hand
- Workspace organized
- Build journal started

### Procedural Steps

#### Week 1: Frame and Base

1. Construct aluminum extrusion frame per CAD
2. Mount holonomic wheels and motors
3. Install motor controllers and wire to battery
4. Mount Jetson, USB hub, and DC-DC converters
5. **Verification**: robot can be pushed manually with all wheels spinning freely

**Reference**: This phase is largely mechanical and outside the scope of the documentation set. Reference your CAD drawings, your build journal, and standard mechanical assembly practices.

#### Week 2: Lift/Gantry Assembly

1. Mount linear rail and lead screw
2. Install lift carriage plate
3. Mount STS3215 lift motor with proper coupling
4. Install limit switch at top of travel
5. Wire lift motor to a Feetech bus

**Reference**: `lift_fix.md` for the controller architecture you'll need in Phase 2. Don't implement the controller yet — that's software work. But understand the three-zone controller approach so the mechanical design supports it (rigid mounting, no slop in the lead screw, accessible limit switch).

**Verification**: lift moves up and down smoothly under manual rotation of the lead screw, with no binding.

#### Week 3: Arm Mounting

1. Assemble SO-101 follower arms (if not pre-assembled)
2. Mount both arms to the lift carriage plate at correct geometry
3. Wire arm motors to dedicated Feetech buses (one bus per arm)
4. Assemble SO-101 leader arms for teleop
5. Mount pan/tilt head assembly

**Reference**: SO-ARM100 documentation for arm assembly. The arm assembly itself is upstream-documented.

**Verification**: arms move freely through their full range when unpowered (no mechanical binding).

#### Week 4: Sensors and Calibration

1. Mount D435i to head pan/tilt
2. Mount D405 wrist cameras to grippers (rigid mounting — no flex)
3. Mount LD06 lidar near base, level with apartment floor
4. Mount ICM20948 IMU in a vibration-isolated location
5. Run all USB cables with strain relief
6. Set up udev rules for stable device names

**Reference**: 
- `pincopen_urdf.md` for the URDF mount frame conventions — the physical mounting must match what the URDF describes
- `voice_control.md` for microphone placement if mounting the audio array now
- `sensor_calibration.md` for motor zeros and limits calibration before Phase 1 sign-off — every Feetech motor needs calibrated joint zeros and software limits before ROS2 work begins

**Verification gates** (Definition of Done for Phase 1):

- [ ] Every motor responds to commanded position via Feetech bus
- [ ] All cameras stream RGB and depth without dropouts at 30 FPS
- [ ] Lidar produces continuous 360° scans
- [ ] IMU produces accel, gyro, and magnetometer values
- [ ] Battery powers the system for at least 2 hours of testing
- [ ] All USB devices have stable names via udev
- [ ] No loose mechanical connections (push-test every joint)
- [ ] Photo documentation of wiring and mechanical layout in build journal

### Common Pitfalls

- **Mounting cameras with 3D-printed brackets that flex**: rigid brackets only. Wrist camera flex destroys policy training data.
- **Wire routing that pinches at joint motions**: route cables through the arm cores, not across joints.
- **Skipping calibration documentation**: every calibration value goes in the journal. You will need them.
- **Underspeccing the lift motor**: the lift carries both arms plus payload. The lift servo runs near its torque limit. Don't economize here.

---

## Phase 2: ROS2 Foundation (Weeks 5-7)

### Goal

A ROS2 workspace that brings up all hardware drivers, publishes sensor data in correct frames, and exposes service interfaces for base, lift, and head control. Manipulation arms are not yet involved with ROS2 — they'll come in via the bridge in Phase 4.

### Prerequisites

- Phase 1 complete
- ROS2 Humble installed on Jetson
- LeRobot conda environment exists (but not exercised yet)

### Procedural Steps

#### Week 5: URDF and robot_state_publisher

1. Refactor your SolidWorks-exported URDF into the macro structure
2. Build URDFs for each gripper variant
3. Build URDFs for cameras with proper optical frames
4. Verify the URDF loads in RViz with all frames visible

**Reference**: `pincopen_urdf.md` for the complete macro-based URDF approach. Follow the PincOpen pattern explicitly.

**Verification**: 
- `xacro robot.urdf.xacro > /tmp/robot.urdf` succeeds
- `check_urdf /tmp/robot.urdf` passes
- `ros2 launch robot_description description.launch.py` produces a complete robot in RViz with no frame errors

#### Week 6: Hardware Drivers

1. Build base_driver (cmd_vel → wheel velocities)
2. Build lift_driver with the three-zone controller from lift_fix
3. Build pan_tilt_driver for head
4. Configure realsense-ros and ldlidar drivers
5. Build the ICM20948 driver
6. Apply the lift controller fixes

**Reference**: 
- `lift_fix.md` for the three-zone controller implementation
- Existing drivers (your current ROS2 workspace) for base and pan-tilt

**Verification**:
- `ros2 topic echo /cmd_vel` and driving manually produces correct wheel response
- Lift moves to commanded heights reliably with the three-zone fix
- All sensor topics publish at expected rates

#### Week 7: TF Tree and Robot Localization

1. Verify static TF tree from URDF is complete
2. Configure robot_localization EKF for wheel + IMU fusion (no visual yet)
3. Tune EKF parameters for stable odometry

**Reference**: 
- `navigation.md` for the EKF configuration (only the wheel + IMU portion at this stage; visual odometry fusion comes in Phase 3)
- `sensor_calibration.md` for IMU bias calibration, wheel encoder calibration, and ELP wrist camera intrinsic calibration — all must be done before EKF tuning

**Verification gates** (Definition of Done for Phase 2):

- [ ] `ros2 launch robot_bringup full_robot.launch.py` brings up all drivers without errors
- [ ] All sensor topics publish at expected rates
- [ ] TF tree visible in `view_frames`, no orphans, no duplicate publishers
- [ ] EKF produces stable `odom → base_footprint` transform during manual driving
- [ ] Lift moves to commanded heights with <2mm steady-state error
- [ ] Three-zone controller's `v_min_effective` calibrated for your hardware

### Common Pitfalls

- **Multiple TF publishers for the same transform**: produces a fighting TF tree. Use `tf2_echo` to verify each transform has one publisher.
- **EKF tuning skipped**: defaults rarely work. Tune `process_noise_covariance` for your motion profile.
- **Lift v_min_effective set theoretically not empirically**: calibrate on the actual robot under actual load. Theoretical values will not work.
- **Mixing Python 3.10 and 3.12 environments**: never source ROS2 setup in a shell with conda activated, and vice versa.

---

## Phase 3: Navigation Stack (Weeks 8-11)

### Goal

Robot autonomously navigates between rooms in your apartment with reliable obstacle avoidance. Two operational modes (mapping and localization) both work.

### Prerequisites

- Phase 2 complete
- All sensors and drivers reliable
- TF tree stable
- Apartment available for mapping sessions

### Procedural Steps

#### Week 8: Lidar-Only SLAM (Sanity Check)

1. Set up slam_toolbox in mapping mode (just for verification)
2. Drive around one room
3. Verify a coherent 2D map appears
4. This is purely a "does the lidar produce usable data" check

**Reference**: This is preliminary work — once verified, you'll switch to RTAB-Map.

**Verification**: a coherent 2D map of one room.

#### Week 9: RTAB-Map Mapping Mode

1. Add D435i to the SLAM stack
2. Switch to RTAB-Map with multi-modal fusion
3. Configure RTAB-Map for mapping mode
4. Drive through one room, verify visual loop closure triggers

**Reference**: `navigation.md` — Stage 1 (Initial Mapping) section. Use the mapping-mode RTAB-Map config from there.

**Verification**: RTAB-Map produces both 2D occupancy and 3D point cloud, with successful loop closures.

#### Week 10: Apartment Mapping Session

1. Plan the mapping route — every room, multiple loops
2. Map the apartment in one continuous session
3. Save the `.db` and export the `.pgm`
4. Manually edit the `.pgm` if needed (clean up dynamic obstacles caught during mapping)
5. Inspect the result in RViz

**Reference**: `navigation.md` — Stage 1 workflow section.

**Verification**: a coherent apartment-wide 2D map at `/home/robot/maps/apartment/apartment.pgm`.

#### Week 11: Localization Mode and Nav2

1. Configure RTAB-Map for localization-only mode
2. Configure Nav2 with the saved map
3. Tune costmap layers (static, obstacle, voxel, inflation)
4. Test point-to-point navigation across the apartment
5. Add recovery behaviors for getting stuck

**Reference**: `navigation.md` — Stage 3 (Daily Navigation) section. Switch to localization-mode RTAB-Map config.

**Verification gates** (Definition of Done for Phase 3):

- [ ] RTAB-Map produces coherent map covering full apartment
- [ ] Localization-mode RTAB-Map successfully relocalizes from random starting poses
- [ ] Robot navigates point-to-point with <10cm position error, <10° orientation error
- [ ] Navigation works in all rooms
- [ ] Robot recovers gracefully from being manually moved (relocalization works at startup)
- [ ] Costmap reflects dynamic obstacles in real time
- [ ] EKF now fuses wheel + IMU + visual odometry from RTAB-Map

### Common Pitfalls

- **Sparse mapping coverage**: missed rooms or corners during mapping. Easier to re-map than to add later.
- **Glass surfaces invisible to lidar**: manually mark these in the saved `.pgm`.
- **Magnetometer interference near appliances**: disable magnetometer fusion if your apartment has too much magnetic noise.
- **Voxel layer too aggressive**: phantom obstacles from floor noise. Set `min_obstacle_height: 0.05`.
- **Localization fails at startup**: this is expected if relocalization doesn't find matches. Have a manual initial-pose workflow ready.

---

## Phase 4: First Policy + Bridge (Weeks 12-18)

### Goal

End-to-end demo: robot drives to a zone, executes a trained policy (18D action space, mostly-stationary base for the first skill), and reports completion. This phase is where ROS2 and LeRobot first meet. The action space is 18D from the start — see `architecture.md`.

### Prerequisites

- Phase 3 complete
- 3090 Ti workstation ready
- LeRobot conda environment installed and tested in isolation
- Familiarity with the canonical 18D joint order from `architecture.md`

### Procedural Steps

#### Weeks 12-13: Integrate MolmoAct2 (Optional Prep Work)

If you plan to compare MolmoAct2 to ACT specialists later, do the integration now while you're in code-heavy phase. If you're going ACT-only initially, skip this.

**Reference**: `policy_training.md` for the minimum integration commands.

**Note on 18D**: MolmoAct2's pretrained weights are arms-only. Fine-tuning to 18D requires adding action expert dimensions for base+lift, or treating the pretrained weights as visual encoder only and training the action head from scratch. Plan for this if comparing to ACT.

**Verification**: `python -c "from lerobot.policies.molmoact2 import MolmoAct2Policy; print('OK')"` succeeds.

#### Week 13-14: Build the Bridge (18D)

1. Define the proto file (`local_bridge.proto`) per `architecture.md` — 18D state and action vectors, no action_mode enum
2. Generate Python stubs for both Python 3.10 (ROS2) and 3.12 (LeRobot)
3. Implement the LeRobot wrapper (`wrapper_server.py`)
4. Implement the ROS2 bridge node with Nav2-bypass logic (cancel goals, publish to /cmd_vel directly)
5. Add bridge velocity/position limit enforcement
6. Test with mock data flowing through (no real policy yet)

**Reference**: `ros_lerobot_bridge.md` for the complete bridge specification, with 18D protocol from `architecture.md`.

**Verification**: 
- Bridge sends synthetic 18D observations to wrapper, wrapper echoes synthetic 18D actions back
- Round-trip preserves the canonical joint order (Gate 4.2)
- Nav2 properly cancelled when policy starts, resumes when policy ends (Gate 4.6)
- Latency measured and within budget
- No memory leaks across 1000+ inference cycles in mock mode

#### Weeks 15-16: Data Collection for First Task

1. Define the first task (e.g., "pick mug from center of table") — arms-mostly task, base/lift static
2. Verify data collection produces the 18D format matching `ob15_general_dataset_v1`
3. Collect 50 demonstrations with variation discipline
4. Even though base and lift won't move during this task, they're still in the action vector (just near-zero)
5. Push dataset to HuggingFace Hub

**Reference**: 
- LeRobot's record/replay documentation
- `policy_training.md` for masking-based co-training (may not need this yet for first task)

**Verification**: 50 valid demonstrations in v3.0 LeRobot dataset format, all with 18D state and action shapes, with proper camera names.

#### Week 17: Train First Policy

1. Train ACT (or chosen architecture) on the 50 demonstrations
2. Action space is 18D; the policy outputs all dimensions but mostly near-zero for base/lift on this task
3. Monitor validation loss
4. Evaluate offline on held-out demos

**Reference**: LeRobot training documentation. ACT is the right choice for first policy due to training speed and reliability.

**Verification**: trained checkpoint with validation MSE below threshold, ready for real-robot deployment.

#### Week 18: End-to-End Deploy

1. Start policy_server on 3090 Ti with trained checkpoint
2. Start wrapper_server.py and bridge_node on Jetson
3. Manually invoke the policy via ROS2 action
4. Iterate on failures
5. Run 20-trial evaluation

**Reference**: `ros_lerobot_bridge.md` for deployment commands.

**Verification gates** (Definition of Done for Phase 4):

- [ ] Bridge sends real 18D observations and receives real 18D actions
- [ ] Canonical joint order verified by Gate 4.2
- [ ] Nav2 bypass verified by Gate 4.6
- [ ] First policy achieves >60% success on the trained task
- [ ] No crashes or memory leaks during extended use
- [ ] Inference latency <250ms round-trip
- [ ] Failure modes documented in build journal

### Common Pitfalls

- **Joint order mismatch across bridge**: the most common bug. Test by sending a known pose through the bridge round-trip and verify it comes out unchanged.
- **Camera key naming drift**: training data uses `head`, deployment uses `head_camera`. Match exactly.
- **Bridge synchronizer stops firing silently**: add a watchdog timer.
- **Treating MolmoAct2 as v1 deployment policy**: it's not. Use ACT for v1. MolmoAct2 is comparison/research.

---

## Phase 5: Skill Library (Weeks 19-26)

### Goal

A library of 3-5 trained skills, with zones defined, behavior trees composing them, and per-zone policy specialization beginning.

### Prerequisites

- Phase 4 complete
- One working ACT specialist
- Bridge stable and reliable

### Procedural Steps

#### Weeks 19-20: Zone Server and Zone Definition

1. Build the zone_server ROS2 package
2. Define zones in `apartment_zones.yaml`
3. Test zone queries via ROS2 services

**Reference**: `zone_control.md` — Stage 2 (Zone Definition) section.

**Verification**: zone server returns correct metadata for each zone; parking poses tested via manual driving.

#### Weeks 20-21: Behavior Tree Infrastructure

1. Set up the skill_executor node with BehaviorTree.CPP
2. Build the core BT leaf nodes (NavigateToZone, SetLiftHeight, InvokePolicy, etc.)
3. Write the first skill BT (pick_object.xml)
4. Test the full pipeline: BT → Nav2 → bridge → policy
5. Note: BT leaf is `InvokePolicy` (not `InvokeArmPolicy`) since action space is 18D uniformly

**Reference**: `zone_control.md` — Behavior tree architecture section.

**Verification**: a single skill BT executes end-to-end successfully on real hardware.

#### Weeks 22-24: Arms-Style Skill Library Expansion

For each of 2-3 additional skills that don't require whole-body coordination:

1. Collect 100-200 episodes for the (skill, zone) pair
2. Train the policy (still 18D action space, base/lift mostly stationary)
3. Add to skill library
4. Add corresponding BT XML
5. Evaluate

**Reference**: 
- `policy_training.md` for masking-based co-training to absorb public data
- LeRobot training docs

**Verification**: each skill achieves >70% success at its zone.

#### Weeks 24-25: First Whole-Body Skill

Introduce the first skill that genuinely requires coordinated base + lift + arm motion. Recommended: **clothes pickup from floor** (good test of all 18 dimensions, common household task) or **shelf reach above standing height**.

1. Collect 150-300 episodes — more data than arms-only skills, because whole-body is harder
2. Train the policy (18D, all dimensions actively used)
3. Add to skill library with appropriate BT
4. Evaluate against Gate 5.5

**Reference**: `policy_training.md` — note that public data is mostly stationary-arm, so most public data still gets base+lift masked. The base+lift action signal comes from your own whole-body data.

**Verification**: whole-body skill achieves >50% success (Gate 5.5). Lower threshold than arms-only because coordination is inherently harder.

#### Week 26: Multi-Skill Composition + Optional Charger

1. Compose skills into multi-step tasks (e.g., "clear the dishes")
2. Test compositional behavior
3. Document failure modes
4. **Optional**: implement charger zone (DockToCharger, UndockFromCharger BT primitives), validate against Gate 5.6

**Verification gates** (Definition of Done for Phase 5):

- [ ] 3-5 arms-style skills available, each with >70% success rate
- [ ] At least 1 whole-body skill available with >50% success rate (Gate 5.5)
- [ ] Behavior trees compose skills into multi-step tasks
- [ ] Zone server reliably routes tasks to correct specialists
- [ ] Per-zone policies demonstrably outperform a general policy
- [ ] (Optional) Charger zone working if implemented

### Common Pitfalls

- **Trying to build a general policy instead of specialists**: at your data scale, specialists win even with the 18D action space.
- **Skill boundaries chosen badly**: natural pauses in tasks (drive → stop → manipulate → stop) are the right boundaries.
- **Tactile integration here**: defer unless a specific skill is failing for tactile-relevant reasons. Then reference `tactile_sensing.md`.
- **Whole-body policies over-using the base**: monitor evaluations for unnecessary base motion on arms-style tasks. If it appears, your training mix is too whole-body-heavy.

---

## Phase 6: Voice Interface (Weeks 27-32)

### Goal

Natural language → working robot. Voice command pipeline producing structured commands that the skill executor consumes.

### Prerequisites

- Phase 5 complete
- Skill executor reliable
- 3090 Ti has VRAM headroom for an additional model

### Procedural Steps

#### Week 27: Audio I/O

1. Set up ReSpeaker mic array
2. Verify audio capture
3. Set up speaker for TTS playback
4. Test echo cancellation

**Reference**: `voice_control.md` — microphone hardware section.

**Verification**: clean audio in, clear audio out, with the robot speaking and listening not creating feedback.

#### Week 28: STT and Wake Word

1. Install openWakeWord with a stock model
2. Install whisper.cpp with base.en quantized model
3. Build wake_word_node and stt_node
4. Test transcription accuracy

**Reference**: `voice_control.md` — STT and wake word sections.

**Verification**: transcription works reliably for tested commands.

#### Weeks 29-30: Intent Parser

1. Decide: reuse Molmo2-ER (if already running) or add Qwen2.5-3B
2. Set up intent_service on 3090 Ti
3. Build intent_parser_client on Jetson
4. Test JSON output parsing

**Reference**: `voice_control.md` — intent parser section.

**Verification**: structured intents parsed correctly for command variations.

#### Week 31: TTS and Orchestration

1. Install Piper TTS
2. Build tts_node
3. Build voice_orchestrator that connects intent → skill executor → TTS response
4. End-to-end voice → action testing

**Verification**: complete voice flow from wake word to action result spoken back.

#### Week 32: Reliability Work

1. Tune wake word threshold for your environment
2. Handle edge cases (unclear speech, ambiguous commands, multiple speakers)
3. Add fallback behaviors for failed parsing
4. Final integration testing

**Verification gates** (Definition of Done for Phase 6):

- [ ] Voice commands trigger correct skill execution
- [ ] False wake word triggers <1 per hour during normal household activity
- [ ] Robot speaks intelligible responses
- [ ] System handles unclear commands gracefully
- [ ] End-to-end latency <3 seconds from end of speech to action start

### Common Pitfalls

- **Skipping the microphone hardware investment**: a bad mic ruins everything downstream. ReSpeaker pays for itself.
- **Treating voice as a force multiplier**: voice is a frontend. Skills must work via direct invocation before voice is added.
- **Untested wake words in real environments**: TV will trigger them. Plan for it.

---

## Phase 7 (Continuous): Iteration and Maintenance

After Phase 6, the system is in steady state. Ongoing work:

- Failure recovery improvements
- Additional skills as needed
- Per-zone policy retraining when zones change
- Map updates when apartment layout changes
- Software updates to LeRobot fork

**Reference**: All documents continue to apply. The system is now mature enough that ongoing work is incremental rather than foundational.

---

## What to Do When Stuck

If you're not sure what to do next:

1. **Identify your current phase** (use the verification gates)
2. **Find the procedural step you're on**
3. **Open the referenced subject document**
4. **If the subject document doesn't cover your issue**: open `TROUBLESHOOTING.md`
5. **If still stuck**: the issue may be hardware-specific or in the build journal from past sessions

---

## When You Finish

When Phase 6 is complete, the README's "Status" line can be updated to reflect a working voice-controlled apartment robot. At that point, the build sequence has served its purpose. Maintenance, additional skills, and refinements are ongoing work, not part of the initial build.

The realistic timeline from Day Zero to Phase 6 complete: **9-12 months part-time (15-20 hours/week) or 6 months focused (35-40 hours/week)**. This is honest based on the complexity of the integration work. Plan accordingly.