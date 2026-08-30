# Project Status — ob15 Robot

**Last updated**: May 2026  
**Robot**: ob15 — XLerobot platform with kiwi drive base, dual SO-101 arms, lift gantry, passive D435i gimbal  
**Control stack**: LeRobot fork (`ImpurestTadpole/lerobot`) + ROS2 Humble (Jetson Orin)  
**Operational config**: `xlerobot` type, `use_head=False` → 15D action space

---

## Quick Status

| Phase | Area | Status |
|---|---|---|
| 1 | Robot hardware & calibration | ✅ **Complete** |
| 2 | ROS2 foundation | 🔶 **Mostly done — lift calibration pending** |
| 3 | Navigation / SLAM | 🔶 **Functional — needs production map** |
| 4 | LeRobot data collection & policy bridge | ✅ **Working** (233 eps, multiple policies trained) |
| 5 | Skill library & composition | 🔵 **In progress** |
| 6 | Voice interface | ⬜ Not started |

---

## ✅ DONE

### Hardware

- [x] Kiwi drive base assembled (3× STS3215, IDs 7-9 on bus1)
- [x] Dual SO-101 arms mounted on gantry platform
  - Left arm: IDs 1-6 on bus1 (ttyACM1)
  - Right arm: IDs 1-6 on bus2 (ttyACM0)
- [x] Lift/gantry axis installed (STS3215 motor ID 9 on bus2, ~575 mm travel)
- [x] RealSense D435i on passive 2-axis RGBD gimbal (head camera)
- [x] 2× Innomaker USB wrist cameras
- [x] LD06 lidar
- [x] ICM-20948 IMU
- [x] All motors responding and calibrated

---

### LeRobot / Data Collection (Phase 4)

- [x] `ImpurestTadpole/lerobot` fork installed in conda `lerobot` env (Python 3.12)
- [x] `xlerobot.py` robot class working with `use_head=False` → 15D action space
- [x] `lift_axis.py` implemented:
  - P-controller with velocity limits
  - `home_on_connect`, `freeze/unfreeze` API
  - Stall detection and backoff homing
- [x] **233 episodes collected** — `Odog16/ob15_packing_box` dataset on HuggingFace
- [x] Multiple SmolVLA policies trained:
  - `Odog16/smolvla_ob15_packing_box_policy_1` through `policy_30k_4`
- [x] ZMQ host/client architecture working (ob15 operates, data flows)
- [x] `ob15` robot type registered:
  - `/home/jetson/lerobot/src/lerobot/robots/ob15/config_ob15.py`  
    → `OB15Config(XLerobotConfig, use_head=False)` — inherits all xlerobot defaults
  - `/home/jetson/lerobot/src/lerobot/robots/ob15/__init__.py`
  - `/home/jetson/lerobot/src/lerobot/robots/ob15/ob15_host.py` (ZMQ host daemon)

---

### ROS2 — `bob_1` package (base navigation testbed)

- [x] Kiwi drive driver (`sts3215_control`) — wheels responding
- [x] LD06 lidar driver publishing `/scan`
- [x] RealSense D435i (`realsense2_camera`) publishing RGB + depth
- [x] ICM-20948 IMU publishing `/imu/data`
- [x] Nav2 navigation stack configured
- [x] RTAB-Map SLAM configured (mapping + localization modes)
- [x] EKF odometry (wheel + IMU fusion)
- [x] `bob_1.urdf` — accurate SolidWorks base geometry
- [x] Nav2 `cmd_vel` remapped to `/cmd_vel_raw` → routes through safety limiter

---

### ROS2 — `robot_safety` package

- [x] `cmd_vel_limiter` node:
  - Velocity clipping (configurable max linear/angular)
  - Slew-rate limiting
  - 500 ms watchdog (zero on timeout)
  - E-stop input integration
- [x] `safety_monitor` node (IMU-based collision detection stub)
- [x] `safety.launch.py` — conditional bring-up
- [x] Integrated into `bob_1/bringup.launch.py` via `use_safety` argument

---

### ROS2 — `ob15_description` package

- [x] **`ob15.urdf`** — full robot description grounded in xlerobot simulation dimensions:
  - Base: SolidWorks-accurate kiwi drive geometry (from bob_1)
  - Lift: prismatic joint (0.005–0.575 m), mast at z=0.05 m, platform home at z=0.760 m
  - Arms: SO-101 kinematic chain, joints named to match LeRobot motor names
    (`right_arm_shoulder_pan`, `left_arm_elbow_flex`, etc.)
  - Head: passive 2-axis gimbal (no motor joints), D435i at xlerobot head_pan position (x=−0.178 m from top_base)
  - Arm mounts: `xyz="-0.135 ±0.133 0"` on lift platform — from xlerobot simulation
  - Wrist cameras + TCP frames for both arms
  - `realsense_color_frame` / `realsense_color_optical_frame` per ROS2 convention
- [x] Package builds cleanly, URDF passes `check_urdf`
- [x] `display.launch.py` — RViz + joint slider GUI for URDF visualization
- [x] `ob15.rviz` — RViz config

---

### ROS2 — Bus handoff (Nav2 ↔ policy execution)

- [x] `bob_1/launch/policy_mode.launch.py` — documents and guides the handoff:
  - Explains the ttyACM1 bus conflict between `sts3215_control` and `ob15_host`
  - Gives step-by-step workflow to switch between nav mode and policy mode

---

### Documentation

- [x] `TODO/README.md` — architecture overview
- [x] `TODO/build_sequence.md` — phase-by-phase roadmap
- [x] `TODO/VERIFICATION_GATES.md` — concrete pass/fail criteria per phase
- [x] `TODO/lift_fix.md` — three-zone controller design for lift deadband
- [x] `TODO/navigation.md` — Nav2 + RTAB-Map configuration
- [x] `TODO/workspace_assessment.md` — current workspace assessment
- [x] `TODO/ros_lerobot_bridge.md` — bridge architecture docs

---

## 🔶 IN PROGRESS / NEEDS ATTENTION

### Lift Calibration (Gate 2.4)

The three-zone controller described in `lift_fix.md` addresses the known stall/deadband problem. The current `lift_axis.py` uses a pure P-controller that stops short of commanded positions.

- [x] **Implement three-zone controller** in `lift_axis.py` — fresh position read, Zone A/B/C, direction-asymmetric v_min
- [x] **Calibration script** at `lerobot/src/lerobot/robots/ob15/scripts/deadband_calibration.py`
- [ ] **Calibrate `v_min_effective_up` and `v_min_effective_down`** on physical hardware under load — run `deadband_calibration.py`, update `ob15.json` with results
- [ ] Verify Gate 2.4: each commanded height reached within 5 mm across 5 test positions

### URDF Physical Verification (Gate 2.1 full)

- [x] `check_urdf` passes — tree structure valid
- [x] All 12 arm joint names match LeRobot motor names exactly (verified programmatically)
- [x] No head_pan/head_tilt joints (correct for ob15 passive gimbal)
- [ ] **Visual check still needed** — run `ros2 launch ob15_description display.launch.py` and verify:
  - Arm chain renders correctly with joint sliders
  - Lift joint moves correctly (platform descends as joint value increases)
  - Mast column at z=0.05 m, arm mounts at `xyz="-0.135 ±0.133 0"` look right vs physical

### ob15 Robot Type Migration

- [x] `~/.config/lerobot/robots/ob15.json` created — `type: ob15`, updated camera paths (`/dev/video4`, `/dev/video6`, `/dev/video8`), all lift_axis v_min fields
- [ ] **Verify on hardware**: `lerobot-teleoperate --robot.type=ob15` — confirm connect, home lift, short teleop session
- [ ] Update dataset collection commands to use `--robot.type=ob15`

---

## ⬜ TODO (not yet started)

### Phase 2 — ROS2 Foundation

- [ ] **Gate 2.5**: EKF odometry validation
  - Drive a 5 m square, verify drift < 50 cm
  - Verify yaw drift over 360° rotation < 10°
- [x] **Stable device names (udev rules)**
  - `bob_1/config/99-ob15.rules` — template with placeholders for USB serial numbers
  - `bob_1/scripts/setup_udev.sh` — run with hardware connected to detect serials and install rules
  - Run `bash setup_udev.sh` then `bash setup_udev.sh --install` to activate
- [ ] **URDF → xacro refactor** (deferred — current flat URDF is functional)
  - Wrap base, each arm, gimbal into xacro macros
  - Makes it easier to swap components in future

### Phase 3 — Navigation

- [ ] **Production apartment map** — full mapping session, all rooms
  - Current status: nav stack configured, test maps made, no final saved map
  - Procedure: `ros2 launch bob_1 bringup.launch.py slam_mode:=mapping`
  - Save `.db` and `.pgm` when satisfied
- [ ] **Gate 3.3**: Localization from random start pose
- [ ] **Gate 3.4**: Nav2 goal planning across apartment, 8/10 success
- [ ] **Gate 3.5**: Dynamic obstacle (person) appears in costmap within 1 s
- [x] **`apartment_zones.yaml`** — `packing_station` (with trained policy ref) and `kitchen_counter` zones defined; fill `parking_pose` x/y/yaw from `/amcl_pose` after mapping

### Phase 4 — Bridge / ROS2↔LeRobot Integration

- [x] **Architecture decision**: 15D + ZMQ shim (Path A). Matches existing 15D dataset. Full gRPC deferred until ROS arm drivers exist.
- [x] **`skill_msgs` package** — `action/RunPolicy.action` — builds cleanly
- [x] **`robot_lerobot_bridge` package** — `bridge_node.py`:
  - Accepts `RunPolicy` action goals
  - Cancels Nav2 goals on start
  - Deactivates `sts3215_node` lifecycle to release bus1
  - Spawns `ob15_host` subprocess + inference client subprocess
  - Re-activates `sts3215_node` on cleanup → Gate 4.6 automated
  - Config: `config/bridge_params.yaml`; launch: `launch/bridge.launch.py`
- [ ] **Gate 4.1**: Bridge round-trip test with mock data (run on hardware)
- [ ] **Gate 4.2**: Joint order verified programmatically (12 arm joints match URDF ✅); full runtime round-trip needs hardware
- [ ] **Gate 4.6**: Verify sts3215_node lifecycle deactivate/activate on hardware

### Phase 5 — Skill Library

- [ ] **Improve packing box policy success rate**
  - Current: unknown — evaluate `policy_30k_4`; target > 70% (Gate 5.3)
- [x] **Zone server ROS2 package** (`robot_zones`) — `zone_server.py` with `~/get_zone` and `~/list_zones` services; loads `apartment_zones.yaml`
- [x] **Skill executor** (`skill_executor`) — `skill_executor_node.py`:
  - Sequence: NavigateToPose (Nav2) → SetLiftHeight (ob15 CLI) → RunPolicy (bridge)
  - Loads zone data from file or queries zone_server
  - Accepts `RunPolicy` action goals (zone_name in policy_path field)
- [ ] **First end-to-end test**: `ros2 action send_goal /skill_executor/execute_skill skill_msgs/action/RunPolicy "{policy_path: packing_station, task_description: pack, timeout_s: 60.0}"`
- [ ] **2-3 additional skills** beyond packing box
- [ ] **First whole-body skill** (lift + arm coordination) — Gate 5.5: ≥ 50% success

### Phase 6 — Voice Interface

- [ ] Audio I/O setup (ReSpeaker or equivalent)
- [ ] Wake word detection (openWakeWord)
- [ ] STT (Whisper)
- [ ] Intent parser (LLM → structured JSON skill invocation)
- [ ] TTS response (Piper)
- [ ] End-to-end: voice → skill executor → spoken result
- [ ] Gate 6.4: ≥ 7/10 voice commands end-to-end

---

## Key Files Reference

```
~/ros2_ws/src/
  bob_1/                          ROS2 nav testbed (kiwi base + sensors)
    launch/bringup.launch.py      main bringup (use_safety:=true supported)
    launch/navigation.launch.py   Nav2 stack (cmd_vel→/cmd_vel_raw)
    launch/policy_mode.launch.py  bus handoff guide: nav → policy
    urdf/bob_1.urdf               base-only URDF (SolidWorks, accurate)
    config/nav2_params.yaml       Nav2 tuning
    config/apartment_zones.yaml   zone template (not yet filled)

  ob15_description/               ob15 full-robot URDF package
    urdf/ob15.urdf                complete URDF (base+lift+arms+cameras)
    launch/display.launch.py      RViz visualization + joint sliders
    config/ob15.rviz              RViz config

  skill_msgs/                     RunPolicy.action definition
  robot_lerobot_bridge/           ZMQ shim bridge (nav ↔ policy mode switch)
    robot_lerobot_bridge/bridge_node.py
    config/bridge_params.yaml
    launch/bridge.launch.py
  robot_zones/                    Zone server (loads apartment_zones.yaml)
    robot_zones/zone_server.py
    config/apartment_zones.yaml
  skill_executor/                 Nav→lift→policy sequencer
    skill_executor/skill_executor_node.py

  robot_safety/
    robot_safety/cmd_vel_limiter.py   velocity limiter + watchdog + E-stop
    robot_safety/safety_monitor.py    IMU collision detection
    launch/safety.launch.py
    TODO/                         all planning docs (this file lives here)
      PROJECT_STATUS.md           ← this file
      VERIFICATION_GATES.md       pass/fail criteria per phase
      build_sequence.md           phase-by-phase procedural roadmap
      lift_fix.md                 three-zone lift controller design
      navigation.md               Nav2 + RTAB-Map config details
      ros_lerobot_bridge.md       bridge architecture

~/lerobot/src/lerobot/robots/
  xlerobot/
    xlerobot.py                   robot class (use_head flag added)
    config_xlerobot.py            operational config (cameras, ports, lift)
    lift_axis.py                  gantry P-controller + homing
  ob15/
    config_ob15.py                OB15Config = XLerobotConfig(use_head=False)
    ob15_host.py                  ZMQ host daemon (run on Jetson)
    __init__.py

~/.config/lerobot/robots/
  xlerobot.json                   current runtime config (switch to ob15)
```

---

## Bus Conflict Summary

`ttyACM1` (bus1) is **shared** between two drivers that cannot run simultaneously:

| Mode | Owner | What runs |
|---|---|---|
| Navigation | `sts3215_control` (ROS2) | wheels via Nav2 |
| Policy / data collection | `ob15_host` (LeRobot) | arms + wheels |

**Handoff procedure**:  
```bash
# → policy mode
Ctrl-C bringup terminal
conda activate lerobot && python -m lerobot.robots.ob15.ob15_host

# → nav mode
Ctrl-C ob15_host
ros2 launch bob_1 bringup.launch.py
```
See `bob_1/launch/policy_mode.launch.py` for the full reminder.

---

## Current Bottleneck

**Lift controller deadband** (Gate 2.4) is the most critical unresolved hardware issue.  
The P-controller in `lift_axis.py` stalls below ~200 raw ticks of velocity, causing the
lift to stop short of commanded positions. This affects every downstream skill that varies
lift height during execution.

**Fix**: implement and calibrate the three-zone controller from `lift_fix.md`.  
Estimated time: 2-3 hours (1 h implementation, 1-2 h empirical calibration on hardware).

---

*This document supersedes `bob1_migration_notes.md` and `workspace_assessment.md` as the
primary project status reference. Update this file when a task moves from TODO to DONE.*
