# XLerobot Apartment Robot

A dual-arm mobile manipulator for everyday household tasks, built around the SO-101 arm platform with a custom holonomic base, lift/gantry, and a hybrid ROS2 + LeRobot software stack.

This is a research and personal-build project. It is not a turnkey product and assumes the builder is comfortable with hardware assembly, ROS2, Python development, and machine learning workflows.

> **Status**: Active development. Hardware assembly underway; ROS2 foundation in progress. Several subsystems (lift control fixes, MolmoAct2 integration, ROS2↔LeRobot bridge) under active implementation. Not yet at a demonstrable end-to-end state. Roadmap below.

---

## What This Robot Does

When fully built, the robot accepts spoken commands (*"hey robot, get me the mug from the kitchen counter"*), navigates autonomously through an apartment, and performs household manipulation tasks using fine-tuned vision-language-action policies.

The capability boundary is deliberate:

**Target capabilities** (when complete): Per-zone manipulation specialists for known tasks (pick-and-place, simple bimanual handoffs, fetch tasks across rooms). Voice command interface. Apartment-scale navigation with obstacle avoidance.

**Out of scope** (even when complete): Novel tasks the robot wasn't trained for. Generalist behavior across arbitrary objects. Real-time conversational interaction. Tasks requiring simultaneous base + arm coordinated motion (the architecture uses sequential handoff: drive, then manipulate).

---

## High-Level Architecture

```
┌─────────────── Voice Layer ──────────────┐
│  Wake word → STT → LLM intent → TTS      │
└────────────────────┬─────────────────────┘
                     ▼
┌──────── Skill Executor (Behavior Trees) ─┐
│  Composes: navigate + manipulate + verify │
└──────┬─────────────────────┬─────────────┘
       ▼                     ▼
┌─── Nav2 Stack ──┐    ┌── ROS2↔LeRobot ──┐
│  RTAB-Map SLAM  │    │  gRPC bridge      │
│  Costmap/planner│    │  Policy server    │
│  /cmd_vel       │    │  on remote GPU    │
└────────┬────────┘    └─────────┬─────────┘
         │                       │
         ▼                       ▼
┌─────────────── Robot Hardware ──────────┐
│  Holonomic base, lift, dual SO-101 arms │
│  D435i + LD06 + IMU + wrist cameras     │
└──────────────────────────────────────────┘
```

The system separates **action authority** by execution phase, not hardware ownership. ROS2 owns hardware drivers across the whole robot — every motor publishes joint states, accepts commands, and reports safety conditions through ROS2. Action authority hands off between two phases:

- **Navigation phase**: Nav2 plans paths and commands the base. The policy is dormant. Arms held in travel pose, lift at safe transit height.
- **Policy execution phase**: the learned policy controls all 18 dimensions — both arms, head pan/tilt, base velocities, and lift height. Nav2 is dormant. The bridge routes policy commands directly to the wheel controller (not via Nav2's costmap), so the policy can approach manipulation targets without being blocked by costmap inflation.

The result is **sequential authority handover at the bridge**: Nav2 drives, then hands authority to the policy for the manipulation segment, then takes it back. The bridge mediates the handoff and enforces velocity limits as a safety layer during policy execution.

For detailed architecture decisions, see `architecture.md`.

---

## Hardware Overview

The complete hardware list is in `BOM.xlsx`. Major components:

- **2× SO-101 follower arms** (12 DoF total), 2× SO-101 leader arms for teleop
- **Custom holonomic base** with 4 omni or mecanum wheels
- **Lift/gantry** with single STS3215 motor + rack-and-pinion (~575mm range)
- **2× pan/tilt servos** for head
- **Intel RealSense D435i** (head camera)
- **2× Intel RealSense D405** (wrist cameras)
- **LDLidar LD06** (2D lidar for navigation)
- **ICM20948** IMU (9-axis)
- **NVIDIA Jetson Orin Nano 8GB** (onboard compute)
- **External workstation with RTX 3090 Ti** (inference server)
- **ReSpeaker Mic Array v2.0** (audio capture)

Total cost: roughly $4,000-6,000 for all hardware not counting the GPU workstation. The 3090 Ti machine is in addition; if you don't already have one, budget another $2,000+.

---

## Software Stack

The system spans two machines and three Python environments:

| Component | Machine | Python | Purpose |
|---|---|---|---|
| ROS2 Humble + Nav2 + drivers | Jetson | 3.10 | Hardware, navigation, BTs |
| LeRobot client | Jetson | 3.12 (conda) | Bridge to inference server |
| LeRobot policy server | 3090 Ti | 3.12 (conda) | Policy inference |

The two Python versions cannot share a process — they communicate over gRPC. This separation is forced by ROS2 Humble's Python 3.10 lock and LeRobot's Python 3.12+ requirement.

### Key Software Components

- **LeRobot fork**: based on HuggingFace LeRobot v0.5.2 with custom additions (XLerobot robot class, MolmoAct2 integration, tactile sensor support, co-training utilities)
- **ROS2 workspace**: ~12 packages covering description, drivers, navigation, behavior trees, voice, and the bridge
- **Inference server**: policy server (LeRobot async inference) + visual planner (Molmo2-ER) + intent parser (Qwen2.5-3B or Molmo2-ER reuse)
- **Audio stack**: openWakeWord, whisper.cpp, Silero VAD, Piper TTS

---

## Repository Structure

```
xlerobot/
├── README.md                     # This file
├── BOM.xlsx                      # Bill of Materials
├── LICENSE
│
├── docs/
│   ├── architecture.md           # System design rationale
│   ├── build_guide.md            # Hardware assembly steps
│   ├── calibration.md            # Calibration procedures
│   ├── operations.md             # Daily-use guide
│   └── troubleshooting.md
│
├── robot_ws/                     # ROS2 workspace (Python 3.10)
│   └── src/
│       ├── robot_description/    # URDF (xacro macros)
│       ├── robot_bringup/        # Launch files
│       ├── robot_drivers/        # Hardware drivers
│       ├── robot_navigation/     # Nav2 + RTAB-Map config
│       ├── robot_zones/          # Zone server
│       ├── robot_zones_msgs/
│       ├── skill_executor/       # Behavior tree runner
│       ├── skill_msgs/
│       ├── robot_lerobot_bridge/ # ROS2 ↔ LeRobot gRPC bridge
│       ├── voice_interface/      # Wake word, STT, TTS, intent
│       ├── voice_interface_msgs/
│       └── robot_safety/
│
├── lerobot_runtime/              # LeRobot client wrapper (Python 3.12)
│   ├── proto/                    # Bridge protocol (shared with ROS2)
│   ├── wrapper_server.py
│   └── configs/
│
├── inference_server/             # Server-side runtime (3090 Ti)
│   ├── server/
│   ├── proto/
│   └── configs/
│
├── lerobot/                      # LeRobot fork (submodule or peer repo)
│   └── (your fork at v0.5.2 with additions)
│
└── data_collection/              # Tools for recording teleop datasets
```

---

## Build Phases

The project is organized into six sequential phases. Each ends with a working subsystem demonstrable on its own.

### Phase 1: Robot Build and Calibration (Weeks 1–4)
Mechanical assembly, motor wiring, sensor mounting, calibration discipline. Output: a robot that teleoperates smoothly with all sensors publishing valid data.

### Phase 2: ROS2 Foundation (Weeks 5–7)
Hardware drivers, URDF, basic launch files, sensor data flow. Output: `ros2 launch robot_bringup full_robot.launch.py` brings up everything visible in RViz.

### Phase 3: Navigation Stack (Weeks 8–11)
RTAB-Map mapping of apartment, Nav2 configuration, named locations. Output: robot autonomously navigates between rooms with obstacle avoidance.

### Phase 4: First Policy + Bridge (Weeks 12–18)
ROS2↔LeRobot bridge, data collection workflow, train one ACT specialist. Output: end-to-end demo of "drive to table, pick up object."

### Phase 5: Skill Library (Weeks 19–26)
Multiple skills, behavior tree composition, per-zone fine-tuning. Output: composable multi-step tasks like "clear the dishes."

### Phase 6: Voice Interface (Weeks 27–32)
Voice frontend, intent parsing, response generation. Output: voice-controlled apartment robot.

**Realistic timeline**: 9–12 months part-time, or 6 months focused. The original 6-month estimate is optimistic once integration overhead is accounted for.

For phase-by-phase implementation detail, see `docs/build_guide.md`.

---

## Getting Started

### Prerequisites

- Ubuntu 22.04 LTS on both Jetson and 3090 Ti machine
- ROS2 Humble installed on Jetson
- Wired Ethernet between Jetson and inference server (do not use WiFi for the policy stream)
- Comfort with: ROS2 launch files, Python venvs, git workflows, basic hardware debugging

### Initial Setup

```bash
# 1. Clone the workspace
git clone --recursive https://github.com/YourUser/xlerobot.git ~/xlerobot
cd ~/xlerobot

# 2. Set up the LeRobot conda environment (Jetson)
conda create -n lerobot python=3.12 -y
conda activate lerobot
cd lerobot
pip install uv
uv pip install -e ".[async,molmoact2]"

# 3. Build the ROS2 workspace (system Python 3.10, in a separate shell)
source /opt/ros/humble/setup.bash
cd ~/xlerobot/robot_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install

# 4. Set up udev rules for stable device names
sudo cp robot_bringup/config/udev/*.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules

# 5. On the 3090 Ti machine, mirror the LeRobot install and start servers
# (See docs/inference_server_setup.md)
```

### Daily Operation

```bash
# Terminal 1: ROS2 stack
source ~/xlerobot/robot_ws/install/setup.bash
ros2 launch robot_bringup full_system.launch.py

# Terminal 2: LeRobot wrapper (in conda env)
conda activate lerobot
cd ~/xlerobot/lerobot_runtime
python wrapper_server.py --policy-server <3090_ti_ip>:8080

# On the 3090 Ti:
conda activate lerobot
cd ~/inference_server
./scripts/start_all.sh
```

Once everything is running, voice commands work directly:
*"Hey robot, get the mug from the kitchen counter."*

---

## Key Design Decisions

A few decisions that shape everything else:

**Hybrid architecture, not pure VLA.** Nav2 handles navigation phases (driving between zones, obstacle avoidance). The learned policy handles manipulation phases (anything that requires coordinated arm + base + lift motion). The two never run simultaneously.

**18D action space, always.** The policy commands all 18 dimensions: 12 arm joints, 2 head joints, 3 base velocity dimensions, and 1 lift height. This matches the existing data collection pipeline (`ob15_general_dataset_v1` is already 18D). For tasks that don't need base or lift motion, the policy outputs near-zero values on those dimensions. Action masking during co-training absorbs public stationary-arm data to expand the training signal without proportionally more local data collection.

**Bridge bypasses Nav2 during policy execution.** When a policy is active, the bridge commands `/cmd_vel` directly to the wheel controller, not via Nav2's costmap-aware planner. This is required because Nav2's costmap would block the policy from approaching manipulation targets (clothes pile, shelf edge) by treating them as obstacles. Safety is enforced by ROS2 wheel velocity limits + bridge command clipping + hardware E-stop + BT watchdog.

**Per-zone policy specialization.** Rather than one general policy, train zone-specific specialists with 150–300 episodes per (task, zone) pair. The behavior tree routes each task to the appropriate specialist.

**Sequential handoff at the bridge.** Drive (Nav2 active, policy dormant) then manipulate (policy active, Nav2 dormant). Within policy execution, the policy can coordinate base + arms + lift simultaneously. No mixed-control mode where both Nav2 and the policy are commanding at the same time.

**Dedicated inference server, not edge inference.** The 5B-parameter MolmoAct2 cannot run on the Jetson; the 3090 Ti hosts policies and serves them via gRPC over wired Ethernet. The Jetson handles real-time control and audio.

**Behavior trees for orchestration, not Nav2's internal BT.** Nav2 keeps its own BT for navigation; a separate skill executor BT composes navigation + manipulation + verification, including the action authority handoff between Nav2 and the policy.

**Optional charger zone.** The charging station is a known zone in the apartment map, but not a required starting point. The robot can be powered on from any known pose; RTAB-Map relocalizes and operation continues. Auto-return-to-charger is supported but not mandatory in v1.

For full rationale on each, see `architecture.md`.

---

## Honest Limitations

What this project explicitly does *not* try to do:

- Beat published VLA benchmarks. Your 3090 Ti and 200 episodes per task can't compete with Ai2's 32-H100 fine-tuning runs.
- Generalize to arbitrary novel objects or tasks. Specialists work; generalists need orders of magnitude more data.
- Run in cluttered or dynamic environments without per-zone tuning. Each zone is a calibrated working surface.
- Coordinate simultaneous base motion and arm manipulation outside of trained tasks. The policy can do this for skills it's been trained on (clothes pickup, shelf reach); for skills outside its training set, behavior is undefined.
- Match commercial home robots in reliability. Expect 70-90% per-skill success rates after iteration, not 99%.

This is a research and learning project that produces a useful demonstration platform. It's not a product.

---

## Contributing

This is primarily a personal project but contributions are welcome, especially:

- Hardware build documentation improvements
- Additional gripper macros (the URDF system is designed to be modular)
- Co-training script improvements (action masking, sample weighting)
- Per-zone policy training recipes that have worked for you
- BT leaf node implementations for new skill primitives

Open issues for bugs and pull requests for code changes. Discussion of architectural changes should happen in issues first.

---

## Acknowledgments

Built on the shoulders of several open-source projects:

- **HuggingFace LeRobot** — the policy framework and async inference architecture
- **Allen Institute for AI (Ai2)** — MolmoAct2 model and training recipes
- **Physical Intelligence** — π0/π0.5 architecture inspirations
- **Pollen Robotics** — SO-101 design and PincOpen gripper reference architecture
- **Intel RealSense, LDRobot, Feetech** — hardware that just works
- **introlab** — RTAB-Map
- **Open Robotics** — ROS2 and Nav2

The XLerobot platform itself is a community modification of LeRobot's reference robots, scaled up for mobile manipulation.

---

## License

Code: Apache 2.0 (matching LeRobot upstream).

Hardware designs: CERN-OHL-S-2.0 where applicable; some components reference proprietary designs (Feetech servos, Intel RealSense). See individual subsystem READMEs.

Trained policy weights: case-by-case depending on training data licenses.

---

## Contact

Project lead: [Your name] — [your email]

For technical questions, prefer GitHub issues over email.