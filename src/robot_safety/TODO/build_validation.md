# Build Validation: Pre-Move Checklist

Validation of all build instructions across the change_list, plus the answer to the directory layout question (mono vs separate). **Read this before starting on Ubuntu.** Several things in the existing docs need to be corrected based on findings from the actual upstream source.

> **Critical finding**: `lerobot_ros` exists upstream as a community package targeting ROS2 Jazzy (Python 3.12). This invalidates the assumption that ROS2 and LeRobot need to live in separate Python environments connected by a gRPC bridge. **You may not need the bridge at all if you use Jazzy.** Read section 1 carefully before committing to a ROS distribution.

---

## 1. CRITICAL: Should You Use ROS2 Humble or Jazzy?

This decision changes the entire architecture. Make it before installing anything.

### The Original Plan: Humble (Python 3.10) + LeRobot (Python 3.12)

Documented across `architecture.md`, `ros_lerobot_bridge.md`, `structure.md`:

- ROS2 Humble uses Python 3.10
- LeRobot requires Python 3.12+
- Two separate environments
- Custom gRPC bridge (~1000 lines) connects them via localhost
- ~3 weeks of bridge development work

### The Alternative: Jazzy (Python 3.12) — Same Python as LeRobot

ROS2 Jazzy uses Python 3.12 natively. The upstream `lerobot_ros` package (https://github.com/sacovo/lerobot_ros) demonstrates the integration:

```bash
# This is how lerobot_ros sets up everything in ONE venv
cd ros_ws/
git clone https://github.com/sacovo/lerobot_ros.git

curl -LsSf https://astral.sh/uv/install.sh | sh
. "$HOME/.local/bin/env"

uv venv --system-site-packages   # KEY: shares ROS2 Python with venv
source .venv/bin/activate

uv pip install "./lerobot_ros[so101]"
colcon build
```

The `--system-site-packages` flag is the trick: it lets the uv venv see system ROS2 Python packages while adding LeRobot deps locally. **Same Python interpreter, both worlds visible.**

This means:

- ❌ **No gRPC bridge needed** — LeRobot and ROS2 run in the same process
- ❌ **No `ros_lerobot_bridge.md` work** — the upstream `lerobot_ros` already provides record/replay/policy_controller nodes
- ❌ **No separate `lerobot_runtime/` directory** — everything is in `ros_ws/`
- ✅ **~3 weeks saved** vs the bridge architecture
- ✅ **Less code to maintain** — uses upstream community work

### Trade-offs

**Humble (current plan)**:
- Mature, long-term support until May 2027
- Most tutorials online target Humble
- Custom bridge is yours to maintain — full control, but more code

**Jazzy (new option)**:
- Released May 2024, supported until May 2029
- Native Python 3.12 — no version split
- `lerobot_ros` ready to use
- Slightly less mature ecosystem; some packages may still target Humble

### Recommendation: Use Jazzy

Given:

- You're starting fresh on Ubuntu (no existing Humble investment)
- The bridge is the riskiest, most complex component in the original plan
- `lerobot_ros` solves the integration problem already
- Jazzy supports until 2029 (plenty of runway for this project)

**Use Jazzy.** This removes a major chunk of work and risk.

### What This Changes in the Documents

If you switch to Jazzy:

| Document | Impact |
|---|---|
| `ros_lerobot_bridge.md` | **Mostly obsolete.** Replace with `lerobot_ros` integration notes (~50 lines). |
| `architecture.md` | Remove the "two Python environments" framing. Action authority handoff (Nav2 vs policy) still applies, but happens within a single process. |
| `structure.md` | Single workspace (see section 2 below). No `lerobot_runtime/`. |
| `build_sequence.md` | Phase 4 simplified: skip bridge work; integrate `lerobot_ros` instead. |
| `voice_control.md` | Unchanged — voice stack is independent. |
| `tactile_sensing.md` | Unchanged. |
| `policy_training.md` | Unchanged — training happens on the 3090 Ti separately. |
| `sensor_calibration.md` | Unchanged — calibration uses `lerobot-calibrate` either way. |

### If You Insist on Humble

Some reasons to stick with Humble: you need a specific Humble-only package, your apartment has compute that doesn't work on Jazzy yet, or your team has Humble experience. In that case, the bridge architecture from `ros_lerobot_bridge.md` is correct as written.

But for a new build with no prior commitment: **Jazzy is the right choice.**

---

## 2. Mono Repo vs Separate Directories

The answer depends on the Humble vs Jazzy choice above.

### With Jazzy (Recommended)

**Single repository, single workspace.** One ROS2 colcon workspace contains everything:

```
~/robot_ws/                                  # Single ROS2 workspace
├── .venv/                                   # uv venv with --system-site-packages
├── src/
│   ├── robot_description/                   # URDF/xacro
│   ├── robot_bringup/                       # Launch + config
│   ├── robot_drivers/
│   │   ├── base_driver/
│   │   ├── lift_driver/
│   │   ├── pan_tilt_driver/
│   │   ├── feetech_bus_driver/
│   │   ├── icm20948_driver/
│   │   └── charger_driver/
│   ├── robot_perception/
│   ├── robot_navigation/
│   ├── robot_zones/
│   ├── skill_executor/
│   ├── voice_interface/
│   ├── web_interface/
│   ├── robot_safety/
│   ├── lerobot_ros/                         # Cloned from upstream
│   ├── lerobot_interfaces/                  # ROS2 messages for lerobot_ros
│   └── your_lerobot_fork/                   # OR pip-install from path
├── build/, install/, log/                   # colcon artifacts
└── README.md
```

LeRobot itself stays as a separate library installed via `uv pip install`. Either:
- **From git** (cleanest): `uv pip install "git+https://github.com/YourUser/lerobot.git@your-branch"`
- **From path** (for active dev): `uv pip install -e /path/to/lerobot/` (your fork)

The LeRobot fork lives in `~/code/lerobot/` (development) and gets installed into the venv. The colcon workspace doesn't contain LeRobot source.

**Why this works**:

- One workspace = one terminal session, one set of paths, one source of truth
- The `--system-site-packages` venv sees ROS2 plus your installed packages
- ROS2 nodes can `import lerobot` directly
- No bridge serialization between processes — direct Python calls

### With Humble (If You Stick With Original Plan)

Separate workspaces required because of Python version split:

```
~/robot_ws/                                  # ROS2 workspace (Python 3.10)
├── src/...                                  # ROS2 packages only

~/lerobot/                                   # LeRobot fork (Python 3.12)
└── (LeRobot source)

~/lerobot_runtime/                           # Bridge wrapper (Python 3.12)
└── wrapper_server.py
```

Three directories, two Python environments. The bridge connects them via localhost gRPC.

This is what `structure.md` describes. Necessary only if forced onto Humble.

### Why Not Truly Mono (One Repo for Everything)?

You could put the LeRobot fork inside `~/robot_ws/src/lerobot/` and `colcon build` it. **Don't.** Reasons:

- `colcon build` will try to build LeRobot as a ROS2 package and fail (it's not one)
- Python imports get confused between colcon's `install/` paths and the LeRobot package
- LeRobot has its own development workflow (`uv pip install -e .`) that doesn't mesh with colcon

Keep LeRobot a sibling, not a child, of the ROS2 workspace. Install it into the workspace's venv.

### Summary

| Approach | When to use |
|---|---|
| **Single ROS2 workspace + sibling LeRobot dir** (Jazzy) | Default. Recommended. |
| **Two workspaces + bridge** (Humble) | Only if Humble is required |
| **Single ROS2 workspace with LeRobot as colcon package** | Don't do this |
| **Submodule LeRobot inside workspace** | Acceptable but adds complexity |

---

## 3. Build Instruction Validation

Checking each document against actual upstream source. Issues found:

### architecture.md

- ✅ 18D action space — confirmed in `ob15_general_dataset_v1` and xlerobot config
- ✅ Canonical joint order — matches LeRobot xlerobot motor naming
- ⚠️ **The bridge protocol section may be unnecessary** if using Jazzy (see section 1)
- ⚠️ "Single robot class `xlerobot_full`" — note that the upstream class is just `xlerobot`. Decide whether to keep `xlerobot_full` as a fork-specific class or just extend `xlerobot` in place

### build_sequence.md

- ✅ Phase 1-3 instructions match standard ROS2 workflow
- ⚠️ **Phase 4 needs rewriting if using Jazzy**: skip bridge work, integrate `lerobot_ros` instead
- ✅ Phase 5-6 instructions unchanged

### ros_lerobot_bridge.md

- ✅ Code is correct AS WRITTEN for Humble
- ⚠️ **Largely obsolete if using Jazzy** — replace with a much shorter `lerobot_ros` integration guide

### sensor_calibration.md

- ✅ `lerobot-calibrate` CLI usage verified against source
- ✅ `MotorCalibration` dataclass fields verified
- ✅ Calibration storage path verified: `~/.cache/huggingface/lerobot/calibration/robots/<type>/<id>.json`
- ✅ `setup_motors` and `calibrate` flow verified
- ⚠️ IMU/wheel/camera calibration sections are correct but verify your specific drivers support the auto-calibration parameters listed

### structure.md

- ✅ ROS2 package list is reasonable
- ⚠️ **If using Jazzy: remove `lerobot_runtime/` directory.** LeRobot installs into the venv directly, not into a separate runtime dir
- ⚠️ **If using Jazzy: add `lerobot_ros/` and `lerobot_interfaces/` to `robot_ws/src/`** (from upstream)
- ⚠️ Robot class naming — `xlerobot_full` vs upstream `xlerobot`

### tactile_sensing.md

- ✅ `AnySkinProcess` import from `anyskin` package — verified against `anyskin-main` source
- ✅ 15-value output shape after temp filtering — verified
- ✅ QT Py hardware path — verified
- ⚠️ The eFlesh section was written before checking the actual eFlesh repo. Verify shape and config when integrating

### voice_control.md

- ✅ Wake word, STT, TTS recommendations all reasonable
- ✅ ReSpeaker XVF3800 update applied
- ⚠️ Intent parser via Qwen2.5-3B — confirm the specific model is still on Hugging Face when you go to install (model availability changes)

### zone_control.md

- ✅ BT structure is sound
- ✅ AprilTag-based docking update applied
- ⚠️ The `InvokePolicy` BT leaf integration needs `lerobot_ros` (or your custom bridge). With Jazzy + `lerobot_ros`, you call the policy_controller service instead of a custom bridge action

### policy_training.md

- ✅ MolmoAct2 integration commands match Ai2's approach
- ⚠️ **MolmoAct2 integration revised**: per upstream, MolmoAct2 includes the LeRobot fork as a **submodule** (initialized via `git submodule update --init --recursive`), not patches. Simpler than what's documented. See section 6 below for the corrected procedure.

### pincopen_urdf.md

- ✅ Macro pattern verified against PincOpen driver repo structure
- ✅ Mimic joint approach is correct
- ⚠️ `xacro` is installed via `apt install ros-jazzy-xacro` (substitute distro)

### navigation.md

- ✅ RTAB-Map + Nav2 config is standard
- ✅ EKF fusion strategy is standard
- ⚠️ LD06 driver: confirmed `ldlidar_stl_ros2` works on Humble; check Jazzy compatibility before relying on it (some community packages haven't been ported)

### hardware_decisions.md

- ✅ USB port budget verified
- ✅ AnySkin integration verified
- ✅ ReSpeaker XVF3800 — UVC device, no driver work needed
- ⚠️ Wireless charging at 12V/3A — still non-standard hardware; verify your specific transmitter/receiver pair before relying on it

### lift_fix.md

- ✅ Three-zone controller logic verified against `lift_axis.py` in the xlerobot fork
- ✅ Configuration parameters match what's used upstream
- ✅ Calibration approach verified

---

## 4. Ubuntu Setup Order (Validated)

Step-by-step Ubuntu setup based on the corrected (Jazzy-based) architecture:

### 4.1. Ubuntu Version

**Ubuntu 24.04 LTS** for ROS2 Jazzy.

If you can't use 24.04 (e.g., Jetson L4T constraints): use **Ubuntu 22.04 + ROS2 Humble + the bridge architecture from the original docs.**

### 4.2. Install ROS2 Jazzy

Official Jazzy install procedure (verified May 2026):

```bash
# Set locale
locale  # check for UTF-8
sudo apt update && sudo apt install locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

# Enable universe
sudo apt install software-properties-common
sudo add-apt-repository universe

# Add ROS2 apt repo
sudo apt update && sudo apt install curl -y
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
    -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
    | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

# Install
sudo apt update
sudo apt install ros-jazzy-desktop ros-dev-tools

# Source in .bashrc
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

Verify:

```bash
ros2 --version    # should print "jazzy"
python3 --version # should print "Python 3.12.x"
```

### 4.3. Install uv (Python Package Manager)

```bash
curl -LsSf https://astral.sh/uv/install.sh | sh
. "$HOME/.local/bin/env"

# Add to .bashrc
echo '. "$HOME/.local/bin/env"' >> ~/.bashrc
```

### 4.4. Create the Workspace

```bash
mkdir -p ~/robot_ws/src
cd ~/robot_ws

# Create the venv that sees ROS2 + will hold LeRobot
uv venv --system-site-packages
source .venv/bin/activate

# Verify
python -c "import rclpy; print(rclpy.__file__)"
# Should print: /opt/ros/jazzy/lib/python3.12/site-packages/rclpy/__init__.py
```

### 4.5. Clone Your LeRobot Fork

```bash
cd ~/code   # or wherever you keep code
git clone https://github.com/YourUser/lerobot.git
cd lerobot
git checkout your-feature-branch

# Install into the workspace venv (development mode)
cd ~/robot_ws
source .venv/bin/activate
uv pip install -e ~/code/lerobot

# Verify
python -c "from lerobot.robots import xlerobot; print('OK')"
```

### 4.6. Clone lerobot_ros (or Skip If Using Bridge)

If using the Jazzy path:

```bash
cd ~/robot_ws/src
git clone https://github.com/sacovo/lerobot_ros.git

# Install lerobot_ros deps
cd ~/robot_ws
uv pip install -e ./src/lerobot_ros[so101]
```

If on Humble: skip this step, build the bridge from `ros_lerobot_bridge.md` instead.

### 4.7. Install Hardware-Specific Drivers

```bash
# RealSense (Intel D435i)
sudo apt install ros-jazzy-realsense2-camera

# USB cameras (for ELP wrist cameras)
sudo apt install ros-jazzy-usb-cam ros-jazzy-camera-calibration

# Audio (for voice + sound_play)
sudo apt install ros-jazzy-audio-common ros-jazzy-sound-play

# Nav2 stack
sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup

# RTAB-Map
sudo apt install ros-jazzy-rtabmap-ros

# Robot localization (EKF)
sudo apt install ros-jazzy-robot-localization

# AprilTag detection
sudo apt install ros-jazzy-apriltag-ros

# Behavior tree (for skill executor)
sudo apt install ros-jazzy-behaviortree-cpp ros-jazzy-py-trees-ros

# Xacro (URDF preprocessing)
sudo apt install ros-jazzy-xacro
```

LD06 lidar (community package):

```bash
cd ~/robot_ws/src
git clone https://github.com/ldrobotSensorTeam/ldlidar_stl_ros2.git
# If this doesn't build on Jazzy, try the official package:
# git clone https://github.com/Myzhar/ldrobot-lidar-ros2.git
```

ICM20948 (write your own or use community):

```bash
pip install adafruit-circuitpython-icm20x  # for the I²C driver
# You'll wrap this in a custom ROS2 node — see hardware_decisions.md
```

### 4.8. Build the Workspace

```bash
cd ~/robot_ws
source .venv/bin/activate
colcon build --symlink-install
source install/setup.bash
```

`--symlink-install` lets you edit Python files without rebuilding (useful during development).

### 4.9. Verify End-to-End

```bash
# Test ROS2 + LeRobot in one process
python -c "
import rclpy
from lerobot.robots import xlerobot
print('rclpy:', rclpy.__file__)
print('lerobot xlerobot module loaded successfully')
"
```

If both imports succeed in one Python process: you have the integrated environment working. This is the goal.

---

## 5. Things to Verify on Your Hardware

These can't be verified from documentation alone — confirm on your actual setup:

- [ ] Ubuntu 24.04 boots cleanly on your specific hardware
- [ ] Jetson Orin Nano runs L4T compatible with Ubuntu 24.04 (check NVIDIA's L4T release notes — may force you to Ubuntu 22.04 + Humble)
- [ ] librealsense builds with CUDA on your specific JetPack version
- [ ] All Feetech motors respond on `/dev/ttyACM*` after udev rules
- [ ] LD06 lidar driver compiles on Jazzy (if it doesn't, fall back to Humble or use the official LDRobot package)
- [ ] ELP cameras enumerate at the expected USB speeds
- [ ] Wireless charger transmitter/receiver pair achieves expected power transfer

The Jetson-specific point is the biggest risk. Verify the Jetson can run Jazzy before committing. If it can't, you're back to Humble.

---

## 6. MolmoAct2 Integration: Corrected Procedure

The original `policy_training.md` described a patch-based integration. The actual procedure from Ai2's repo:

```bash
# Clone the molmoact2 repository
cd ~/code
git clone https://github.com/allenai/molmoact2.git
cd molmoact2

# Initialize the LeRobot submodule
git submodule update --init --recursive
cd lerobot

# Inside the submodule, follow LeRobot's standard install
uv pip install -e .
```

This is significantly simpler than the patch-and-merge approach in `policy_training.md`. The submodule pins LeRobot to a known-compatible version automatically.

For deployment on your robot, two options:

1. **Use Ai2's pinned LeRobot version** as your fork's base — clone Ai2's submodule, branch from it
2. **Cherry-pick MolmoAct2 policy files** from Ai2's fork into your own LeRobot fork — more work but lets you use a newer LeRobot base

For first deployment: option 1. Once everything works, option 2 if you need newer LeRobot features.

---

## 7. Critical Pre-Build Decisions

Before you start the build, lock these in:

| Decision | Default | Required by |
|---|---|---|
| ROS2 distribution | Jazzy (with Humble as fallback) | Section 1 |
| Workspace layout | Single ROS2 workspace + sibling LeRobot dir | Section 2 |
| Bridge architecture | None (use `lerobot_ros`) on Jazzy | Sections 1-2 |
| MolmoAct2 integration | Submodule approach (Ai2's repo) | Section 6 |
| Tactile sensor | Defer until needed | `tactile_sensing.md` |
| Charger | AprilTag-guided wireless | `hardware_decisions.md` |
| Wrist cameras | ELP USB | `hardware_decisions.md` |
| Voice interface | Phase 6 | `build_sequence.md` |
| WebUI | Phase 7 | `hardware_decisions.md` |
| Lights | Phase 2 if doing them | `hardware_decisions.md` |
| Ubuntu version | 24.04 (if Jazzy) or 22.04 (if Humble) | Section 4.1 |

These decisions cascade — once locked, they shape every subsequent document.

---

## 8. What Changes Need to Propagate If Switching to Jazzy

Estimated effort to update the change_list for Jazzy:

| Document | Effort | Action |
|---|---|---|
| `architecture.md` | 30 min | Remove "two Python environments" framing |
| `ros_lerobot_bridge.md` | **Replace entirely** with ~100-line `lerobot_ros` integration guide | 2-3 hours |
| `structure.md` | 1 hour | Single workspace, add `lerobot_ros/` |
| `build_sequence.md` | 2 hours | Phase 4 rewrite using `lerobot_ros` |
| `zone_control.md` | 30 min | Update InvokePolicy to call `lerobot_ros` policy_controller |
| `sensor_calibration.md` | 0 | Unchanged |
| `policy_training.md` | 30 min | Update MolmoAct2 section to submodule approach |
| `voice_control.md` | 0 | Unchanged |
| `tactile_sensing.md` | 0 | Unchanged |
| `navigation.md` | 0 | Unchanged |
| `pincopen_urdf.md` | 0 | Unchanged |
| `lift_fix.md` | 0 | Unchanged |
| `hardware_decisions.md` | 0 | Unchanged |

**Total: ~6-7 hours of doc work to switch architectures.** Well worth it given the bridge alone was 3 weeks of code.

---

## 9. Recommended Path Forward

1. **Today**: decide Humble vs Jazzy. If Jetson can run Jazzy, choose Jazzy. Section 1 has the full rationale.
2. **Before installing anything**: lock the decisions in section 7.
3. **First Ubuntu task**: complete sections 4.1–4.9. If `python -c "import rclpy; from lerobot.robots import xlerobot"` works, the foundation is correct.
4. **Then**: update the change_list docs per section 8 if you went Jazzy.
5. **Finally**: begin Phase 1 of `build_sequence.md`.

Don't start Phase 1 until the environment validation in 4.9 passes. Don't waste time on Phase 1 hardware build if your software environment is broken.

---

## 10. Honest Assessment of the Existing Docs

The change_list has been built up over many conversations, each adding a layer. After this validation pass:

**What's solid**:
- Architecture decisions (18D, Nav2 bypass during policy, optional charger)
- Motor calibration via LeRobot
- AnySkin integration
- Three-zone lift controller
- AprilTag-based wireless docking
- URDF refactoring approach
- Voice stack model selections
- Co-training mask profiles

**What's questionable**:
- The entire gRPC bridge architecture is over-engineered for the problem. `lerobot_ros` does it better.
- The "two Python environments" framing assumed Humble. Jazzy removes the constraint.
- Some specific package names (LD06 driver) may not have Jazzy support yet — verify before relying on them.

**What's missing**:
- The validation step itself (this document)
- An honest discussion of ROS2 distribution choice
- A test that proves the environment is correctly set up before Phase 1 begins

You've built a solid documentation base. The main thing it lacked was a sanity check against actual upstream sources before commitment. This document is that sanity check.

Now go install Ubuntu.
