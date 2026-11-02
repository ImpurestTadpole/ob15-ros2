# Hardware Decisions & Verification

Answers to specific hardware integration questions, verified against actual upstream source (LeRobot, AnySkin, ROS2 driver packages). Concise bullet form.

> **Read this when**: making hardware choices that change the BOM, USB layout, or audio/charging architecture. Update other docs after decisions here.

---

## 1. LeRobot Script Verification

Verified against `lerobot-main` source. The previous instructions throughout the change_list are correct as written:

- **`lerobot-find-port`** — exists at `src/lerobot/scripts/lerobot_find_port.py`; finds the serial port a device is connected to
- **`lerobot-setup-motors`** — exists at `src/lerobot/scripts/lerobot_setup_motors.py`; one motor at a time ID assignment
- **`lerobot-calibrate`** — exists at `src/lerobot/scripts/lerobot_calibrate.py`; uses `calibrate=False` flag in connect, then calls `device.calibrate()`
- **`xlerobot` robot class** — exists in the fork; canonical motor naming uses `left_arm_*`, `right_arm_*`, `head_pan`, `head_tilt`, `base_*`. Bus 1 = left arm + base; Bus 2 = right arm + head + lift
- **`MotorCalibration` dataclass** — confirmed fields: `id`, `drive_mode`, `homing_offset`, `range_min`, `range_max`. No others.
- **Calibration storage** — confirmed: `~/.cache/huggingface/lerobot/calibration/robots/<type>/<id>.json`, overridable via `HF_LEROBOT_CALIBRATION` env var
- **`MotorNormMode`** — confirmed values: `RANGE_M100_100`, `RANGE_0_100` (typical for grippers), `DEGREES`
- **Lift homing** — confirmed in `xlerobot.calibrate()`: stall detection via current draw OR position not changing, with backoff

**The sensor_calibration.md procedures match the actual codebase.** No corrections needed.

### Minor caveats found in source review

- The `xlerobot.py` interactive prompts use `input()` calls that hang under systemd/non-tty; set `LEROBOT_NONINTERACTIVE=1` for production
- `lerobot-setup-motors` walks the motors in **reverse order** (gripper first, working back to shoulder_pan) — physical assembly accessibility reason
- Base wheel motors skip the sweep step; they're hardcoded to `range_min=0, range_max=4095, homing_offset=0` since they're in velocity mode

---

## 2. ROS2 Driver Verification

| Driver | ROS2 Humble package | Status |
|---|---|---|
| RealSense (D435i) | `realsense2_camera` from `apt install ros-humble-realsense2-camera` | Maintained by Intel; works on Jetson |
| LD06 lidar | `ldlidar_stl_ros2` (community fork, NOT `ldlidar`) | Working but limited; alternative: `ldrobot-lidar-ros2` (official LDRobot) |
| ICM20948 | No official ROS2 driver; community options: `icm20948_driver` (Python), or `mpu9250` family (close protocol) | Roll your own; spec is simple I²C |
| ELP USB cameras | `usb_cam` or `v4l2_camera` from `apt install ros-humble-usb-cam` | Standard UVC; works |
| Audio I/O | `audio_common_msgs`, `audio_capture`, `sound_play` | Standard ROS2 audio stack |

**LD06 specifically**: the popular community package is `ldlidar_stl_ros2` (from `ldrobot/ldlidar_stl_ros2` GitHub). The official LDRobot package `ldrobot-lidar-ros2` is more reliable but newer; either works on Humble.

```bash
# LD06 install
cd ~/robot_ws/src
git clone https://github.com/ldrobotSensorTeam/ldlidar_stl_ros2.git
cd ~/robot_ws && colcon build --packages-select ldlidar_stl_ros2
```

**RealSense specifically**: on Jetson Orin Nano, you need librealsense built with CUDA support OR use the pre-built JetPack version. Don't `pip install pyrealsense2` — it doesn't include hardware acceleration. Build from source:

```bash
cd ~/git && git clone https://github.com/IntelRealSense/librealsense.git
cd librealsense && mkdir build && cd build
cmake .. -DBUILD_WITH_CUDA=ON -DCMAKE_BUILD_TYPE=Release
make -j4 && sudo make install
```

**ICM20948 specifically**: no canonical ROS2 driver. Two options:
- **Use a community Python driver** (e.g., `adafruit-circuitpython-icm20x` via I²C) and wrap it in a ROS2 node yourself (~150 lines)
- **Switch to BNO055 IMU** which has a maintained ROS2 driver (`bno055` package); slightly more expensive but saves you driver work. Same calibration story.

If you've already committed to ICM20948, write the ROS2 wrapper. The calibration story in `sensor_calibration.md` still applies.

---

## 3. AnySkin Hardware Integration (QT Py Dev Board)

Verified against `anyskin-main` source. The actual setup:

### Physical Stack

- **AnySkin sensor PCB** with 5x MLX90393 magnetometers (I²C addresses 0x0C–0x10)
- **Adafruit QT Py** microcontroller (ARM-based, SAMD21 or RP2040 variants both work)
- **QWIIC cable** connects sensor → QT Py (4-wire I²C)
- **USB-C cable** connects QT Py → Jetson (data + power)

### Arduino Firmware

Pre-flashed on the AnySkin startup kit. Source in `arduino/5X_burst_stream/5X_burst_stream.ino`:

- Initializes I²C bus at 400kHz fast mode
- Reads all 5 magnetometers in burst mode
- Streams binary data over USB serial at 115200 baud
- Each sample = 16 floats (4 per chip: temperature + XYZ magnetic field)

If you need to reflash (custom firmware): use the modified MLX90393 fork at `github.com/tesshellebrekers/arduino-MLX90393` (needed for burst commands not in stock library).

### Software Integration

```bash
# Install on Jetson, in the LeRobot conda env (Python 3.12)
conda activate lerobot
pip install anyskin

# Find the port
ls /dev/ | grep -e ACM -e USB
# Typical: /dev/ttyACM0, /dev/ttyACM1 etc.
sudo chmod a+rw /dev/ttyACM0  # or use udev rules

# Smoke test
anyskin_viz /dev/ttyACM0
# Press B to zero/recalibrate baseline
```

### LeRobot Wrapper

The AnySkin library provides `AnySkinProcess` (non-blocking, uses multiprocessing). This is what to wrap in the `TactileSensor` base class from `tactile_sensing.md`:

```python
# src/lerobot/tactiles/anyskin/anyskin.py
from anyskin import AnySkinProcess
from lerobot.tactiles.tactile_sensor import TactileSensor

class AnySkin(TactileSensor):
    def __init__(self, config):
        self.config = config
        self._proc = None
    
    def connect(self):
        self._proc = AnySkinProcess(
            num_mags=5,
            port=self.config.port,
            baudrate=115200,
            burst_mode=True,
            temp_filtered=True,  # drops temp readings → 15 values output
        )
        self._proc.start()
        self._proc.start_streaming()
    
    def read(self):
        # Returns [timestamp, mag0_x, mag0_y, mag0_z, ..., mag4_z]
        sample = self._proc.last_reading
        return sample[1:].astype('float32')  # drop timestamp → (15,)
    
    def disconnect(self):
        self._proc.pause_streaming()
        self._proc.join()
    
    def get_shape(self):
        return (15,)
```

The output shape is `(15,)` after temperature filtering: 5 taxels × 3 axes (XYZ). This matches `tactile_sensing.md` exactly.

### udev Rule for Stable Port

```bash
# /etc/udev/rules.d/99-anyskin.rules
# Get serial via: udevadm info -a /dev/ttyACM0 | grep serial
SUBSYSTEM=="tty", ATTRS{idVendor}=="239a", ATTRS{idProduct}=="80cb", \
    ATTRS{serial}=="ANYSKIN_LEFT_SN", SYMLINK+="anyskin_left"
SUBSYSTEM=="tty", ATTRS{idVendor}=="239a", ATTRS{idProduct}=="80cb", \
    ATTRS{serial}=="ANYSKIN_RIGHT_SN", SYMLINK+="anyskin_right"
```

Vendor ID `239a` = Adafruit. Product ID varies by QT Py variant — check yours with `lsusb`.

---

## 4. AnySkin → Gripper Stop Integration (Tactile-Aware Grip)

**The architectural question first**: how should "stop the gripper motor when resistance detected" work?

Three places this could live:

| Layer | Where | Pros | Cons |
|---|---|---|---|
| Policy | Inside the trained model | Learned behavior, adapts to context | Slow to train, no guarantee |
| LeRobot robot class | In `send_action` or `get_observation` | Real-time, deterministic | Bypasses policy intent |
| Hardware reflex (Feetech) | Motor's built-in current/torque protection | Fastest (microseconds), always on | Coarse — same threshold for all tasks |

**Recommendation: layered approach.** Use all three.

### Layer 1: Feetech Motor Built-in Protection (Already Configured)

The `so_follower` robot class already configures the gripper's hardware-level protection:

```python
# From src/lerobot/robots/so_follower/so_follower.py:166-169
if motor == "gripper":
    self.bus.write("Max_Torque_Limit", motor, 500)    # 50% of max torque
    self.bus.write("Protection_Current", motor, 250)  # 50% of max current  
    self.bus.write("Overload_Torque", motor, 25)      # 25% torque when overloaded
```

This already provides the "don't burn out the motor" floor. When `Protection_Current` is exceeded, the motor reduces its applied torque to `Overload_Torque` (25%). **This is your safety floor and is already in place.** It's coarse but always active.

For xlerobot specifically, verify these settings are applied to `left_arm_gripper` and `right_arm_gripper` motors. If not, add them in `xlerobot.configure()`:

```python
# Add to XLerobot.configure() for both grippers
for gripper_name in ["left_arm_gripper", "right_arm_gripper"]:
    bus = self.bus1 if "left" in gripper_name else self.bus2
    bus.write("Max_Torque_Limit", gripper_name, 500)
    bus.write("Protection_Current", gripper_name, 250)
    bus.write("Overload_Torque", gripper_name, 25)
```

### Layer 2: AnySkin-Triggered Stop in Robot Class

The cleanest integration: read tactile in `get_observation`, check threshold in `send_action`, override gripper commands when over threshold:

```python
# Conceptual extension to xlerobot.py
def get_observation(self) -> dict:
    obs = super().get_observation()  # existing arm + camera obs
    
    # Add tactile readings
    if self.tactiles.get("left_fingertip"):
        obs["tactile.left"] = self.tactiles["left_fingertip"].read()
        # Magnitude across all taxels (rough force proxy)
        obs["tactile.left.magnitude"] = float(np.linalg.norm(obs["tactile.left"]))
    if self.tactiles.get("right_fingertip"):
        obs["tactile.right"] = self.tactiles["right_fingertip"].read()
        obs["tactile.right.magnitude"] = float(np.linalg.norm(obs["tactile.right"]))
    
    return obs

def send_action(self, action: dict) -> dict:
    """Tactile-guarded gripper command."""
    
    # Read current tactile state
    left_force = self._latest_tactile_magnitude("left")
    right_force = self._latest_tactile_magnitude("right")
    
    # Override gripper commands if force threshold exceeded
    # Threshold value: empirical; calibrate per gripper assembly
    FORCE_THRESHOLD = 5.0  # units depend on calibration baseline
    
    if "left_arm_gripper.pos" in action and left_force > FORCE_THRESHOLD:
        # Don't close further — hold current position
        present_pos = self.bus1.sync_read("Present_Position", ["left_arm_gripper"])
        action["left_arm_gripper.pos"] = present_pos["left_arm_gripper"]
        logger.info(f"Left gripper held: tactile force {left_force:.2f}")
    
    if "right_arm_gripper.pos" in action and right_force > FORCE_THRESHOLD:
        present_pos = self.bus2.sync_read("Present_Position", ["right_arm_gripper"])
        action["right_arm_gripper.pos"] = present_pos["right_arm_gripper"]
        logger.info(f"Right gripper held: tactile force {right_force:.2f}")
    
    return super().send_action(action)
```

**Threshold calibration**: at session startup, capture baseline with grippers open (no contact). Subtract baseline from live readings. The `FORCE_THRESHOLD` is the magnitude above baseline that indicates contact. Tune empirically — typical: 3-8 units after baseline subtraction.

### Layer 3: Policy-Level Awareness

Tactile data is in the observation dict, so the policy can learn to modulate gripper closure based on tactile feedback. This is automatic if you include `observation.tactile.*` in the dataset features.

**No code change needed** beyond ensuring tactile is in the observation. The policy learns the behavior.

### Recording This in the Dataset

For tactile data to train the policy, it must be in the recorded episodes:

```python
# In your data collection script, the observation dict from xlerobot already
# includes tactile if AnySkin sensors are connected. The dataset just records it.

# Dataset features will look like:
features = {
    "observation.state": {...},
    "action": {...},
    "observation.images.head": {...},
    "observation.images.left_wrist": {...},
    "observation.images.right_wrist": {...},
    "observation.tactile.left": {"dtype": "float32", "shape": [15], "names": None},
    "observation.tactile.right": {"dtype": "float32", "shape": [15], "names": None},
}
```

See `tactile_sensing.md` for the full mask profile during co-training (mask tactile out for public datasets that don't have it).

---

## 5. Audio: Speaker HAT + ReSpeaker XVF3800

### Speaker Output: Adafruit Speaker HAT vs USB Speakers

Two options for audio output on Jetson:

**Adafruit Speaker Bonnet/HAT** (~$15):
- I²S audio over GPIO
- Drives small 4Ω speakers directly
- Compact, integrates into robot chassis
- Requires kernel config + `alsa-utils` setup
- Audio quality: adequate for voice, not music

**USB powered speaker** (~$20-50):
- Anker Soundcore Mini, Logitech Z120, similar
- Plug-and-play via USB
- Better fidelity, louder
- Takes one USB port

**Recommendation: USB speaker.** The HAT saves a USB port but adds kernel config and only marginally improves integration. The audio quality is also lower. For a robot that talks back to users, USB speaker is the simpler choice.

If you do want the Speaker HAT for compactness:

```bash
# Enable I²S in the device tree (Jetson-specific procedure)
sudo /opt/nvidia/jetson-io/jetson-io.py
# Enable audio interface: I²S
sudo reboot

# Test
speaker-test -c2 -t sine -f 440 -l 1
```

The ROS2 side (`sound_play` or Piper TTS playback) doesn't care which output device is used.

### Microphone Input: ReSpeaker XVF3800

The **XVF3800** is the chip; the **ReSpeaker XVF3800 with XIAO ESP32S3** is the dev board (~$45-60). Replaces the older ReSpeaker Mic Array v2.0 mentioned in `voice_control.md`.

**Key features verified**:
- 4-mic array with onboard DSP
- AEC (acoustic echo cancellation) — crucial when robot speaks
- Beamforming (directional pickup)
- Noise suppression
- XIAO ESP32S3 onboard adds wireless capability you don't need

**Connection**: USB-C from board to Jetson. Audio enumerates as a standard USB Audio Class device.

```bash
# Identify the device
arecord -l
# Look for: card X: SEEEDXVF3800

# Test capture
arecord -D plughw:1,0 -f cd -d 10 test.wav

# In ROS2 / Whisper, set device name in audio_capture config
```

**Differences from older ReSpeaker Mic Array v2.0**:
- XVF3800 has better noise floor and AEC
- Same 4-mic geometry
- Better firmware update path (over USB)
- ESP32S3 means it could in theory be standalone (battery + WiFi audio streaming), but you don't need that

**Update to voice_control.md needed**: change references from "ReSpeaker Mic Array v2.0" to "ReSpeaker XVF3800 with XIAO ESP32S3". Software side identical (UVC audio class).

### Wiring summary

```
USB Speaker        →  Jetson USB 3.0 port
ReSpeaker XVF3800  →  Jetson USB 3.0 port
                      (USB Audio Class — no driver install)
```

Both consume one USB port each. See USB port budget section below.

---

## 6. Wireless Charging Station (12V 3A)

### Hardware Choice

12V 3A wireless charging is non-standard — typical wireless charging is Qi at 5-15W. To get 12V 3A (36W), you're looking at:

- **High-power Qi extension** (some industrial Qi solutions go to 30-50W)
- **Custom inductive coil pair** with rectifier
- **WiTricity-style resonant systems** (overkill, expensive)

**The most reliable approach for 12V 3A wireless on a hobbyist budget**:

- **Transmitter (charging station)**: 12V/3A DC supply → inductive coil transmitter board (e.g., Aliexpress "12V 60W wireless power" modules)
- **Receiver (on robot)**: matched coil + rectifier → buck/boost to your battery's charge voltage
- **Alignment**: coils must be within ~10mm and well-aligned (efficiency drops fast with misalignment)

### Architectural Implications

You need:

1. **Robot-side**: receiver coil + charge controller circuit, exposing "charging current" signal to Jetson (for "am I docked?" detection)
2. **Station-side**: transmitter coil at fixed pose in apartment, mounted at known height
3. **Battery management**: charge controller appropriate for your battery chemistry (LiFePO4, Li-ion, lead acid all differ)

### Charging Detection

The Jetson needs to know when charging is active. Two approaches:

- **Read charge current via INA219 sensor** (I²C, $5): measures voltage and current going into the battery; positive current = charging
- **Read coil receiver "power good" signal**: most wireless receiver modules expose this as a digital high/low

Either signal goes into a `power_monitor` ROS2 node (already in `structure.md`):

```python
# robot_drivers/power_monitor/power_monitor/battery_state_node.py
class BatteryStateNode(Node):
    def __init__(self):
        super().__init__('battery_state')
        self.create_timer(1.0, self._publish_battery_state)
        self.pub = self.create_publisher(BatteryState, 'battery/state', 10)
    
    def _publish_battery_state(self):
        msg = BatteryState()
        msg.voltage = self._read_voltage_v()    # via INA219
        msg.current = self._read_current_a()    # positive = charging
        msg.percentage = self._estimate_soc()   # state of charge estimate
        self.pub.publish(msg)
```

### Should the Charging Station Use Odometry OR an AprilTag?

**Use AprilTag.** Reasons:

- **Odometry alone has cumulative drift.** Over a day of operation, position estimate drifts by meters. You can't reliably re-dock to within 10mm using odometry-only.
- **The wireless charger needs sub-cm alignment** for reasonable efficiency. Odometry can't deliver this.
- **AprilTag detection gives absolute pose** from a single observation at sub-cm accuracy when the tag is in clear view.

**Implementation**:

- **Print AprilTag (36h11 family)** at 80-150mm size, mount on the charging station at known pose
- **Use `apriltag_ros`** ROS2 package on Humble
- **In the docking BT primitive**: 1) navigate via Nav2 to "near charging zone" using odometry+map, 2) once tag is visible in head camera, switch to tag-based servoing, 3) close the final 30cm via the tag pose, 4) detect "power good" signal, stop

```yaml
# config/apriltags.yaml
apriltag_ros:
  ros__parameters:
    family: '36h11'
    size: 0.10   # 10cm tag
    tags:
      - id: 0
        name: 'charging_station'
```

The `DockToCharger` BT leaf in `zone_control.md` should be updated to use tag pose, not just odometry.

```python
class DockToCharger(py_trees.behaviour.Behaviour):
    def update(self):
        # Read latest tag pose from /apriltag_detections
        tag_pose = self._latest_tag_pose_in_camera_frame()
        if tag_pose is None:
            # Lost the tag — abort or retry
            return py_trees.common.Status.FAILURE
        
        # Compute relative pose: robot wants tag at known offset
        target_offset = np.array([0.0, 0.0, 0.05])  # 5cm in front
        error = tag_pose.translation - target_offset
        
        # Servo: drive base to reduce error
        twist = Twist()
        twist.linear.x = 0.5 * error[2]  # forward/back
        twist.linear.y = 0.5 * error[0]  # left/right
        # ... clip velocities ...
        self.cmd_vel_pub.publish(twist)
        
        # Check for engagement
        if self._is_charging():
            twist = Twist()  # stop
            self.cmd_vel_pub.publish(twist)
            return py_trees.common.Status.SUCCESS
        
        if self._timeout_exceeded():
            return py_trees.common.Status.FAILURE
        return py_trees.common.Status.RUNNING
```

**Alternative if AprilTag detection is too unreliable**: short-range IR beacon + photodiode pair on the charging station and robot. More work, more reliable in low light.

---

## 7. Camera Count

Total cameras on the robot, after architectural decisions:

| Camera | Purpose | Connection |
|---|---|---|
| **D435i (head)** | RGB + depth for navigation costmap, head observation, scene understanding | USB 3.0 |
| **ELP USB (left wrist)** | Manipulation observation, left arm | USB 2.0 / 3.0 |
| **ELP USB (right wrist)** | Manipulation observation, right arm | USB 2.0 / 3.0 |
| **(Optional) Front-facing OpenCV camera** | If AprilTag detection benefits from a separate camera | USB 2.0 |

**Total: 3 cameras (4 if you add a dedicated tag camera).** Three is sufficient — the head D435i can detect AprilTags for charging, and wrist cameras don't need to.

**Don't add more cameras without specific reason.** Each one:
- Consumes USB bandwidth
- Adds processing load to the Jetson
- Increases inference latency (more pixels for the policy to process)
- Adds another calibration concern

Common temptation to add a "rear-facing camera" or "downward floor camera" — resist unless a specific failure mode demands it.

---

## 8. USB Port Budget for Jetson Orin Nano

The Jetson Orin Nano dev kit has **4 USB 3.0 ports total** (no USB 2.0 dedicated ports). Inventory of what needs to plug in:

| Device | Type | Bandwidth |
|---|---|---|
| Feetech bus 1 (left arm + base, via USB-serial adapter) | USB 2.0 serial | Low |
| Feetech bus 2 (right arm + head + lift, via USB-serial adapter) | USB 2.0 serial | Low |
| D435i head camera | USB 3.0 | High (color + depth streams) |
| ELP left wrist camera | USB 2.0 | Medium |
| ELP right wrist camera | USB 2.0 | Medium |
| LD06 lidar | USB 2.0 serial | Low |
| ICM20948 IMU | I²C — **NOT USB** | N/A |
| AnySkin left (QT Py) | USB 2.0 serial | Low |
| AnySkin right (QT Py) | USB 2.0 serial | Low |
| ReSpeaker XVF3800 | USB Audio | Medium |
| USB speaker | USB Audio | Low |

**Count: 10 USB devices, 4 ports.** You need a hub.

### Solution: Powered USB 3.0 Hub

- Use **one powered USB 3.0 hub with 7-10 ports**
- Powered externally — don't rely on the Jetson's USB power budget (it's marginal)
- Plug the hub into **one Jetson USB 3.0 port**
- Keep the **D435i on its own direct Jetson USB 3.0 port** — USB 3.0 cameras don't play well sharing controllers with other high-bandwidth devices
- Optionally keep one ELP camera on a separate direct port if you see frame drops

Recommended hub: anything from Anker, UGreen, Sabrent with external 12V/3A power supply, ~$30-50.

### USB Topology

```
Jetson USB Port 1 ──── D435i (direct, USB 3.0 lane to itself)
Jetson USB Port 2 ──── Powered USB 3.0 Hub
                       ├── Feetech bus 1
                       ├── Feetech bus 2
                       ├── ELP left wrist
                       ├── ELP right wrist
                       ├── LD06 lidar
                       ├── AnySkin left
                       ├── AnySkin right
                       ├── ReSpeaker XVF3800
                       └── USB speaker
Jetson USB Port 3 ──── (Reserved for debugging / data transfer / keyboard)
Jetson USB Port 4 ──── (Reserved)
```

### USB Bandwidth Math

D435i at 640x480, 30 FPS, color + depth ≈ 200-300 MB/s. USB 3.0 = 5 Gbps = 625 MB/s. The D435i alone uses about half of one USB 3.0 controller's bandwidth. **Don't share its port with another USB 3.0 device.**

The 9 other devices on the hub combined are nowhere near 5 Gbps. They'll fit comfortably.

### Symptoms of USB Bandwidth Saturation

- RealSense frame drops in `ros2 topic hz /camera/color/image_raw` (should be 30 Hz, drops below)
- ELP camera "device or resource busy" errors
- Feetech bus timeouts in motor reads
- Audio glitches

If any of these happen, redistribute: move the affected device to a direct port instead of the hub.

### USB Identification Discipline

10 USB serial-like devices means udev rules are essential. Every device needs a stable `/dev/...` name:

```
/dev/feetech_bus1
/dev/feetech_bus2
/dev/elp_left_wrist
/dev/elp_right_wrist
/dev/ld06_lidar
/dev/anyskin_left
/dev/anyskin_right
/dev/respeaker
/dev/speaker
```

Otherwise enumeration order changes between reboots and everything breaks.

---

## 9. Robot Lighting?

**Optional. Recommended: yes, for two reasons.**

### Practical reasons

1. **Manipulation areas in dim apartments** (under tables, in corners): visual policies trained on well-lit scenes fail when lighting changes. A robot-mounted LED bar ensures consistent illumination of the workspace.
2. **Status indication**: the robot is large and unfamiliar to anyone sharing the space. Lights signal what it's doing (idle, navigating, manipulating, charging, error).

### Hardware

- **Workspace illumination**: simple WS2812B (NeoPixel) strip, 30-60 LEDs, mounted at head height angled down. ~$15. Powered from main battery via a separate buck converter.
- **Status indicator**: a single RGB LED ring or 8-pixel strip, visible from all sides. Mounted at top of robot.

### Control

A small microcontroller (Arduino Nano, Adafruit QT Py — you already have these for AnySkin) drives the LEDs via WS2812B protocol. The Jetson sends commands over USB serial.

```
ROS2 node: /robot_lights/set_state
  States: 'idle' (slow breathing white), 'navigating' (steady blue),
          'manipulating' (steady green), 'voice_listening' (cyan),
          'charging' (yellow pulse), 'error' (red blink)
```

### What NOT to do

- **Don't use the workspace illumination as part of policy input training.** The policy will become dependent on lighting being on. Train with lights on AND off (variation), or treat lights as part of the unchanging robot self-image.
- **Don't put lights anywhere they'll appear in wrist camera frames.** Sudden illumination changes during manipulation confuse the policy.
- **Don't make the status LEDs blink at rates that interfere with cameras.** 30 FPS camera + 30 Hz blink = aliasing artifacts. Run status LEDs at 1-5 Hz or steady.

### Wiring

```
Main battery (12V) ─── Buck converter (12V → 5V, 3A capable) ─── LED strips
                                                                       │
QT Py (USB to Jetson) ──── data line ──── WS2812B strips
```

LEDs powered by main battery, controlled via a separate microcontroller talking to Jetson over USB. Doesn't load the Jetson's 5V rail.

---

## 10. Local WebUI for Interaction

**Strong yes — build this.** A local webUI gives you a fallback for when voice fails, plus debugging visibility you'll want anyway.

### Architecture

```
Browser (laptop/phone on local WiFi)
        │ HTTPS
        ▼
Jetson: web_interface ROS2 node (Flask/FastAPI + WebSocket)
        │
        ├─ ROS2 actions (ExecuteSkill, ExecuteTask)
        ├─ ROS2 topics (battery state, camera feeds, joint states)
        └─ ROS2 services (zone server, calibration)
```

### What the WebUI Should Expose

**Always useful:**
- Status panel: battery, current task, location, errors
- Camera feeds (head + both wrist cams) — debugging visual policies live
- Skill invocation buttons: same actions the voice intent parser sends
- Zone selector: send robot to a specific zone
- Map view with current robot pose

**Useful for debugging:**
- Joint state graph (live updating)
- BT execution view (which leaf is currently active)
- Log tail
- Manual `/cmd_vel` teleop

**Useful for setup:**
- Calibration status (which calibrations are current)
- Zone definition editor (drag/drop poses on the map)
- Trigger calibration procedures

### Implementation

The cleanest path: **Flask + SocketIO** for backend, vanilla JS or simple React for frontend. ROS2 integration via the `rclpy` Python library directly in the Flask app.

```python
# robot_ws/src/web_interface/web_interface/server.py
from flask import Flask
from flask_socketio import SocketIO
import rclpy

app = Flask(__name__)
socketio = SocketIO(app)

# ROS2 init + node
rclpy.init()
node = rclpy.create_node('web_interface')
skill_client = ActionClient(node, ExecuteSkill, 'execute_skill')

@app.route('/api/skill', methods=['POST'])
def invoke_skill():
    data = request.json
    goal = ExecuteSkill.Goal(
        skill_name=data['skill'],
        target_object=data.get('target_object'),
        target_location=data.get('location'),
    )
    skill_client.send_goal_async(goal)
    return {'status': 'sent'}

# WebSocket for live state
@socketio.on('connect')
def on_connect():
    # Spin a thread that publishes robot state to socket
    ...

if __name__ == '__main__':
    socketio.run(app, host='0.0.0.0', port=8080)
```

### Should It Replace Voice or Complement It?

**Complement, not replace.** Different modalities for different scenarios:

- **Voice**: from across the room, hands busy, single-shot commands
- **WebUI**: complex multi-step tasks, debugging, parameter adjustment, when voice fails (noisy environment, multiple speakers)

Both produce the same underlying intent → both invoke the same skill executor. Same architecture as `voice_control.md`, just a different frontend.

### Code Footprint

| Component | Lines |
|---|---|
| Flask backend with ROS2 bridge | ~400 |
| Frontend (HTML/JS or React) | ~600 |
| WebSocket state streaming | ~150 |
| Camera feed proxy (MJPEG over HTTP) | ~100 |

**Total: ~1250 lines.** 2-3 weeks part-time work. Add as a Phase 7 task (after the core system works).

### Access from Outside the Apartment?

**Default: no.** Local WiFi only. Don't expose to the internet without:

- Authentication (at minimum HTTP basic auth, ideally OAuth)
- HTTPS via Let's Encrypt or self-signed
- A VPN if you need remote access (Tailscale, WireGuard)

A robot exposed to the internet is a robot vulnerable to remote takeover. Keep it local-only unless you have specific reason and proper security in place.

---

## Summary of Changes Required to Other Docs

After these decisions:

### voice_control.md
- Change references from "ReSpeaker Mic Array v2.0" to "ReSpeaker XVF3800 with XIAO ESP32S3"
- Add USB speaker as standard output instead of Speaker HAT

### structure.md
- Add `web_interface/` package under `robot_ws/src/`
- Add `robot_lights/` package (optional)
- Confirm `power_monitor/` is in place for wireless charge detection

### zone_control.md
- Update `DockToCharger` BT primitive to use AprilTag servoing instead of odometry-only
- Add AprilTag config to `apartment_zones.yaml`

### tactile_sensing.md
- Confirm AnySkin uses `AnySkinProcess` class from `anyskin` pip package (the doc's `AnySkinProcess` class skeleton needs to call into the upstream library, not reimplement it)
- Add the three-layer tactile-stop architecture (Feetech hardware + LeRobot send_action + policy)

### sensor_calibration.md
- Add AprilTag camera-to-tag calibration if doing precision wireless docking (skip if approximate alignment is acceptable)

### navigation.md
- Add AprilTag detection node to the daily-navigation ROS2 graph
- Note that the charging zone uses tag-based final approach

### build_sequence.md
- Add Phase 7 task: web interface
- Add Phase 6/7 task: wireless charging station setup with AprilTag
- Add to Phase 1: install powered USB hub before any USB devices are connected

These are smaller patches than the original architecture changes — applying them is straightforward.
