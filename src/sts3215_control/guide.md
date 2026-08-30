# sts3215_control — Setup & Usage Guide

A ROS 2 driver for **Feetech STS3215** serial bus servo motors.
Works with any robot that uses STS3215 (or any SMS/STS protocol) motors:
single joints, multi-joint arms, differential drive bases, or mixed setups.

---

## Requirements

- ROS 2 Humble (Ubuntu 22.04)
- `SCServo_Linux` repository alongside this package in `ros2_ws/src/`
- A USB-to-serial adapter (CH340, CP2102, FTDI, or STM32 CDC-ACM)
- Feetech STS3215 motors powered and connected to the adapter

---

## 1. Build

```bash
cd ~/ros2_ws
colcon build --packages-select sts3215_control --symlink-install
source install/setup.bash
```

> **Important:** always `source install/setup.bash` in every new terminal,
> and re-source after any build that adds new `.srv` or `.msg` files.

---

## 2. Install the udev rule (once per machine)

This gives the servo bus a **stable device name** (`/dev/sts_servos`)
regardless of how many other USB devices are plugged in.

```bash
sudo cp ~/ros2_ws/src/sts3215_control/rules/99-sts3215.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger
ls -la /dev/sts_servos    # should appear → ttyACM0 or ttyUSB0
```

If your adapter is not listed in the rule file, find its IDs and add a line:

```bash
lsusb                                               # find Vendor:Product
udevadm info -a -n /dev/ttyACM0 | grep idVendor    # confirm
```

---

## 3. Find your motor IDs

Before writing any config, scan the bus to discover what motors are
present and at what baud rate:

```bash
ros2 run sts3215_control scan_motors /dev/sts_servos
# or specify baud explicitly:
ros2 run sts3215_control scan_motors /dev/sts_servos 1000000
```

Output example:
```
=== Scanning /dev/sts_servos @ 1000000 baud ===
  FOUND  ID=1  pos=2048  voltage=12.0V
  FOUND  ID=2  pos=1800  voltage=12.0V
  >>> 2 servo(s) found <<<
  Update motors.yaml:  motor_ids: [1, 2]
  Update launch file:  baud_rate: 1000000
```

---

## 4. Configure for your robot

Copy the template config and fill in the values from the scan:

```bash
cp ~/ros2_ws/src/sts3215_control/config/motors.yaml \
   ~/ros2_ws/src/sts3215_control/config/my_robot.yaml
```

Edit `my_robot.yaml`:

```yaml
sts3215_node:
  ros__parameters:
    port: /dev/sts_servos          # stable udev symlink
    baud_rate: 1000000

    # ── Motor mapping ────────────────────────────────────────────────
    motor_ids:   [1, 2]            # bus IDs found by scan_motors
    joint_names: ["joint_1", "joint_2"]   # matching ROS joint names

    # ── Robot type ───────────────────────────────────────────────────
    # "generic"    – position + velocity topics only (default)
    # "diff_drive" – subscribes to /cmd_vel, runs kinematics
    # "arm"        – subscribes to ~/joint_trajectory (MoveIt output)
    robot_type: "generic"

    # Required for diff_drive only:
    # wheel_radius:     0.05   # metres
    # wheel_separation: 0.20   # metres

    # ── Motion limits ────────────────────────────────────────────────
    feedback_hz:   50.0
    default_speed: 1500    # raw 0–3400 (1500 ≈ 22 rpm – safe start)
    default_acc:   50      # raw 0–254  (50 = 5000 steps/s²)

    # Per-joint overrides (optional, must match motor_ids length):
    # joint_speeds:     [1000, 1500]
    # joint_accs:       [30,   50  ]

    # ── Calibration ──────────────────────────────────────────────────
    # Zero offset in radians per joint.
    # Set at runtime with the /set_zero_offset service (see section 7).
    # joint_offsets:    [0.0, 0.0]

    # Direction: 1 = normal, -1 = flip (for mechanically reversed joints)
    # joint_directions: [1, -1]
```

---

## 5. Launch

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch sts3215_control sts3215.launch.py \
  params_file:=$HOME/ros2_ws/src/sts3215_control/config/my_robot.yaml
```

Expected output:
```
[sts3215_node] Opened /dev/sts_servos @ 1000000 baud, 2 motor(s) [type=generic]
[sts3215_node] Motor ID 1 OK
[sts3215_node] Motor ID 2 OK
[sts3215_node] sts3215_node ready — feedback 50 Hz, diag 1 Hz
```

---

## 6. Control topics

| Topic | Type | Direction | Purpose |
|-------|------|-----------|---------|
| `~/joint_states` | `sensor_msgs/JointState` | out | position (rad), velocity (rad/s), effort |
| `~/position_cmd` | `std_msgs/Float32MultiArray` | in | target positions in radians |
| `~/velocity_cmd` | `std_msgs/Float32MultiArray` | in | normalised velocity ±1.0 per joint |
| `~/torque_enable` | `std_msgs/Bool` | in | enable / disable torque |
| `/cmd_vel` | `geometry_msgs/Twist` | in | diff_drive mode only |
| `~/joint_trajectory` | `trajectory_msgs/JointTrajectory` | in | arm mode only |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | out | voltage, temp, load per motor |

**Move a joint to π rad (180°):**
```bash
ros2 topic pub --once /sts3215_node/position_cmd \
  std_msgs/msg/Float32MultiArray "{data: [3.14159]}"
```

**Watch live feedback:**
```bash
ros2 topic echo /sts3215_node/joint_states
```

**Watch diagnostics (voltage, temperature, load):**
```bash
ros2 topic echo /diagnostics
```

---

## 7. Services

**Scan the bus at runtime** (no restart needed):
```bash
ros2 service call /sts3215_node/scan_bus sts3215_control/srv/ScanBus
```

**Set current position as zero** (physically move joint to home first):
```bash
# Single joint
ros2 service call /sts3215_node/set_zero_offset \
  sts3215_control/srv/SetZeroOffset "{joint_name: 'joint_1'}"

# All joints at once
ros2 service call /sts3215_node/set_zero_offset \
  sts3215_control/srv/SetZeroOffset "{joint_name: ''}"
```

After calling set_zero_offset, copy the printed offset value into
`joint_offsets` in your YAML to persist across restarts.

**Torque enable / disable:**
```bash
ros2 service call /sts3215_node/torque_enable_srv \
  std_srvs/srv/SetBool "{data: false}"
```

---

## 8. Keyboard teleop

```bash
source ~/ros2_ws/install/setup.bash

# Joint mode: nudge individual joints with arrow keys
ros2 run sts3215_control teleop_keyboard.py

# Twist mode: publish cmd_vel (needs a kinematics node to reach motors)
ros2 run sts3215_control teleop_keyboard.py --mode twist

# Wheel mode: publishes rad/s on velocity_cmd (launch sts3215 with operating_mode: wheel)
ros2 run sts3215_control teleop_keyboard.py --mode wheel
```

Joint mode keys: `TAB` cycle joint · `←/→` move · `↑/↓` change step · `c` centre · `t` torque · `q` quit

Wheel mode: put `operating_mode: "wheel"` in your motors YAML so the driver boots in **SMS_STS_MODE_WHEEL_CLOSED**; then `--mode wheel` drives `~/velocity_cmd` (rad/s per joint). Space stops; **servo** and **wheel** boots are not interchangeable without restarting the node.

---

## 9. Using with a robot description package

Any robot package can reuse this driver without modifying it:

```python
# inside my_robot_bringup/launch/robot.launch.py
from ament_index_python.packages import get_package_share_directory
import os

motors_config = os.path.join(
    get_package_share_directory("my_robot_description"),
    "config", "motors.yaml"
)

IncludeLaunchDescription(
    PythonLaunchDescriptionSource([
        get_package_share_directory("sts3215_control"),
        "/launch/sts3215.launch.py"
    ]),
    launch_arguments={"params_file": motors_config}.items(),
)
```

The robot description package owns its `motors.yaml`.
`sts3215_control` never needs to be modified.

---

## 10. Config templates

### Single joint / generic
```yaml
motor_ids:   [1]
joint_names: ["joint_1"]
robot_type:  "generic"
```

### 6-DOF arm
```yaml
motor_ids:        [1,    2,     3,     4,      5,      6    ]
joint_names:      ["shoulder_pan", "shoulder_lift", "elbow",
                   "wrist_pitch",  "wrist_roll",    "gripper"]
robot_type:       "arm"
joint_speeds:     [1000, 800,   1000,  1500,   1500,   2000 ]
joint_accs:       [30,   30,    40,    50,     50,     80   ]
joint_directions: [1,    -1,    1,     1,      -1,     1    ]
```

### Differential drive base
```yaml
motor_ids:        [1,            2           ]
joint_names:      ["left_wheel", "right_wheel"]
robot_type:       "diff_drive"
wheel_radius:     0.05
wheel_separation: 0.20
joint_directions: [1, -1]    # right wheel is physically reversed
```

### Kiwi / Leki-style — three omni wheels (holonomic)

Uses `geometry_msgs/Twist` on **`cmd_vel`**: **`linear.x`** = forward (m/s), **`linear.y`** = lateral left (m/s), **`angular.z`** = yaw CCW (rad/s).  
Motors must be in **velocity (wheel) mode** — the node sets that automatically.

Inverse kinematics (per wheel *i*, bearing α_i from +x to the wheel):

`v_i = -vx·sin(α_i) + vy·cos(α_i) + ω·L`  
then `ω_wheel_i = v_i / R_wheel` → STS raw speed via `SyncWriteSpe`.

```yaml
motor_ids:   [1, 2, 3]
joint_names: ["wheel_0", "wheel_1", "wheel_2"]   # same order as angles below
robot_type:  "kiwi"

wheel_radius:             0.032   # metres — omni roller radius at ground
kiwi_center_to_wheel_m:   0.087   # L — centre of robot to each wheel contact

# Bearings from +x (forward) to each wheel, CCW [deg].  Symmetric Kiwi: 0, 120, 240.
kiwi_wheel_angles_deg: [0.0, 120.0, 240.0]

# Flip any wheel that spins backward when it should be forward:
joint_directions: [1, 1, -1]

default_acc: 40   # wheel accel profile on the bus
```

Measure **L** and **R** on your chassis; tune **angles** if your CAD differs from a perfect 120° triangle. If the robot drifts sideways when commanding only `linear.x`, adjust angles or `joint_directions` one wheel at a time.

**Teleop:** standard `teleop_twist_keyboard` only sets `linear.x` and `angular.z`. For strafing you need **`linear.y`** also — use a holonomic teleop node, `ros2 run joy teleop_node` with a suitable config, or publish `Twist` yourself.

---

## Diagnostics thresholds

| Metric | WARN | ERROR |
|--------|------|-------|
| Voltage | < 10.0 V | < 8.5 V |
| Temperature | > 65 °C | > 75 °C |
| Load | > 80 % | > 95 % |
