# Sensor and Equipment Calibration

This document covers calibration procedures for every sensor and actuator on the robot. The motor calibration section follows the **actual LeRobot calibration flow** — `lerobot-calibrate` command, `MotorCalibration` dataclass, JSON files in `~/.cache/huggingface/lerobot/calibration/`. This is what the LeRobot fork produces and what dataset normalization and policy training expect.

> **The critical insight**: motor calibration in LeRobot is not just "where is zero?" It's the normalization basis for everything the policy sees. The recorded dataset's `observation.state` and `action` values are normalized using `range_min` and `range_max` from calibration. If calibration changes between recording and deployment, the policy sees different values for the same physical position — silent failure.

> **Required reading**: `architecture.md` (18D joint order), `lift_fix.md` (deadband calibration specifics).

---

## What Needs Calibrating, and Why

| Item | What gets calibrated | LeRobot supports natively? | Storage |
|---|---|---|---|
| Feetech motors (arms, head, base wheels) | Homing offset + range min/max per motor | **Yes — `lerobot-calibrate`** | JSON in HF cache |
| Lift axis (Z gantry) | Zero-position homing via stall detection | **Yes — included in xlerobot calibrate** | Inline in motor JSON |
| Teleop leader arms | Same as follower motors | **Yes — `lerobot-calibrate`** | JSON in HF cache |
| ICM20948 IMU | Gyro bias, accel bias, magnetometer hard/soft iron | No (driver-side) | YAML in robot_bringup |
| Wheel encoders (linear/rotation) | Ticks-per-meter, ticks-per-radian | No (driver-side) | YAML in robot_bringup |
| LD06 lidar | Mount orientation only (no intrinsics) | No (URDF) | URDF xacro |
| D435i head camera | Verify factory intrinsics, depth-color alignment | No (cameras are raw streams to policy) | YAML in robot_bringup |
| ELP wrist cameras | Optional intrinsic calibration | No (cameras are raw streams to policy) | Optional YAML |
| Tactile sensors | Per-taxel baseline offsets | No (sensor-specific) | See `tactile_sensing.md` |

**Important architectural note**: LeRobot deliberately does not calibrate cameras intrinsically. Policies learn directly from raw pixel data; intrinsic calibration is unnecessary for learned policies. Camera intrinsic calibration is only needed if you want classical geometric reasoning (visual servoing, projecting 3D points onto 2D images for planners). For pure learned-policy use, skip it.

---

## Part 1: Motor Calibration via LeRobot

This is the section that matters most. Get this wrong and every downstream piece (data collection, training, deployment) is broken.

### The Calibration Pipeline

LeRobot's calibration follows a strict three-step pattern, used by every robot and teleop class in the fork:

1. **`setup_motors`** (one-time, when motors are new or factory-reset): assigns motor IDs sequentially on the bus
2. **`calibrate`** (per robot, per id, repeatable): captures homing offsets and range min/max, writes to motors and to a JSON file
3. **`connect`** (every session): auto-loads the JSON, writes calibration values back to the motors

The calibration file is named by the robot's `id` and lives at:

```
~/.cache/huggingface/lerobot/calibration/robots/<robot_type>/<id>.json
~/.cache/huggingface/lerobot/calibration/teleoperators/<teleop_type>/<id>.json
```

Override via the `HF_LEROBOT_CALIBRATION` environment variable if you want a different location (e.g., to put calibration under version control with the rest of your config).

### MotorCalibration Dataclass

The on-disk JSON is a dict mapping motor name to a `MotorCalibration` record:

```python
@dataclass
class MotorCalibration:
    id: int                # motor's bus ID (1-N)
    drive_mode: int        # 0 = normal, 1 = inverted direction
    homing_offset: int     # encoder ticks subtracted from raw reading
    range_min: int         # min encoder tick observed during sweep
    range_max: int         # max encoder tick observed during sweep
```

An example `my_xlerobot.json` (truncated):

```json
{
    "left_arm_shoulder_pan": {
        "id": 1, "drive_mode": 0, "homing_offset": 1843,
        "range_min": 312, "range_max": 3784
    },
    "left_arm_shoulder_lift": {
        "id": 2, "drive_mode": 0, "homing_offset": 2102,
        "range_min": 580, "range_max": 3512
    },
    "left_arm_gripper": {
        "id": 6, "drive_mode": 0, "homing_offset": 2048,
        "range_min": 1024, "range_max": 3072
    },
    "right_arm_shoulder_pan": {
        "id": 1, "drive_mode": 0, "homing_offset": 1956,
        "range_min": 280, "range_max": 3812
    },
    "head_pan": {
        "id": 7, "drive_mode": 0, "homing_offset": 2048,
        "range_min": 1024, "range_max": 3072
    },
    "head_tilt": {
        "id": 8, "drive_mode": 0, "homing_offset": 2048,
        "range_min": 1200, "range_max": 2896
    },
    "base_left_wheel": {
        "id": 7, "drive_mode": 0, "homing_offset": 0,
        "range_min": 0, "range_max": 4095
    }
}
```

Note: base wheels use `range_min: 0, range_max: 4095` (full encoder revolution) since they're commanded in velocity mode rather than position mode.

### How Calibration Drives Normalization

This is the part most people miss. The motor calibration is the **basis for value normalization** in observations and actions.

Each motor has a `norm_mode` (set in the robot config, not calibration):

- `RANGE_M100_100`: normalize to [-100, 100], using `range_min/range_max` as the endpoints
- `RANGE_0_100`: normalize to [0, 100] (typical for grippers)
- `DEGREES`: normalize to degrees, using `(range_min + range_max) / 2` as zero

The conversion in `motors_bus.py`:

```python
# Raw → normalized for RANGE_M100_100
norm = (((bounded_val - min_) / (max_ - min_)) * 200) - 100

# Raw → normalized for RANGE_0_100  
norm = ((bounded_val - min_) / (max_ - min_)) * 100

# Raw → degrees
mid = (min_ + max_) / 2
norm = (val - mid) * 360 / max_res
```

**Implications for your build**:

- **The dataset's `observation.state` and `action` values are normalized.** A recorded episode contains values in [-100, 100], not raw encoder ticks.
- **Different calibration = different normalization.** If you recalibrate after recording 200 episodes, those episodes' state values no longer correspond to the same physical positions.
- **The `homing_offset` shifts what "zero" means**, but the policy sees the normalized output, not the offset directly. Still: recalibrating with a different homing pose changes the normalized range distribution.
- **`range_min/range_max` define the value scale.** A wider recorded range = compressed values for any given joint motion.

The practical rule: **calibrate once, before data collection, and don't change it.** If you must change calibration (motor replacement, hardware modification), record fresh data after — don't try to mix old data with new calibration.

### The Calibration Sequence (xlerobot)

The `calibrate` method in `XLerobot.calibrate()` runs in this order:

1. **Left arm**: disable torque → user moves arm to mid-range → press ENTER → `set_half_turn_homings` captures homing offsets → user sweeps each joint through full range → press ENTER → `record_ranges_of_motion` captures min/max
2. **Right arm**: same procedure on bus 2
3. **Head pan/tilt**: same procedure on bus 2
4. **Base wheels**: skip mid-range/sweep (they rotate continuously). Set `range_min=0, range_max=4095, homing_offset=0`
5. **Lift axis** (optional): home by driving down until stall, set current position as 0mm
6. Write calibration to motors via `bus.write_calibration()`
7. Save JSON to `self.calibration_fpath`

The bus methods that do the actual capture:

- `set_half_turn_homings(motors)`: computes homing offset such that current position becomes encoder middle (2047 on a 12-bit encoder). Writes `Homing_Offset` register.
- `record_ranges_of_motion(motors)`: streams positions live; tracks min/max as you sweep each joint. Press ENTER to finish.

### Running Calibration

```bash
# Make sure both USB ports are accessible
sudo chmod 666 /dev/ttyACM0 /dev/ttyACM1

# Activate the LeRobot conda environment
conda activate lerobot

# Run calibration
lerobot-calibrate \
    --robot.type=xlerobot \
    --robot.port1=/dev/ttyACM1 \
    --robot.port2=/dev/ttyACM0 \
    --robot.id=apartment_v1
```

The `id` is the calibration key. Reuse the same `id` everywhere downstream:

```bash
# Recording uses the calibration matching this id
lerobot-record --robot.type=xlerobot --robot.id=apartment_v1 ...

# Teleoperation uses it too
lerobot-teleoperate --robot.type=xlerobot --robot.id=apartment_v1 ...
```

Different IDs let you maintain calibration profiles for different scenarios (e.g., `apartment_v1` for one teleop setup, `apartment_lab` for a debug rig). Treat the id as part of the calibration's identity.

### Calibration Procedure: What to Do Physically

When you run `lerobot-calibrate`, the robot prompts you through the procedure. Here's what each prompt means and what to do:

**Prompt: "Move left arm motors to the middle of their range of motion and press ENTER..."**

Physical action: position each joint of the left arm visually centered between its mechanical limits. Don't worry about exact precision — visual centering is fine, since this just sets the homing offset reference.

- Shoulder pan: forearm roughly forward (not pointing left or right)
- Shoulder lift: upper arm roughly horizontal
- Elbow flex: forearm roughly 90° to upper arm
- Wrist flex: in neutral wrist position
- Wrist roll: in any consistent reference rotation (mark it for repeatability)
- Gripper: half-open

Press ENTER. The script calls `set_half_turn_homings` which writes the homing offset so that the current position becomes encoder middle (~2047).

**Prompt: "Move all left arm joints sequentially through their entire ranges of motion. Recording positions. Press ENTER to stop..."**

Physical action: with torque disabled, move each joint **slowly** through its full range. Important details:

- Don't fight against mechanical hard limits — move until the joint resists, then back off slightly
- Move one joint at a time for clarity (the live table shows current positions)
- Be especially careful with the wrist roll — if it's a continuous-rotation joint, you'll roll past the encoder discontinuity. Either rotate it through ~330° max, OR if your version has a continuous-rotation wrist (full-turn motor), the script handles this differently (see `so_leader.py` for example: `range_min=0, range_max=4095`)
- Each joint must show different min and max values, or calibration fails with `ValueError: Some motors have the same min and max values`

The live table updates with `MIN`, `POS`, `MAX` for each motor. When you've swept every joint, press ENTER.

**Same procedure repeats for**: right arm, head pan/tilt. The base wheels skip this (they're full-rotation velocity-controlled).

**Lift axis homing**:

```
Prompt: "Press ENTER to start lift axis homing, or 's' to skip:"
```

If you press ENTER, the lift drives down (with `home_at_top=True`, this means downward) until it stalls. Stall detection uses either:

- Current draw exceeding `home_stall_current_ma` threshold (if `use_current=True`)
- Position not changing for several iterations

Then backs off `home_backoff_mm` to unjam from the limit. Sets current position as 0mm.

If you skip, you'll need to home manually later before any lift positioning works correctly.

### After Calibration

The JSON file is written to `~/.cache/huggingface/lerobot/calibration/robots/xlerobot/apartment_v1.json`.

**Highly recommended**: copy this file to your version-controlled config directory:

```bash
# Put it under version control alongside other configs
cp ~/.cache/huggingface/lerobot/calibration/robots/xlerobot/apartment_v1.json \
   ~/robot_ws/src/robot_bringup/config/calibration/motors/
   
cd ~/robot_ws
git add src/robot_bringup/config/calibration/motors/apartment_v1.json
git commit -m "Motor calibration apartment_v1: $(date +%Y-%m-%d)"
```

Then, before each session, either:

**Option A**: rely on the default cache location (works for personal use)

**Option B**: set `HF_LEROBOT_CALIBRATION` to your versioned location:

```bash
export HF_LEROBOT_CALIBRATION=~/robot_ws/src/robot_bringup/config/calibration/
```

Option B is better for multi-machine consistency (Jetson and 3090 Ti pointing at the same calibration source) and makes the calibration auditable.

### Reconnecting Reuses the Calibration

When `connect()` is called next session, the XLerobot class:

1. Reads the JSON from `calibration_fpath`
2. Loads into `self.calibration`
3. Calls `bus1.write_calibration()` and `bus2.write_calibration()` to push the values to the physical motors (homing offsets get written to motor EEPROM)
4. Skips manual calibration

For non-interactive runs (under systemd, etc.), set `LEROBOT_NONINTERACTIVE=1` so the prompt doesn't hang:

```bash
LEROBOT_NONINTERACTIVE=1 lerobot-teleoperate --robot.type=xlerobot --robot.id=apartment_v1 ...
```

### When to Recalibrate

- After any motor replacement
- After any mechanical disassembly/reassembly of an arm joint
- If joint zero positions visibly drift (motor backlash, slip)
- If `range_min/range_max` no longer matches the physical sweep (e.g., a mechanical stop changed)

**Do NOT recalibrate** to "fix" issues that look like calibration problems but aren't:
- Joints feel sluggish: check motor torque settings, P/I/D coefficients (`configure_motors`)
- Joints overshoot: check P_Coefficient (xlerobot uses 16 by default, see `configure()` method)
- Joint moves wrong direction: that's `drive_mode` — set it in the calibration JSON or via URDF axis sign

Recalibration produces a **different normalization basis**, which invalidates any previously recorded data. Treat it as a destructive operation.

### Motor ID Setup (One-Time Only)

Before first calibration, motors need their IDs assigned. New Feetech motors all ship with ID 1. If you connect them all to the bus at once with the same ID, the bus can't distinguish them.

```bash
lerobot-setup-motors --robot.type=xlerobot \
    --robot.port1=/dev/ttyACM1 \
    --robot.port2=/dev/ttyACM0
```

The script walks you through one motor at a time:

```
"Connect the controller board to the 'left_arm_gripper' motor only and press enter."
```

Physical procedure: with the bus disconnected, connect just the indicated motor to the controller. Press ENTER. The script writes the correct ID to that motor's EEPROM. Repeat for every motor.

**Note**: the order is reverse — gripper first, then wrist_roll, etc., working back toward shoulder_pan. This is intentional because the motors in the daisy-chained bus might not be physically accessible all at once during assembly.

Do this once per arm, before calibration. After this, IDs persist in motor EEPROM until you explicitly reassign them.

### Per-Robot vs Per-Teleop Calibration

If you're using a leader/follower teleop setup (e.g., bi_so_leader → bi_so_follower), **calibrate both independently**:

```bash
lerobot-calibrate --robot.type=xlerobot --robot.port1=... --robot.port2=... --robot.id=apartment_v1
lerobot-calibrate --teleop.type=bi_so_leader --teleop.port=... --teleop.id=apartment_leader_v1
```

The teleop calibration goes to `~/.cache/huggingface/lerobot/calibration/teleoperators/bi_so_leader/apartment_leader_v1.json`.

Why both: the leader and follower don't share encoder values one-to-one. Each has its own mid-range, its own physical limits, its own offset. The teleop system maps normalized values from leader to follower, and that mapping is only correct if both are calibrated.

### Common Calibration Failures

| Symptom | Cause | Fix |
|---|---|---|
| `ValueError: Some motors have the same min and max values` | Didn't move a joint during the sweep | Restart calibration; move every joint deliberately |
| Joints move wrong direction after calibration | Wrong `drive_mode` in calibration | Edit JSON: change `drive_mode` from 0 to 1 (or vice versa), reconnect |
| Joint can't reach commanded positions | `range_min/range_max` doesn't span actual joint range | Recalibrate; sweep more thoroughly |
| `EOFError` during calibration prompt | Running calibration non-interactively | Don't try; calibration is interactive only |
| All motors report same position | Multiple motors with same ID | Run `lerobot-setup-motors` first |
| Motor not responding | Wrong port assignment in config | Run `lerobot-find-port` to identify ports |

### Calibration GUI Alternative

LeRobot provides a pygame-based calibration GUI for adjusting range sliders visually after the basic calibration. Located in `src/lerobot/motors/calibration_gui.py`. Useful for fine-tuning `range_min/range_max` without re-doing the full sweep.

Trigger via the script:

```python
from lerobot.motors.calibration_gui import run_calibration_gui

# After basic calibration, fine-tune visually
run_calibration_gui(bus, calibration)
```

Skip this initially; only use it if your sweep-based calibration has obviously bad ranges.

---

## Part 2: Lift Axis Calibration

See `lift_fix.md` for the three-zone controller specifics. Two distinct concerns:

**Lift homing** (covered above in motor calibration): driving the lift down until stall to establish 0mm position. Done as part of `lerobot-calibrate` for xlerobot.

**Lift deadband calibration** (separate one-time procedure): determining `v_min_effective_up` and `v_min_effective_down` for the three-zone controller. This is hardware-specific and depends on payload, lubrication, and gravity direction.

```bash
# Run with lift at midrange, full arm payload attached
cd ~/robot_ws/src/robot_drivers/lift_driver/scripts
python3 deadband_calibration.py
```

Output: `config/calibration/lift/lift_deadband.yaml`:

```yaml
lift_axis:
  v_min_effective_up: 250
  v_min_effective_down: 200
  tolerance_mm: 2.0
  near_target_threshold_mm: 15.0
  kp_vel: 300
  v_limit: 800
  dir_sign: -1
  home_at_top: true
```

**Verification**: command 5 different heights (50, 100, 250, 400, 550mm), each should be reached within 5mm.

**When to repeat**: after lubrication change, lift rebuild, payload change >500g, or if lift fails to reach targets reliably.

---

## Part 3: IMU Calibration (ICM20948)

The IMU is outside LeRobot's calibration scope — it's a ROS2-side concern. The driver and your ROS2 launch handle it.

### Gyro Bias (Every Session Startup)

Gyros drift with temperature. The bias must be subtracted from every reading. Most ICM20948 drivers support auto-cal:

```yaml
# robot_bringup/config/icm20948_params.yaml
icm20948:
  ros__parameters:
    auto_calibrate_gyro: true
    gyro_calibration_duration_s: 30
    gyro_calibration_samples: 3000
```

The robot must be **completely stationary** during the 30-second calibration window at startup. Mount the robot solidly; don't bump it.

Manual calibration if your driver doesn't support auto-cal:

```python
# scripts/calibrate_gyro_bias.py
import numpy as np, yaml, time

# Read 30s of stationary gyro data
samples = []
for _ in range(3000):
    gx, gy, gz = imu.read_gyro_rad_s()
    samples.append([gx, gy, gz])
    time.sleep(0.01)

samples = np.array(samples)
bias = samples.mean(axis=0)
noise_std = samples.std(axis=0)

with open('config/calibration/imu/icm20948_biases.yaml', 'w') as f:
    yaml.dump({
        'gyro_bias_rad_s': bias.tolist(),
        'gyro_noise_rad_s': noise_std.tolist(),
        'calibration_timestamp': time.strftime('%Y-%m-%d %H:%M:%S'),
    }, f)
```

**Pass criterion**: gyro noise <0.002 rad/s on each axis (typical ICM20948 spec). Much higher = bad mounting (vibration coupling) or bad chip.

### Accelerometer Bias (Initial Setup, Rarely Re-Done)

Six-position calibration with the IMU oriented so gravity aligns with each axis (±X, ±Y, ±Z). Procedure: for each of 6 orientations, hold for 10 seconds, average readings. Least-squares fit gives a 3×3 scale matrix and 3×1 bias.

```python
# scripts/calibrate_accel.py — abbreviated
positions = [
    ('+Z up', [0, 0, 9.81]),
    ('-Z up', [0, 0, -9.81]),
    ('+X up', [9.81, 0, 0]),
    ('-X up', [-9.81, 0, 0]),
    ('+Y up', [0, 9.81, 0]),
    ('-Y up', [0, -9.81, 0]),
]

measured, expected = [], []
for label, exp in positions:
    input(f"Orient IMU so {label}, press ENTER")
    samples = [imu.read_accel_m_s2() for _ in range(1000)]
    measured.append(np.array(samples).mean(axis=0))
    expected.append(exp)

# Solve: measured = scale * expected + bias
A_aug = np.column_stack([np.array(expected), np.ones(6)])
cal_matrix, _, _, _ = np.linalg.lstsq(A_aug, np.array(measured), rcond=None)
scale = cal_matrix[:3, :].T
bias = cal_matrix[3, :]

with open('config/calibration/imu/icm20948_accel.yaml', 'w') as f:
    yaml.dump({'accel_bias_m_s2': bias.tolist(),
               'accel_scale_matrix': scale.tolist()}, f)
```

Only repeat after physical IMU disturbance.

### Magnetometer — Recommendation: Disable It

The magnetometer reads Earth's field (~25-65 μT depending on location), but household appliances and motors distort it by 100+ μT. Indoor robots typically can't get reliable yaw from the magnetometer.

**Pragmatic recommendation**: disable magnetometer fusion in the IMU filter:

```yaml
# imu_filter_madgwick params  
imu_filter_madgwick:
  ros__parameters:
    use_mag: false
```

You lose absolute yaw reference; gain reliable indoor operation. The EKF still corrects yaw drift via visual-inertial odometry from RTAB-Map.

If you insist on magnetometer fusion, calibrate by figure-8 motion to determine hard and soft iron offsets. See `imu_filter_madgwick` documentation; not detailed here because the recommendation is to skip it.

---

## Part 4: Wheel Encoder Calibration

The base driver needs ticks-per-meter (linear) and ticks-per-radian (rotation) parameters tuned to your specific wheels and surface.

### Linear Calibration

```bash
# Mark 2 meters on the floor with tape; align robot at start
ros2 service call /reset_wheel_odom std_srvs/srv/Empty

# Drive forward exactly 2 meters using teleop; stop at end mark
# Check the wheel odom estimate
ros2 topic echo /wheel_odom --once | grep "position"

# Compute correction
# actual / reported = scaling factor for ticks_per_meter
```

Repeat 3 times, average the correction factor. Apply to config:

```yaml
# config/calibration/wheels/wheel_calibration.yaml
holonomic_base:
  ticks_per_meter_x: 12450
  ticks_per_meter_y: 12450
  wheel_radius_m: 0.063
  wheel_base_x_m: 0.32
  wheel_base_y_m: 0.28
  calibration_date: '2026-05-15'
  calibration_surface: 'apartment hardwood floor'
```

### Rotational Calibration

```bash
# Mark robot's forward direction on the floor
ros2 topic pub --once /cmd_vel geometry_msgs/Twist "{angular: {z: 0.5}}"
# Let it rotate 360°; stop when visually back to start
# Compare reported rotation to actual
```

**Pass criterion**: 5m drive → odometry reports 4.95-5.05m. 360° rotation → odometry reports 358-362°.

### Surface Dependency Warning

Wheel calibration depends on the surface. Hardwood differs from carpet by 5-15%. Calibrate on the operating surface. The EKF (next section) compensates for some slip via visual odometry, but bad wheel calibration still drags it.

---

## Part 5: LD06 Lidar Mount Orientation

The LD06 has no intrinsic calibration — that's done at the factory. What you calibrate is its **mount orientation in the URDF**, which the lidar driver doesn't know about.

### Procedure

1. Place robot ~2m from a straight wall, perpendicular
2. `ros2 launch ldlidar_node ldlidar_with_mgr_launch.py`
3. In RViz with `fixed_frame: lidar_link`, view `/scan`
4. The wall should be a horizontal line at y=0 (perpendicular distance), centered at x=0
5. If tilted: mount roll is off — measure angle, update URDF mount rotation
6. If off-center: mount yaw is off — measure, update

Update `sensors/ld06_lidar.urdf.xacro` mount joint:

```xml
<joint name="${prefix}_lidar_mount_joint" type="fixed">
  <parent link="${parent_link}"/>
  <child link="${prefix}_lidar_link"/>
  <origin xyz="0.15 0 0.30" rpy="0 0 0.0157"/>  <!-- 0.9° yaw correction -->
</joint>
```

**Common gotcha**: lidar mounted upside down. Symptom: `/scan` appears mirrored. Fix: rotate `rpy` by 180° about the appropriate axis.

**Pass criterion**: known straight wall appears as straight line in `/scan`, perpendicular distance matches measured distance within 2cm.

---

## Part 6: D435i Head Camera Verification

The D435i ships factory-calibrated. Verify rather than recalibrate.

### Verify Intrinsics

```bash
ros2 launch realsense2_camera rs_launch.py \
    enable_color:=true enable_depth:=true align_depth.enable:=true

ros2 topic echo /camera/color/camera_info --once
# For 640x480: fx and fy should be ~600-700, cx ~320, cy ~240
# If wildly off, run rs-calibration-tool (Intel's tool, not ROS-based)
```

### Verify Depth Alignment

In RViz, overlay `/camera/color/image_raw` and `/camera/aligned_depth_to_color/image_raw`. Depth should align with color edges within 1cm at 1m distance.

If misaligned by more than 5 pixels, depth-to-color extrinsics drifted (rare; usually after impact). Run Intel's `rs-calibration-tool`.

### Mount Pose

The URDF camera macro accounts for the D435i's internal depth sensor offset (-17.5mm in x):

```xml
<link name="${prefix}_camera_depth_optical_frame"/>
<joint name="${prefix}_camera_depth_optical_joint" type="fixed">
  <parent link="${prefix}_camera_link"/>
  <child link="${prefix}_camera_depth_optical_frame"/>
  <origin xyz="-0.0175 0 0" rpy="${-pi/2} 0 ${-pi/2}"/>
</joint>
```

Don't change `-0.0175` — it's hardware-constant. The optical frame rotation (`-pi/2 0 -pi/2`) follows REP 103 conventions.

---

## Part 7: ELP Wrist Cameras

ELP USB cameras have **no factory calibration**. Whether to calibrate them depends on your use case.

### Calibrate If

- You'll do classical visual servoing
- You'll project 3D points onto the wrist camera image
- You want to use stereo from two ELP cameras for depth (you'll need extrinsics too)

### Don't Bother If

- You're using learned policies (ACT, MolmoAct2, π0, Diffusion Policy)
- Policies see raw images and learn the distortion implicitly

For this project, **learned policies are the plan**. Skip intrinsic calibration unless you have a specific classical-vision use case.

### If You Do Calibrate

```bash
# Print 8x6 checkerboard, 25mm squares, mount rigidly
ros2 run usb_cam usb_cam_node_exe --ros-args \
    -p video_device:=/dev/elp_left_wrist \
    -p image_width:=640 -p image_height:=480 \
    -p pixel_format:=mjpeg2rgb \
    -p framerate:=30.0 \
    -r image_raw:=/camera_left_wrist/image_raw

ros2 run camera_calibration cameracalibrator \
    --size 8x6 --square 0.025 \
    --ros-args -r image:=/camera_left_wrist/image_raw \
               -r camera:=/camera_left_wrist
```

Output: save the resulting YAML to `config/calibration/cameras/left_wrist_elp_intrinsics.yaml`. Load via `camera_info_url` in the camera node config.

Repeat for right wrist. Re-projection error should be <0.3 pixels.

---

## Part 8: Tactile Sensor Calibration

See `tactile_sensing.md`. Tactile calibration is sensor-specific (AnySkin baseline zeroing vs eFlesh per-taxel offsets and gains). The calibration discipline (versioned, stored, repeatable) is the same as the rest of this document, but the procedures live in the tactile doc.

---

## Part 9: EKF Fusion Weight Tuning

After all upstream sensors are calibrated, the EKF that fuses them needs its weights tuned.

### Why It Matters

The EKF weights each measurement inversely to its covariance. Low covariance = more trust. Default covariances in driver packages are conservative — too cautious. Tune for your hardware.

### Procedure

1. Start with defaults to confirm fusion works without crashing
2. Drive a known 5m square path: start and end at marked spots
3. Compare estimated final pose to actual (measuring tape)
4. Identify which source is dragging the estimate:
   - Linear position error: wheel encoders slipping (raise wheel cov) OR visual odom failing (lower visual cov)
   - Rotation error: gyro drift (raise IMU yaw cov) OR mag interference (disable mag)
5. Adjust one source at a time, re-test

### Production Config

```yaml
# config/calibration/ekf/ekf_tuned.yaml
ekf_filter_node:
  ros__parameters:
    frequency: 30.0
    two_d_mode: true
    publish_tf: true
    
    # Wheel odom — trust velocity short-term, not position
    odom0: /wheel_odom
    odom0_config: [false, false, false,
                   false, false, false,
                   true, true, false,
                   false, false, false,
                   false, false, false]
    
    # IMU — trust yaw + accel + gyro
    imu0: /imu/data
    imu0_config: [false, false, false,
                  false, false, true,
                  false, false, false,
                  false, false, true,
                  true, true, false]
    imu0_remove_gravitational_acceleration: true
    
    # Visual-inertial odometry — trust position corrections
    odom1: /rtabmap/odom
    odom1_config: [true, true, false,
                   false, false, true,
                   false, false, false,
                   false, false, false,
                   false, false, false]
```

**Pass criterion**: drive 5m square, return to start. EKF pose estimate within 10cm of actual.

---

## File Layout Across All Calibration Sources

```
~/.cache/huggingface/lerobot/calibration/          # LeRobot-managed (motor cal)
└── robots/xlerobot/
    └── apartment_v1.json                           # MotorCalibration dict

~/robot_ws/src/robot_bringup/config/calibration/   # ROS2-side calibration
├── motors/
│   └── apartment_v1.json                           # Copy of HF cache for versioning
├── lift/
│   └── lift_deadband.yaml                          # deadband_calibration.py output
├── imu/
│   ├── icm20948_biases.yaml                        # Gyro
│   └── icm20948_accel.yaml                         # Accel (six-position)
├── wheels/
│   └── wheel_calibration.yaml                      # Linear + rotation
├── cameras/
│   ├── left_wrist_elp_intrinsics.yaml              # If you calibrated wrist cams
│   └── right_wrist_elp_intrinsics.yaml
├── tactile/
│   └── eflesh_left.yaml                            # If using tactile (see tactile_sensing.md)
└── ekf/
    └── ekf_tuned.yaml                              # Final EKF weights
```

Version control everything in `robot_bringup/config/calibration/`. The motor JSON is the most important — it's the basis for normalization.

---

## Pre-Data-Collection Checklist

Before recording your first demonstration in Phase 4, verify:

- [ ] `lerobot-setup-motors` completed (motor IDs assigned)
- [ ] `lerobot-calibrate` completed; JSON exists at `~/.cache/huggingface/lerobot/calibration/robots/xlerobot/<id>.json`
- [ ] Calibration JSON copied to `config/calibration/motors/` and committed
- [ ] Lift deadband calibrated; `lift_deadband.yaml` populated
- [ ] IMU gyro bias calibrated (auto-cal on startup works)
- [ ] Magnetometer fusion disabled (recommended) or calibrated
- [ ] Wheel encoders calibrated on operating surface
- [ ] LD06 lidar mount orientation verified in URDF
- [ ] D435i intrinsics verified, depth aligns with color
- [ ] ELP wrist cameras working (intrinsic cal optional for learned policies)
- [ ] EKF weights tuned; return-to-start test within 10cm

Missing the motor calibration step is catastrophic — every recorded episode will have arbitrary normalization. Missing other calibrations degrades performance but doesn't invalidate data.

---

## Recalibration Schedule

| Calibration | Frequency | Cost if skipped |
|---|---|---|
| Motor calibration | Once per hardware setup; **do not recalibrate after data collection** | All recorded data invalidated |
| Gyro bias | Every session startup (automatic) | EKF drift, poor localization |
| Lift deadband | After payload changes >500g | Lift overshoots/undershoots |
| Wheel encoders | After tire wear or surface change | Wheel odom drift |
| EKF weights | After any odometry source change | Worse localization accuracy |
| Tactile baselines | Every session (if using tactile) | Wrong tactile readings |

The motor calibration appears infrequently in this table for an important reason: **once you've recorded data with a calibration, you're locked into that calibration until you re-record from scratch**. Treat motor calibration as a one-time project setup that you only repeat after major hardware changes that force re-recording anyway.

---

## Troubleshooting: When Calibration Appears Wrong

| Symptom | Likely calibration cause |
|---|---|
| Policy works at one zone, fails at another | Not calibration; check ELP camera focus/positioning |
| Robot drives in curves when commanded straight | Wheel calibration uneven |
| Lift overshoots or stops short | Lift deadband stale |
| Map drifts during long navigation | EKF weights too biased toward one source |
| Yaw estimate jumps near appliances | Magnetometer fusion enabled with interference |
| Joint moves wrong direction | `drive_mode` in motor calibration wrong |
| Joint can't reach commanded position | `range_min/range_max` too narrow; recalibrate (only if no data recorded yet) |
| Recorded data has nonsensical values | Motor not calibrated when recording started |
| Policy works in sim, fails on real robot | Motor calibration changed between training data and deployment |

The last one is the most insidious. If you recalibrated motors at any point during the project, all recorded data prior to that recalibration uses the old normalization. Mixing them in training produces policies that fail in confusing ways.

**The discipline**: calibrate once, version-control the JSON, and treat changes as a major project event requiring fresh data collection.

---

## What This Document Does NOT Cover

- **Hand-eye calibration** (camera-to-end-effector transform): not needed for learned policies; only needed for classical visual servoing or geometric planners
- **Camera-to-camera extrinsics**: not needed unless doing stereo depth from ELP cameras
- **Tactile sensor specifics**: see `tactile_sensing.md`
- **Network calibration**: not a thing
- **Sim-to-real calibration**: out of scope for this project

The calibrations covered here are the ones that matter for this specific build. If you find yourself wanting to calibrate something not listed, it probably falls into the "needed for classical robotics, not learned policies" category — and your time is better spent elsewhere.