# Verification Gates

The single biggest cause of cascading project failure is moving forward on partially-working subsystems. This document is the discipline that prevents it.

For each phase, this document specifies:

1. **What "done" means** — concrete, testable criteria
2. **How to test** — specific commands and procedures
3. **What failure looks like** — symptoms that mean you're not done
4. **What to do if a gate fails** — diagnostic steps

> The rule: do not start work on Phase N+1 until every gate for Phase N is verified. There are no exceptions. "Mostly working" Phase 2 means Phase 3 will fail in ways you can't diagnose.

---

## How to Use This Document

When you think you've finished a phase:

1. Open this document to the relevant phase
2. Run every test
3. Mark each gate as PASS or FAIL in your build journal
4. If any FAIL: do not proceed. Diagnose and fix.
5. Once all gates PASS: log the date and commit hash, move to next phase

This is bureaucratic. It is also the difference between a project that ships and a project that grinds to a halt at week 30.

---

## Phase 1 Gates: Robot Build and Calibration

### Gate 1.1: All Motors Respond Individually

**Test**: For each motor (arm joints, lift, head pan/tilt), command a small movement and verify it executes.

```python
# Quick test script — run from LeRobot conda env
from lerobot.motors.feetech import FeetechMotorsBus, OperatingMode

# Replace with your bus port and motor IDs
bus = FeetechMotorsBus(port='/dev/feetech_left_arm', motors={
    'shoulder_pan': (1, 'sts3215'),
    'shoulder_lift': (2, 'sts3215'),
    # ... etc
})
bus.connect()

# For each motor: read position, command +5°, verify position changed
for name in bus.motors:
    pos_before = bus.read('Present_Position', name)
    bus.write('Goal_Position', name, pos_before + 100)  # ~5° in ticks
    time.sleep(1.0)
    pos_after = bus.read('Present_Position', name)
    assert abs(pos_after - (pos_before + 100)) < 20, f"{name} didn't move"
    print(f"{name}: OK ({pos_before} → {pos_after})")

bus.disconnect()
```

**Pass criterion**: every motor moves within 20 ticks of the commanded position.

**Failure symptoms**:
- Motor doesn't move at all → power, ID conflict, or dead servo
- Motor moves but doesn't track command → mechanical binding or under-torqued servo
- Motor moves randomly → electrical noise on the bus

**If fails**: check udev rules, verify power, swap suspect servo with a known-good one from your spares.

---

### Gate 1.2: All Cameras Stream Reliably

**Test**: Each camera produces continuous video at expected rates with no dropouts.

```bash
# For each RealSense camera, run for 60 seconds and verify no errors
realsense-viewer
# Or programmatically:
python -c "
import pyrealsense2 as rs
import time

pipeline = rs.pipeline()
config = rs.config()
config.enable_device('<SERIAL_NUMBER>')
config.enable_stream(rs.stream.color, 640, 480, rs.format.rgb8, 30)
config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
pipeline.start(config)

start = time.time()
frame_count = 0
while time.time() - start < 60:
    frames = pipeline.wait_for_frames(timeout_ms=200)
    frame_count += 1

actual_fps = frame_count / 60
print(f'Camera <SERIAL>: {actual_fps:.1f} FPS over 60s')
assert actual_fps > 28, f'Frame rate too low'
pipeline.stop()
"
```

**Pass criterion**: each camera produces ≥28 FPS sustained over 60 seconds.

**Failure symptoms**:
- Frame rate drops over time → USB bandwidth saturation
- Random timeouts → cable issue or hub power
- Frames freeze on motion → camera firmware needs update

**If fails**: try different USB cable (must be USB 3.0), different port (not behind the hub), update RealSense firmware.

---

### Gate 1.3: Lidar and IMU Publish

**Test**: Run drivers and verify output rates.

```bash
# LD06
ros2 topic hz /scan  # should show ~10 Hz

# IMU
ros2 topic hz /imu/data  # should show ~100 Hz
ros2 topic echo /imu/data --once  # verify orientation is non-zero
```

**Pass criterion**: LD06 at ~10 Hz, IMU at ~100 Hz, both with sensible values.

**Failure symptoms**:
- Wrong rates → driver configuration issue
- Stuck values → sensor not properly connected or initialized
- Magnetometer all zeros → calibration needed or interference

**If fails**: check power, check I2C/USB connections, verify driver parameters.

---

### Gate 1.4: Battery Endurance

**Test**: Power the robot from battery for at least 2 hours of light use without protection circuit triggering.

**Pass criterion**: 2+ hours of operation, battery voltage stays above BMS cutoff.

**If fails**: battery is undersized, BMS is misconfigured, or quiescent current draw is excessive.

---

### Gate 1.5: Build Journal Up-to-Date

**Test**: Open the build journal. Verify entries exist for:

- [ ] Servo IDs and their physical positions
- [ ] udev rule mappings
- [ ] Wiring photos with annotations
- [ ] Calibration values for each joint
- [ ] Any deviations from BOM/documentation

**If fails**: stop hardware work, document what you've done, then continue.

---

## Phase 2 Gates: ROS2 Foundation

### Gate 2.1: URDF Loads Cleanly

```bash
xacro robot.urdf.xacro > /tmp/robot.urdf
check_urdf /tmp/robot.urdf
ros2 launch robot_description description.launch.py
```

**Pass criterion**:
- `xacro` produces no warnings or errors
- `check_urdf` reports "Successfully Parsed XML"
- RViz shows complete robot with all expected frames
- All joints can be moved via joint_state_publisher_gui

**Failure symptoms**:
- Disconnected links in TF tree
- Missing meshes (model invisible)
- Wrong joint axes (joint moves in unexpected direction)

**If fails**: see `pincopen_urdf.txt` for the mesh path conventions and macro structure.

---

### Gate 2.2: TF Tree Is Complete and Sane

```bash
ros2 run tf2_tools view_frames
# Open frames.pdf — every link should connect to base_footprint
# No duplicate transform publishers
```

**Pass criterion**: single connected tree from `map` (or `odom`) down to every leaf link, with exactly one publisher per transform.

**Failure symptoms**:
- Orphan frames not connected to the tree
- Multiple publishers for same transform (TF "fights")
- Transforms going stale during operation

**If fails**: check static_transform_publishers, URDF includes, and that EKF isn't conflicting with another odometry source.

---

### Gate 2.3: Base Driver Tracks Commands

```bash
# Send a small velocity command
ros2 topic pub /cmd_vel geometry_msgs/Twist "{linear: {x: 0.1}, angular: {z: 0.0}}" --once

# Verify robot moves forward smoothly
# Then verify it stops on cmd_vel = 0
```

**Pass criterion**: robot tracks `/cmd_vel` smoothly. Stops when commanded zero. No oscillation, no drift.

**If fails**: check wheel motor calibration, encoder readings, kinematics math (especially for holonomic configurations).

---

### Gate 2.4: Lift Reliably Tracks Commanded Heights

**Test**: Command 5 different heights spaced across the range, verify each is reached within tolerance.

```python
# Pseudo-test
for target_mm in [100, 250, 400, 550, 50]:
    send_set_lift_height_action(target_mm)
    wait_for_completion()
    actual_mm = read_lift_height()
    error = abs(actual_mm - target_mm)
    print(f"Target {target_mm}: actual {actual_mm}, error {error}")
    assert error < 5, f"Lift error too high"
```

**Pass criterion**: every commanded height reached within 5mm.

**Failure symptoms**:
- Lift moves but stops short → the deadband issue documented in `lift_fix.txt`
- Lift overshoots and oscillates → kp_vel too high
- Lift moves wrong direction → sign convention issue

**If fails**: see `lift_fix.txt`. Specifically, the three-zone controller's `v_min_effective` calibration is the most common fix.

---

### Gate 2.5: EKF Produces Stable Odometry

**Test**: Drive robot in a square pattern manually. Verify `odom → base_footprint` transform produces a coherent path in RViz.

**Pass criterion**: 
- Transform updates smoothly during motion (no jumps)
- Drift over a 5m square is <50cm
- Yaw drift over 360° rotation is <10°

**Failure symptoms**:
- Transform jumps → process noise covariance too small
- Excessive drift → wheel odometry not contributing properly
- Yaw drifts immediately → IMU calibration bad or magnetometer interfering

**If fails**: see `navigation.txt` EKF configuration section. Recalibrate IMU. Consider disabling magnetometer fusion.

---

### Gate 2.6: All Phase 2 Launch Files Succeed

```bash
ros2 launch robot_bringup full_robot.launch.py
```

**Pass criterion**: no errors. All expected topics publish. RViz shows complete robot with sensor data flowing.

**If fails**: launch one component at a time to isolate which package fails.

---

## Phase 3 Gates: Navigation

### Gate 3.1: RTAB-Map Builds Coherent Single-Room Map

**Test**: In mapping mode, drive through one room. Save the map. Visualize.

**Pass criterion**:
- 2D map shows walls and features clearly
- 3D point cloud has reasonable density
- At least one loop closure triggered during the session
- Map is geometrically correct (right angles look right, distances are accurate)

**Failure symptoms**:
- Map appears smeared → odometry drift overwhelming SLAM
- Sparse features → lighting or texture issues
- No loop closures → driving pattern lacks revisits

**If fails**: improve lighting, verify EKF quality (loop back to Gate 2.5), redrive with more loops.

---

### Gate 3.2: Full Apartment Mapping Complete

**Test**: Map the entire apartment in one session. Inspect the result.

**Pass criterion**:
- Every room visible in the map
- Doorways and corridors clear
- No major distortions (a hallway shouldn't bend if it's straight)
- At least 5+ loop closures across the session
- `.db` file size reasonable (10-200 MB for typical apartment)

**If fails**: re-map. Don't try to fix a bad map in software — start over.

---

### Gate 3.3: Localization Works From Random Starting Pose

**Test**: 
1. Switch to localization mode
2. Power off, move robot to random location in apartment
3. Power on, wait for relocalization
4. Verify the robot's reported pose matches its actual location

**Pass criterion**: relocalization succeeds within 60 seconds for 9/10 trials.

**Failure symptoms**:
- Never relocalizes → map has insufficient visual features
- Relocalizes to wrong location → ambiguous features (similar-looking rooms)
- Slow relocalization → expected in some environments

**If fails**: re-map with more visual coverage. Consider adding distinctive markers in featureless areas.

---

### Gate 3.4: Nav2 Path Planning Works

**Test**: Use RViz "2D Goal Pose" tool to send goals across the apartment. Verify robot navigates.

**Pass criterion**:
- Robot plans valid paths
- Reaches goal within <10cm position, <10° orientation
- Successful navigation in 8/10 trials
- Recovers from temporary obstacles

**If fails**: tune Nav2 costmap parameters (see `navigation.txt`). Common issues: inflation radius wrong for footprint, obstacle layer too aggressive.

---

### Gate 3.5: Costmap Updates With Dynamic Obstacles

**Test**: While robot is stationary in a room, walk in front of it. Verify the costmap shows your position.

**Pass criterion**: obstacle appears in costmap within 1 second of you stepping in front of robot. Clears when you move away.

**If fails**: check D435i point cloud is being published. Verify voxel layer is enabled and `min_obstacle_height` is set correctly.

---

## Phase 4 Gates: First Policy + Bridge

### Gate 4.1: Bridge Round-Trip With Mock Data

**Test**: Send synthetic observations through ROS2 bridge, verify wrapper receives them and echoes synthetic actions back.

```bash
# Use the mock_lerobot test from ros_lerobot_bridge.txt
python -m robot_lerobot_bridge.test.test_bridge_mock_lerobot
```

**Pass criterion**: 100 round trips complete, all action data matches expected, no errors.

**If fails**: see `ros_lerobot_bridge.txt`. Most common: joint order mismatch, camera key naming, gRPC connection issue.

---

### Gate 4.2: Joint Order Verified Across Bridge

**Test**: Send a specific known 18D pose through the bridge. Verify it comes back unchanged.

```python
# Pseudo-code — uses the canonical 18D joint order from ARCHITECTURE_V2.md
test_pose = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6,    # left arm 6 joints (indices 0-5)
             0.7, 0.8, 0.9, 1.0, 1.1, 1.2,    # right arm 6 joints (indices 6-11)
             0.0, -0.3,                         # head pan, tilt (indices 12-13)
             0.0, 0.0, 0.0,                     # base x.vel, y.vel, theta.vel (indices 14-16)
             250.0]                             # gantry height mm (index 17)

ros2_send_observation_with_state(test_pose)
received_action = wait_for_action_chunk()
assert len(received_action) == 18, f"Expected 18 dims, got {len(received_action)}"
assert all(abs(a - p) < 0.01 for a, p in zip(received_action, test_pose))
```

**Pass criterion**: round-trip preserves all 18 dimensions in order and value.

**Failure symptoms**: any single joint mismatch means a configuration bug. This will silently destroy policy training otherwise.

---

### Gate 4.3: First Policy Achieves >60% Success

**Test**: Run 20 trials of the trained skill with varying object positions.

**Pass criterion**: ≥12/20 successes (60%).

**Failure symptoms**:
- 0% success → integration bug, not policy issue. Re-verify gates 4.1 and 4.2.
- 30-50% → data collection issues. Add demonstrations targeting failure positions.
- Variable success that depends on time of day → lighting issue. Standardize lighting.

**If fails**: don't proceed to Phase 5. A 60% first skill becomes 80%+ after iteration. A <30% first skill probably has a deeper issue.

---

### Gate 4.4: Inference Latency Within Budget

**Test**: Measure end-to-end latency from observation publish to action receive.

```bash
# During inference, log timestamps:
# - When ROS2 publishes synchronized observation
# - When ROS2 receives action chunk
# Difference should be <250ms
```

**Pass criterion**: median round-trip latency <250ms.

**If fails**: check network (use wired ethernet, not WiFi), check policy server GPU utilization, consider reducing camera resolution.

---

### Gate 4.5: No Memory Leaks Over Extended Use

**Test**: Run inference for 1 hour continuously. Monitor memory on Jetson and 3090 Ti.

**Pass criterion**: memory usage stable (variation <500MB) over the hour.

**If fails**: check bridge proto serialization (often a culprit), reduce gRPC buffer sizes.

---

### Gate 4.6: Nav2 Properly Dormant During Policy Execution

**Test**: With a policy active, monitor `/cmd_vel` topic publishers. Verify only the bridge is publishing, not Nav2's controller_server.

```bash
# In terminal 1: monitor publishers on /cmd_vel
ros2 topic info /cmd_vel --verbose

# In terminal 2: invoke a policy via skill executor
ros2 action send_goal /run_arm_policy skill_msgs/action/RunArmPolicy "{policy_name: 'test_policy', timeout_s: 10}"

# Verify: during policy execution, only the bridge_node is in the publisher list,
# NOT nav2_controller_server. After policy ends, controller_server returns.
```

**Pass criterion**: exactly one publisher on `/cmd_vel` during policy execution (the bridge). Nav2 resumes after policy completes.

**Failure symptoms**:
- Two publishers compete → robot motion is jittery, oscillates between commands
- Nav2 doesn't release → robot stops when policy expects motion
- Nav2 doesn't resume → next navigation fails

**If fails**: see `ros_lerobot_bridge.txt` for the cancel-Nav2-goals sequence in StartPolicy handler.

---

## Phase 5 Gates: Skill Library

### Gate 5.1: Zone Server Returns Correct Metadata

**Test**: Call zone services from a test client.

```bash
ros2 service call /zones/get_by_name robot_zones_msgs/srv/GetZoneByName "{zone_name: 'kitchen_counter'}"
```

**Pass criterion**: returns expected pose, workspace volume, lift height, and policies.

---

### Gate 5.2: Behavior Tree Executes Full Skill

**Test**: Send `ExecuteSkill` action goal with skill_name="pick_object", target_zone="kitchen_counter".

**Pass criterion**: BT executes all steps (navigate → set lift → invoke policy → verify → return to travel pose). Reports success or failure correctly.

**If fails**: check BT XML structure, verify each custom BT node works in isolation first.

---

### Gate 5.3: Three or More Skills Working

**Pass criterion**: at least 3 distinct skills (e.g., pick, place, handoff) each achieve >70% success at their assigned zones.

---

### Gate 5.4: Multi-Skill Composition Works

**Test**: Execute a composed task like "fetch the mug from the kitchen and bring it to the dining table" — which sequences navigate → pick → navigate → place.

**Pass criterion**: composed task succeeds ≥60% of trials. Note that subskill success rates multiply: 80% × 80% × 80% × 80% = 41%, so 60% composed implies high per-subskill rates.

**If fails**: identify which step is the weakest link. Improve that one specifically.

---

### Gate 5.5: First Whole-Body Skill Achieves Acceptable Success

**Test**: A skill that genuinely requires coordinated base + lift + arm motion (recommended: clothes pickup from floor, or shelf reach above standing height). 20 trials with varied object positions.

**Pass criterion**: ≥10/20 successes (50%). Lower threshold than arms-only-style skills because whole-body coordination is inherently harder.

**Failure symptoms**:
- Robot drives forward but doesn't reach down → lift coordination broken
- Robot reaches but doesn't follow with base → base coordination broken
- Robot moves base unnecessarily on test → base over-actuation from training data
- Robot moves only arms, ignores base → policy didn't learn to use base (need more whole-body training data)

**If fails**: this validates whether the 18D action space with masking-based co-training actually produces working whole-body behavior. If it doesn't after honest tuning, the design assumption is wrong and per-task action modes may be needed after all.

---

### Gate 5.6 (Optional): Charger Dock and Undock

**Test**: Robot navigates to charger zone, executes DockToCharger, verifies contact engagement, then UndockFromCharger.

**Pass criterion**: 9/10 successful auto-dock attempts; 10/10 successful undock attempts.

**Skip this gate** if not implementing charger in v1. The robot can operate from any known pose without it.

---

## Phase 6 Gates: Voice Interface

### Gate 6.1: Wake Word Reliable in Real Environment

**Test**: Run wake word detection for 1 hour during normal household activity (TV on, conversation, kitchen sounds).

**Pass criterion**: 
- <2 false triggers per hour
- >95% true positive rate when wake word is actually spoken

**If fails**: adjust threshold. Consider a less-common wake word.

---

### Gate 6.2: STT Accurate for Common Commands

**Test**: Speak 20 different commands from your skill vocabulary. Verify Whisper transcribes them correctly.

**Pass criterion**: ≥18/20 transcribed with no errors that affect intent parsing.

**If fails**: try `small.en` model instead of `base.en`. Improve mic placement or hardware.

---

### Gate 6.3: Intent Parser Returns Valid JSON

**Test**: Feed 30 varied phrasings of commands to intent parser. Verify all return valid JSON with correct skill names.

**Pass criterion**: ≥28/30 produce valid, correctly-parsed JSON.

**If fails**: improve system prompt. Add few-shot examples. Validate JSON output and retry on failure.

---

### Gate 6.4: End-to-End Voice Command Works

**Test**: Speak a command from across the room. Robot should: hear wake word → transcribe → parse → execute → respond.

**Pass criterion**: ≥7/10 voice commands successfully executed end-to-end.

**If fails**: identify which layer is the weakest link. Add logging across all stages to diagnose.

---

## When All Gates Pass

By the time you've passed all gates for Phase 6, you have:

- A working dual-arm mobile manipulator
- A library of trained skills
- Voice-commanded operation
- Documented procedures for maintenance

At that point, the project is in steady state. Update the README's status line accordingly. Begin the ongoing work of additional skills, refinements, and possible research contributions.

The gates above are not punishment — they're insurance. Every gate you pass is one less failure mode you'll be hunting at week 30.

Do them in order. Don't skip them. The discipline pays off.
