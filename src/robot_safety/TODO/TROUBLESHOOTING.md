# Troubleshooting Index

Symptom → likely cause → which document covers it. Use this when something is wrong and you don't know where to look.

This document is organized by **what you observe**, not by what subsystem is broken. Because when something breaks, you usually know the symptom but not the underlying cause.

> **Use this document like a search index**: Ctrl-F for your symptom. Jump to the relevant section. Follow the document reference for full detail.

---

## How to Use This Document

When something is wrong:

1. **Identify the most specific symptom** (not "robot doesn't work" — "lift moves but stops 10mm short of target")
2. **Search this document** for that symptom or close variants
3. **Follow the likely cause** to the referenced subject document for full diagnostic
4. **If not found here**: check the build journal for similar past issues, then add this new symptom to the journal once resolved

When you solve a new problem, add a one-line entry to this document. Build it up over time.

---

## Quick Symptom Index

Jump to section:

- [Hardware: Motors and Servos](#hardware-motors-and-servos)
- [Hardware: Sensors](#hardware-sensors)  
- [Hardware: Power and Mechanical](#hardware-power-and-mechanical)
- [Software: ROS2 Workspace](#software-ros2-workspace)
- [Software: TF and Coordinate Frames](#software-tf-and-coordinate-frames)
- [Software: Navigation](#software-navigation)
- [Software: LeRobot and Bridge](#software-lerobot-and-bridge)
- [Software: Voice Interface](#software-voice-interface)
- [Software: Behavior Trees](#software-behavior-trees)
- [Training and Data](#training-and-data)
- [System-Level Issues](#system-level-issues)

---

## Hardware: Motors and Servos

### Servo doesn't respond to commands
**Likely causes** (in priority order):
- Power not connected or insufficient voltage at servo
- Wrong servo ID (was changed by previous code)
- Bus communication failure (USB-TTL issue)
- Dead servo

**Diagnostic**: Use Feetech's official tool to ping the servo directly. If ping fails, it's a hardware/wiring issue.

**Reference**: `DAY_ZERO.md` servo bench-test procedure.

---

### Lift moves but stops short of target
**Likely cause**: deadband stall — the three-zone controller's `v_min_effective` is too low for your specific hardware.

**Pattern**: lift moves at full speed, decelerates as it approaches target, stops 5-20mm short.

**Reference**: `lift_fix.txt` — the three-zone controller and deadband calibration script.

---

### Lift overshoots and oscillates around target
**Likely cause**: `kp_vel` too high, or stale position cache in apply_action.

**Pattern**: lift reaches target, swings past, returns, oscillates a few times before settling (or never settles).

**Reference**: `lift_fix.txt` — Fix 1 (fresh position read) and reduce `kp_vel`.

---

### Lift moves in wrong direction
**Likely cause**: sign convention mismatch with `home_at_top` and `dir_sign`.

**Reference**: `lift_fix.txt` — direction sign discussion. Verify by commanding small movements and observing.

---

### Arm joints exhibit rough/jerky motion
**Likely causes**:
- Mechanical binding in the joint
- PID gains in servo wrong
- Communication latency on the bus

**Diagnostic**: Move the joint manually (with servo powered off) and feel for binding. If smooth manually but jerky under power, it's gain tuning.

**Reference**: Servo manufacturer's documentation for gain tuning. SO-101 community forums for known-good values.

---

### Position readings jump randomly
**Likely cause**: electrical noise on the servo bus (poor shielding, ground loop) or wrong baud rate.

**Diagnostic**: Slow down the bus rate. If problem disappears, it's electrical. If problem persists, check encoder.

---

### Servo gets unusually hot
**Likely cause**: undersized for load. Lift servo carrying both arms + payload is the most common offender.

**Reference**: Check servo's continuous current draw. If consistently near max, you need a stronger servo or reduce load.

---

## Hardware: Sensors

### RealSense camera drops frames intermittently
**Likely causes** (in priority order):
- USB 2.0 cable being used (looks identical to USB 3.0)
- USB bandwidth shared with too many devices
- USB cable too long (>3m problematic)
- Camera firmware needs update

**Diagnostic**: Check cable specs. Test on different USB ports. Run camera alone (disconnect everything else).

**Reference**: Intel RealSense documentation. `DAY_ZERO.md` camera verification.

---

### Camera produces no images at all
**Likely causes**:
- USB connection issue
- realsense2_camera driver crashed
- Camera firmware corruption (rare but possible after power loss during firmware update)

**Diagnostic**: `realsense-viewer` from command line. If that works, problem is in your ROS2 driver setup. If that fails, hardware issue.

---

### Depth image has many invalid pixels
**Likely cause**: lighting conditions, reflective surfaces, or distance out of range.

**Diagnostic**: Move to better-lit area, point at non-reflective surface. If problem persists, check IR projector is working (look at IR image streams).

---

### LD06 lidar doesn't produce data
**Likely causes**:
- Power not connected (LD06 has separate power and data wires)
- USB-TTL adapter issue
- Wrong baud rate in driver config

**Reference**: LDLidar manufacturer documentation. Verify with their official tool first.

---

### IMU values stuck at zero or constant
**Likely causes**:
- I2C address wrong
- Power not connected
- Initialization sequence failed

**Diagnostic**: `i2cdetect` on the bus to see if the device is enumerating.

---

### IMU magnetometer values unreliable
**Likely cause**: magnetic interference in the environment. Common near appliances, transformers, ferrous objects.

**Reference**: `navigation.txt` — disable magnetometer fusion if environment is too magnetically noisy.

---

## Hardware: Power and Mechanical

### Robot shuts down unexpectedly
**Likely causes** (in priority order):
- Battery BMS triggered (over-current or under-voltage protection)
- DC-DC converter overloaded
- Loose power connection

**Diagnostic**: Check battery voltage at moment of shutdown. If near BMS cutoff, you're drawing too much current. If voltage is fine, suspect wiring.

**Reference**: `DAY_ZERO.md` power supply verification.

---

### Wheel motors stall under load
**Likely cause**: undersized motors for robot weight.

**Diagnostic**: Weigh the robot, calculate required torque for required acceleration. Compare to motor spec.

---

### Robot has visible vibration during motion
**Likely causes**:
- Wheel imbalance or alignment
- Mechanical resonance at certain speeds
- Loose mounting bracket

**Diagnostic**: Manually push robot — does it roll straight? If not, alignment. If yes, check mounting.

---

### Camera mount flexes during motion
**Likely cause**: 3D-printed bracket with insufficient stiffness, or zip-tied mount instead of bolted.

**Impact**: This corrupts policy training data silently. The policy sees camera images that don't match what it learned.

**Fix**: Replace with rigid bracket (aluminum or thicker plastic). Bolt, don't zip-tie.

---

## Software: ROS2 Workspace

### `colcon build` fails with cryptic errors
**Likely causes**:
- Missing dependency from `package.xml`
- Python environment conflict (sourced ROS2 in a conda shell)
- Stale build artifacts

**Diagnostic**: Try `rm -rf build install log && colcon build` for clean build. If still fails, error message will be clearer.

---

### Package builds but doesn't run
**Likely causes**:
- Forgot to `source install/setup.bash`
- Sourced a different workspace
- Wrong Python environment

**Diagnostic**: `ros2 pkg list | grep your_package` should show your package.

---

### Launch file errors out
**Likely causes**:
- Missing node or wrong executable name
- Parameter file path wrong
- Required parameter not provided

**Diagnostic**: Launch each node in launch file individually with `ros2 run`. Find which one fails first.

---

### Two terminals confused (ROS2 vs LeRobot)
**Symptom**: imports fail, "module not found" errors that don't make sense.

**Cause**: sourced ROS2 in a shell with conda activated, or vice versa.

**Fix**: Two separate terminals. One sources ROS2 only. Other activates conda only. Never mix.

**Reference**: `README.md` "Daily Operation" section, `BUILD_SEQUENCE.md` Phase 2 common pitfalls.

---

## Software: TF and Coordinate Frames

### Robot model in RViz is shattered or wrong
**Likely causes**:
- TF tree has disconnected frames
- Multiple publishers for same transform
- URDF didn't load properly

**Diagnostic**: `ros2 run tf2_tools view_frames` and inspect the PDF. Look for orphan frames or duplicate publishers.

**Reference**: `pincopen_urdf.txt` URDF validation workflow.

---

### "TF_OLD_DATA" warnings
**Likely cause**: a frame publisher has stopped but downstream consumers still expect it.

**Diagnostic**: `ros2 topic hz /tf` and `ros2 topic hz /tf_static` to see what's actively publishing.

---

### `/tf` and `/tf_static` both trying to publish same transform
**Likely cause**: configuration mistake — typically `robot_state_publisher` and a manual `static_transform_publisher` both defined for the same frame.

**Fix**: Remove the redundant publisher. Choose one source of truth.

---

### Costmap and lidar/depth don't align
**Likely causes**:
- Sensor mounting transform wrong in URDF
- Lidar `frame_id` parameter doesn't match URDF frame name
- TF tree has the sensor in wrong position

**Diagnostic**: In RViz, display both raw lidar and the URDF model. They should align.

---

## Software: Navigation

### Robot freezes during navigation
**Likely causes** (in priority order):
- Bridge synchronizer stopped firing (no observations reaching policy)
- Costmap detected obstacle the robot can't plan around
- Localization confidence dropped below threshold

**Diagnostic**: Check `/local_costmap/costmap` for unexpected obstacles. Check synchronizer activation rate in bridge logs.

**Reference**: `ros_lerobot_bridge.txt` synchronizer watchdog, `navigation.txt` recovery behaviors.

---

### RTAB-Map doesn't trigger loop closures
**Likely causes**:
- Driving pattern doesn't revisit areas
- Insufficient visual features (white walls, dim lighting)
- Loop closure threshold too strict

**Reference**: `navigation.txt` mapping stage. Re-map with deliberate loops.

---

### Localization fails at startup
**Likely cause**: robot was moved to area not similar enough to mapped poses.

**Diagnostic**: Move robot to a known location with distinctive visual features. Wait for relocalization.

**Reference**: `navigation.txt` Stage 3 — relocalization-failure-on-startup case.

---

### Nav2 plans paths through walls
**Likely causes**:
- Static map doesn't reflect actual obstacles
- Inflation radius too small
- Costmap layer ordering wrong

**Diagnostic**: View `/global_costmap/costmap` in RViz. If walls aren't marked, fix the static layer. If marked but path goes through, fix inflation.

---

### Robot drifts during stationary rotation
**Likely cause**: IMU gyro bias or wheel odometry erroneously reports motion.

**Diagnostic**: Keep robot stationary. Watch `odom → base_footprint` transform. Should be stable.

**Reference**: `navigation.txt` IMU calibration section.

---

### Costmap doesn't update with dynamic obstacles
**Likely causes**:
- Voxel layer not configured
- D435i point cloud not being published
- `min_obstacle_height` too high (floor noise above threshold)

**Reference**: `navigation.txt` costmap layer configuration.

---

## Software: LeRobot and Bridge

### Bridge connection fails on startup
**Likely causes**:
- LeRobot wrapper not running
- Wrong port number
- Firewall blocking gRPC
- Policy server not running on 3090 Ti

**Diagnostic**: `nc -zv localhost 9090` to test local connection. `nc -zv <3090_ti_ip> 8080` for remote.

**Reference**: `ros_lerobot_bridge.txt` deployment commands.

---

### Bridge sends observations but no actions return
**Likely causes**:
- Policy server crashed or hung
- Joint dimension mismatch
- Camera key mismatch
- Action chunk too large for gRPC buffer

**Diagnostic**: Check policy server logs on 3090 Ti.

---

### Policy produces nonsensical actions
**Likely causes** (in priority order):
- Joint order mismatch across bridge — actions for joint 1 going to motor 7
- Camera key naming mismatch — policy expecting `head` getting `head_camera`
- Wrong policy loaded
- Normalization stats from training don't match runtime data

**Reference**: `ros_lerobot_bridge.txt` "Cross-Bridge Contracts" section.

---

### Inference latency too high
**Likely causes** (in priority order):
- WiFi instead of wired ethernet
- 3090 Ti GPU saturated (running other things)
- Camera resolution too high
- gRPC compression disabled

**Diagnostic**: Measure each hop separately. Find the slow one.

---

### Memory leak during inference
**Likely cause**: gRPC proto messages not being freed properly.

**Diagnostic**: Watch RAM over time during inference. If growing, you have a leak. Profile to find the source.

---

### Action chunks arrive late, robot pauses
**Likely cause**: `chunk_size_threshold` too low — robot drains its action queue before next chunk arrives.

**Fix**: Increase threshold so next chunk request fires earlier.

**Reference**: `ros_lerobot_bridge.txt` for chunk threshold tuning.

---

## Software: Voice Interface

### Wake word triggers from TV/conversation
**Likely cause**: threshold too low for your environment.

**Fix**: Raise threshold from 0.55 to 0.65 or higher. Re-test.

**Reference**: `voice_control.txt` wake word configuration.

---

### Wake word doesn't trigger when spoken to robot
**Likely causes**:
- Threshold too high
- Microphone too far from speaker
- Background noise drowning out command
- Wrong wake word model loaded

**Fix**: Try threshold of 0.45 first to verify model works at all. Then raise until false positives are acceptable.

---

### STT transcribes wrong words
**Likely causes** (in priority order):
- Microphone quality
- Background noise
- Whisper model too small (`tiny.en` is inaccurate)
- Speaking too quietly or too fast

**Reference**: `voice_control.txt` STT model selection. Upgrade to `small.en` if `base.en` insufficient.

---

### LLM returns invalid JSON
**Likely causes**:
- System prompt insufficient
- Model generates code fences (markdown formatting)
- Model hallucinated extra fields

**Fix**: Strip markdown code fences before parsing. Retry on JSON parse failure. Validate against schema.

**Reference**: `voice_control.txt` intent parser implementation.

---

### LLM outputs skill names that don't exist
**Likely cause**: model hallucinating from training. Prompt doesn't constrain it enough to your skill vocabulary.

**Fix**: Validate output skill against your registered skills. Treat unknowns as "unknown" and ask for clarification.

---

### TTS sounds robotic or distorted
**Likely causes**:
- Using `low` quality Piper voice (upgrade to `medium`)
- Speaker hardware insufficient
- Audio buffer issues

---

### Echo from speaker triggers wake word
**Likely causes**:
- Microphone too close to speaker
- No echo cancellation configured

**Fix**: Application-level muting — disable wake word detection while TTS is playing.

**Reference**: `voice_control.txt` echo cancellation section.

---

## Software: Behavior Trees

### BT fails immediately on first tick
**Likely causes**:
- BT XML syntax error
- Required parameters not on blackboard
- Custom BT node not registered

**Diagnostic**: Use Groot2 to validate the BT XML. Check skill_executor logs for which node failed.

---

### BT hangs on a specific node
**Likely cause**: The underlying service or action never returns. Could be:
- Nav2 stuck on a goal
- Bridge waiting for inference
- Service has a bug

**Fix**: Add timeouts to every BT node. No node should wait forever.

---

### BT succeeds in mock but fails on real robot
**Likely cause**: real hardware exposes edge cases that mocks don't.

**Fix**: Add more robust failure handling, retries, and timeout logic. Real-world BTs need more defensive code than mocked ones.

---

### Zone server returns "zone not found"
**Likely causes**:
- Zone name spelled differently in YAML vs request
- Zones YAML not loaded
- Wrong zones file path

**Diagnostic**: `ros2 service call /zones/list robot_zones_msgs/srv/ListZones` to see what zones are loaded.

---

## Training and Data

### Policy training loss doesn't decrease
**Likely causes** (in priority order):
- Learning rate wrong (too high or too low)
- Data normalization bad
- Bug in data pipeline (wrong cameras, wrong actions)
- Insufficient data

**Diagnostic**: Inspect a few samples from the dataloader. Are images what you expect? Are actions in the right range?

---

### Policy works in evaluation but fails on real robot
**Likely causes** (in priority order):
- Distribution shift (lighting, object positions, etc. different from training)
- Real-time timing different from training
- Joint order or camera mapping mismatch
- Action format mismatch (radians vs normalized)

**Reference**: `ros_lerobot_bridge.txt` cross-bridge contracts. `BUILD_SEQUENCE.md` Phase 4 pitfalls.

---

### Co-training degrades policy performance
**Likely cause**: cross-embodiment data dominating, with garbage action signals after joint name remapping.

**Fix**: Reduce co-training weight. Implement action masking from `cotrain_changes.txt`. Or remove co-training entirely.

**Reference**: `cotrain_changes.txt` — action masking section.

---

### Validation MSE looks good but real-robot performance bad
**Likely cause**: distribution shift between training data and deployment conditions. Or, the dataset has more variation than the eval set.

**Fix**: Evaluate with held-out episodes that span all collection sessions, not just the most recent.

---

### Episode quality has degraded over weeks of collection
**Likely cause**: teleop quality drift — you're tired, you're inconsistent, you've forgotten the original style.

**Fix**: Periodically replay a known-good early episode and compare your current teleop to it. Discard low-quality episodes aggressively.

---

## System-Level Issues

### "It worked yesterday, doesn't work today"
**Diagnostic checklist**:
1. Did you push code changes? Check `git status` and `git log`
2. Did Ubuntu auto-update something? Check `/var/log/apt/history.log`
3. Did udev rules drift? Check `ls -la /dev/feetech_*`
4. Did the network change? Check Jetson↔3090 Ti connectivity
5. Did you swap any hardware? Check the build journal

If none of above: power-cycle everything and try again.

---

### Intermittent failures with no clear cause
**Likely causes** (in priority order):
- USB bandwidth or power issue
- Network packet loss (don't use WiFi for policy stream)
- Race condition in code (especially in bridge threading)
- Thermal issue (Jetson throttling under load)

**Diagnostic**: Add timestamp logging at every stage. Find when failures occur in time. Cross-reference with system metrics (CPU, memory, network).

---

### Subsystem worked, integration breaks it
**Common cause**: each subsystem made assumptions about the others that were incompatible.

**Diagnostic**: Verify each subsystem still works in isolation. If yes, the integration introduced the bug. If no, an integration concern has reached into the subsystem (e.g., shared resource contention).

---

### CPU/RAM saturation on Jetson
**Likely culprits** (in priority order):
- RTAB-Map in mapping mode (should be localization-only for daily use)
- Camera resolution too high
- Multiple Python processes loaded with heavy libraries
- Logging at debug level

**Reference**: `navigation.txt` compute budget section.

---

### Whole system freezes
**Likely causes**:
- Out of memory
- TF tree fragmentation (every node waiting on missing transforms)
- gRPC connection deadlock

**Diagnostic**: SSH from another machine. Check `htop`. Identify the resource exhausted.

---

## Adding to This Index

When you solve a new problem, add an entry. Format:

```markdown
### [Symptom in your words]
**Likely cause**: [what was actually wrong]
**Diagnostic**: [how you found it]
**Fix**: [what made it go away]
**Reference**: [if applicable, link to a deeper doc]
```

Over time, this becomes the single most valuable document in your project. Past you teaches future you what to do.

---

## Last Resort

If you've tried everything and you're truly stuck:

1. **Sleep on it.** Genuinely. Tired debugging makes things worse.
2. **Explain the problem out loud.** To another person or to yourself. Rubber-duck debugging is real.
3. **Bisect the problem.** Git bisect for code regressions. Physical bisect for hardware issues (disconnect half the components, see if problem persists).
4. **Search the build journal for similar past issues.** Past you knew something present you doesn't.
5. **Open an issue with full reproduction steps.** Even if no one answers, the act of writing it up often clarifies the problem.

Almost every robot issue has been solved by someone before. Your job is to find the right search terms.
