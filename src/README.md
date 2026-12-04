# ob15 ROS2 Workspace

ROS2 (Humble-era) workspace for **ob15** — a mobile bimanual robot (dual-arm + kiwi-drive
holonomic base, pan/tilt head, lift, PincOpen gripper) running on a **Jetson Orin Nano**,
integrating with **LeRobot** for learned-policy manipulation, and using Nav2 / slam_toolbox /
RTAB-Map for navigation with a lidar + IMU + RealSense sensor suite.

## Packages

- `ob15_description` — canonical bringup: URDF/xacro, ros2_control config, launch files,
  Nav2/EKF/RTAB-Map params, udev rules, docs (`ARCHITECTURE.md`)
- `bno055` — Bosch BNO055 IMU driver (vendored)
- `ros2_icm20948` — alternate/fallback IMU driver
- `ldlidar_stl_ros2` — LDROBOT lidar driver (LD06/LD19/STL27L, vendored)
- `realsense-ros` — Intel RealSense RGB-D camera driver
- `sts3215_control` + `SCServo_Linux` — Feetech STS3215 bus servo driver/SDK (wheels, lift)
- `pinc_open_driver` — gripper hardware interface
- `robot_safety` — velocity limiter / command watchdog / E-stop
- `robot_zones` / `robot_zones_msgs` — apartment zone definitions + queries
- `skill_executor` / `skill_msgs` — nav → lift-preset → policy execution sequencing
- `robot_lerobot_bridge` — ZMQ bridge between `skill_executor` and LeRobot `ob15_host`
- `archive` — old `bob_1` predecessor package, kept for reference; also
  `m-explore-ros2` (multi-robot map-merge/explore, never wired into this
  single-robot workspace) and `robot_safety_TODO` (stale draft copies of
  `robot_safety`'s live `safety_monitor.py`/`safety.launch.py`, superseded)

Data flow: LD06 lidar `/scan` + RealSense depth + wheel `/odom` + BNO055 IMU → EKF
(`robot_localization`) → `odom→base_link` TF → slam_toolbox/RTAB-Map → Nav2 → `robot_safety`
→ `sts3215_node` → wheels.

## Hardware wiring — Jetson Orin Nano 40-pin header

### BNO055 IMU (Bosch BNO055, Adafruit breakout, I2C mode)

Configured in `ob15_description/config/bno055_params.yaml`: `i2c_bus: 7`, `i2c_addr: 0x28`.
Pins 3/5 are the only header pins wired to `/dev/i2c-7` on the Orin Nano SoC pinmux (fixed,
not configurable).

| BNO055 pin | Orin Nano header pin | Signal |
|---|---|---|
| Vin | Pin 2 | 5V |
| GND | Pin 6 | GND |
| SDA | Pin 3 | I2C_SDA (bus 7) |
| SCL | Pin 5 | I2C_SCL (bus 7) |

Fallback UART mode (`ob15_description/config/bno055_uart.yaml`) uses an external CP2104
USB-UART adapter at `/dev/ttyUSB0` instead of the header.

### LD06 Lidar (LDROBOT LD06, UART mode)

Configured as `lidar_port` default (`/dev/ttyTHS1`) in `ob15_description/launch/nav_bringup.launch.py`
and `full_bringup.launch.py`. Pins 8/10 are the fixed header pins for UART1 (`/dev/ttyTHS1`)
on the Orin Nano SoC pinmux.

| LD06 wire | Orin Nano header pin | Signal |
|---|---|---|
| Red (5V) | Pin 4 | 5V |
| Black (GND) | Pin 9 | GND |
| Yellow (TX, data out) | Pin 10 | UART1_RXD |
| Green (PWM, motor speed) | *not wired to header* | drive separately (3.3V PWM ~30 kHz), or leave at default free-spin speed |

Notes:
- LD06 only transmits (continuous scan stream), so header Pin 8 (UART1_TXD) is unused.
- The PWM motor-control line isn't referenced anywhere in this repo's config — verify on
  your actual hardware build whether it's wired or left floating.
- Confirm wiring on hardware with `i2cdetect -y 7` (should show address `0x28`) and
  `ls /dev/ttyTHS1` before trusting this table.

### LD19/LD06 ROS2 driver options surveyed

This repo vendors `ldlidar_stl_ros2` (LDRobot's original official package, supports
LD06/LD19/STL27L). Other ROS2 Humble options considered:

| Package | Notes |
|---|---|
| `ldlidar_stl_ros2` (in use) | Original official LDRobot package. Supersedes nothing; superseded by `ldlidar_ros2` below but still works fine on Humble. |
| [`ldrobotSensorTeam/ldlidar_ros2`](https://github.com/ldrobotSensorTeam/ldlidar_ros2) | Newer official LDRobot package. `ros2 launch ldlidar_ros2 ld19.launch.py` (+ `viewer_ld19.launch.py` for RViz2). Foxy+. |
| [`Myzhar/ldrobot-lidar-ros2`](https://github.com/Myzhar/ldrobot-lidar-ros2) | Community package built on Nav2 Lifecycle nodes; full YAML config, SLAM Toolbox support, LD19 URDF included. Set `lidar.bins: 455` (fixed point count per revolution) for SLAM Toolbox compatibility. Best pick if migrating to Lifecycle-managed nodes. |
| [`richardw347/ld19_lidar`](https://github.com/richardw347/ld19_lidar) | Lightweight standalone community driver, `ros2 launch ld19_lidar lidar.launch.py`. |

No need to switch off `ldlidar_stl_ros2` unless Lifecycle-node integration with Nav2 becomes
a requirement — `Myzhar/ldrobot-lidar-ros2` would be the migration target in that case.

## Common commands

Full step-by-step bringup, mapping, and Nav2 control guide: [`ob15_description/docs/NAV_RUNBOOK.md`](ob15_description/docs/NAV_RUNBOOK.md).

### Bringup

Map while navigating autonomously (default `map_mode:=slam` — runs `slam_toolbox` live
alongside the full Nav2 stack, so the map keeps extending while goals are executed):

```bash
ros2 launch ob15_description nav_bringup.launch.py
```

Navigate on an already-saved map instead (AMCL localizes, no further mapping):

```bash
ros2 launch ob15_description navigation.launch.py map_mode:=localize map:=/home/jetson/ros_maps/apartment.yaml
```

(Or pass the same `map_mode:=localize map:=...` args to `nav_bringup.launch.py` to also bring
up sensors/base in one command.)

Xbox controller teleop (manual override / E-stop — A activates, B stops + zeroes cmd_vel,
X/Y pause/resume mapping, LB/RB speed down/up):

```bash
ros2 launch ob15_description teleop_joy.launch.py
```

### RTAB-Map (3D mapping)

Standalone (with bringup's `launch_navigation:=false`):

```bash
ros2 launch ob15_description rtabmap_mapping.launch.py
```

Fresh database each run:

```bash
ros2 launch ob15_description rtabmap_mapping.launch.py rtabmap_args:='--delete_db_on_start'
```

### Saving a 2D occupancy map for Nav2

Topic is `/rtabmap/map` (not `/rtabmap/grid_map`, which doesn't exist), and
`save_map_timeout` must be a float (`5000.0`, not `5000`):

```bash
ros2 run nav2_map_server map_saver_cli -f ~/maps/rtabmap_2d -t /rtabmap/map \
  --ros-args -p save_map_timeout:=5000.0
```

### Viewing / commanding remotely (RViz on another PC)

Requires matching `ROS_DOMAIN_ID` on both machines and multicast not blocked on the LAN.

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch ob15_description rviz_only.launch.py
```

In RViz: **Fixed Frame** must be `map` (already the saved default in `ob15.rviz`) for
"2D Pose Estimate" / "2D Nav Goal" clicks to publish real map coordinates instead of
self-referential `base_link`-relative ones. Add the Nav2 panel once via
**Panels → Add New Panel → nav2_rviz_plugins → Navigation 2** for pause/resume/cancel
controls and BT status; add `Path` displays on `/plan` and `/local_plan` to see planned
routes.

Sending a goal from the command line (useful for testing exact coordinates before saving
a zone — `orientation.z`/`w` encode yaw as a quaternion):

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: 'map'}, pose: {position: {x: 1.5, y: 0.5, z: 0.0}, orientation: {z: 0.0, w: 1.0}}}}"
```

Named task zones (`robot_zones` package — populate real poses in
`robot_zones/config/apartment_zones.yaml` by driving to each location and reading
`/amcl_pose` or `/odometry/filtered`):

```bash
ros2 service call /zone_server/get_zone robot_zones_msgs/srv/GetZone "{name: 'packing_station'}"
```

### Syncing this workspace to another PC

```bash
rsync -avz --delete \
  --exclude 'build/' --exclude 'install/' --exclude 'log/' \
  /home/jetson/ros2_ws/src/ \
  <REMOTE_USER>@<REMOTE_HOST>:/home/<REMOTE_USER>/ros2_ws/src/
```
```bash
rsync -avz --delete \
  --exclude 'build/' --exclude 'install/' --exclude 'log/' \
  /home/jetson/ros2_ws/src/ \
  <REMOTE_USER>@<REMOTE_HOST>:/home/<REMOTE_USER>/ros2_ws/src/
```

Then on the remote machine (rebuild only actually needed if a C++ package changed):

```bash
cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash
```

### Diagnostics

Check for orphaned processes left behind by a hard Ctrl-C / crash (a recurring cause of
CPU overload, servo-bus contention, and RealSense USB instability — kill any found before
relaunching):

```bash
ps -eo pid,ppid,etimes,pcpu,cmd | awk '$2==1' | grep -iE \
  "realsense|bno055|kiwi_drive|joint_state|cmd_vel_limiter|static_transform|depth_to_scan" \
  | grep -v grep
uptime   # load average should stay well under the core count (6 on Orin Nano)
```

RealSense USB disconnect/reset loop (`Disable of device-initiated U1/U2 failed` →
`reset SuperSpeed USB device` → `USB disconnect` in `journalctl -k`): disable USB
autosuspend for the D435i (`idVendor=8086 idProduct=0b3a`) via udev rule
(`/etc/udev/rules.d/99-realsense-no-autosuspend.rules`):

```bash
echo on | sudo tee /sys/bus/usb/devices/<bus-port>/power/control   # one-shot check
cat /sys/bus/usb/devices/<bus-port>/power/control                 # should read "on", not "auto"
```

BNO055 I2C presence check (`i2cdetect`'s default quick-write probe silently skips some
address ranges — force a real read):

```bash
i2cget -y 7 0x28 0x00   # should return 0xa0 (BNO055 chip ID)
```

AddressSanitizer rebuild for a suspected memory bug in a C++ package (apply via colcon
flags, not permanent CMakeLists.txt changes):

```bash
rm -rf build/<pkg> install/<pkg>
colcon build --packages-select <pkg> --cmake-args \
  -DCMAKE_CXX_FLAGS="-fsanitize=address -fno-omit-frame-pointer -g -O1" \
  -DCMAKE_EXE_LINKER_FLAGS="-fsanitize=address"
```
