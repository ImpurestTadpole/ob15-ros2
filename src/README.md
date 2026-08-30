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
- `archive` — old `bob_1` predecessor package, kept for reference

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
