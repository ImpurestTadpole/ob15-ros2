# Bob-1 — build & hardware setup

Holonomic **kiwi-drive** robot: three Feetech STS3215 wheels at 120°, **LD06** LiDAR, optional **Intel RealSense D435i**, ROS 2 **Humble**.

```
         +y
          |
 wheel_3  +──── +x     wheel_1 (120°) / wheel_2 (240°)
 (rear 0°)

base_link → wheels, lidar_Link (LD06), realsense_Link (D435i)
```

**TF chain (conceptual):** `map` → `odom` → `base_link`. Who publishes `map→odom` depends on the mode (SLAM, AMCL, or RTAB-Map) — see [RUNNING.md](RUNNING.md).

---

## Prerequisites

**Platform:** Ubuntu 22.04 (x86 dev PC or Jetson aarch64).

Install ROS 2 Humble (desktop or ros-base) plus system deps you will need at runtime:

- `nav2-bringup`, `slam-toolbox`, `robot-state-publisher`, `joy`, teleop packages
- For RealSense: **librealsense** (Intel / JetPack docs), then `realsense2_camera` from apt or build `realsense-ros` from source (`ros2-development` branch in this workspace)

Optional for 3D mapping (install when needed):

```bash
sudo apt install ros-humble-rtabmap-launch ros-humble-rtabmap-ros
```

---

## Workspace layout

Clone / place dependencies as siblings under `~/ros2_ws/src/` (adjust names to your forks):

| Package | Role |
|---------|------|
| `bob_1` | This package — URDF, bringup, Nav2, SLAM, teleop |
| `sts3215_control` | Feetech STS3215 wheel driver |
| `SCServo_Linux` | Feetech SDK (dependency of sts3215) |
| `ldlidar_stl_ros2` | LD06 LiDAR driver |
| `realsense-ros` | Intel RealSense (optional) |
| `bno055` | Onboard IMU (optional, Jetson) — confirmed hardware is a BNO055 (I2C bus 7, addr 0x28), not the previously-assumed ICM-20948 |

---

## Build

Every fresh shell before building or running nodes:

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
```

Install declared dependencies and build:

```bash
rosdep update && rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-up-to bob_1
source install/setup.bash   # add to ~/.bashrc on this machine
```

On a **second PC** used only for RViz, build at least `bob_1` so share files (e.g. `bob_1_slam.rviz`) install correctly:

```bash
cd ~/ros2_ws && colcon build --packages-select bob_1 && source install/setup.bash
```

---

## One-time hardware setup

| Task | Notes |
|------|--------|
| STS3215 udev | Copy `sts3215_control/rules/99-sts3215.rules` → `/etc/udev/rules.d/`, reload udev; device often `/dev/sts_servos` or `/dev/ttyACM*` |
| Motor IDs | `ros2 run sts3215_control scan_motors /dev/ttyACM0 1000000` → align with `config/motors.yaml` |
| LD06 serial | Bringup default `lidar_port:=/dev/ttyTHS1` (Jetson UART); USB adapters usually `/dev/ttyUSB0` |
| RealSense | Single camera needs no serial; multiple cameras: `rs-enumerate-devices` → `realsense_serial:=…` |
| RTAB-Map maps dir | `mkdir -p ~/ros_maps` (database path defaults to `~/ros_maps/rtabmap_bob1.db` when using RTAB-Map) |

---

## Config files (tuning reference)

| File | Purpose |
|------|---------|
| `config/motors.yaml` | Servo IDs, directions, serial device |
| `config/kinematics.yaml` | Wheel geometry, teleop limits, kiwi parameters |
| `config/nav2_params.yaml` | Holonomic DWB, costmaps, AMCL |
| `config/slam_toolbox.yaml` | 2D LiDAR SLAM parameters |
| `config/robot_localization.yaml` | EKF (used by `imu.launch` from `robot.launch` when `use_imu`, default true) |
| `config/realsense_pc_on.yaml` / `realsense_pc_off.yaml` | RealSense NEON point cloud (pc_on: rgbd off for stable `/depth/color/points`) vs lighter mode |
| `config/bob_1_slam.rviz` | RViz layout (installed to share) |

---

## URDF-only check (no hardware)

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch bob_1 display.launch.py
```

---

## License

BSD — see `package.xml`.
