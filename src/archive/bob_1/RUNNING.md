# Bob-1 — running the robot (operations)

Use this document after the workspace is built (see [SETUP.md](SETUP.md)).

---

## Shell setup (every new terminal)

**Jetson or PC:**

```bash
source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash
```

**Optional — RViz on a second PC** (same LAN / DDS domain):

```bash
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
```

Use the **same integer** on the Jetson (e.g. `export ROS_DOMAIN_ID=0` before bringup). Do **not** paste placeholders like `export ROS_DOMAIN_ID=<same as Jetson>` — bash treats `<` as redirection and errors with `syntax error near unexpected token newline'`.

If RViz reports **timestamp … earlier than all the data in the transform cache** on `camera_depth_optical_frame`, the PC is often **behind** Jetson time or DDS delivered the cloud late — fix **chrony**; the `rviz_slam` preset keeps the live RealSense cloud **off** by default for that reason.

Sync clocks with **chrony** when using RViz remotely (`chronyc tracking`) — see **`launch/README.txt`**.

**Odometry:** `robot.launch.py` includes **ICM-20948 + Madgwick + EKF** by default (`use_imu:=true`). Use **`use_imu:=false`** only without `ros2_icm20948` or on a bench PC.

**After editing `bob_1` Python / launch / config:**

```bash
cd ~/ros2_ws && colcon build --packages-select bob_1 --symlink-install && source install/setup.bash
```

---

## Command cheat sheet — where to run what

| Step | Machine | Command |
|------|-----------|---------|
| **A0** One-time RTAB-Map apt | **Jetson** | `sudo apt install -y ros-humble-rtabmap-launch ros-humble-rtabmap-ros` |
| **A0** Map directories | **Jetson** | `mkdir -p ~/ros_maps ~/maps` |

### Option A — 2D map only (slam_toolbox + LiDAR), then navigate

| Step | Machine | Command |
|------|-----------|---------|
| **A1** Map (SLAM + Nav2 + hardware) | **Jetson** | `ros2 launch bob_1 bringup.launch.py use_rtabmap:=false map_mode:=slam launch_navigation:=true lidar_port:=/dev/ttyTHS1` |
| **A2** Teleop while mapping | **Jetson** (2nd terminal) | `ros2 launch bob_1 teleop_keyboard.launch.py` |
| **A3** RViz (optional) | **PC** | `ros2 launch bob_1 rviz_slam.launch.py` |
| **A4** Save 2D map | **Jetson** | `ros2 run nav2_map_server map_saver_cli -f ~/maps/room_2d --ros-args -p save_map_timeout:=120.0` |
| **A5** Stop mapping (Ctrl+C), then navigate | **Jetson** | `ros2 launch bob_1 bringup.launch.py use_rtabmap:=false map_mode:=localize map:=$HOME/maps/room_2d.yaml lidar_port:=/dev/ttyTHS1` |
| **A6** Set pose + goals | **PC** (optional RViz) or Jetson | RViz: **2D Pose Estimate** → **Nav2 Goal** |

Use **`lidar_port:=/dev/ttyUSB0`** if the LD06 is on USB instead of Jetson UART.

### Option B — 3D map (RTAB-Map database), export 2D for Nav2, then navigate

Nav2 plans on a **2D** occupancy grid. The **3D** data lives in the RTAB-Map **`.db`**; you still save a **yaml/pgm** for autonomous navigation.

| Step | Machine | Command |
|------|-----------|---------|
| **B0** One-time (if not done) | **Jetson** | same as **A0** |
| **B1** Map (robot + RealSense + RTAB-Map; **Nav2 SLAM skipped** — expected) | **Jetson** | `ros2 launch bob_1 bringup.launch.py use_rtabmap:=true rtabmap_viz:=false launch_navigation:=true lidar_port:=/dev/ttyTHS1` |
| **B2** Teleop | **Jetson** (2nd terminal) | `ros2 launch bob_1 teleop_keyboard.launch.py` |
| **B3** RViz / global cloud (optional) | **PC** | `ros2 launch bob_1 rviz_slam.launch.py` — **Fixed Frame `map`**. For RTAB-Map: enable **Map (RTAB-Map /rtabmap/map)** and **RTAB-Map cloud_map (accumulated)**; the default **Map** uses `/map` (slam_toolbox only). PointCloud2 on `/camera/.../points` is the live camera, not the global map. |
| **B4** Save **2D** grid for Nav2 (while **B1** still running) | **Jetson** (another terminal) | `ros2 run nav2_map_server map_saver_cli -f ~/maps/rtabmap_2d -t /rtabmap/map --ros-args -p save_map_timeout:=10000` |
| **B5** Stop mapping (Ctrl+C); wait for DB save log | **Jetson** | — |
| **B6** Navigate on exported 2D map | **Jetson** | `ros2 launch bob_1 bringup.launch.py use_rtabmap:=false map_mode:=localize map:=$HOME/maps/rtabmap_2d.yaml lidar_port:=/dev/ttyTHS1` |
| **B7** Set pose + goals | RViz as in **A6** | |

**Artifacts:**

- 3D session: **`~/ros_maps/rtabmap_bob1.db`** (default path; override with `rtabmap_database_path:=...` on bringup).
- Nav2 map files: **`~/maps/rtabmap_2d.yaml`** + **`~/maps/rtabmap_2d.pgm`**.

If **`map_saver_cli`** on `/rtabmap/map` hangs, check QoS / topic names in **`launch/README.txt`**.

### RTAB-Map: no `/rtabmap/cloud_map` or GTSAM `Indeterminant linear system`

- **Maps only publish if something subscribes:** RTAB-Map’s `MapsManager` skips assembling `/rtabmap/cloud_map` and `/rtabmap/map` when **no subscriber** is visible on the Jetson. RViz on another PC often does not count if **DDS discovery** is broken (`ROS_DOMAIN_ID`, `ROS_LOCALHOST_ONLY`, firewall). **bringup** starts **`rtabmap_map_keepalive`** by default (`rtabmap_map_keepalive:=true`) so the robot always holds local subscriptions.
- **Topic checks:** run `ros2 topic hz /rtabmap/cloud_map` **on the Jetson** (same shell as bringup), or fix DDS so the PC joins the graph.
- **RViz:** PointCloud2 **`/rtabmap/cloud_map`**, Map **`/rtabmap/map`**, **Fixed Frame = `map`**. Match RTAB-Map’s publisher QoS on **`cloud_map`**: **Reliable** + **Transient Local** (preset `bob_1_slam.rviz` is set this way; if you add the display by hand, set QoS there or RViz may not latch the cloud). The RealSense **`/camera/.../points`** display is live camera only.
- **Graph optimizer:** `rtabmap_mapping.launch.py` appends **`--Optimizer/Strategy 1`** (**g2o**) by default. RTAB-Map’s registry is **0=TORO, 1=g2o, 2=GTSAM** — using **0** selects TORO (see `OptimizerTORO` gravity warnings and weak maps). Override with `rtabmap_optimizer_strategy:=2` only if you explicitly want GTSAM.
- **“Vertical” laser / map in RViz (Fixed Frame `map`):** often the **`map` frame is tilted** because RGB-D registration used **6DoF**. The launch file appends **`--Reg/Force3DoF true`** for a planar ground robot so **`/scan` and the grid stay level**. If you still see a wall of points, check **`lidar_LD06`** in `urdf/bob_1.urdf` (joint `rpy` vs physical mount) and `ros2 run tf2_ros tf2_echo base_link lidar_Link`.

### RTAB-Map crashes (`VWDictionary`, `Memory.cpp::addLink`, exit **-6**)

Usually means the existing **SQLite DB** no longer matches the visual vocabulary / graph state (crash mid-save, RTAB upgrade, or bad loop closures after optimization failure).

1. Stop bringup, **back up** then remove or replace the DB: `mv ~/ros_maps/rtabmap_bob1.db ~/ros_maps/rtabmap_bob1.db.bak`, **or** start once with  
   `rtabmap_args:='--delete_db_on_start'`.
2. Confirm logs show **`frame_id = base_link`** (default **`rtabmap_frame_id:=base_link`** on bringup). Mapping in **`IMU_Link`** breaks TF consistency.
3. After a clean DB run, save maps before killing the process where possible.

---

## 1. Map the room in 2D (LiDAR) — details

**2D mapping** uses **slam_toolbox** + **`/scan`** (LD06) and publishes **`/map`**.

Build the map — **Jetson:**

```bash
ros2 launch bob_1 bringup.launch.py use_rtabmap:=false map_mode:=slam launch_navigation:=true \
  lidar_port:=/dev/ttyTHS1
```

Save — **Jetson:**

```bash
ros2 run nav2_map_server map_saver_cli -f ~/maps/room_2d --ros-args -p save_map_timeout:=120.0
```

Navigate — **Jetson** (after stopping the previous launch):

```bash
ros2 launch bob_1 bringup.launch.py use_rtabmap:=false map_mode:=localize map:=$HOME/maps/room_2d.yaml \
  lidar_port:=/dev/ttyTHS1
```

---

## 2. Map the room in 3D (RealSense + RTAB-Map) — details

**3D mapping** uses the SQLite DB (default **`~/ros_maps/rtabmap_bob1.db`**) and topics such as **`/rtabmap/cloud_map`**.

Mapping session — **Jetson:**

```bash
ros2 launch bob_1 bringup.launch.py use_rtabmap:=true rtabmap_viz:=false launch_navigation:=true \
  lidar_port:=/dev/ttyTHS1
```

You should see: **`[bob_1] use_rtabmap:=true: skipping navigation.launch …`** — Nav2 is **not** started here so RTAB-Map can own **`map→odom`**. Drive with teleop; Ctrl+C cleanly to flush the DB.

Export **2D** for Nav2 — **Jetson** (mapping stack running):

```bash
ros2 run nav2_map_server map_saver_cli -f ~/maps/rtabmap_2d -t /rtabmap/map \
  --ros-args -p save_map_timeout:=10000
```

Then navigate — **Jetson:**

```bash
ros2 launch bob_1 bringup.launch.py use_rtabmap:=false map_mode:=localize map:=$HOME/maps/rtabmap_2d.yaml \
  lidar_port:=/dev/ttyTHS1
```

**RViz:** global accumulated cloud = **`/rtabmap/cloud_map`** (enable display **RTAB-Map cloud_map** in `rviz_slam`); not **`/camera/.../points`** (live frustum). 2D grid = **`/rtabmap/map`**. `bob_1_slam.rviz` defaults **Map (RTAB-Map)** to off — turn it on when `use_rtabmap:=true`.

---

## 3. Do not run 2D SLAM and RTAB-Map mapping together

Both compete for **`map→odom`**. Use **Option A** or **Option B** in separate runs; for Nav2 autonomy use **`map_mode:=localize`** with a saved **2D** yaml as in the cheat sheet.

---

## 4. Bringup reference (quick variants)

```bash
ros2 launch bob_1 bringup.launch.py use_rtabmap:=false
ros2 launch bob_1 bringup.launch.py lidar_port:=/dev/ttyUSB0 use_rtabmap:=false
ros2 launch bob_1 bringup.launch.py launch_navigation:=false
ros2 launch bob_1 bringup.launch.py use_realsense:=false use_rtabmap:=false
ros2 launch bob_1 bringup.launch.py use_imu:=false
ros2 launch bob_1 bringup.launch.py realsense_pointcloud:=false use_rtabmap:=false
```

**Navigation-only** (bringup already running without Nav2):

```bash
ros2 launch bob_1 navigation.launch.py map_mode:=slam
ros2 launch bob_1 navigation.launch.py map_mode:=localize map:=$HOME/maps/room_2d.yaml
```

**SLAM-only** (two terminals on Jetson):

```bash
ros2 launch bob_1 bringup.launch.py launch_navigation:=false
ros2 launch bob_1 slam.launch.py
```

---

## 5. Teleoperation

```bash
ros2 launch bob_1 teleop_keyboard.launch.py
ros2 launch bob_1 teleop_joy.launch.py
```

| Keys (keyboard) | Action |
|-----------------|--------|
| `w` / `s` | Forward / back |
| `Shift+A` / `Shift+D` | Strafe |
| `a`/`q`, `d`/`e` | Rotate |
| `k`, Space | Stop |

---

## 6. Diagnostics

```bash
ros2 lifecycle get /controller_server
ros2 topic hz /scan
ros2 topic hz /odom
ros2 topic hz /map
ros2 topic echo /odom --once
ros2 topic list | grep rtabmap
```

---

## 7. RealSense topics (namespace `/camera/camera/...`)

| Data | Topic (examples) |
|------|------------------|
| RGB | `/camera/camera/color/image_raw` |
| Depth | `/camera/camera/depth/image_rect_raw` |
| Aligned depth (RTAB-Map) | `/camera/camera/aligned_depth_to_color/image_raw` |
| Live point cloud | `/camera/camera/depth/color/points` |
| Depth → 2D scan (Nav2) | `/depth_scan` |

---

## 8. More help

Narrative troubleshooting (AMCL, RViz PC1, QoS, chrony): **`launch/README.txt`**.

| Topic | Role |
|-------|------|
| `/cmd_vel` | Velocity command (holonomic) |
| `/odom` | Wheel odometry (EKF owns TF when `use_imu:=true`) |
| `/scan` | LD06 |
| `/map` | 2D grid (slam_toolbox or `map_server`) |
| `/rtabmap/map`, `/rtabmap/cloud_map` | RTAB-Map outputs |
