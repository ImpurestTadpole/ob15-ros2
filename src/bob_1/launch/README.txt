bob_1/launch — entry points (ROS 2 Humble)
==========================================

Autonomous navigation (Jetson, typical)
---------------------------------------
One terminal — hardware + SLAM + Nav2:

  source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash
  ros2 launch bob_1 bringup.launch.py

Check Nav2 is up (controller active):

  ros2 lifecycle get /controller_server
  ros2 topic echo /cmd_vel --once

Verify depth scan (RealSense → 2D LaserScan for Nav2 obstacle avoidance):

  ros2 topic hz /depth_scan       # should run at ~15 Hz when camera is up

Verify depth point cloud (feeds Nav2 local VoxelLayer when realsense_pointcloud:=true):

  ros2 topic hz /camera/camera/depth/color/points

RViz on PC1 — ALL of the following are required for displays to work:
-----------------------------------------------------------------------
**Never** run `ros2 launch bob_1 slam.launch.py` (or `slam.launch.py rviz:=true`) on the laptop
while the robot runs on the Jetson. That starts **slam_toolbox on the PC**; `/scan` is stamped
with Jetson time but SLAM and RViz use the PC clock → **no / map**, TF extrapolation, and
"Message Filter dropping message … lidar_Link".  SLAM must run **on the Jetson** next to the
sensors; the PC runs **visualization only**:

  ros2 launch bob_1 rviz_slam.launch.py

  • `bob_1_slam.rviz` disables the **live** RealSense `PointCloud2` by default on remote PCs
    (reduces "timestamp … earlier than transform cache" on `camera_depth_optical_frame` when
    chrony is not perfect). Enable that display in RViz after clocks match; use **RTAB-Map
    cloud_map** for the global 3D view.

Split mapping (Jetson headless): Jetson terminal 1 `bringup.launch.py launch_navigation:=false`,
Jetson terminal 2 `slam.launch.py` (no rviz), PC `rviz_slam.launch.py`. Or one Jetson command:
`bringup.launch.py` (default includes slam_toolbox + Nav2) and PC still uses `rviz_slam.launch.py` only.

Also on PC1:
  • Build and source bob_1 (rviz config comes from install/share; stale builds show empty displays):

     cd ~/ros2_ws
     colcon build --packages-select bob_1
     source install/setup.bash
     ros2 launch bob_1 rviz_slam.launch.py

  • Same ROS_DOMAIN_ID on BOTH machines (export ROS_DOMAIN_ID=0 by default).

  • Sync clocks with chrony — see Troubleshooting section below.

  • Wired Ethernet between PC1 and Jetson is strongly recommended.
    Wi-Fi adds DDS jitter that shifts the scan overlay AND makes the
    PointCloud2 (~8 MB/s at 424x240@15Hz) drop frames.
    To save bandwidth over Wi-Fi, disable the heavy PointCloud2:
      ros2 launch bob_1 bringup.launch.py realsense_pointcloud:=false
    (The lighter /depth_scan LaserScan — ~2 KB/s — still works for Nav2.)

What each display shows in bob_1_slam.rviz:
   White scan    (/scan)                   LD06 LiDAR — 360° ring
   Orange scan   (/depth_scan)             RealSense depth → 2D LaserScan (~87° forward)
   Blue cloud    (/camera/camera/depth/color/points) RealSense — RGB-colored when NEON PC on
   Camera (RGB)  (/camera/camera/color/image_raw)    Enable this Image panel for raw RGB on PC1
   Grey map      (/map)                    SLAM map from slam_toolbox
   Costmap overlay (/global_costmap/costmap, /local_costmap/costmap)  Nav2
   Red path      (/plan)                   Nav2 global plan
   Blue path     (/local_plan)             Nav2 local trajectory

RGB + “RGBD” on PC1:
   • RViz Image uses sensor_msgs/Image — subscribe to /camera/camera/color/image_raw (RGB) and
     optionally /camera/camera/aligned_depth_to_color/image_raw for aligned depth visualization.
   • realsense_pc_on.yaml sets enable_rgbd false (PointCloud2 stability); to get /camera/camera/rgbd,
     set enable_rgbd: true in a copy of that YAML or extend rs_launch args — RViz has no built-in
     RGBD panel; use two Image displays or rqt_image_view.

RTAB-Map 3D mapping (RGB-D + /scan, wheel /odom) — do not run with slam_toolbox at the same time
-----------------------------------------------------------------------------------------------
Install:  sudo apt install ros-humble-rtabmap-launch ros-humble-rtabmap-ros

  mkdir -p ~/ros_maps

**Option A — integrated bringup (recommended):** robot + lidar + camera + RTAB-Map; Nav2 SLAM auto-skipped.

  ros2 launch bob_1 bringup.launch.py use_rtabmap:=true launch_navigation:=true rtabmap_viz:=false

  • Forces realsense_pc_on (NEON PointCloud2) unless rtabmap_sync_realsense:=false.
  • With default map_mode:=slam and no saved map, navigation.launch is skipped (RTAB-Map owns map→odom).

**Option B — two terminals (manual):**

  # Jetson T1 — base + sensors only (avoids duplicate map→odom from slam_toolbox/Nav2)
  ros2 launch bob_1 bringup.launch.py launch_navigation:=false

  # Jetson T2 — RTAB-Map only
  ros2 launch bob_1 rtabmap_mapping.launch.py rtabmap_viz:=false

Optional: clear DB each run:

  ros2 launch bob_1 bringup.launch.py use_rtabmap:=true rtabmap_args:='--delete_db_on_start'

2D grid export (Nav2-style yaml/pgm) from RTAB-Map (see also realsense-ros/guide.md):

  ros2 run nav2_map_server map_saver_cli -f ~/maps/rtabmap_2d -t /rtabmap/map --ros-args \\
    -p save_map_timeout:=10000

---

Saved map + AMCL (living_room on Jetson)
-----------------------------------------
  source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash
  ros2 launch bob_1 bringup.launch.py \
    map_mode:=localize \
    map:=/home/jetson/maps/living_room.yaml \
    use_imu:=true

You can omit map_mode:=localize when map:=… is set — navigation auto-switches to AMCL.

Local costmap uses a VoxelLayer: /scan + RealSense PointCloud2 + /depth_scan. If the camera
is off, use use_realsense:=false (Nav2 strips depth sources so costmaps do not stall).

RViz on PC1 (same ROS_DOMAIN_ID, chrony):  ros2 launch bob_1 rviz_slam.launch.py
Then use "2D Pose Estimate" on the map, then Nav2 goal / 2D Goal Pose.

---

Saved map + AMCL (generic path)
--------------------------------
  ros2 launch bob_1 bringup.launch.py \
    map_mode:=localize map:=$HOME/maps/my_map.yaml

Intel rs_launch.py may print yellow “Parameter X is not supported” lines for map_mode, motors_config,
etc. Those come from the RealSense launch file scanning the whole ROS launch context; they are
noise and do not mean the camera ignored depth/pointcloud settings.

Tune dock pose if needed: amcl_initial_x:=… amcl_initial_y:=… amcl_initial_yaw:=…

---

Hardware only / Nav in another terminal
---------------------------------------
  ros2 launch bob_1 bringup.launch.py launch_navigation:=false
  ros2 launch bob_1 navigation.launch.py

---

Why "AMCL map" looks different / why AMCL seems missing
---------------------------------------------------------
map_mode:=slam (DEFAULT): slam_toolbox builds /map AND localizes simultaneously.
  No AMCL is started.  The /map in RViz IS the slam_toolbox occupancy grid.
  It looks identical to an AMCL map (grey/black/white occupancy format).

map_mode:=localize: map_server loads a saved .yaml map; AMCL localizes on it.

If /map is blank in RViz (or flashes then vanishes):
  1. **Someone must publish /map** — either slam_toolbox (SLAM) or map_server (localize). With
     `bringup.launch.py launch_navigation:=false` there is **no /map** until you start
     `slam.launch.py` **on the Jetson** (not on PC1). On the PC run **only** `rviz_slam.launch.py`.
  2. PC1: `ros2 topic info /map -v` — **Publisher count ≥ 1** (Jetson `slam_toolbox` while SLAM runs).
     **`ros2 topic hz /map` is misleading for `/map`**: the grid is **latched** (transient local), while
     `hz` uses a default subscription that often **never receives** those messages → “not published yet”.
     Check the stream instead with:
       ros2 topic echo /map --once --qos-durability transient_local --qos-reliability reliable
     Jetson and PC1 must share the same **`ROS_DOMAIN_ID`** or the PC never sees the Jetson publisher.
  3. **Start order on Jetson:** run `bringup.launch.py` **first**, wait until `/scan` is steady, **then**
     `slam.launch.py`. If SLAM starts before lidar/odom, scans are dropped and `/map` may not appear.
  4. Displays → **Map** → tick **Enabled**; topic **/map**; Fixed Frame **map** (bob_1_slam.rviz).
  5. Wait a few seconds after SLAM starts for the first grid; drive a short distance if it stays
     tiny — slam_toolbox grows the map as you move.
  6. Rebuild bob_1 on PC1 so RViz loads the latest `bob_1_slam.rviz`.

Sensor roles (SLAM vs obstacle avoidance)
------------------------------------------
  /scan            LD06 360 LiDAR  -> slam_toolbox map building + global costmap + local voxel
  /camera/.../points  RealSense PointCloud2 -> local VoxelLayer (3D obstacles; needs pointcloud on)
  /depth_scan      RealSense depth -> 2D LaserScan -> local VoxelLayer (fast forward slice)
  Disable cloud on Wi-Fi / CPU: realsense_pointcloud:=false (Nav2 still has /depth_scan + /scan)

Global vs local planning (always Nav2 in both modes)
------------------------------------------------------
  Global: planner_server + global_costmap -- LD06 /scan only; stable plan-space.
  Local:  controller_server (DWB) + local VoxelLayer -- /scan + PointCloud2 + /depth_scan.
---

Files
-----
bringup.launch.py       Robot + sensors + optional IMU/EKF + optional navigation.launch.py
robot.launch.py         Motors + URDF + optional lidar / RealSense (included by bringup)
navigation.launch.py    slam_toolbox OR map_server+AMCL + Nav2 core
imu.launch.py           ICM20948 + Madgwick + EKF (included when bringup use_imu:=true)
slam.launch.py          slam_toolbox only OR with_robot_and_nav:=true (robot + Nav2 + SLAM/AMCL)
display.launch.py       URDF + RViz for bench (no drivers)
rviz_slam.launch.py     RViz with bob_1_slam.rviz
teleop_keyboard.launch.py  Holonomic keyboard teleop
teleop_joy.launch.py    Joystick teleop


Troubleshooting (robot idle in RViz / TF errors / camera spam)
--------------------------------------------------------------
PC RViz: "Lookup would require extrapolation into the future" (lidar_Link → map,
base_link → odom) or "Message Filter dropping message … frame 'odom' … earlier than
all the data in the transform cache"
  • Cause: PC and Jetson disagree on time by tens of ms (or network reordering). RViz
    asks for TF at "now" on the PC; transforms are stamped with Jetson time → TF looks
    into the future or drops stale-looking messages. The LaserScan then appears shifted
    or rotated vs the map even though hardware is fine.

  Fix — sync clocks (required for consistent overlay while moving):
    Jetson:   sudo apt install chrony   # NTP to internet, or act as server for LAN
    PC1:      sudo apt install chrony
              Add to /etc/chrony/chrony.conf:   server <JETSON_IP> iburst
              sudo systemctl restart chrony
              chronyc tracking      # RMS offset ideally well under 1 ms after ~1 min
              chronyc sources -v    # verify peer reachable
    If RViz says extrapolation into the **future** (e.g. lidar_Link→map): PC1 is usually
    **ahead** of Jetson time — peer PC1 to the Jetson (line above) or point both at the same
    LAN NTP; re-open RViz after offsets settle.

  Quick sanity check (two terminals):
    ssh jetson 'date +%s.%N'
    date +%s.%N

  Also verify:  export ROS_DOMAIN_ID=0   (same integer on Jetson and PC; pick any 0–232)
                  Do not run  export ROS_DOMAIN_ID=<...>  — the shell treats < as redirection.
  for DDS jitter.

PC1: `ros2 topic info /map -v` shows **Publisher count: 0** (and `ros2 topic echo /map` never prints)
  • PC1 is not seeing the Jetson over DDS. On the **Jetson** (SSH), while `slam.launch.py` runs:
      ros2 topic info /map -v
    You want **Publisher count: 1** and **slam_toolbox**. If Jetson=1 but PC1=0, fix discovery
    (below), not map QoS.

  Checklist (both machines: source /opt/ros/humble + workspace install):
    • `echo $ROS_DOMAIN_ID` — identical (unset usually means 0 on both).
    • Ping Jetson from PC1 and PC1 from Jetson.
    • `ros2 daemon start` on PC1 after changing env. If `ros2 daemon stop` leaves **RemoteDisconnected**
      / XML-RPC errors, kill the wedged daemon: `pkill -9 -f ros2_daemon; sleep 1; ros2 daemon start`
      (see **PC1: ros2 daemon wedged** below). Use `--no-daemon` on one-off CLI commands when unsure.
    • Same RMW if you customized it (Fast DDS vs CycloneDDS).
    • Firewall / Wi‑Fi APs often block DDS multicast — try Ethernet or open UDP multicast.

  Discovery smoke test on PC1 while only Jetson runs SLAM:
      ros2 node list --no-daemon | grep slam
    If nothing appears, RViz will never receive `/map` from the robot.

PC1: ros2 daemon wedged (`RemoteDisconnected`, `ros2 topic echo` / `node list` crash)
  • The background **ros2 daemon** (XML-RPC) died or half-stopped; every `ros2` CLI that uses it
    then fails until it is reset.

  Fix (PC1):
      pkill -9 -f ros2_daemon 2>/dev/null || true
      sleep 1
      ros2 daemon start
    One-off commands without the daemon (always safe for debugging):
      ros2 topic info /map -v --no-daemon
      ros2 topic echo /map --once --qos-durability transient_local --qos-reliability reliable --no-daemon
      ros2 node list --no-daemon

  Shell typo: `~/ros2_wsexport` (missing newline) breaks `export` — use two lines:
      cd ~/ros2_ws
      export ROS_DOMAIN_ID=0

  Stack tuning (already in nav2_params.yaml): transform_tolerance aligned with AMCL (0.5 s),
  DWB slightly relaxed (0.35 s), AMCL update_min_d/a for steadier scan matching while moving.
  bob_1_slam.rviz LaserScan uses a larger message-filter queue to tolerate small jitter —
  it does not replace clock sync. If "queue is full" persists on PC1, disable the PointCloud2
  display or lower RViz frame rate; keep chrony offset sub‑ms.

RealSense: "HID Motion Sensor Failure" / IMU disabled (D435i)
  • Depth/RGB can still work; onboard IMU may be unavailable (USB/HID). Bob-1 uses
    **ICM-20948 + EKF** for fusion when use_imu:=true — you can ignore this if depth streams.

RealSense: xioctl(VIDIOC_QBUF) … No such device
  • USB disconnect / insufficient power / bad cable / bandwidth — camera dropped.

  Run without camera until hardware is stable:

    ros2 launch bob_1 bringup.launch.py use_realsense:=false realsense_pointcloud:=false

Robot creeps / moves briefly right after launch (no goal)
  • Nav2’s controller can emit small /cmd_vel while TF/costmaps activate; kiwi_drive_node
    now applies a short motion hold, deadband, and cmd_vel timeout (see kinematics.yaml).
  • Set motion_enable_delay_sec:=0 only if you need instant teleop from second zero.

RViz: map, LaserScan, and costmaps “flying” / tearing / shaking wildly
  • Almost always **two SLAM nodes** on one domain: e.g. Jetson `bringup.launch.py` (default
    includes slam_toolbox) **and** PC or second terminal `slam.launch.py`. Both publish
    `/map` and `map→odom` — Nav2 logs **StaticLayer: Resizing costmap** alternating between
    two different widths/heights.
  • **Fix:** stop the extra slam. One machine runs mapping; others use
    `rviz_slam.launch.py` only (no slam_toolbox). Check: `ros2 topic info /map` (publisher count).
  • **Headless Jetson:** `rviz:=true` in slam.launch needs a display (`qt.qpa.xcb: could not
    connect to display` otherwise). Use RViz on the laptop with `rviz_slam.launch.py`.

Nav2 goals sent but wheels don’t move
  • ros2 topic echo /cmd_vel   — non‑zero while navigating?
  • ros2 lifecycle get /controller_server   — state active?
  • controller_server crashed (exit -6): often Ctrl‑C mid‑startup or overload;
    restart bringup once Jetson CPU isn’t pegged; try use_realsense:=false.

Nav2: obstacle detection feels weak / camera obstacles ignored on the red global path
  • **Global planner (NavFn)** uses **LD06 only** on the **global costmap** — long-range,
    consistent routes. **RealSense** feeds the **local VoxelLayer** (`/depth_scan` + cloud)
    for **reactive** avoidance while DWB tracks the path.
  • **DWB** must balance collision cost vs path tracking (`BaseObstacle.scale` vs `PathDist`
    etc. in nav2_params.yaml). CPU overload (`Control loop missed`, slam_toolbox “queue full”)
    delays costmap updates — avoidance appears late or hesitant.

Nav2: planner “The goal sent to the planner is off the global costmap”
  • The goal (map frame) lies **outside** the rectangle of the loaded **static map** from
    map_server — NavFn cannot plan there. Common with a saved map that does not cover the
    whole room, or a click just **past the map edge** in RViz.

  • **living_room** example (76×70 @ 0.05 m/px, origin [-0.717, -2.24, 0] from living_room.yaml):
      x ∈ [−0.717,  3.08]   m
      y ∈ [−2.24,   1.26]   m
    A goal at (−0.87, 0.06) fails because **x < −0.717** (left of the map). Place goals
    **inside** the grey map footprint (or remap to extend coverage).

  • Bounds formula:  x ∈ [origin_x, origin_x + width_px × resolution],
                    y ∈ [origin_y, origin_y + height_px × resolution]
    (width/height are the PGM pixel dimensions, first two numbers after the P5 header.)

Nav2: planner “failed to generate a valid path” (goal still *on* the map)
  • The goal cell may be **inside** a wall, inflation, or unknown space on the **global**
    costmap (common when localization was wrong or the map is tight). Try a goal in open
    blue/white / known-free space, or fix AMCL pose first.

  • Repeated failure to the **same** coordinates (e.g. -0.56, -1.01) usually means that
    pose is **not reachable** at the planner tolerance — move the goal or clear obstacles.

AMCL: “Failed to transform initial pose in time” / extrapolation (base_link → odom)
  • RViz stamps `/initialpose` with the **PC clock**; AMCL looks up TF at that stamp. If the
    laptop is slightly **ahead** of the Jetson, TF looks into the **future**. Bringup runs
    **initial_pose_robot_time_bridge** by default (republishes with robot time). Disable only
    with `initial_pose_robot_time_bridge:=false` if you know you need the raw topic.

  • Still use **chrony** so `/scan`, RViz, and TF agree everywhere else.

SLAM map “ghost” walls / scan tilted vs map after fast turns or strafes
  • Kiwi wheels slip — wheel odom drifts; slam_toolbox is tuned to weight laser over bad
    odom (see config/slam_toolbox.yaml). Use **use_imu:=true** on bringup so the EKF fuses
    gyro rate (reduces spin error).
  • **Reset** a bad map:  `ros2 service call /slam_toolbox/reset std_srvs/srv/Empty {}`
  • Operate: slower turns and strafes while mapping; Nav2 max rotation is capped in
    nav2_params.yaml for the same reason (raise max_vel_theta if you need snappier nav after
    you have a good map).
  • If you see "Mapper FATAL … probability search" (rare on Jetson), nudge
    **minimum_travel_heading** and **minimum_travel_distance** up slightly in slam_toolbox.yaml.

SLAM / slam_toolbox: "Smear deviation … Must be between 0.005 and 0.1"
  • Karto requires correlation_search_space_smear_deviation in [0.005, 0.1].  Values above
    0.1 crash async_slam_toolbox_node at startup → no /map frame → Nav2 global_costmap fails.

Nav2 lifecycle: "failed to send response to /controller_server/change_state (timeout)"
  • Default service_call_timeout_sec=1.0 s.  DWB loads 7 critics on a Jetson under
    load in ~1.5 s → lifecycle_manager aborts bringup → controller_server never active
    → robot does not move despite receiving /cmd_vel.
  • Fixed: service_call_timeout_sec:=10.0 in navigation.launch.py.
  • Verify with: ros2 lifecycle get /controller_server   (must say "active")

RViz: robot still not moving despite a valid map
  • "2D Pose Estimate" (arrow icon with a dot — keyboard P) publishes /initialpose
    for AMCL only.  In SLAM mode it does NOTHING.
  • "Nav2 Goal" / "2D Goal Pose" (arrow icon — keyboard G) publishes /goal_pose
    and triggers actual navigation.  This is the button you want.
  • Quick verify: ros2 topic echo /goal_pose   (should show a pose when you click)

Nav2 / global_costmap: "frame map does not exist" / timeout base_link → map
  • Startup race (SLAM): slam_toolbox publishes map→odom only after /scan data arrives.
    navigation.launch.py delays Nav2 core ~4 s in map_mode:=slam so the map frame exists first.
  • If this persists forever: NO laser — check LD06 (`ros2 topic hz /scan`), lidar_port,
    use_lidar:=true, cable/port.

EKF: "Failed to meet update rate"
  • Lower ekf frequency in config/robot_localization.yaml (already tuned for Jetson)
    or reduce IMU / camera rates.
