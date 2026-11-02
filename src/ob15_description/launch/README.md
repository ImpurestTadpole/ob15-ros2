# ob15_description launch files

**Start here:** `nav_bringup.launch.py` (Jetson). With no arguments it brings up the
current working configuration:

```bash
ros2 launch ob15_description nav_bringup.launch.py
ros2 run ob15_description check_stack.py      # ~40 s later, in a second terminal
```

Default = wheels + LD06 + RealSense + Nav2 in **localize** mode (AMCL) on the apartment
map from `robot_zones/maps/`, full-height planning map, keepout + speed masks,
`imu_type:=none` (BNO055 is off the I2C bus; safety_monitor uses the RealSense IMU).
AMCL starts at (0, 0) -- set the real pose with RViz **2D Pose Estimate** (Fixed Frame `map`).

## Entry points (run these)

| File | Where | What |
|---|---|---|
| `nav_bringup.launch.py` | Jetson | **Base + sensors + Nav2 + safety.** The working default. |
| `bringup.launch.py` | Jetson | Arms / head / gantry / grippers (ros2_control). Run alongside nav_bringup. |
| `full_bringup.launch.py` | Jetson | nav_bringup + bringup in one command. |
| `rviz_only.launch.py` | PC | RViz viewer for the running robot. Starts nothing else. |
| `teleop_joy.launch.py` | Jetson | Wired Xbox controller (through the safety limiter). |
| `auto_map.launch.py` | Jetson | Unattended wander for mapping; needs nav_bringup `map_mode:=slam` running. |
| `display.launch.py` | PC | URDF/mesh preview with sliders. **Never** while the real robot is running -- it publishes its own `/tf` and `/joint_states`. |

## Included by the above (don't run directly)

| File | Included by |
|---|---|
| `robot_nav.launch.py` | nav_bringup, full_bringup, rtabmap_mapping, moveit_live -- wheels, lidar, RealSense, IMU/EKF, TF |
| `navigation.launch.py` | nav_bringup -- map_server/AMCL or slam_toolbox, planner, controller, BT, costmap filters |
| `imu_bno055.launch.py`, `imu_icm20948.launch.py` | robot_nav (`imu_type:=bno055` / `icm20948`) |
| `rtabmap_mapping.launch.py` | nav_bringup `use_rtabmap:=true` |

## Common variations

```bash
# Build a new map instead of using the apartment map
ros2 launch ob15_description nav_bringup.launch.py map_mode:=slam
# Sensors only, no Nav2
ros2 launch ob15_description nav_bringup.launch.py launch_navigation:=false
# BNO055 back on the bus
ros2 launch ob15_description nav_bringup.launch.py imu_type:=bno055
# No IMU at all (camera unplugged): disables the stale-IMU E-stop
ros2 launch ob15_description nav_bringup.launch.py use_realsense:=false
# Clear a latched E-stop
ros2 service call /safety_monitor/reset_estop std_srvs/srv/Trigger
```

Map paths must be full paths; a missing file now stops the launch with an error
instead of starting Nav2 without a map.

Archived: ROS 1 XML `display.launch` / `gazebo.launch` (referenced a non-existent
`ob15_v3.4.0` package) are in `../archive/launch_ros1/`.
