# External dependencies

This repository holds only OB15's own packages. The third-party drivers below are separate Git
repositories that live inside `src/` on the robot but are **not** part of this repository
(`.gitignore` excludes them). Seven are pinned to an upstream commit; six of those carry one OB15
change, stored here as a patch.

`scripts/fetch_deps.sh` recreates all of them: it clones each upstream repo, checks out the base
commit below and applies `third_party_patches/<name>.patch` as one commit. Run it on a fresh clone
before `colcon build`.

| Package (path under `src/`) | Upstream | Base commit | OB15 change |
|---|---|---|---|
| `bno055` | https://github.com/flynneva/bno055 | `45e1ff1` | `bno055.patch` |
| `pinc_open_driver` | https://github.com/CNURobotics/pinc_open_driver | `09fbd74` | `pinc_open_driver.patch` (includes a new finger mesh, a binary diff) |
| `realsense-ros` | https://github.com/realsenseai/realsense-ros | `6d87b07` (ros2-master, 4.57.7) | `realsense-ros.patch` (local changes and notes) |
| `ldlidar_stl_ros2` | https://github.com/ldrobotSensorTeam/ldlidar_stl_ros2 | `bf668a8` | `ldlidar_stl_ros2.patch` |
| `SCServo_Linux` | https://github.com/adityakamath/SCServo_Linux | `6724600` | `SCServo_Linux.patch` (exclusive bus lock with `flock` and `TIOCEXCL`, safe `read()` error handling) |
| `archive/ros2_icm20948` | https://github.com/norlab-ulaval/ros2_icm20948 | `5af0f48` | `ros2_icm20948.patch` (alternate IMU driver, archived) |
| `archive/m-explore-ros2` | https://github.com/robo-friends/m-explore-ros2 | `326cf8a` | none. It is never built (`COLCON_IGNORE`) and is not wired in |

Full 40-character commits are in `scripts/fetch_deps.sh`.

## Why patches

Before this repository existed, the robot's tree recorded each driver as a Git gitlink pointing at
a local `ob15-local` commit that exists only on the Jetson (no `.gitmodules`, not on any remote).
A clone could not have resolved those links. The patches are the same commits exported with
`git format-patch`, so the result is reproducible from public upstream sources.

The Jetson's working copies of these drivers may also hold build output (`build/`, `install/`,
`log/`) and compiled examples (SCServo `examples/SMS_STS/Ping/Ping`). Those are not exported.

## System dependencies (not in this repository)

- `ros-humble-foxglove-bridge` (apt) for `ob15_foxglove`: `sudo apt install ros-humble-foxglove-bridge`.

- Ubuntu 22.04 (JetPack) and ROS 2 Humble, Python 3.10. The tests run with the system Python plus `source /opt/ros/humble/setup.bash`.
- ROS packages from apt: Nav2, `slam_toolbox`, `robot_localization`, `ros2_control` / `ros2_controllers`, `xacro`, `rviz2`,
  `ros-humble-spatio-temporal-voxel-layer` (STVL, the 3D local costmap; the runbook says Nav2's VoxelLayer is the fallback),
  and MoveIt 2 for `ob15_moveit_config`. `NAV_RUNBOOK.md` section 0 has the install lines.
- Python: `numpy`, `scipy`, `PyYAML`, `Pillow`, `pytest`.
- Hardware access: udev rules for the two Feetech bus adapters, lidar and IMU (`ob15_description/scripts/setup_udev.sh`).
- LeRobot, a separate project, runs the manipulation policies. `ob15_mission` and `robot_lerobot_bridge` call it.
  `ob15_mission/config/policies.yaml` names the policy-server endpoint (a PC on the LAN; the host comes from the `OB15_POLICY_HOST` environment variable, see `ob15_mission/README.md`).

This list comes from the imports, `package.xml` files and NAV_RUNBOOK, not from a clean-machine install. A build from scratch
has not been tried; treat missing packages as expected and add them here.

## Site data that is not in the repository

The apartment lidar maps, costmap filter masks and the 3D scan (`apartment_scan_reference/`, `src/robot_zones/maps/`) were removed
before publication. See the "Maps" section of the README for the launch arguments that work without them.
