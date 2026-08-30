# Bob-1

ROS 2 **Humble** package for a holonomic **kiwi-drive** robot: three **Feetech STS3215** wheels, **LD06** 2D LiDAR, optional **Intel RealSense D435i**, and **ICM-20948 + EKF** for fused odometry (**enabled by default** in `robot.launch.py`; disable only without hardware).

| Document | Contents |
|----------|----------|
| **[SETUP.md](SETUP.md)** | Workspace deps, **build** (`colcon`), udev, motors/LiDAR/camera one-time setup, config file index |
| **[RUNNING.md](RUNNING.md)** | **Commands**: 2D mapping, 3D (RTAB-Map), saving maps, autonomous navigation on a saved map, bringup variants, teleop, diagnostics |

Deep-dive troubleshooting (RViz on PC1, AMCL, chrony, QoS): **`launch/README.txt`**

---

## Quick start (after setup)

```bash
source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash
ros2 launch bob_1 bringup.launch.py
```

- **2D map + Nav2 SLAM:** default bringup with `use_rtabmap:=false` (see RUNNING.md §1).  
- **3D mapping (RTAB-Map):** `use_rtabmap:=true` (see RUNNING.md §2).  
- **Navigate on a saved 2D map:** `map_mode:=localize map:=...` (RUNNING.md §1b).

---

## License

BSD — see `package.xml`.
