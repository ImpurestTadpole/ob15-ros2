# Navigation, SLAM, and Odometry

Three operational modes the robot lives in: mapping (one-time), zone definition (one-time per environment), and daily navigation. This document covers the technical decisions and configurations for each.

> **Prerequisites**: Phase 2 complete (drivers + URDF working). Read `architecture.md` for the Nav2 dormancy model during policy execution.

---

## Three Stages, Three Modes

| Stage | When | Mode | Output |
|---|---|---|---|
| 1: Mapping | Once per environment | RTAB-Map mapping mode | `.db` + `.pgm` + `.yaml` |
| 2: Zone definition | Once after mapping | Manual driving + YAML | `apartment_zones.yaml` |
| 3: Daily navigation | Every session | Localization + Nav2 | Path planning + manipulation |

The same RTAB-Map runs in different configurations for stages 1 and 3. Same map server consumes the output of stage 1 in stage 3. These aren't separate systems — they're the same components in different modes.

---

## Stage 1: Initial Mapping

Run RTAB-Map in **mapping mode** (`Mem/IncrementalMemory: true`). Teleop the robot through every room with deliberate loops for loop closures.

### Launch and Workflow

```bash
ros2 launch robot_bringup mapping.launch.py
# Drive manually via joystick; aim for 30-60 minutes coverage
# Watch /rtabmap/info for loop closure events

# When done, save outputs
ros2 service call /rtabmap/save_map_2d std_srvs/srv/Empty
ros2 service call /rtabmap/save_map rtabmap_msgs/srv/SaveMap \
    "{file: '/home/robot/maps/apartment/apartment.db'}"
```

### Mapping Mode Config

```yaml
# config/rtabmap_mapping.yaml
rtabmap:
  ros__parameters:
    frame_id: base_footprint
    odom_frame_id: odom
    map_frame_id: map
    
    subscribe_depth: true
    subscribe_rgb: true
    subscribe_scan: true
    subscribe_odom: true
    
    Grid/FromDepth: false           # Use lidar for 2D occupancy
    Grid/RangeMax: "8.0"
    Grid/RayTracing: "true"
    
    Mem/IncrementalMemory: "true"   # Mapping mode
    Mem/InitWMWithAllNodes: "false"
    
    RGBD/LoopClosureReextractFeatures: "true"
    Reg/Strategy: "1"               # ICP after visual loop closure
    Reg/Force3DoF: "true"           # Planar robot
    
    database_path: "~/maps/apartment.db"
    delete_db_on_start: false
    
    approx_sync: true
    sync_queue_size: 30
```

### Output Files

```
~/maps/apartment/
├── apartment.db        # Full RTAB-Map database (graph + loop closures + features)
├── apartment.pgm       # 2D occupancy grid for Nav2
├── apartment.yaml      # Nav2 map metadata
```

The `.yaml` looks like:
```yaml
image: apartment.pgm
mode: trinary
resolution: 0.05
origin: [-2.5, -3.0, 0.0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
```

### Common Mapping Failures

- **No loop closures**: driving pattern lacks revisits. Drive figure-eights through the apartment.
- **Smeared map**: odometry drift exceeds SLAM's correction. Recalibrate EKF (Stage 2 prep).
- **Sparse features**: lighting too dim, walls too featureless. Improve lighting; add visual markers if needed.

---

## Stage 2: Zone Definition

After mapping, define zones in `apartment_zones.yaml`. The zone server consumes this for Stage 3 operations.

### Workflow

1. Open `.pgm` in image viewer alongside RViz
2. Manually drive robot to each zone location
3. Capture pose from `/tf` or `/amcl_pose`
4. Edit `apartment_zones.yaml`

### Schema

```yaml
zones:
  - name: kitchen_counter
    type: manipulation
    parking_pose:
      x: 2.34
      y: 1.10
      yaw: 0.0
    workspace_volume:
      min: [2.10, 0.85, 0.85]
      max: [2.80, 1.45, 1.10]
    lift_height_mm: 850
    head_pan_deg: 0
    head_tilt_deg: -25
    lighting:
      typical_lux: 300
      direction: overhead
    policies:
      pick: "YourUser/policy_kitchen_v3"
    expected_objects: ["mug", "plate", "bowl"]
  
  - name: charging_station        # OPTIONAL
    type: charging
    parking_pose: { x: 0.0, y: 0.0, yaw: 0.0 }
    docking_pose: { x: 0.05, y: 0.0, yaw: 0.0 }
    # No workspace_volume — no manipulation here
```

See `zone_control.md` for the zone server implementation that consumes this.

---

## Stage 3: Daily Navigation

This is the steady-state runtime. RTAB-Map in localization-only mode, Nav2 planning paths, EKF fusing three odometry sources.

### Launch

```bash
ros2 launch robot_bringup full_system.launch.py
```

### Localization Mode Config

```yaml
# config/rtabmap_localization.yaml — note the differences from mapping
rtabmap:
  ros__parameters:
    # ... same frames and subscribers as mapping ...
    
    # KEY DIFFERENCES:
    Mem/IncrementalMemory: "false"  # No new nodes added
    Mem/InitWMWithAllNodes: "true"  # Load full map for matching
    
    database_path: "~/maps/apartment.db"
    delete_db_on_start: false       # Read-only
```

### Nav2 Costmap Layers

```yaml
# config/nav2_params.yaml — global_costmap and local_costmap
global_costmap:
  ros__parameters:
    plugins: ["static_layer", "obstacle_layer", "voxel_layer", "inflation_layer"]
    
    static_layer:
      plugin: "nav2_costmap_2d::StaticLayer"
      map_subscribe_transient_local: true
    
    obstacle_layer:
      plugin: "nav2_costmap_2d::ObstacleLayer"
      observation_sources: lidar
      lidar:
        topic: /scan
        sensor_frame: lidar_link
        data_type: "LaserScan"
        marking: true
        clearing: true
        max_obstacle_height: 2.0
    
    voxel_layer:
      plugin: "nav2_costmap_2d::VoxelLayer"
      observation_sources: depth
      depth:
        topic: /camera/depth/color/points
        sensor_frame: camera_depth_optical_frame
        data_type: "PointCloud2"
        marking: true
        clearing: true
        max_obstacle_height: 1.8
        min_obstacle_height: 0.05   # Above floor noise band
        voxel_min_points: 2
    
    inflation_layer:
      plugin: "nav2_costmap_2d::InflationLayer"
      cost_scaling_factor: 3.0
      inflation_radius: 0.45        # Tune for your footprint
```

### Nav2 During Policy Execution

Per `architecture.md`, Nav2 is **dormant** during policy execution. The bridge cancels active goals, publishes `/cmd_vel` directly. Nav2 resumes when policy ends.

The costmap layers above protect navigation phases only. They do not constrain the policy.

---

## Odometry Fusion: Three Sources

| Source | Strengths | Weaknesses | What to fuse |
|---|---|---|---|
| Wheel encoders | Linear motion, reliable | Slip on smooth floors | Linear velocities (vx, vy) |
| ICM20948 IMU | Rotation, fast updates | Drift on linear motion | Yaw + angular velocity + accel |
| D435i visual-inertial | Drift correction, recovery | Computational cost, featureless areas fail | Absolute pose corrections |

### EKF Configuration

```yaml
# config/ekf.yaml
ekf_filter_node:
  ros__parameters:
    frequency: 30.0
    two_d_mode: true                # Planar robot
    publish_tf: true
    odom_frame: odom
    base_link_frame: base_footprint
    world_frame: odom
    
    # Wheel odometry: trust LINEAR velocity only
    odom0: /wheel_odom
    odom0_config: [false, false, false,    # x, y, z position - drifts
                   false, false, false,    # roll, pitch, yaw - drifts
                   true,  true,  false,    # vx, vy - reliable short-term
                   false, false, false,
                   false, false, false]
    
    # ICM20948 IMU: trust ROTATION
    imu0: /imu/data
    imu0_config: [false, false, false,
                  false, false, true,      # yaw - mag-fused
                  false, false, false,
                  false, false, true,      # yaw rate
                  true,  true,  false]     # linear accel
    imu0_remove_gravitational_acceleration: true
    
    # Visual-inertial: CORRECTIONS
    odom1: /rtabmap/odom
    odom1_config: [true,  true,  false,    # xy position - drift-corrected
                   false, false, true,     # yaw - drift-corrected
                   false, false, false,
                   false, false, false,
                   false, false, false]
```

**Critical rule**: trust velocities from wheel/IMU, positions only from visual-inertial. Multiple absolute-position sources fight each other.

### IMU Calibration Notes

The ICM20948 needs:

- **Gyro bias zeroing**: 30 seconds stationary at startup; driver averages and subtracts
- **Magnetometer hard/soft iron calibration**: figure-8 motion during setup
- **Mounting orientation**: declared in URDF, not driver code

If your apartment has high magnetic noise (large appliances, electronics), disable magnetometer fusion:

```python
# imu_filter_madgwick params
use_mag: false
```

You lose absolute yaw reference but gain stability.

---

## ROS2 Graph During Daily Navigation

```
Hardware drivers:
├── wheel_odom_node       → /wheel_odom
├── icm20948_driver       → /imu/data_raw
├── ldlidar_node          → /scan
└── realsense_node        → /camera/{color,depth}/...

Filters and SLAM:
├── imu_filter_madgwick   → /imu/data (with orientation)
├── robot_localization    → /odom, TF: odom→base_footprint
└── rtabmap (localization) → TF: map→odom

Navigation:
├── map_server            → /map (from apartment.pgm)
├── nav2 stack            → /cmd_vel (when active)
└── base_driver           → wheel motors

Your additions:
├── zone_server           → ROS2 services
├── workspace_check       → ROS2 service
└── skill_executor (BT)
```

**TF tree** (single publisher per transform):

```
map (RTAB-Map)
 └─ odom (robot_localization)
     └─ base_footprint (URDF)
         └─ base_link
             ├─ wheels, lidar_link, imu_link
             └─ lift_link → arm bases, head, cameras
```

If two nodes publish the same transform, the tree fragments. Use `view_frames` to verify.

---

## Compute Budget on Jetson Orin Nano 8GB

| Component | CPU | RAM |
|---|---|---|
| RTAB-Map (localization mode) | ~15% | 1.5GB |
| Nav2 stack | ~10% | 500MB |
| EKF | ~3% | minimal |
| realsense2_camera | ~15% | 300MB |
| ldlidar driver | ~2% | minimal |
| IMU driver + filter | ~2% | minimal |
| Custom nodes (bridge, BT, zones) | ~10% | varies |
| **Total** | **~60%** | **~3GB** |

Comfortable margin on Orin Nano. Mapping mode (Stage 1) is ~2x heavier — run mapping briefly, then switch to localization-only.

**Don't** run MolmoAct2 or any policy inference on the Jetson — that's the 3090 Ti's job. Bridge keeps Jetson load light.

**Optimization levers** if CPU saturates:
1. Lower camera resolution to 640×480 (don't go below — RealSense doesn't enjoy it)
2. Reduce RTAB-Map `Vis/MaxFeatures` from 4000 to 1000
3. Disable RTAB-Map point cloud generation if unused
4. Drop magnetometer fusion (saves ~2% CPU)

---

## Failure Modes to Plan For

**Localization loss in featureless rooms**: RTAB-Map can't match. Mitigation: pause Nav2 when confidence drops below threshold; require manual recovery.

**Glass surfaces invisible to lidar**: LD06 sees through glass. Mitigation: mark in `.pgm` manually as obstacles.

**Magnetometer interference**: appliances corrupt readings. Mitigation: disable magnetometer fusion.

**Wheel slip on hard floors**: wheel encoders report motion that didn't happen. Mitigation: visual odometry corrects, but reduce wheel encoder weight in EKF.

**IMU thermal drift**: gyro bias changes as chip warms. Mitigation: re-zero gyro periodically when stationary.

**Map corruption on power loss**: `.db` corrupted during save. Mitigation: keep backup `.db`, don't update production database during experiments.

---

## Recommended Setup Order

If starting from a Phase 2 (drivers working) state:

1. **Verify wheel + IMU EKF in isolation** — drive manually, watch `odom → base_footprint`
2. **Lidar-only SLAM (slam_toolbox)** as a sanity check on one room
3. **Add D435i, switch to RTAB-Map mapping mode**
4. **Map the full apartment**, save outputs
5. **Switch to localization-only mode**, verify relocalization from random pose
6. **Configure Nav2 with the saved map**, test point-to-point navigation
7. **Define zones**, validate parking poses
8. **Then** layer on skill executor, bridge, etc.

Each step is independently testable. When something breaks, you know which addition broke it.

---

## Verification Gates

Phase 3 Definition of Done:

- [ ] RTAB-Map produces coherent map covering full apartment (Gate 3.2)
- [ ] Localization succeeds from random starting pose 9/10 trials (Gate 3.3)
- [ ] Robot navigates point-to-point <10cm error in 8/10 trials (Gate 3.4)
- [ ] Costmap updates with dynamic obstacles (Gate 3.5)
- [ ] EKF produces stable transform with all three sources fused

See `verification_gates.md` for the full test procedures.
