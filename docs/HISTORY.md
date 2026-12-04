# What was built, and what it taught us

A dated account of the repository's history, reconstructed from the commit messages (hashes in brackets; `git show <hash>` has
the details). Dates are commit dates. Numbers (tolerances, calibration factors, test counts) are the ones the commits report.
Where something is not yet verified on the robot, it says so.

## Before 2026-12-03

- **2026-08-30** `0484bf3`: the workspace's repository is created (the first commit also tracked colcon build output, removed later).
- **2026-09-28**: MoveIt/RViz against the live robot (`moveit_live.launch.py`), `rviz_only.launch.py` for a remote viewer, a planner crash
  fixed by sizing the global costmap, and a safety bypass closed: the behavior server's `cmd_vel` now goes through `cmd_vel_limiter` (`d37ac3f`).
- **2026-11-02**: apartment map, zones and costmap filters (`5b288b8`); the nested driver repos are pinned at local `ob15-local`
  commits (`375e9f3`); build output and bytecode stop being tracked (`fda7c75`).

## 2026-12-03: bring-up, tip-over limits, first missions

**Hardware bring-up and tip-over** (`8081bbd`, verified on the robot 2026-12-02). OB15 fell over during a Nav2 run. It is tall on a
support radius of about 0.055 m and tips near 1.1 m/s², so acceleration and deceleration limits were cut to 0.25–0.3 m/s² in the
smoother, `cmd_vel_limiter` and the wheel-servo ramp (`default_acc` 120 to 40). The same commit fixed the bus-2 adapter serial and the
head-tilt direction (checked against the D435i accelerometer), replaced the 0.15 m footprint circle with a polygon that covers the
stowed arms, made SLAM mode use a 10 x 10 m rolling global costmap (the planner crashed outside the map), and added
`cloud_self_filter.py`, which removes the robot's own arms from the head-camera cloud (they had left a 15 s phantom-obstacle trail).
DWB was replaced by MPPI (Omni) because DWB turned the base during strafes and stalled on small yaw corrections.

**Missions** (`8b89e01`). `ob15_mission` runs task graphs: drive to a station, hand the serial buses and the camera to a LeRobot policy,
take them back, drive to the next. It refuses to move unless both arms are stowed, and resends a goal once if the base ended more than
8 cm or 6 degrees off. Verified: a two-lap loop, 10/10 subtasks, every station within 4.5 cm and 4 degrees.

**Forward-only navigation and autonomous mapping** (`3b78fa3`). The controller became Regulated Pure Pursuit: forward only, turning in
place, never reversing or strafing. The lidar's rear 170 degrees are blocked by the chassis and it sees the sides only 13 cm up, so MPPI's
reversing and strafing hit obstacles during exploration. The new `explore` node finds frontiers, chooses standing spots 0.45 m clear of
walls, checks them against both costmaps, and enforces a geofence that latches the software e-stop.

## 2026-12-04: the day of the dock

**The e-stop latch bug** (`eab2258`). Publishing `/e_stop true` never latched anything: `safety_monitor` republishes its own state at
10 Hz, so an outside `true` was overwritten within 0.1 s. Both the panel's E-STOP button and the explorer's geofence depended on it.
`safety_monitor` now has `~/set_estop` (SetBool) and `~/trigger_estop`, and a latched e-stop holds until cleared. Tested on the robot:
latch, clear, latch each held steady for 1.5 s. The latch gates the base's `cmd_vel`; it does not stop the arms or lift, which the
LeRobot rollout drives directly.

**Arm direction** (`ee224ab`). A static check of the right arm against its joint states showed that only `wrist_flex` (j4) with
direction -1 puts the fingertips 25 cm forward and 8 cm below the shoulder; all +1 put them 27 cm above. The docking code had
trusted the wrong TF arm heights (an earlier arms-over-table dock hit a table). The left arm and joints j1/j5 are still unverified.

**Station docking by shape** (`d8c16de`). Drive to a table and stop at the policy's recording pose using the table's own lidar and
depth shape, with no tags. `teach_station` stores the signature while the robot is placed by hand; the `station` backend matches it with
point-to-line ICP, moves forward-only with a fixed target and a travel cap, and stops on a lidar-corridor or camera-envelope hit. On the
robot: measure-only repeats to 1–2 mm, and a hand-measured 10 cm / 3 cm shift read back within about 2 cm.

**Yaw calibration** (`d95e3d9`). Fitted from a bag of two turns each way at 0.3 rad/s against the SLAM map yaw: wheel odometry
over-read yaw by 15% (k_wheel 0.870), the BNO055 gyro by 3.5% (k_gyro 0.965). Result: `wheel_base` 0.1257 and `gyr_factor` 932.6. The CCW and CW ratios agreed
to 0.6%, so it is a scale error, not slip. Provisional: only 4 SLAM windows were usable, and the commit asks for a re-check with a spin.

**The panel and readiness** (`dbe15f5`, `3860f6b`, `aa0822d`, `fb508fa`). `robot_web_ui` gained drive (capped at 0.15 m/s and 0.4 rad/s
with a 0.3 s dead-man), a live map with click-to-navigate, missions, body control that is locked until unlocked and confirmed, and a system
tab. A readiness gate refuses motion until the e-stop is clear and odom, IMU, EKF, TF and AMCL are live. Later commits added AUTO-LOCALIZE,
map-tagged landmarks, explore and save-map, DO TASK, zones drawn on the map, SET PREDOCK FROM HERE, the self-test card, and the operator
runbook `docs/OPERATOR.md`.

**Relocalize, landmark identity, `do_task`** (`f289a7e`, `f23bab8`). `relocalize` matches the live scan against the saved map and
publishes `/initialpose` only when the match is trusted (score at least 0.5, margin at least 0.08, at least half the points near walls; 0.9 s on the
robot). Every map gets an id (`name@hash`) and waypoints, predocks and zones are tagged with it, so a mission refuses a landmark from another map.
`do_task ZONE` chains preflight, relocalize, Nav2 to the predock, dock, policy and undock.

**Why the dock stopped short: three causes.** The first on-robot `do_task` runs taught most of the day's lessons.

1. *Travel cap* (`7fab75b`): the dock stopped 4.5 cm short, 1.5 mm and 1.7 degrees off. The cap measured path length, which included a
   lateral-correction leg. It now counts advance along the docking line.
2. *Linear scale* (`a11ee3c`): a 0.150 m odometry drive moved 0.1351 m by the station fixes (ratio 0.900); two dock runs agreed (0.902). The wheels are
   physically 0.050 m, and 0.045 m is the effective rolling radius (omni rollers, driver speed scale). `wheel_radius` is now 0.045 and `wheel_base`
   was scaled by the same factor (0.1131), so the yaw calibration is unchanged.
3. *A wrong first fix* (`fa5980d`): the unseeded wide search accepted a wrong basin on a flat table edge (25 degrees / -14 cm; truth about 2 degrees)
   and the dock failed with "pose jumped". Lateral position is not observable far out on a flat edge. The first fix is now seeded from AMCL's
   pose (search of +-6 cm / +-4 degrees, gate +-0.10 m / 8 degrees); the wide grid is only a fallback.

**Strafe assist** (`fa5980d`, Owen's request). While driving forward, the approach adds a small sideways speed (0.8 x lateral error, capped at
0.02 m/s and 0.10 m in total, only while more than 0.10 m out), replacing turn, leg, turn-back for errors that fit. The lidar corridor widens 5 cm on
the strafe side. On the robot a 16 mm correction ended 0.1 mm sideways and 2.2 degrees off, 3.7 cm short of the target (that stop is the lidar ghost below).

**Smaller fixes along the way**: forward-only RPP now uses `PoseProgressChecker` so long turns in place are not aborted as "no progress" (`543dc5b`);
`cloud_self_filter` was spinning OpenBLAS threads at about 205% CPU (`543dc5b`, not yet measured on the Orin); the dock skips the predock leg when the robot is
already there, within 0.30 m, 10 degrees and 5 cm sideways, and retries once for the recoverable failures (`46dcd4d`, `fa5980d`); every station fix is
logged (`fix_log`).

**The last failure of the day** (`f1bdc59`). A dock stopped 3.7 cm short, perfectly lined up, on "2 unexpected lidar returns at x = 0.20 m". The next
15 scans showed nothing there: an LD06 near-range ghost (a single return at x = 0.16 m had tripped a drive script too). The lidar stop now needs at least 2
points in at least 2 consecutive scans, and it logs the points and scan stamps that triggered it. The same run was not seeded because AMCL's yaw sigma had grown to 17 degrees during the
33 s Nav2 leg, so `do_task` now relocalizes again at the predock when AMCL is unsure.

## Open items

- Yaw scale needs confirming with CW and CCW spins at two speeds plus a wall reference (`selftest spin_truth`).
- The EKF averages the gyro and wheel yaw rates equally (both variance 0.04); a design note proposes a tighter gyro variance. Not applied.
- `slam_toolbox_mapping.yaml` values (0.06 m, 0.30 s, 0.30) are untuned on the robot.
- Left-arm direction and right-arm j1/j5 are unverified.
- The costmap-filter manager dies with the `apartment_lidar` map (open bug); use the `workroom_v2` map.
- The battery cut-out cuts power to the Jetson abruptly; after one, check for zero-byte files in `install/` (see OPERATOR.md section 7).
