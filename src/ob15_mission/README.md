# ob15_mission

Drive OB15 to a known place, run a LeRobot policy there, then drive to the next place: the
same loop as ohho-omnibot's mission runner (`omnibot_lerobot/sim_mission_*`), on the real robot.

A mission is a task graph (`ob15.taskgraph/v1`; ohho's `ohho.taskgraph/v1` files load too):

```json
{"schema": "ob15.taskgraph/v1", "name": "two_stations", "subtasks": [
  {"id": "go-a",   "backend": "nav2",   "params": {"waypoint": "station_a"}},
  {"id": "pick-a", "backend": "policy", "params": {"profile": "blockpass_pi05", "duration_s": 60}, "depends_on": ["go-a"]},
  {"id": "go-b",   "backend": "nav2",   "params": {"x": 1.2, "y": -0.4, "yaw_deg": 90}, "depends_on": ["pick-a"]}
]}
```

| backend | params | done when |
|---|---|---|
| `nav2` | `waypoint` name, or `x`, `y`, `yaw`/`yaw_deg` (map frame); optional `timeout_s` | NavigateToPose succeeds. One abort before the base moves 5 cm is retried once. Refuses to start unless both arms are stowed. |
| `policy` | `profile` (config/policies.yaml), optional `duration_s`, `task`, `fps`, `extra_args` | the rollout exits 0, the hardware is back under ROS, and both arms are stowed again |
| `wait` | `seconds` | the time has passed |

Every subtask publishes `queued`, `running`, then `done`/`failed`/`skipped` on
`/ob15/mission/events` (JSON in `std_msgs/String`). The first failure publishes one
`/ob15/mission/replan` and the remaining subtasks are skipped. Each run writes
`~/ob15_missions/<name>_<time>/` (graph.json, events.jsonl, mission.json, policy_<id>.log).

## Policy handoff (why a policy step is more than "run lerobot-rollout")

Nav2's drivers and LeRobot cannot share hardware: `/sts3215_node` holds bus 1 (left arm +
wheels), `/head_feedback_node` holds bus 2 (right arm + head + lift), and the RealSense node
holds the D435i that the policy uses as its head camera. A `policy` subtask therefore:

1. zeroes `/cmd_vel_raw`, turns the RealSense streams off (`enable_color/depth/gyro/accel`
   params on `/camera/camera`), and calls `~/enable_bus false` on both drivers;
2. runs the profile's command (`lerobot-rollout --interactive=false --duration=...` from the
   `lerobot` conda env, remote inference on PC1), logging to `policy_<id>.log`;
3. calls `~/enable_bus true`, turns the camera streams back on, waits until the camera and the
   arm feedback are live, and checks both arms are back at the stowed pose (the profiles use
   `--return_to_initial_position=true`) before the mission may drive again.

Step 3 (plus cancelling Nav2 and stopping a running rollout) also runs when the mission ends
for any reason: success, failure, `/ob15/mission/stop`, Ctrl-C.

## Use

```bash
# 1. Robot up with Nav2 on a saved map (waypoints are map-frame poses, so the map must persist)
ros2 launch ob15_description nav_bringup.launch.py map_mode:=localize map:=$HOME/ros_maps/<map>.yaml imu_type:=bno055
#    (or map_mode:=slam for a single session; waypoints saved in it are lost when SLAM restarts)

# 2. Teach waypoints: drive there (teleop or a Nav2 goal), face the work area, save
ros2 run ob15_mission save_waypoint station_a
ros2 run ob15_mission save_waypoint --list          # ~/ob15_missions/waypoints.yaml

# 3. On PC1: start the policy server that matches the profile (same as for run_blockpass.sh)

# 4. Run (someone at the e-stop)
ros2 run ob15_mission mission_runner --ros-args -p mission:=$HOME/ob15_missions/my_mission.json

# Stop at any time (hands the hardware back to ROS):
ros2 topic pub --once /ob15/mission/stop std_msgs/msg/Empty "{}"
ros2 topic echo /ob15/mission/events
```

Test a new mission without a policy server by using `"profile": "handoff_check"`: it does the
full handoff, opens the camera and pings every motor on both buses from the lerobot env, and
moves nothing.

Parameters (`--ros-args -p name:=value`): `waypoints_file`, `policies_file`, `log_dir`,
`nav_timeout_s` (180), `require_stowed_arms` (true), `stowed_left`, `stowed_right`,
`stowed_tolerance_rad` (0.35), `handback_timeout_s` (25).

Arrival check: after Nav2 reports success the runner waits `nav_settle_s` (1.0) for the base to
stop, then resends the goal once if the robot is more than `nav_refine_xy_m` (0.08) or
`nav_refine_yaw_deg` (6) off. Humble's MPPI has no deceleration model, so the tip-safe
velocity smoother can carry the base a few cm past the goal. Set either to 0 to disable.
If Nav2 times out but the base is already within those tolerances of the goal, the leg
counts as `arrived_unconfirmed` (success) instead of `timeout`.
`mission.json` records `error_m`, `yaw_error_deg` and `refined_from` for each nav leg.

Tests (no ROS needed): `python3 -m pytest test -q`.

## Station docking without tags (`station` backend)

`nav2` (to the station's predock pose) -> `station` -> `policy` puts the robot at the policy's recording pose
within 2 cm / 2 deg using only the scene's own shape: the table legs and front edge (13 cm lidar), the tabletop
edges and height (head depth cloud), and what occupied the footprint + arm region when the pose was taught.
No tags, no SLAM map (everything local is in the odom frame).

```bash
# 1. robot placed BY HAND at the exact recording pose (arms as in the recording); nothing moves
ros2 run ob15_mission teach_station packing --region packing_zone --policy-profile blockpass_pi05
# 2. robot ~0.7 m straight back, same heading (this is where nav2 should leave it)
ros2 run ob15_mission teach_station packing --predock --back 0.70 --predock-waypoint packing_predock
ros2 run ob15_mission teach_station --list
```

`~/ob15_missions/stations.yaml` keeps one entry per station (region, predock pose and offset to the target,
tolerance 0.02 m / 2 deg, policy profile, checks) and `~/ob15_missions/stations/<name>[_predock].npz` the
signatures (see `config/stations.example.yaml`). `teach_station` averages >= 20 frames and refuses noisy frames,
a scene without a tabletop, or a degenerate one (a wall or flat edge alone does not fix the lateral position).

```json
{"id": "dock-packing", "backend": "station", "depends_on": ["go-packing-predock"],
 "params": {"station": "packing", "measure_only": false, "undock_on_fail": true}}
```

`measure_only: true` localises five times and reports the offset to the taught pose without moving (use it
first on every station). Rules the backend enforces (see `station.py` / `shape_match.py`):

* **Localisation** = 2D point-to-line ICP of the live lidar + depth "virtual scan" against the signature, plus
  leg-like point landmarks (they fix the position along an edge). It refuses on: inlier ratio / RMS, too little
  of the taught shape seen, degeneracy (information along the weakest axis -> predicted sigma > 12 mm), a result
  outside the gate around the guess, a tabletop height other than taught +-3 cm (no more "anything table-height is
  the table"), and a pose jump > 3 cm / 3 deg beyond the odometry motion. Standing still it needs 3 consistent fixes
  (median) before any decision.
* **Motion**: forward and turn-in-place only. A lateral error is only corrected from >= 0.5 m out (turn, short
  drive, turn back, re-localise; <= 2 tries); closer it fails. The target is the taught pose, fixed; the total distance
  driven never exceeds the first measured distance + 5 cm, and a target that "moves away" is a failure. Speed <= 0.05 m/s,
  0.02 within 0.15 m, yaw rate <= 0.15 rad/s, `/cmd_vel_raw`. Final check within tolerance, else one re-approach, else fail.
* **Stops** (fail, never guess): a lidar return in the base corridor (+-0.20 m, front 0.15 m + 0.05 m gap) that is not in
  the signature; >= 3 depth points inside the footprint extended 3 cm ahead (z 0.1-1.2 m) that are not in the expected
  occupancy (so the arms go over the tabletop as demonstrated, but not into a block, a cup or a person); cloud older
  than 0.8 s pauses it, 3 s fails; localisation unreliable > 1 s fails (3 s of trying at the start); turns need the 0.46 m
  circle empty (any point for turns > 3 deg, anything outside the signature for smaller ones); `/ob15/mission/stop`.
* After a failure the base reverses along the recorded trail (`undock_on_fail`, default true); `travel_cap` and
  `overshoot` instead latch the e-stop through `/safety_monitor/set_estop` (param `station_estop_reasons`).

## Autonomous mapping (frontier exploration)

With `nav_bringup.launch.py map_mode:=slam` running and the arms stowed:

    ros2 run ob15_mission explore --ros-args -p name:=flat -p fence_radius_m:=2.5
    ros2 run ob15_mission explore --ros-args -p dry_run:=true      # show the goal it would pick, no motion

The explorer reads the live SLAM `/map`, finds the boundaries between explored and unknown
space, and sends Nav2 to a standing spot near the best one. Each spot keeps `clearance_m`
(0.45) from walls and `standoff_m` (0.30) from unknown space, and must be reachable without
squeezing through a gap narrower than that clearance. The robot faces the unknown area so the
head camera sees it. Goals that are reached or fail are not picked again.

The SLAM map comes only from the 13 cm-high lidar. Before a spot is used, it is also checked
against the Nav2 costmaps: the local costmap includes the head-camera obstacles, the global
one is lidar-only. A spot with a lethal (real obstacle) cell within `clearance_m` in either is
rejected, and so is every spot until the local costmap has arrived.

The robot drives forward only, using Regulated Pure Pursuit: it turns in place, never
strafes, and never reverses. The sides are seen only by the low lidar, and the rear is blind.

It finishes when nothing reachable is left inside the fence, or after `max_duration_s` (900).
It then drives back to the start and saves `~/maps/<name>.pgm/.yaml`, which you can load with
`map_mode:=localize map:=...`, and the slam_toolbox pose graph `~/maps/<name>.posegraph`.

Safety:
- Goals must lie within `fence_radius_m` of the start.
- If the base goes more than `fence_radius_m + fence_margin_m` (0.4) out, it cancels and
  latches `/e_stop`. Clear it with `ros2 service call /safety_monitor/reset_estop std_srvs/srv/Trigger`.
- Stop with Ctrl-C or `ros2 topic pub --once /ob15/mission/stop std_msgs/msg/Empty`. This
  cancels the goal and zeroes the base, with no return trip and no save. Use
  `-p explore:=false` afterwards to only return and save.
- Events are published on `/ob15/explore/events` and logged to
  `~/ob15_missions/<name>/explore.jsonl`.
