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
