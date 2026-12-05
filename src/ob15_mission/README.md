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

1. zeroes `/cmd_vel/dock`, turns the RealSense streams off (`enable_color/depth/gyro/accel`
   params on `/camera/camera`), and calls `~/enable_bus false` on both drivers;
2. runs the profile's command (`lerobot-rollout --interactive=false --duration=...` from the
   `lerobot` conda env, remote inference on PC1), logging to `policy_<id>.log`;
3. calls `~/enable_bus true`, turns the camera streams back on, waits until the camera and the
   arm feedback are live, and checks both arms are back at the stowed pose (the profiles use
   `--return_to_initial_position=true`) before the mission may drive again.

Step 3 (plus cancelling Nav2 and stopping a running rollout) also runs when the mission ends
for any reason: success, failure, `/ob15/mission/stop`, Ctrl-C.

### The e-stop during a policy run (phase 1, H3)

The rollout drives the arms (and head, lift) on the motor buses itself, so `/e_stop` never reached it. `run_policy` now watches `/e_stop` every 0.2 s
(`policy_estop.EstopWatch`): a latch (`true`), or no `/e_stop` message for more than 1 s (same rule as `cmd_vel_limiter`; also "none heard since the policy started")
aborts the run with end reason `estop` / `estop_stale`:

1. SIGKILL the rollout's process group at once. Not SIGINT/SIGTERM: lerobot-rollout turns those into a graceful shutdown, which runs `--return_to_initial_position`
   (a motion) and the robot disconnect (releases the arm torque). SIGKILL leaves the motors torqued at their last goal.
2. `enable_bus true` on both drivers.
3. **Hold position**: `<driver>/readonly_torque true` (Goal_Position := Present_Position, then torque ON, never off) on both arm groups. Best effort: a failure is reported, the hand-back goes on.
4. camera streams on, wait for camera + arm feedback.

No stow (only on an explicit later request); the `require_stowed_arms` check is skipped and the outcome is a failure with the per-step report in `data.estop_abort`.

**H7 (the two other moments).** (1) A policy is NEVER started while `/e_stop` is latched, never heard, or silent for more than 1 s: `run_policy` returns `estop` / `estop_stale`
("no policy was started, nothing moved") before it touches the camera or the buses. (2) The check is repeated right after every hand-back (the e-stop may have come while
the buses were being taken back and nothing watched it): if it is latched or unknown then, the arms are HELD (`readonly_torque true`: goal = present, torque stays on),
the `require_stowed_arms` check is skipped, the outcome is `estop` / `estop_stale` with the report in `data.estop_after_run`. No stow after an e-stop, ever, until the e-stop
is reset AND the operator asks for it.
Known gaps: the lift's own failsafe (zero velocity) does not run on SIGKILL (the lift is not moving during a profile run: UNVERIFIED on hardware); the head motors are not in
the hold group. Measure the latency and what keeps moving with `ob15_description/scripts/estop_probe.py` during a real run.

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

The policy server's host is not in the repository: `policies.yaml` says `tcp/${OB15_POLICY_HOST}:7447`, and the mission node reads `OB15_POLICY_HOST` from its
environment (a run is refused with a clear error while it is unset). Keep the real value in your private notes.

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
  0.02 within 0.15 m, yaw rate <= 0.15 rad/s, `/cmd_vel/dock`. Final check within tolerance, else one re-approach, else fail.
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

## Relocalize on load

After loading a saved map AMCL starts at a default pose. `relocalize` finds the real pose from one lidar scan, with no motion:

```bash
ros2 run ob15_mission relocalize                 # node; map = whatever /map_server loaded (or -p map_yaml:=...)
ros2 service call /ob15/relocalize std_srvs/srv/Trigger     # robot must stand still; `message` is the JSON summary
```

It collects `collect_s` (2.5 s) of /scan, scores the points against the map's walls (distance transform, one FFT correlation
per heading, 3 deg steps), refines the best candidates, and publishes `/initialpose` **only when the match is unambiguous**:
best score >= 0.5, margin to the best *different* place (> 0.3 m or > 15 deg away) >= 0.08, and >= 50 % of the points within
10 cm of a wall. Otherwise nothing is published and the reasons and the competing candidates come back (a plain corridor or
a symmetric room is refused, not guessed). It searches near AMCL's current pose first, then the whole map; `-p region:="[xmin,xmax,ymin,ymax]"`
limits the search and `-p publish:=false` only reports. It refuses if odom changes during the scan.
The pure matcher is `ob15_mission/relocalize.py` (`load_map`, `match`, `match_with_fallback`); tests use synthetic maps.

## Landmarks are tied to their map

A waypoint or a station's predock pose only means something on the map it was recorded on (a predock saved in an older SLAM
session was meaningless on `workroom_v1`). Every waypoint written by `save_waypoint` and every predock pose written by
`teach_station --predock` now carries `map_id: <name>@<12 hex>`, a hash of the loaded map's pgm + resolution + origin (renaming or
moving the files keeps it; a re-exported map changes it), or `live` for an unsaved SLAM session.

* `mission_runner`'s nav2 steps with `waypoint:` refuse a waypoint recorded on another map (`wrong_map`) and when the stack's
  map cannot be identified. A waypoint without a map id (saved before this) is used with a warning; `-p require_map_id:=true`
  refuses those too. Explicit `x`/`y` goals are unchanged. Station docking itself needs no map (it matches the table shape).
* `ros2 run ob15_mission tag_map [--dry-run]` stamps untagged entries with the loaded map. After saving a SLAM session as a map:
  `tag_map --from live --to ~/maps/NAME.yaml`. `--from any` re-binds everything once you have checked it is the same place.
* `ros2 run ob15_mission rederive_predock NAME --rel X Y YAW_DEG` re-derives a station's predock on the current map from a
  `measure_only` result and AMCL's pose: `target = P_map o inverse(rel)`, `predock = target o predock_offset`; it updates
  stations.yaml and the station's predock waypoint, tagged with the map. `--dry-run` only prints.

## Do a task (`do_task`): choose the TASK, the robot knows where it happens

    ros2 run ob15_mission do_task blockpass --dry-run          # a task name: its station, policy, text, duration; prints the plan, moves nothing
    ros2 run ob15_mission do_task blockpass                    # drive to the task's predefined location, dock, run the policy, undock
    ros2 run ob15_mission do_task --task-name blockpass        # the same, forcing "this is a task name"
    ros2 run ob15_mission do_task --list                       # zones, stations, TASKS (runnable or why not), policies

A **task** is an entry of `~/ob15_missions/tasks.yaml` (when that file is missing the packaged `config/tasks.yaml` is used, seeded with `blockpass`):

    tasks:
      - name: blockpass                    # what the operator chooses
        station: blockpass_table           # the predefined location: a taught station (predock pose + signatures)
        policy: blockpass_jepa_smooth      # a profile in policies.yaml
        task: "picking block up ..."       # text for the policy (optional: the station's, then the profile's)
        duration_s: 60                     # policy run time (optional: the station's, then the profile's)
        return_to: start                   # optional: a waypoint, or 'start', to drive back to after the undock

The plan is the same as for a zone (`preflight -> relocalize -> go-predock -> relocalize-predock -> align -> dock -> policy -> undock [-> go-back]`); only how the
station is chosen changes. Several tasks may share one station (different policy / text / duration). A task **cannot run** (and is refused with the reason) when its
station does not exist or has no signature / predock pose, its policy profile is not in `policies.yaml`, or the station's predock was recorded on a different map than
the one loaded now (`recorded on map A, but B is loaded`; a predock with no map id only gets a note). A plain `do_task NAME` is a task if one has that name, else a zone.
`--station`, `--policy`, `--task "text"`, `--duration`, `--return-to` still override a task's values for one call (`--task` is the policy's text; the task is `--task-name`).

**Add a new task**
1. Teach the station on the loaded map: `ros2 run ob15_mission teach_station NAME ...` (this writes the signatures and the predock, tagged with the map id).
2. Make sure the policy profile exists in `config/policies.yaml` (or reuse one).
3. Add an entry to `~/ob15_missions/tasks.yaml` (copy the block above). Bad entries are ignored and named in `do_task --list` / `/ob15/tasks`.
4. `ros2 run ob15_mission do_task NAME --dry-run`, then check `do_task --list`: the task says `runnable` or why not.

## Do a task at a zone (`do_task`)

    ros2 run ob15_mission do_task --list                       # zones, stations, policies, what can run
    ros2 run ob15_mission do_task workroom --dry-run           # print the plan, move nothing
    ros2 run ob15_mission do_task workroom                     # go there, dock, run the station's policy, undock
    ros2 run ob15_mission do_task office --station desk --policy green_brackets_pi05 --task "tidy the desk" --duration 40 --return-to start

The registry is the files you already have: a station (`stations.yaml`) names its `region` (= the zone), its predock pose (with `map_id`),
its `policy_profile` and, optionally, a default `task` text and `duration_s`; the profile is in `policies.yaml`. A zone is any name in the
zones file (`robot_zones/config/apartment_zones.yaml`, which may add `stations: [..]` and `default_station:`) or any station's `region`.
The station's values are the defaults; `--station`, `--policy`, `--task`, `--duration` override them for one call.

Graph: `preflight -> relocalize -> go-predock (nav2) -> dock (station) -> policy -> undock [-> go-back]`.

* Files are checked first, with every problem listed, before ROS starts: unknown zone/station, a station that belongs to another zone,
  several stations with none chosen, signature file missing, no predock pose, no/unknown policy profile. Exit code 2.
* `preflight` is the first step and refuses before the base moves: e-stop latched (never cleared by this), arms not stowed (names the
  joint), Nav2 server missing, no map->base_link, `/scan` or the depth cloud stale, and the station's predock pose recorded on another map
  than the loaded one (untagged is allowed unless `require_map_id`).
* `relocalize` runs the lidar-vs-map match only if AMCL is unsure (position sigma > 0.25 m or yaw sigma > 10 deg, or no pose) and fails the
  task if no trusted match is found: the robot never navigates on a guess. It comes before the drive because relocalize needs a stationary robot.
* A failed dock never starts the policy (the dock retreats along its own trail on failure, as before); `--return-to start` drives back to the
  map pose the robot had after preflight/relocalize, `--return-to NAME` to a map-checked waypoint. Stop with `/ob15/mission/stop`.

### Predock approach and the station's first fix

* The predock Nav2 step uses `yaw_mode: travel`: the goal heading becomes the bearing from where the robot is to the predock pose, if that is
  within 25 deg of the taught heading (and the robot is > 0.6 m away). Nav2 then arrives already pointing along its last leg and makes no final
  turn in place (that turn is what oscillated and aborted). The station planner turns out the remaining heading error itself.
* The station's first fix (robot stopped by Nav2, not by hand) uses a wider capture: 0.5 m along the approach, 30 deg in heading, a coarse
  start grid of +-0.2 m / +-14 deg. It is NOT wider across the approach: the lateral position is weakly observed 0.7 m out (a fit can slide along a
  flat table edge and still look good: `test_lateral_position_is_not_observable_far_out`), so across stays at 0.25 m, and the first pose still needs
  3 mutually consistent fixes. Moving fixes keep the tight 0.25 m / 15 deg gate.
* Lateral corrections (turn, short drive, turn back) now work from 0.40 m out (was 0.5), with legs up to 25 deg (was 15) and 0.15 m left after
  the leg (was 0.25); closer than that it still refuses rather than strafe.

### do_task: skip the Nav2 leg, retry the dock

* The predock nav2 step carries `skip_if_within_m: 0.3, skip_if_within_deg: 15`: if the robot is already that close to the taught predock pose
  and AMCL's sigma is below the "poor" limits (0.25 m / 10 deg), the step succeeds without driving ("already_there").
* The dock step carries `retries: 1`: after a failure whose retreat confirmed (or that never moved), the dock runs once more from where the
  retreat left the robot, with fresh fixes. Never after a stop rule (lidar/camera: something is in the way), an e-stop reason (travel cap,
  overshoot) or a retreat that did not confirm. The failed attempts are listed in the step's `attempts`.

### Align to the predock (`align` backend, do_task step `align-predock`)

After Nav2 (and the relocalize at the predock) `do_task` slides the base onto the predock pose before the dock, so the dock starts centred
and keeps its 10 cm strafe budget for real errors. Slow and holonomic: vx <= 0.05, vy <= 0.03 m/s, wz <= 0.12 rad/s, a P loop on odometry
toward a target fixed once from the (trusted) map pose; the base never reverses (the lidar's rear arc is blind). Before every command the
footprint (+4 cm) is swept along the move and through the turn against every lidar return outside the robot's own radius; a hit in two
consecutive scans stops it (`align_blocked`). More than 0.40 m or 20 deg away, or an untrusted map pose, and the step reports `skipped` and the
dock goes on from where Nav2 stopped. `do_task --no-align` leaves it out.

### One placement for signature, map target and predock

`teach_station NAME` (target) also records the target's map pose (`target_map` in stations.yaml: AMCL pose at teach time, so AUTO-LOCALIZE first); the
`--predock` teach cross-checks the predock pose against `target_map o predock_offset` and prints a WARNING when they differ by more than
5 cm / 3 deg. `set_predock --from-here` additionally matches the target signature against the current view and REFUSES (`signature_mismatch`)
when it reads the spot as more than 5 cm / 3 deg from the target: the signature was taught somewhere else (on 2026-12-04 one was 16 cm to the
side, so the dock converged on the signature and the seeded gate rejected the map target). Re-teach the station, target first. `allow_mismatch: true`
in the step params skips the check. Every write also records `target_map`.

### A changed camera view is reported, not guessed at

`teach_station` records the head's `head_pan_joint` / `head_tilt_joint` (and `gantry_axis`) with each signature (npz meta and `head` /
`predock_head` in stations.yaml). The preflight and the dock start refuse with `head camera not at the taught angle: tilt X vs Y deg taught`
when the live pan or tilt differs by more than `head_tol_deg` (1.5); `measure_only` only reports it (`data.head_check`), `skip_head_check: true`
overrides, and `restore_head: true` (opt-in, moves the head) sends the head back through `head_action` first. Stations taught before this
carry no angle: not checked (re-teach). While docking, the live tabletop height is compared with the taught one interpolated by distance
(target signature at the table, predock signature at the predock): three consecutive disagreements over `table_view_tol_m` (1.5 cm), while
farther than 0.15 m, stop the dock with `view_changed` ("table height in view differs by N cm"). Every fix_log entry now has `inl_lidar` /
`inl_depth` (inliers/points per source) and `table_z` / `table_z_exp`: a tilt change eats the depth inliers, not the lidar ones.

### Signature handover (predock signature -> target signature)

The predock signature localises from `far_m` (0.40 m, a `station` param) out, the target signature closer in; `predock_offset` links the two and is
taught by hand, so after the target is re-taught from a new placement it can be stale by centimetres (2026-12-04: 3-4 cm / 2.5 deg, and the jump rule
then failed the dock with "localization unreliable"). The dock now STOPS at `far_m`, settles, takes a stationary consensus (acq_n fixes) with the
TARGET signature only and re-anchors the target from it (no comparison with the predock prediction); the cap and the advance stay anchored to
odometry from d0. The re-anchor is logged (`data.handover`: rem before/after, jump x/y/xy/yaw; fix_log `mode: handover`, `handover_jump`, and a
`sig` field on every fix). A re-anchor over `handover_max_xy_m` (6 cm) / `handover_max_yaw_deg` (4 deg), or one that would need more distance than
the travel cap has left, fails with `signature_offset_stale` and says to re-teach the predock (`teach_station NAME --predock --back 0.70`). A dock that
starts inside `far_m` never hands over. `teach_station` stores when the predock was taught (`predock_taught`) and warns when the target is re-taught
over an existing predock; the dock logs `data.predock_stale` when the predock is older than the target.

### Close-up evidence: correction, wheel slip, and what "docked" means

2026-12-04: a dock reported "docked within (-1, -1) mm" by odometry while the robot stood about 10 cm short of the table. Predock-to-target was 0.382 m, odometry counted 0.394 m, the shape
match moved 0.340 m, and the close-up advisory gaps grew 1 -> 11 -> 22 -> 31 -> 41 mm, all "(ignored)" under the 6 cm hard limit (slip, or the mains cable pulling). Inside `freeze_m` the target
is still dead-reckoned from odometry and the fits are advisory, but consistent evidence is no longer thrown away (all values in `StationConfig`, none of the speeds, tolerances, freeze or e-stop rules changed):

* **Correction**: `closeup_corr_n` (3) consecutive reliable matches that all read the robot SHORT of where odometry says, with a median gap >= 15 mm and a spread <= 10 mm, move the frozen target by that median (the base drives
  that much further). Bounded by the travel cap (d0 + 5 cm) and by 6 cm in total (`closeup_hard_xy_m`); the existing hard limit (a match 6 cm from the prediction fails the dock) still applies. Only in that direction:
  a match that says "already past it" is the sliding-fit artefact that `freeze_m` was introduced for (`test_closeup_fixes_that_slide...`).
* **Stall** (`wheel_slip`): while approaching, if odometry advanced >= 2 cm and the least-squares displacement of >= 3 reliable matches over that span is < 5 mm, the base stops and the dock fails with "wheel slip or blocked: odometry
  advanced X cm while the last N shape matches moved only Y mm". It is never retried (a retry would drive into the same problem); the mission's usual failure handling applies.
* **Verdict**: "docked" now also needs the median of the last 3 reliable matches (moved to the final pose by odometry, at most 4 s old) within `tol_xy_m` + 10 mm (30 mm). Otherwise the base re-approaches ONCE on the match position
  (`reapproach`), then fails with `final_error` "not docked: at the taught pose by odometry (x, y) mm but the last 3 shape matches say (x, y) mm". With fewer than 3 matches (the table out of view) the old odometry verdict stands and the
  message says "no close-up matches to verify it". The done message and `data.verdict` carry both numbers; `data.closeup_correction` lists the corrections.

### The map seed must not decide the dock

The first station fix starts from the map pose when it is trusted (tight seed gate, no wide search), else unseeded with the wide search and the
0.5 m / 30 deg acquisition gate (`make_fix_job`; before, a job-index bug made every first fix use the seed gate). When `acq_n` seeded fixes in a
row are refused ONLY for "outside the gate" and agree with each other, the seed is wrong (the saved map may hardly contain the table): the seed is
dropped, once per attempt, a fresh acquisition window starts and the first fixes are retaken unseeded and wide, with every reliability rule (inliers,
rms, coverage, information, start range) unchanged. `data.seed_fallback` has the seed, what the gated fixes agreed on, the unseeded consensus and the
differences; `data.seed_source` has the map pose, AMCL sigma, the predock it was taken against and the last relocalize score/margin with its age.

### Zones drawn in the panel, and "set predock from here"

* `tasks.load_zones` reads the zones file (read only) plus `~/ob15_missions/zones.yaml`, the panel's overlay (same format, each zone tagged with the
  map id it was drawn on); an overlay zone replaces a file zone of the same name, and may list `stations: [..]`.
* `ros2 run ob15_mission set_predock STATION --from-here` (the panel's SET STATION FROM HERE, recommended): the robot stands ON the working spot.
  It runs a trusted `relocalize`, then target = the map pose and predock = target o predock_offset (nothing moves; refused if the relocalize was not
  trusted or is older than 60 s).
* `ros2 run ob15_mission set_predock STATION` (the panel's RE-MEASURE PREDOCK) is accepted only for a measurement taken within 0.30 m of the target: far out
  the sideways reading slides along a flat table edge (two measures at 0.68 m and 0.47 m both read y = -0.157 m while the robot was centred, so the target
  was 16.8 cm off). `measure_only` without `set_predock` is now seeded from the map pose like the dock. The older description follows:
  stand the robot where the table is in view (arms stowed, AMCL sure of its pose: AUTO-LOCALIZE first).
  It runs the station's `measure_only`, derives target = AMCL pose o inverse(measure) and predock = target o predock_offset, and writes the predock
  (and the predock waypoint, if the station names one) tagged with the loaded map's id. It moves nothing, and writes nothing if AMCL is unsure,
  the map is unknown or the measurement is not reliable (3 of the fixes must be). The panel button runs exactly this.


### `/cmd_vel/hold` (M0.5)

While a `policy` subtask runs (from the start of `run_policy` until the hardware is back under ROS, every exit path) the mission node publishes a zero `Twist` at 10 Hz on
`/cmd_vel/hold` (twist_mux input, priority 55, timeout 0.3 s): above Nav2 (10) and the unused policy slot (50), below the dock (60) and the human inputs (90/100).
Nothing else may drive the base during the rollout; outside a policy run it is silent (an input that streams idle zeros would block every lower one).
