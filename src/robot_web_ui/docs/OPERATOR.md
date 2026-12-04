# OB15 operator runbook

Short and practical. Written against the code as committed on the Jetson (2026-12-05, `fa5980d`).
Things marked **(ask the maintainer)** are facts nobody has written down yet.

Panel: `http://<jetson-ip>:8080` (the robot's current LAN IP, it may change: `hostname -I` on the robot).
Everything that moves something needs the **token**: `~/.config/robot_web_ui/token`, also printed when the panel starts. Paste it in SETUP > ACCESS TOKEN. Latching the e-stop never needs it.

## The rules

1. **Someone stands at the physical e-stop for every motion**, every time. The software e-stop stops the *base* only (it gates `/cmd_vel` in `cmd_vel_limiter`). It does **not** stop the arms or the lift (the LeRobot policy drives those directly): the hardware e-stop is the stop for arm motion. (What the hardware e-stop is and what it cuts: ask the maintainer.)
2. The software e-stop is a latch (`/safety_monitor/set_estop`). Clearing it is always deliberate: red **E-STOP** button on every tab to latch; the same button turns into **CLEAR E-STOP** (token + confirm). No mission, task or test ever clears it for you.
3. Arms stowed before the base drives (tasks refuse otherwise).
4. Read the **READY banner** under the status strip before moving anything.

## 1. Start-up

1. Power on (switch order, boot time: ask the maintainer). The Jetson answers SSH about 1-3 minutes after power returns.
2. The panel is **not** a service. If the URL does not answer, on the robot:
   `source ~/ros2_ws/install/setup.bash && setsid nohup ros2 launch robot_web_ui web_ui.launch.py >> ~/web_ui.log 2>&1 &`
3. The nav stack never starts by itself. **SYSTEM > NAV STACK**: choose **LOCALIZE on a saved map**, pick `workroom_v2` (the current working map, id `workroom_v2@dbe6f5cae870`), leave IMU on `bno055`, press **START STACK**. Wait for **STACK READY**.
   - Do not use the default map of `nav_bringup` (`apartment_lidar`): its costmap-filter manager dies at start (open bug). `~/ros_maps/apartment.yaml` is an old RTAB-Map export and `workroom_v1` has doubled walls: don't use either.
4. Tell it where the robot is, on **DRIVE** (robot standing still):
   - **AUTO-LOCALIZE** matches the live scan to the map and sets the pose only if it is unambiguous (about 3 s). If it says *NOT sure, nothing published*, nothing was changed.
   - Or click the map where the robot is, drag for its heading, **SET AS INITIAL POSE**.
5. Check the **READY banner**. `DRIVE READY` and `NAV READY` must be green. Right after a start the only red item should be the e-stop if it is latched. `AMCL: set the initial pose` means step 4 was not done. `AMCL: pose confidence` is a warning (sigma over 0.25 m): drive a little or set the pose again.
6. Clear the e-stop only when you are at the robot and its surroundings are safe.
7. After a reboot or a power cut run the read-only self-test (section 8) before any motion.

## 2. Mapping a new area

1. **SYSTEM > NAV STACK**: **MAP: build a new map (SLAM)**, START STACK. If another stack is running, stop it first (the panel only stops what it started; otherwise stop it where it was started). The SLAM start then uses `slam_toolbox_mapping.yaml` (denser scans, keeps thin walls); there is a checkbox to turn that off.
2. Map by **driving** slowly on DRIVE (caps 0.15 m/s, 0.4 rad/s; slip is what damages a map) or by letting the **MISSIONS > MAPPING** card do it: name, fence radius (metres around the start), max minutes, **EXPLORE & MAP**. Tick *dry run* first to see where it would go without moving. The explorer keeps goals inside the fence; if the base ever gets further out than the fence plus its margin it cancels and **latches the software e-stop** (clear it yourself). **STOP EXPLORING** at any time, then carry on by hand. The explorer saves the map itself when it finishes.
3. **SAVE MAP NOW** (as the name in the box; letters, digits, `_`, `-`; tick *overwrite* to replace) writes the picture and the pose graph.
4. Keep **bind SLAM-session waypoints to it** ticked: waypoints and station predock poses made during the SLAM session are tagged `live` (an unsaved map). Saving re-tags them to the saved map. If you forgot: `ros2 run ob15_mission tag_map --from live --to ~/maps/<name>.yaml` (`--dry-run` first).
5. Restart the stack in **LOCALIZE** on the new map and do start-up step 4. Zones, waypoints and stations from another map are refused (see `wrong_map`).

## 3. Teaching a station (a table the robot docks at)

Nothing moves while teaching; the robot only listens (lidar, depth cloud). Arms stowed, table in view.

1. Place the robot **by hand** at the exact pose the policy was recorded from (arms as in the recording).
2. **MISSIONS > TEACH STATION**: name, mode *station pose*, **TEACH**. (CLI: `ros2 run ob15_mission teach_station NAME --region ZONE --policy-profile PROFILE`.) It averages 20+ frames and refuses a noisy scene, one with no tabletop, or a flat edge alone.
3. Move the robot **0.70 m straight back** (same heading), mode *predock (backed off)*, back 0.70, **TEACH**.
4. With the stack running LOCALIZE on the map, put the robot **exactly on the working spot** again (the pose the policy was recorded at, arms stowed), then **MISSIONS > STATIONS > SET STATION FROM HERE** on that station. It relocalizes on the map (a fresh, trusted scan match), then writes the target and the predock pose on the loaded map (tagged with the map id). Nothing moves. The table must show `this map` in the *predock pose* column afterwards.
   **Do not set the station from far out.** *RE-MEASURE PREDOCK* (measure the table, then derive) is only accepted when the robot is within 0.30 m of the working spot: farther out the table's flat edge hides the sideways position, and one such measure put a target 16.8 cm off, which made every dock lean left. The write is refused otherwise.
5. Test it: tick *measure only (no motion)* and **RUN STATION**: it reports how far the robot is from the taught pose. Then without it for a real dock.

## 4. Drawing zones

**DRIVE > MAP & NAVIGATE**: tick **EDIT ZONE**, click the corners on the map (at least 3, not crossing), name it, choose a type (`manipulation`, `navigation_only`, `passage`, `charging`), **SAVE ZONE**. UNDO CORNER / CLEAR fix a draft; **EDIT SELECTED** / **DELETE SELECTED** change a saved one. Zones are saved on the loaded map in `~/ob15_missions/zones.yaml`; the committed `apartment_zones.yaml` is never rewritten. DO TASK uses the stations whose `region` equals the zone name (or that the zone lists).

## 5. DO TASK (zone -> dock -> policy -> undock)

**MISSIONS > DO TASK**: pick zone, station, policy, optional task text and seconds, whether to drive back to the start, undock, and relocalize-if-unsure. **PLAN (no motion)** lists the steps and every reason it cannot run. **RUN TASK** needs the token and is refused while the e-stop is latched or something else is driving.

The steps: *preflight* (refuses before any motion) > relocalize (only if AMCL is unsure) > Nav2 to the predock (skipped if already within 0.30 m, 10 deg and 5 cm sideways) > relocalize again at the predock (only if the long drive made AMCL unsure; it gives the dock a trusted seed) > dock (one automatic retry) > policy > undock > optional drive back. Stand at the e-stop. **STOP MISSION** stops the runner; **FORCE KILL RUNNER** is the last resort. CLI: `ros2 run ob15_mission do_task ZONE [--dry-run]` (exit 0 done, 1 failed, 2 refused).

If a dock fails, the robot backs out along its own trail (undock on failure) and the reason is in the mission log (MISSIONS tab) and SYSTEM > MISSION EVENTS.

## 6. If it fails: reasons and what to do

| reason | what it means | what to do |
|---|---|---|
| `preflight` | refused before moving; the message lists every problem (e-stop, arms, Nav2, no map pose, stale scan/cloud, wrong map) | fix each item, run again; nothing moved |
| `wrong_map` / "station predock pose: ... map" | the waypoint or predock was recorded on a different map than the one loaded | load the right map (start-up step 3), or on the new map redo SET STATION FROM HERE, or `tag_map` if you know it is the same place |
| `arms_not_stowed` | an arm joint is more than 0.35 rad from the stowed pose (the message names it) | **BODY** tab: tick *unlock*, press **LEFT ARM** / **RIGHT ARM** under *Stow* (token + confirm; needs the arm controllers running and the e-stop clear). Otherwise `~/ob15_ros_checks/arm_joint_ramp.py` for one joint, or a LeRobot rollout that returns to the start pose. The mission checks again before it drives |
| AMCL not set / `no map->base_link transform` / `localization_poor` | no trusted pose on the map | **AUTO-LOCALIZE** or SET AS INITIAL POSE on DRIVE; if relocalize says not sure, move the robot to a spot with more of the room in view and retry. `no_relocalize`: the relocalize node is not running (`ros2 run ob15_mission relocalize`) |
| `localization` ("pose jumped N cm beyond motion", "no 3 consistent fixes") | the table match disagreed with the wheel motion, or was never stable. Usually a wrong first fix or the table hidden | one automatic retry from the predock. If it repeats: *measure only* from the predock; check the table is in view and the predock pose is on this map; run AUTO-LOCALIZE first (the first fix is seeded from the map pose); re-teach if the scene changed |
| `lateral_error` | the robot is off the docking line and too close or out of budget to correct (up to 10 cm is strafed out on the way in; more is turned out from at least 0.40 m away) | one automatic retry from the predock. If repeated, the predock pose or the Nav2 stop is off: redo SET STATION FROM HERE |
| `travel_cap` | odometry says the robot advanced more than the first measured distance + 5 cm without arriving (or too far to go for what is left) | not retried. Odometry and the table fixes disagree: check wheel scale with the self-test `linear_scale`; check the predock; look at `data.fix_log` in the mission result |
| `lidar_stop` / `camera_stop` | something not in the taught scene is in the base corridor (lidar) or inside the footprint (depth camera) | **it stopped on purpose.** Look at the robot, remove the object, run again. Never retried automatically |
| `final_error` / `heading_not_fixed` / `bad_start` | ended outside 2 cm / 2 deg, heading could not be corrected, or started less than 0.25 m or more than 1.2 m from the table | one automatic retry from the predock. `bad_start`: bring the robot to the predock first. If it repeats, redo the predock |
| `overshoot` / `turn_blocked` | the robot is already past the target (it never reverses: undock instead), or the 0.46 m turning circle is not clear | not retried. Clear the space or undock, then start again |
| `no_sensor` / `timeout` | lidar or depth cloud not arriving / took too long | SYSTEM > ROS NODES and the READY banner; restart the stack |
| `aborted` (Nav2) | Nav2 gave up on the way to the predock | check the path is not blocked; try again; AUTO-LOCALIZE first |

## 7. Safety, battery, power cuts

- **Battery cut-out** (seen 3 times): the Jetson loses power at once. There is no shutdown in the logs, the panel and SSH vanish and every ROS process dies. What the wheels, servos and lift do at that moment, and whether the wheel servos share that supply: ask the maintainer. Once a file was left empty (`install/.../explore_node.py`, 0 bytes). Recovery: charge or plug in, power on, wait for SSH, start the panel if needed, START STACK, AUTO-LOCALIZE, run the read-only self-test. If a package misbehaves: `find ~/ros2_ws/src ~/ros2_ws/install -size 0 -newer <time of the cut>`, then `rm -rf build/<pkg> install/<pkg>` and `colcon build`. Uncommitted work on the robot is at risk: commit often.
- E-stop: panel **E-STOP** (latches), **CLEAR E-STOP** (token + confirm). The panel's **STOP ALL** only kills the processes it started and does not touch `/e_stop`.
- A latched e-stop shows in the READY banner as `E-stop clear` failing. The panel refuses to drive, run missions or move the body while latched.

## 8. Self-test

Read-only (nothing moves), any time, about 15 s:
`ros2 run ob15_description selftest` (add `--json file` to keep the table; `--estop-roundtrip` also latches and clears the e-stop once, only from a clear state). It prints PASS / WARN / FAIL / SKIP with the number and the limit: topic rates, TF, e-stop and limiter, arms stowed, lidar, IMU level, Nav2 and AMCL state, CPU, disk, temperature, power warnings, time.

Guided motion (the robot moves: person at the e-stop, a wall straight ahead for the straight tests, 0.6 m clear around for the turns):
`ros2 run ob15_description selftest --motion fwd10 turn90 ramp linear_scale spin_truth estop_stop --i-am-at-the-estop`
`estop_stop` always runs last and **leaves the e-stop latched**: clear it yourself. `linear_scale` prints the effective wheel radius implied by the lidar (current setting 0.045; pass `--wheel-radius` if it changes).

The same checks appear on **SYSTEM > SELF-TEST** with a results table; motion tests there need the token and a tick that you are at the e-stop.
