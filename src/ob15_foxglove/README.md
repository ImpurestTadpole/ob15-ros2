# ob15_foxglove

[Foxglove](https://foxglove.dev) access to the OB15: a live 3D view (map, scan, plan, robot model, the dock's detected target), the head camera, mission events, and a few
deliberate buttons. It uses the stock `foxglove_bridge` node with an allowlist, so a laptop on the LAN can look at the robot and, if you ask for it, do a short list of things.

## Install (once, on the Jetson)

```bash
sudo apt install ros-humble-foxglove-bridge
cd ~/ros2_ws && colcon build --packages-select ob15_foxglove && source install/setup.bash
```

## Run

```bash
ros2 launch ob15_foxglove foxglove.launch.py                  # read-only view
ros2 launch ob15_foxglove foxglove.launch.py interact:=true   # + the few actions below
ros2 launch ob15_foxglove foxglove.launch.py drive:=true      # interact + drive from the Teleop panel (see "Drive from Foxglove")
```

Then in Foxglove (desktop app, or the web app in a browser on the same network): **Open connection > Foxglove WebSocket >** `ws://<jetson-ip>:8766`, and **Layout > Import from file >**
`share/ob15_foxglove/layouts/ob15_dock.json` (in the repo: `layouts/ob15_dock.json`).

Port **8766**: 8765 is the inference panel and 8080 the web panel. Override with `port:=...`.

## What a client can do

| | read-only (default) | `interact:=true` |
|---|---|---|
| Topics it can see | `/tf`, `/tf_static`, `/robot_description`, `/joint_states`, `/odom`, `/amcl_pose`, `/map`, `/scan`, `/plan`, costmaps, `/e_stop`, `/diagnostics`, `/ob15/mission/events`, `/ob15/station/detected_pose`, the colour image, the dock's point cloud | same |
| Topics it can publish | none | `/initialpose` (3D panel "set pose estimate"), `/ob15/nav_goal` (3D panel "publish pose" -> `nav_relay` -> Nav2; `/goal_pose` itself is not reachable), `/ob15/mission/stop`, `/go_to_zone/goal` (zone name -> Nav2), `/ob15/waypoint/save` (a name -> a saved waypoint) |
| Services it can call | none | `/ob15/relocalize` (scan match on the saved map), `/safety_monitor/trigger_estop` (ASSERT the software e-stop), `/go_to_zone/cancel` |
| Velocity | none | none (with `drive:=true`: `/foxglove/cmd_vel` only, through the relay) |
| Parameters | none | none |

Never reachable from a client, in either profile: velocity commands (`/cmd_vel*`), clearing the e-stop (`set_estop`, `reset_estop`), arm / head / gantry commands, parameters. The tests
(`test/test_profiles.py`) fail if an allowlist ever grows one of those, or if the layout uses anything outside the lists. Navigation goals still go through Nav2's own chain
(velocity smoother, `cmd_vel_limiter`, `safety_monitor`).

**The bridge has no authentication.** Anyone on the same network who can reach the port sees the robot's sensors, and in `interact` mode can send the commands above. Use it on a
network you trust, start `interact:=true` only while someone is watching the robot, and stop the bridge afterwards.

## The simple operator interface: one command, one status, one stop (all profiles; the services from interact up)

Added so a panel needs no JSON typing and no knowledge of the older nodes (which all still exist, unchanged, as the layer underneath: this is a facade, to be switched over in layouts first and the old topics removed later).
Typed messages live in the new package `ob15_interfaces`. The node is `ob15_api` (started by the launch file in every profile).

| What | Interface |
|---|---|
| **Do something** | service `/ob15/do_task` (`ob15_interfaces/srv/DoTask`): `task` (or `zone`), `dry_run`, `skip_policy` -> `accepted`, `message`, `steps[]` |
| **See what is happening** | topic `/ob15/status` (`ob15_interfaces/msg/Status`, 2 Hz and latched): `mode` (idle / going_to_zone / navigating / task / stopping), `phase`, `zone`, `last_error`, `detail`, `estop`, `estop_known`, `remaining_m` |
| **Stop** | service `/ob15/stop` (`std_srvs/Trigger`): stops everything, zeroes the base, then **latches the e-stop** |
| **Choose a zone** | topic `/ob15/zones` (`ob15_interfaces/msg/Zones`, latched): `zones` (measured, can be driven to) and `tasks` (zones with a taught station + policy) |
| **Choose a task** | topic `/ob15/tasks` (`ob15_interfaces/msg/Tasks`, latched, re-published when the loaded map or the task file changes): per task `name`, `station`, `zone`, `policy`, `task` text, `duration_s`, `runnable`, `reason`; plus `current_map` and `problems` |

- **Task first**: `task: blockpass` runs the task (see `ob15_mission` README, "Do a task"): the robot looks up the task's predefined location (station), drives there, docks, runs the policy and undocks. A plain `zone: blockpass` with `skip_policy: false` is resolved as a task first (a task wins over a zone of the same name); `skip_policy: true` always means a zone. Give a task or a zone, not both; a task never combines with `skip_policy`.
  Tasks come from `~/ob15_missions/tasks.yaml`; the launcher checks the station, the policy profile and that the station's predock was recorded on the map loaded now (`/ob15/tasks` shows `runnable` and why not). `/ob15/status.task` is the task of the current or last request.
- `skip_policy: true` is "go to zone" (go_to_zone_node, Nav2 to the zone's pose); `false` is the full task (preflight, drive to the predock, dock, policy, undock) through the task launcher. A full task needs the bridge launched with `tasks:=true`, otherwise the service says so and refuses.
  `dry_run: true` checks and returns the plan without moving anything.
- Refused while something is already running (`busy`), while the e-stop is latched or unknown (a dry run is still allowed), and for an unknown or unmeasured zone, with the reason in `message`. The last refusal or failure stays in `last_error` until the next accepted request.
- `/ob15/stop` is idempotent and always safe: it publishes `/ob15/mission/stop` (dock, policy, undock), cancels go_to_zone, the click-to-navigate goal and every Nav2 goal (action cancel-all), then publishes zero velocity on `/cmd_vel/teleop_foxglove` (twist_mux priority 90, so it beats Nav2 and docking) for 0.5 s. The reply lists which parts answered. **Then it latches the software e-stop** (`/safety_monitor/trigger_estop`): the reply says `stopped and e-stop latched: clear it to move again`; if the latch failed it says `stopped, but the e-stop was NOT latched (...)` and `success` is false. The e-stop can only be cleared on the web panel or the hardware, never from Foxglove, so every STOP needs a deliberate clear before the next move.
- Why a service and not an action: Foxglove (and `foxglove_bridge`) can call services and publish topics but cannot send ROS actions, so progress is on `/ob15/status` and the request returns when accepted or refused.
- Try it from the Jetson: `ros2 service call /ob15/do_task ob15_interfaces/srv/DoTask "{task: blockpass, dry_run: true}"`, `ros2 topic echo /ob15/status`, `ros2 service call /ob15/stop std_srvs/srv/Trigger`.
- The software stop over a WebSocket can be delayed: keep the hardware e-stop within reach.

## One page: Navigate & Tasks (`layouts/ob15_all.json`)

`ob15_all.json` has two tabs, **Drive** and **Navigate & Tasks**, and the sidebar (ASSERT E-STOP, STOP MISSION, RELOCALIZE, events). The Navigate & Tasks tab:

- the **3D view** (top-down, fixed on the map: a click sets a goal in the map frame, drag for the heading), one **/ob15/status** panel (mode, phase, task, last error, e-stop), the **/ob15/positions** list (saved positions, `usable` and why not on the loaded map) and the **/ob15/tasks** list;
- **SAVE POSITION HERE** (`/ob15/save_position`, edit `name`; `overwrite` false by default), **GO TO POSITION** (`/ob15/do_task {"waypoint": name}`), **SAVE MAP** (`/ob15/save_map`), **STOP / CANCEL** (`/ob15/stop`: Nav2, dock, policy, base zeroed, e-stop latched), **PLAN TASK** and **START TASK** (`/ob15/do_task {"task": name}`).
  A Foxglove button sends the request text in its box, so choosing a name means editing that text; a dropdown needs the extension panel (next step).
- The old per-feature panels (GO TO ZONE, the JSON-in-JSON task buttons, the raw go_to_zone / nav_goal / task status panels) are gone from this layout; the topics and services behind them still exist.

**GO TO POSITION** (`do_task` with `waypoint`) sends Nav2 to a position saved in `~/ob15_missions/waypoints.yaml` through the click-to-navigate relay (so the goal is also checked against the loaded map and the e-stop). It is refused when the position was saved on another map (or on an unsaved live map, or with no map id), when the e-stop is latched or unknown, when a mission or task is running, when the map in use cannot be told, or when Nav2 is not available. `/ob15/status` shows `navigating`, `detail: saved position NAME` and the distance left. `/ob15/stop` and CANCEL stop it. `dry_run: true` checks everything and moves nothing. Positions are typed on `/ob15/positions` (latched, re-published when the file or the loaded map changes).

**SAVE MAP** (`/ob15/save_map`, `map_saver` node) saves the map being built with slam_toolbox's `save_map` + `serialize_map` as `~/maps/NAME.yaml/.pgm/.posegraph` (what the web panel does), then re-tags positions and stations saved on the unsaved `live` map with the new map's id. The name is letters / digits / `_` / `-`; an existing map is only replaced with `overwrite: true`. In localize mode (no slam_toolbox) it refuses: "no SLAM session running: maps are saved while mapping". It does **not** switch the stack mode (that is still the web panel's NAV STACK).

**z is always up.** Every 3D panel has an explicit `followMode`: the Navigate view is top-down on the map frame (`follow-none`; poses it publishes are in `map`, which `nav_relay` requires); the Drive view follows `base_link` by **position only** (`follow-position`), so the camera never takes the robot's roll / pitch / yaw. No layout uses `follow-pose` or `follow-heading`. Because a click in the Drive tab's 3D view would be in the display frame `base_link`, `nav_relay` refuses it with "goal frame is 'base_link', not 'map'": click goals on the Navigate tab.

## The OB15 Operator panel (extension, optional)

`extension/ob15-operator/` is a Foxglove extension (TypeScript, built on the laptop that runs Foxglove, not on the robot): one panel with the status and e-stop badges,
STOP, a **dropdown of saved positions** (GO TO POSITION, check only, SAVE POSITION HERE), a **dropdown of tasks** (PLAN, START TASK with a second confirming press),
SAVE MAP, and the robot's last reply, plan steps and error. It uses only the topics and services above, so it works in the interact / drive / tasks profiles and cannot do
anything the buttons cannot; it never clears the e-stop. It greys out what the robot would refuse and shows the robot's reason.
Build and install: `cd extension/ob15-operator && npm ci && npm test && npm run package`, then drag `ob15.ob15-operator-0.1.0.foxe` onto Foxglove and add the panel
"OB15 Operator" (see the extension's README). Its tests include a contract check against `../ob15_interfaces`.

## Click to navigate (interact and drive)

In the 3D panel pick the **Publish pose** tool (toolbar, top right of the panel), click the goal on the map and drag to set the heading. The pose goes to `/ob15/nav_goal`; `nav_relay` checks it and sends it to Nav2's
`navigate_to_pose`, the same action `go_to_zone` and RViz use, so the velocity smoother, `cmd_vel_limiter` and the e-stop gate still apply. Nothing about speeds or Nav2 parameters changes.

`nav_relay` refuses (the reason shows in the **nav status** panel, `/ob15/nav_goal/status`): a frame other than `map` (the layout's display frame is `map` for this reason: the 3D panel publishes in its display frame), a position outside the loaded
map or on an occupied cell, a bad orientation, no `/map` yet, an unknown or latched e-stop, no `navigate_to_pose` server, and a second goal within 0.3 s. A new click replaces the previous goal.
**CANCEL NAV** (service `/ob15/nav_goal/cancel`) cancels it. States: `sending`, `navigating` (with `remaining_m`), `succeeded`, `aborted`, `canceled`, `refused`. It only manages goals sent from Foxglove; a mission or `do_task` that
is running is not arbitrated (a click while one runs makes Nav2 take the new goal), so use STOP MISSION first.

## Start a task: drive to a zone, dock, run the policy (`tasks:=true`)

```bash
ros2 launch ob15_foxglove foxglove.launch.py tasks:=true      # interact + /ob15/task/start; separate from drive:=true (use both only if you need both)
```

Import `layouts/ob15_tasks.json` (the dock layout plus task panels). A task is one that `ros2 run ob15_mission do_task` can run: a zone with a taught station (`teach_station`, still done on the robot)
and a policy profile. The **tasks** panel lists the zones, stations and policies (`/ob15/task/list`); **task status** shows the state (`/ob15/task/status`).

- The launcher's `/ob15/task/start` also takes `{"task_name": "blockpass", "dry_run": true}` (a task instead of a zone; `zone` and `task_name` are exclusive) and its status JSON carries `task_name`; `task` there is the policy's text.
- **PLAN TASK** (blue) publishes `{"zone": "workroom", "dry_run": true}`: the plan is built and checked exactly as `do_task --dry-run` does, every refusal reason is listed, **nothing moves**.
- **START TASK** (red) publishes the same with `"dry_run": false`: the graph is written to `~/ob15_missions/graphs` and `mission_runner` runs it (preflight, relocalize, drive to the predock, dock, policy, undock).
- Optional keys: `station`, `policy`, `task` (text for the policy), `duration` (1-900 s), `return_to` (`start` or a waypoint name), `relocalize`, `align`, `undock` (true/false). Any other key is refused. A request without `dry_run` only plans.
- Refused while the e-stop is latched (or unknown) and while a mission is already running. The mission's own preflight still refuses before the base moves (arms not stowed, Nav2 missing, stale sensors, a predock taught on another map).
- **STOP MISSION** stops it (the robot is handed back to ROS and the arms are stowed, as for any mission). If the bridge is stopped while a task runs, the launcher asks the mission to stop and waits up to 20 s instead of killing it.
- Policy steps need `OB15_POLICY_HOST` in the environment the bridge was launched from.
- This lets anyone who can reach the (unauthenticated) bridge port start a policy that moves the arms: use it only on a trusted network, with someone watching and a hand on the physical e-stop.

## Go to a zone, save a waypoint (interact and drive)

Both layouts have these panels (the interact profile must be running; in view mode the buttons do nothing):

- **Zone names** (`/go_to_zone/zones`) and **GO TO status** (`/go_to_zone/status`): which zones exist and what the last request did.
- **GO TO ZONE**: edit the name in the box (`{"data": "kitchen"}`) and press. `go_to_zone_node` sends it to Nav2; unmeasured zones and zones on another map are refused, and the reason shows in the status panel. **CANCEL GO TO** cancels it. This is plain navigation, not `do_task` (no docking, no policy).
- **SAVE WAYPOINT HERE**: edit the name (`{"data": "my_spot"}`) and press. `waypoint_saver` stores the robot's current map pose in `~/ob15_missions/waypoints.yaml`, tagged with the loaded map's id, the same as
  `ros2 run ob15_mission save_waypoint`. An existing name is refused unless you send `overwrite:my_spot`. The result (or the reason it was refused) appears in the **last waypoint** panel (`/ob15/waypoint/saved`).
  Names: letters, digits, `_` and `-`, up to 40 characters. It moves nothing.

Teaching a station (`teach_station`) and running `do_task` are not in Foxglove.

## Drive from Foxglove

`drive:=true` starts the bridge in the interact profile plus ONE more client topic, `/foxglove/cmd_vel` (a `geometry_msgs/Twist`), and the `drive_relay` node. The relay is the only thing
that publishes to `/cmd_vel/teleop_foxglove` (twist_mux input, priority 90), so the mux, the velocity limiter's acceleration caps and the safety monitor's e-stop still apply. `/cmd_vel*` itself is never reachable from a client (the allowlist tests cover every `/cmd_vel/*` input and `/cmd_vel_mux`).

Import `layouts/ob15_drive.json` (the dock layout plus a **Teleop** panel). Hold the arrow buttons: 0.08 m/s forward / backward, 0.4 rad/s turning (the relay's own clamp: the panel can never ask for more), published at 15 Hz while held.

The relay's rules (`ob15_foxglove/drive_logic.py`, tested):
- **Deadman**: if the last command is older than 0.3 s (button released, network hiccup, Foxglove closed) it publishes zeros for 1 s and then goes quiet.
- **Clamps**: forward +0.15 / backward -0.08 m/s, turning +-0.40 rad/s; sideways 0 unless you launch with `allow_strafe:=true` (then +-0.10 m/s). Non-finite values become zero.
- **E-stop**: nothing is published while `/e_stop` is true or unknown (one zero when it trips). The relay never touches `set_estop` / `reset_estop`.
- **Yields**: if any other node publishes on `/cmd_vel/nav` or `/cmd_vel/dock` (Nav2's chain, a mission, docking), the relay publishes nothing, so a running mission is never overridden
  (the mux alone would let priority 90 win; making teleop pre-empt a task is a later phase). The velocity smoother streams exact zeros on `/cmd_vel/nav` even at idle, so `ignore_other_zero` is **true by default** (launch arg `ignore_other_zero:=false`
  to turn it off): zeros from others never block driving, any non-zero command from another publisher still does.

Use it only on a trusted network, with someone watching the robot and a hand near the physical e-stop. Foxglove has no way to CLEAR the e-stop on purpose; the layout's ASSERT E-STOP
button only latches it.

## The layout

`layouts/ob15_dock.json`: 3D view (display frame `map`; map, scan, plan, robot model, AMCL pose, the dock's detected target as a yellow arrow; costmaps and the depth cloud are off until you
switch them on), the colour camera, the mission events, and three buttons (STOP MISSION, RELOCALIZE, ASSERT E-STOP) that only work in `interact` mode. The 3D panel's publish tool is set to
"publish pose" on `/ob15/nav_goal` (click-to-navigate, below). To set AMCL's initial pose instead, choose "set pose estimate" in the panel's publish settings and change its topic to `/initialpose`. The colour image panel needs the compressed image topic (`image_transport` compressed plugin); if it stays empty,
open the 3D panel's image or pick `/camera/camera/color/image_raw`.

## See the dock before the robot moves

While the station dock runs, `odom -> station_target` is broadcast and each accepted fix is published on `/ob15/station/detected_pose` (needs the station detected-pose commit).
With the robot standing at the predock pose, call `measure_only` from the mission tools, or watch the yellow arrow during a dock: a wrong match is visible against the table in the point cloud.

## Files

- `ob15_foxglove/profiles.py`: the allowlists and `bridge_params()` (pure Python, tested).
- `ob15_foxglove/ob15_api.py`, `api_logic.py`: the simple operator interface (see above); `../ob15_interfaces`: its typed messages.
- `ob15_foxglove/task_launcher.py`, `task_logic.py`: the task launcher (`tasks:=true`) and its request parsing.
- `ob15_foxglove/nav_relay.py`, `nav_logic.py`: click-to-navigate (the goal checks are pure and tested).
- `ob15_foxglove/waypoint_saver.py`, `waypoint_logic.py`: the waypoint save node (started with interact / drive) and its request parsing.
- `ob15_foxglove/drive_logic.py`, `drive_relay.py`: the drive relay (pure rules, and the ROS node around them).
- `launch/foxglove.launch.py`: starts the bridge with a profile (and the relay with `drive:=true`).
- `layouts/ob15_dock.json`, `layouts/ob15_drive.json`, `layouts/ob15_tasks.json`: the Foxglove layouts; `layouts/ob15_all.json` has all of them in one (launch with `tasks:=true drive:=true`): see "One page" below.
- `ob15_foxglove/map_saver.py`, `position_logic.py`: SAVE MAP and the saved-position rules.
