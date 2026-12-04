# robot_web_ui

A LAN control panel for `ros2_ws/scripts/mode_*.sh` — start/stop any run
mode (scanning, teleop, autonomous nav, auto-nav + LeRobot, arms-only,
bridge-only), watch live status/logs, and fire `/e_stop`, from a phone,
laptop, or tablet on the same network as the robot. No app install, no
account — it's one static page talking to a small HTTP API.

## Run it

```bash
ros2 launch robot_web_ui web_ui.launch.py
# or directly:
ros2 run robot_web_ui web_ui --port 8080 --scripts-dir ~/ros2_ws/scripts
```

Then from any device on the same network:

```
http://<robot-hostname-or-ip>:8080
```

Find the robot's address with `hostname -I` on the robot, or its mDNS name
(`<hostname>.local`) if avahi is running.

**Operating the robot: see [docs/OPERATOR.md](docs/OPERATOR.md)** (start-up, mapping, teaching a station, DO TASK, failure reasons, safety).

## GO TO card (named places)

Under the E-STOP bar, on every tab: pick a room or work surface and press **GO**. The
robot drives there via `ob15_description`'s `go_to_zone` node, which `nav_bringup` starts.
The card shows live distance and ETA; **CANCEL** stops the trip. Same API from anything
on the LAN:

```
GET  /api/nav/zones            list of places
GET  /api/nav/status           {"state": "idle|navigating|succeeded|failed|canceled|rejected", ...}
POST /api/nav/go  {"zone": "kitchen"}
POST /api/nav/cancel
```

The card needs the panel started from a sourced ROS 2 shell, because it talks ROS through
`robot_web_ui/nav_bridge.py` (rclpy, imported lazily). Without that, only the card is
disabled, with a message saying why. The HTTP server itself is still stdlib-only. A
missing `~/ros2_ws/scripts` (mode scripts) no longer stops the panel; only the run-mode
START buttons fail.

## Why stdlib-only

The server (`robot_web_ui/server.py`) uses only `http.server` and
`subprocess` — no Flask/FastAPI/uvicorn. Neither was already installed on
this workspace's Python, and a robot control panel isn't worth adding a new
dependency surface for; the whole API is six small JSON endpoints.

## What it does under the hood

- **Start/stop** POSTs to `/api/start` / `/api/stop` launch or kill a
  `mode_*.sh` script as its own process group (`setsid` + `killpg`), so the
  background `ros2 launch` processes each script backgrounds get cleaned up
  together, not just the wrapper shell.
- **Status** (`/api/status`, polled every 1.5s by the page) reports
  running/idle + uptime per mode.
- **Logs** (`/api/logs/<mode>`) tails each mode's combined stdout/stderr
  from an in-memory ring buffer (last 2000 lines) — expand a card's "LOG"
  toggle to see it.
- **Maps** (`/api/maps`) lists `*.yaml` under `~/ros_maps` for the map
  picker on nav-dependent modes.
- **Mutual exclusion**: `scanning` / `teleop` / `autonomous_nav` /
  `auto_nav_lerobot` / `arms_only` all touch the same wheels/LiDAR/arms
  hardware, so starting one while another is running asks to stop the
  other first (`409` from the API, confirmed client-side) rather than
  silently double-launching two `sts3215_node`s on the same bus.

## E-STOP — read this before relying on it

The E-STOP button does **not** set a real latch. It runs:

```bash
ros2 topic pub -1 /e_stop std_msgs/msg/Bool "{data: true}"
```

The button calls `/safety_monitor/set_estop` (`std_srvs/SetBool`), which **latches**
the E-stop in `safety_monitor` until it is cleared (the same service with `false`, or
`/safety_monitor/reset_estop`). `cmd_vel_limiter` then forces zero base output.
Publishing `/e_stop` directly does not work while `safety_monitor` runs, because its 10 Hz
timer overwrites the topic within 0.1 s. The button falls back to publishing the topic only
when the service is unavailable. This is still a software stop: keep the hardware E-stop
within reach.

## Adding a mode

Add an entry to `MODES` in `server.py` (id, label, script filename, group,
description, fields) — the frontend is generated entirely from
`GET /api/modes`, so no HTML/JS changes are needed for a straightforward
new mode. See `ros2_ws/scripts/MODES.md` for the mode scripts themselves.

## Security note

No auth, no TLS — this is meant for a trusted home/lab LAN only. Don't
port-forward this to the internet.

## DRIVE / MISSIONS / BODY / SYSTEM tabs

Extra tabs for driving, mapping, missions, station docking and status. They need the same sourced ROS shell as the
GO TO card (`ros_bridge.py` shares its rclpy node); without ROS the tabs show why instead of failing.

| Tab | What it does | Through |
| --- | --- | --- |
| DRIVE | live camera (MJPEG, 5 fps, subscribed only while open), map + scan + Nav2 plan + robot pose, click-to-navigate (drag for heading), set initial pose, save/go/delete waypoints, hold-to-drive pad (also W/A/S/D) | `/cmd_vel_raw` (never `/cmd_vel`), Nav2 `navigate_to_pose` |
| MISSIONS | run a graph from `~/ob15_missions/*.json`, stop it, live log; list stations, run a station dock (optionally after a Nav2 move to a waypoint; "measure only" default), teach a station | `ros2 run ob15_mission mission_runner` / `teach_station`, `/ob15/mission/stop` |
| BODY | joint table, stowed flags (read-only); locked move controls: head, lift +-2 cm, arm joint jog +-0.1 rad, stow | ros2_control trajectory / gantry controllers (arm modes only) |
| SYSTEM | load, memory, temperatures, e-stop / self-collision / Nav2 state, mission events, ROS node list | `/e_stop`, `/self_collision`, `/ob15/mission/events` |

Safety rules (enforced server-side, the page only repeats them):
- Manual drive: 0.15 m/s and 0.4 rad/s caps, reverse 0.08 m/s, sideways only when the strafe toggle is on. The browser
  must re-send every 100 ms; 0.3 s of silence (tab hidden, window blurred, network gone) publishes one zero and stops.
  Refused while the e-stop is latched; a manual command cancels an active Nav2 goal. Missions are refused while driving.
- The E-STOP button is on every tab and keeps the `set_estop` behaviour. **Clearing** it asks for a confirmation and
  needs the token; latching never needs the token.
- Click-to-navigate and missions have no motion code of their own: Nav2 and the mission runner handle stowed arms,
  the geofence and undock. Every start asks for a confirmation.
- BODY moves need the unlock checkbox, a confirmation, the token, fresh `/joint_states` and a running controller, and
  are limited to one small step each. Not available while a policy run owns the buses.
- Token: when the panel listens beyond localhost (the default `--host 0.0.0.0`) a random token is created in
  `~/.config/robot_web_ui/token` (mode 600) and printed at start-up. Everything that POSTs (including the existing mode
  START/STOP, GO TO and clearing the e-stop) needs it as the `X-Token` header; enter it in SETUP > ACCESS TOKEN.
  `--token X` sets one, `--no-token` disables it. Reads (map, state, camera stream) are not token-protected: an `<img>`
  cannot send headers, so keep the panel on the robot LAN.

Tests: `cd robot_web_ui && python3 -m pytest test -q` (a fake bridge for the HTTP layer; `test_ros_bridge.py` uses a
private `ROS_DOMAIN_ID` with `ROS_LOCALHOST_ONLY=1` so it cannot reach the robot).

### Readiness gate (odometry / EKF / localization)

`robot_web_ui/readiness.py` decides whether the base may move; the server enforces it (409 + the missing items), the banner
under the header shows it on every tab, and nothing in it ever sets or clears the e-stop.

| item | rule | needed for |
| --- | --- | --- |
| /e_stop present, e-stop clear | safety_monitor publishing, not latched (unknown = not clear) | everything |
| /odom | a message < 0.5 s ago | everything |
| IMU (/bno055/imu or /imu) | fresh, only when the stack runs an IMU | everything |
| EKF | /odometry/filtered >= 10 Hz and < 0.5 s old (off and not required with `imu_type:=none`) | everything |
| TF odom -> base_link | resolvable, stamp < 0.3 s old | everything |
| map -> odom | resolvable. SLAM: running. AMCL: also an `/initialpose` received since AMCL started (AMCL publishes map -> odom from its default pose at once, so the transform proves nothing); its `/amcl_pose` sigma is shown as an advisory item (it stays wide until the robot moves ~0.25 m) | goto, missions |
| Nav2 | `navigate_to_pose` server up | goto, missions |

Manual drive and "set initial pose" need only the first group; stop / cancel / stop-mission are never gated. A drive command
that arrives while readiness is lost is refused and answered with a zero command. Freshness uses the bridge's own arrival
times, not message stamps. The expected IMU / map mode come from the stack the panel started (its launch command), or are
guessed from the running nodes for a stack started elsewhere. The stack card shows STARTING (with what it is waiting for),
STACK READY, or NOT READY after 90 s.

### Auto-localize

DRIVE > "AUTO-LOCALIZE" calls the `ob15_mission` `relocalize` node (`ros2 run ob15_mission relocalize`): it matches the live scan to the
loaded map and publishes `/initialpose` only when the match is unambiguous, otherwise it shows why and the competing places. Needs the
token, base readiness, and a stationary robot (refused while driving, navigating or running a mission).

### Landmarks are tied to their map

Waypoints saved from the panel carry `map_id` (the loaded map's content hash, or `live` for an unsaved SLAM session), exactly like
`ros2 run ob15_mission save_waypoint`. DRIVE lists waypoints from another map as disabled "(other map)", does not draw them, and
`/api/goto` refuses them (409), as the mission runner does. Untagged (older) waypoints still work and are marked; stamp them with
`ros2 run ob15_mission tag_map`. The STATIONS table shows whether each predock pose belongs to the loaded map.

### Exploring and saving maps

MISSIONS > MAPPING wraps the existing `ros2 run ob15_mission explore` (frontier explorer: forward-only, costmap-checked standing
spots, geofence that latches the e-stop, returns home and saves). It starts only when the stack is in SLAM mode, base/Nav2/map
readiness passes, nothing else is moving the robot, the name is new (or "overwrite" is ticked), and the fence (1-6 m) and duration
(1-30 min) are sane. STOP EXPLORING publishes `/ob15/mission/stop` and SIGINTs the explorer, never SIGKILL (it cancels its own Nav2 goal;
if it does not exit, the log says to use the E-STOP). "SAVE MAP NOW" calls slam_toolbox `save_map` and `serialize_map` into `~/maps/NAME`
with 3 retries each (the map_saver sometimes times out waiting for /map), refuses to overwrite silently, and (optionally) binds
landmarks recorded in this SLAM session (`map_id: live`) to the saved map.

### DO TASK

MISSIONS > DO TASK picks a zone (stations from `stations.yaml`, policy default from the station, overridable), PLAN shows the graph or every
reason it would be refused (no motion, no token needed), RUN TASK (token, readiness, confirm) starts `ros2 run ob15_mission do_task ...`
as the mission job, so STOP MISSION and the event log work as for any mission. Needs `ob15_mission` importable by the panel (source the
workspace before starting it); otherwise the card reports that.

### Readiness: setting the pose

`/api/initialpose` and `/api/relocalize` need only the `pose` items (wheel odometry, IMU/EKF, TF odom->base_link): they move nothing, so a
latched e-stop does not block them. "AMCL: pose set" is true when an `/initialpose` was seen (from anyone) OR AMCL published an `/amcl_pose`
after the panel first saw it (an `/initialpose` can be missed while the DDS match is still being made). The pose is forgotten only when
AMCL has been absent from the graph for more than 5 s (graph lookups flicker under load).

### Zones and predock poses on the map

DRIVE > map: tick EDIT ZONE, click corners (3-64, no self-crossing, >= 0.1 m2), name it, SAVE ZONE. Zones are saved on the loaded map into
`~/ob15_missions/zones.yaml` (an overlay; `apartment_zones.yaml` is never rewritten, comments and all). A zone drawn on another map is not drawn
and is marked "(other map)". EDIT SELECTED loads one to adjust. Stations > SET PREDOCK FROM HERE runs `ros2 run ob15_mission set_predock STATION`
(measure_only + rederive on the loaded map; needs only the odometry/TF readiness, not the e-stop, because nothing moves).
