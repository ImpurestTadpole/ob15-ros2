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

`cmd_vel_limiter` (`robot_safety`) subscribes to `/e_stop` and gates output
on it, so this does stop commanded base motion immediately. But if
`safety_monitor` is also running, it publishes its **own** `/e_stop` state
on a 10Hz timer (see `robot_safety/safety_monitor.py::_publish_estop`) —
and it has no external-trigger service, only IMU-spike detection — so
within ~100ms it will publish `false` again and undo the button's `true`
unless an IMU spike happens to be tripping it too. There are two real
publishers on one topic with no arbitration between them.

**Treat this button as "stop commanded motion right now," not as a
certified E-stop.** The correct fix is a `SetBool`-style service on
`safety_monitor` (it already has a `reset_estop()` method with a docstring
saying "call this externally via a service" — no such service exists yet)
that both this UI and any future physical E-stop button call into, instead
of two uncoordinated publishers on the same topic. Until that exists, don't
depend on this button in a situation where a person or pet could be at
risk — use the physical means you already have (power cutoff, holding the
robot) as the actual safety mechanism.

## Adding a mode

Add an entry to `MODES` in `server.py` (id, label, script filename, group,
description, fields) — the frontend is generated entirely from
`GET /api/modes`, so no HTML/JS changes are needed for a straightforward
new mode. See `ros2_ws/scripts/MODES.md` for the mode scripts themselves.

## Security note

No auth, no TLS — this is meant for a trusted home/lab LAN only. Don't
port-forward this to the internet.
