---
name: run-robot-web-ui
description: Launch, screenshot, and drive robot_web_ui — the stdlib-only Python HTTP control panel for the ob15 robot's mode_*.sh scripts. Use when asked to run, start, test, or screenshot robot_web_ui, or to verify a change to server.py / static/app.js / static/index.html / static/style.css actually works.
---

Paths below are relative to `robot_web_ui/` (this package's root, i.e.
`ros2_ws/src/robot_web_ui/`), not to this skill directory.

`robot_web_ui` is a single-file `http.server` app (`robot_web_ui/server.py`)
serving a static page (`robot_web_ui/static/`) that starts/stops/monitors
`mode_*.sh` scripts elsewhere in the workspace. It needs **no ROS2 build,
no colcon, no sourcing** to run the server itself — plain `python3
server.py` works. It only touches ROS2 when a user clicks START on a mode
(which shells out to that mode's script) or hits E-STOP (which shells out
to `ros2 topic pub`).

## Run it — agent path (driver.sh)

Use `.claude/skills/run-robot-web-ui/driver.sh`, a curl (+ headless Chrome)
harness verified end-to-end in this container:

```bash
D=.claude/skills/run-robot-web-ui/driver.sh
$D start 8100                          # launches python3 server.py in bg, confirms it answers
$D screenshot 8100 /tmp/webui.png      # real headless-Chrome render, for visual verification
$D modes 8100                          # GET /api/modes  (frontend is generated from this)
$D start-mode bridge_only 8100         # POST /api/start {mode, fields}
$D logs bridge_only 8100               # GET /api/logs/<mode>?tail=50
$D status 8100                         # GET /api/status
$D stop-all 8100                       # POST /api/stop_all
$D estop 8100                          # POST /api/estop {state:true}
$D stop 8100                           # kills the server process started by `start`
```

`start` takes optional `[port] [scripts-dir] [maps-dir]`; defaults are
`8099`, `~/ros2_ws/scripts`, `~/ros_maps`. `scripts-dir` must exist (server
refuses to boot otherwise) but the individual `mode_*.sh` files inside it
don't need to be runnable — starting a mode whose ROS2 environment isn't
sourced just produces a fast, visible failure in the log buffer (see
Gotchas), which is itself useful for testing the start/log/status/stop
flow without a full ROS2 stack.

Frontend changes (`static/*`) need only `screenshot` + `modes`/`status` to
verify — `index.html`/`app.js` render the mode list purely from
`GET /api/modes`, no rebuild step. Backend changes (`server.py`) need a
`start` (fresh process picks up the edit) then whichever endpoint you
touched.

## Run it — human path

```bash
ros2 launch robot_web_ui web_ui.launch.py
# or
ros2 run robot_web_ui web_ui --port 8080 --scripts-dir ~/ros2_ws/scripts
```

Requires the workspace built (`colcon build`) and sourced. Opens a page at
`http://<host>:8080` meant for a phone/laptop on the LAN. Useless
headless — for verification, use the driver above instead.

## Gotchas

- **Starting any real mode without a sourced ROS2 workspace fails fast and
  visibly** — `/opt/ros/humble/setup.bash: line 8: AMENT_TRACE_SETUP_FILES:
  unbound variable`, process exits code 1, `[web_ui] process exited
  (code=1)` lands in the log ring buffer, and `/api/status` correctly
  reports `running: false` afterward. This is the *expected* signal in a
  bare container — it confirms the process-tracking/log-pump/status
  machinery works, not that the robot stack itself works. Don't mistake it
  for a driver bug.
- **`google-chrome --headless` prints a harmless snap/libproxy warning**
  (`GLIBCXX_3.4.29 not found ... libgiolibproxy.so`) to stderr before the
  actual screenshot succeeds — ignore it, check the output file was
  written.
- **`/api/estop` times out after 5s** with `{"ok": false, "detail":
  "... timed out after 5.0 seconds"}` when no ROS2 daemon/graph is up to
  receive `ros2 topic pub`. That's the server behaving correctly (see
  README's "E-STOP — read this before relying on it" section for why this
  endpoint is best-effort in the first place, even on real hardware).
- **Two servers on the same port collide** — `driver.sh start` doesn't
  check for an existing process on that port first; if a previous session
  left one running, kill it (`pkill -f "server.py --port <port>"`) or use
  a different port.
- **`--scripts-dir` must exist or the server refuses to start** (`raise
  SystemExit`) — point it at a real directory even if you don't intend to
  actually launch any mode script.
