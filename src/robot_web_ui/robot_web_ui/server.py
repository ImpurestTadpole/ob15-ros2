#!/usr/bin/env python3
"""
robot_web_ui.server — LAN control panel for the mode scripts in
ros2_ws/scripts/ (mode_scanning.sh, mode_teleop.sh, mode_autonomous_nav.sh,
mode_auto_nav_lerobot.sh, mode_arms_only.sh, mode_bridge_only.sh).

Deliberately stdlib-only (http.server, subprocess, json) -- no Flask/FastAPI
-- so there's nothing extra to pip-install on the Jetson. Binds 0.0.0.0 so
any device on the same network/subnet can reach it.

What it actually does:
  - starts/stops mode_*.sh as a process-group subprocess (setsid, so the
    ros2 launch children each script backgrounds get killed together, not
    just the shell wrapper)
  - tails each mode's combined stdout/stderr into a bounded in-memory buffer
  - publishes to /e_stop via `ros2 topic pub -1` for the E-STOP button (see
    KNOWN LIMITATION below -- this is a best-effort trigger, not a real latch)
  - lists *.yaml under ~/ros_maps for the map picker

E-STOP: the button calls /safety_monitor/set_estop (std_srvs/SetBool), which LATCHES
the E-stop in safety_monitor until it is cleared (the same service with false, or
/safety_monitor/reset_estop). Publishing /e_stop directly does not work while
safety_monitor runs: its 10 Hz timer overwrites it within 0.1 s. Only if the
service is unavailable (safety_monitor not running) does the button fall back to
publishing /e_stop, which cmd_vel_limiter obeys and nothing then overwrites.

Usage:
  ros2 run robot_web_ui web_ui
  ros2 run robot_web_ui web_ui --port 8080 --scripts-dir ~/ros2_ws/scripts
"""

from __future__ import annotations

import argparse
import json
import os
import signal
import subprocess
import threading
import time
import mimetypes
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse, parse_qs

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError

from .api_ext import Ext, stream_camera
from .nav_bridge import NavBridge
from .ros_bridge import RosBridge


def _static_dir() -> Path:
    # setup.py installs static/* under share/robot_web_ui/static/ (ament_python
    # only puts *.py files from packages=[...] into site-packages -- a
    # __file__-relative "static" dir next to this module would never exist
    # after a real colcon install, only when running from the source tree).
    try:
        return Path(get_package_share_directory("robot_web_ui")) / "static"
    except PackageNotFoundError:
        # not colcon-installed (e.g. running straight from the source tree)
        return Path(__file__).resolve().parent / "static"


STATIC_DIR = _static_dir().resolve()     # resolved: a --symlink-install share dir would otherwise fail the 403 check below
LOG_MAXLEN = 2000

# ---------------------------------------------------------------------------
# Mode registry -- single source of truth for both the API and the frontend.
# Mirrors ros2_ws/scripts/mode_*.sh and their own --help-equivalent header
# comments; keep this in sync if a script's flags change.
# ---------------------------------------------------------------------------

STACK_GROUP = "stack"  # mutually exclusive -- these all touch wheels/LiDAR/arms
AUX_GROUP = "aux"      # can run alongside a stack mode

MODES = [
    {
        "id": "scanning",
        "label": "SCAN",
        "number": "01",
        "script": "mode_scanning.sh",
        "group": STACK_GROUP,
        "view": "scan",
        "description": "Drive around and build a map (slam_toolbox 2D, or RTAB-Map 3D).",
        "fields": [
            {"name": "lidar_port", "flag": "--lidar-port", "type": "text", "default": "/dev/ttyTHS1", "scope": "global"},
            {"name": "three_d", "flag": "--3d", "type": "bool", "default": False, "label": "3D (RTAB-Map)"},
        ],
    },
    {
        "id": "teleop",
        "label": "TELEOP",
        "number": "02",
        "script": "mode_teleop.sh",
        "group": STACK_GROUP,
        "description": "Manual keyboard driving. No Nav2, no arms.",
        "fields": [
            {"name": "lidar_port", "flag": "--lidar-port", "type": "text", "default": "/dev/ttyTHS1", "scope": "global"},
        ],
    },
    {
        "id": "autonomous_nav",
        "label": "AUTO NAV",
        "number": "03",
        "script": "mode_autonomous_nav.sh",
        "group": STACK_GROUP,
        "description": "Nav2 goal-to-goal on a saved map. No arms, no LeRobot.",
        "fields": [
            {"name": "map", "flag": "--map", "type": "map_select", "required": True},
            {"name": "lidar_port", "flag": "--lidar-port", "type": "text", "default": "/dev/ttyTHS1", "scope": "global"},
        ],
    },
    {
        "id": "auto_nav_lerobot",
        "label": "AUTO + LEROBOT",
        "number": "04",
        "script": "mode_auto_nav_lerobot.sh",
        "group": STACK_GROUP,
        "description": "Full stack: nav + arms/grippers + LeRobot bridge + skill_executor.",
        "fields": [
            {"name": "map", "flag": "--map", "type": "map_select", "required_unless": ("map_mode", "slam")},
            {
                "name": "map_mode", "flag": "--map-mode", "type": "select", "default": "localize",
                "options": ["localize", "slam"],
            },
            {"name": "lidar_port", "flag": "--lidar-port", "type": "text", "default": "/dev/ttyTHS1", "scope": "global"},
            {"name": "real_grippers", "flag": "--real-grippers", "type": "bool", "default": False, "label": "Real grippers"},
            {"name": "zones_file", "flag": "--zones-file", "type": "text", "default": "", "label": "Zones file (optional)", "scope": "global"},
        ],
    },
    {
        "id": "arms_only",
        "label": "ARMS ONLY",
        "number": "05",
        "script": "mode_arms_only.sh",
        "group": STACK_GROUP,
        "description": "Arms/head/gantry/gripper ros2_control only. Desk testing, no base.",
        "fields": [
            {"name": "real_grippers", "flag": "--real-grippers", "type": "bool", "default": False, "label": "Real grippers"},
        ],
    },
    {
        "id": "bridge_only",
        "label": "BRIDGE ONLY",
        "number": "06",
        "script": "mode_bridge_only.sh",
        "group": AUX_GROUP,
        "description": "Bridge + zone_server + skill_executor only. Stack must already be up.",
        "fields": [
            {"name": "zones_file", "flag": "--zones-file", "type": "text", "default": "", "label": "Zones file (optional)", "scope": "global"},
        ],
    },
]
MODES_BY_ID = {m["id"]: m for m in MODES}


class ModeProcess:
    """Tracks one running (or last-run) mode script and its log buffer."""

    def __init__(self, mode_id: str):
        self.mode_id = mode_id
        self.proc: subprocess.Popen | None = None
        self.started_at: float | None = None
        self.log: deque[str] = deque(maxlen=LOG_MAXLEN)
        self.lock = threading.Lock()
        self._reader_thread: threading.Thread | None = None

    def is_running(self) -> bool:
        return self.proc is not None and self.proc.poll() is None

    def start(self, scripts_dir: Path, args: list[str]) -> None:
        with self.lock:
            if self.is_running():
                raise RuntimeError(f"{self.mode_id} is already running")
            script_path = scripts_dir / MODES_BY_ID[self.mode_id]["script"]
            if not script_path.is_file():
                raise FileNotFoundError(f"mode script not found: {script_path} (these scripts are not installed on this robot; use the NAV STACK card on the SYSTEM tab)")
            self.log.clear()
            self.proc = subprocess.Popen(
                [str(script_path), *args],
                cwd=str(scripts_dir),
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,
                preexec_fn=os.setsid,  # own process group -- lets us kill the whole tree
            )
            self.started_at = time.time()
            self._reader_thread = threading.Thread(target=self._pump_output, daemon=True)
            self._reader_thread.start()

    def _pump_output(self) -> None:
        proc = self.proc
        if proc is None or proc.stdout is None:
            return
        for line in proc.stdout:
            self.log.append(line.rstrip("\n"))
        self.log.append(f"[web_ui] process exited (code={proc.poll()})")

    def stop(self, timeout_s: float = 6.0) -> None:
        with self.lock:
            if not self.is_running():
                return
            pgid = os.getpgid(self.proc.pid)
            try:
                os.killpg(pgid, signal.SIGINT)
            except ProcessLookupError:
                return
            try:
                self.proc.wait(timeout=timeout_s)
            except subprocess.TimeoutExpired:
                self.log.append("[web_ui] SIGINT timed out, sending SIGKILL")
                try:
                    os.killpg(pgid, signal.SIGKILL)
                except ProcessLookupError:
                    pass

    def status(self) -> dict:
        running = self.is_running()
        return {
            "id": self.mode_id,
            "running": running,
            "pid": self.proc.pid if running else None,
            "started_at": self.started_at if running else None,
            "uptime_s": (time.time() - self.started_at) if running and self.started_at else None,
        }


class ProcessManager:
    def __init__(self, scripts_dir: Path):
        self.scripts_dir = scripts_dir
        self.processes = {m["id"]: ModeProcess(m["id"]) for m in MODES}

    def _running_in_group(self, group: str) -> list[str]:
        return [
            mid for mid, mp in self.processes.items()
            if mp.is_running() and MODES_BY_ID[mid]["group"] == group
        ]

    def start(self, mode_id: str, args: list[str], force: bool) -> None:
        mode = MODES_BY_ID[mode_id]
        conflicts = [
            mid for mid in self._running_in_group(mode["group"])
            if mid != mode_id
        ] if mode["group"] == STACK_GROUP else []
        if conflicts and not force:
            raise ConflictError(conflicts)
        for mid in conflicts:
            self.processes[mid].stop()
        self.processes[mode_id].start(self.scripts_dir, args)

    def stop(self, mode_id: str) -> None:
        self.processes[mode_id].stop()

    def stop_all(self) -> None:
        for mp in self.processes.values():
            if mp.is_running():
                mp.stop()

    def status(self) -> dict:
        return {mid: mp.status() for mid, mp in self.processes.items()}

    def logs(self, mode_id: str, tail: int) -> list[str]:
        buf = self.processes[mode_id].log
        return list(buf)[-tail:]


class ConflictError(Exception):
    def __init__(self, conflicts: list[str]):
        super().__init__(f"conflicts with running mode(s): {conflicts}")
        self.conflicts = conflicts


def build_args(mode: dict, payload: dict) -> list[str]:
    """Turn a JSON field dict into the CLI args a mode_*.sh script expects."""
    args: list[str] = []
    values = payload.get("fields", {})
    for field in mode["fields"]:
        name = field["name"]
        value = values.get(name, field.get("default"))
        if field["type"] == "bool":
            if value:
                args.append(field["flag"])
            continue
        if value in (None, ""):
            continue
        args += [field["flag"], str(value)]
    return args


def validate_required(mode: dict, payload: dict) -> str | None:
    values = payload.get("fields", {})
    for field in mode["fields"]:
        if field.get("required") and not values.get(field["name"]):
            return f"missing required field: {field['name']}"
        cond = field.get("required_unless")
        if cond:
            other_name, other_value = cond
            if values.get(field["name"]) in (None, "") and values.get(other_name) != other_value:
                return f"missing required field: {field['name']} (unless {other_name}={other_value})"
    return None


def list_maps(maps_dir: Path) -> list[str]:
    if not maps_dir.is_dir():
        return []
    return sorted(str(p) for p in maps_dir.glob("*.yaml"))


def publish_estop(state: bool) -> tuple[bool, str]:
    """Latch (True) or clear (False) the E-stop via safety_monitor's set_estop service.
    Falls back to publishing /e_stop only when that service doesn't exist."""
    data = "true" if state else "false"
    try:
        result = subprocess.run(
            ["ros2", "service", "call", "/safety_monitor/set_estop", "std_srvs/srv/SetBool",
             f"{{data: {data}}}"],
            capture_output=True, text=True, timeout=8.0,
        )
        if result.returncode == 0 and "success=True" in result.stdout:
            return True, "safety_monitor: " + ("E-stop latched" if state else "E-stop cleared")
    except (subprocess.TimeoutExpired, FileNotFoundError):
        pass
    try:
        result = subprocess.run(
            ["ros2", "topic", "pub", "-1", "/e_stop", "std_msgs/msg/Bool", f"{{data: {data}}}"],
            capture_output=True, text=True, timeout=5.0,
        )
        ok = result.returncode == 0
        return ok, ("safety_monitor unavailable; published /e_stop directly (not latched): "
                    + (result.stdout if ok else result.stderr))
    except (subprocess.TimeoutExpired, FileNotFoundError) as exc:
        return False, str(exc)


def load_or_create_token() -> str:
    """A random shared secret kept in ~/.config/robot_web_ui/token (mode 600) so it survives restarts."""
    import secrets
    p = Path.home() / ".config" / "robot_web_ui" / "token"
    try:
        t = p.read_text().strip()
        if t:
            return t
    except OSError:
        pass
    t = secrets.token_urlsafe(9)
    try:
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(t + "\n")
        p.chmod(0o600)
    except OSError:
        pass
    return t


def make_handler(manager: ProcessManager, maps_dir: Path, nav: NavBridge, ext: Ext | None = None, ros: RosBridge | None = None):
    class Handler(BaseHTTPRequestHandler):
        server_version = "robot_web_ui/0.1"

        def log_message(self, fmt, *args_):
            pass  # keep stdout for the mode scripts' own logs, not HTTP access noise

        def _json(self, code: int, payload: dict) -> None:
            body = json.dumps(payload).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()
            self.wfile.write(body)

        def _read_json(self) -> dict:
            length = int(self.headers.get("Content-Length", 0))
            if length == 0:
                return {}
            return json.loads(self.rfile.read(length) or b"{}")

        def _static(self, rel_path: str) -> None:
            path = (STATIC_DIR / rel_path.lstrip("/")).resolve()
            if STATIC_DIR not in path.parents and path != STATIC_DIR:
                self.send_error(403)
                return
            if not path.is_file():
                self.send_error(404)
                return
            mime = mimetypes.guess_type(str(path))[0] or "application/octet-stream"
            data = path.read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", mime)
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):  # noqa: N802
            parsed = urlparse(self.path)
            path = parsed.path
            qs = parse_qs(parsed.query)

            if ext is not None and path == "/api/camera.mjpg":
                stream_camera(self, ros)
                return
            if ext is not None and path.startswith("/api/"):
                r = ext.get(path, qs)
                if r is not None:
                    code, ctype, body = r
                    self.send_response(code)
                    self.send_header("Content-Type", ctype)
                    self.send_header("Content-Length", str(len(body)))
                    self.send_header("Cache-Control", "no-store")
                    self.send_header("Access-Control-Allow-Origin", "*")
                    self.end_headers()
                    self.wfile.write(body)
                    return
            if path == "/" or path == "/index.html":
                self._static("index.html")
            elif path.startswith("/static/"):
                self._static(path[len("/static/"):])
            elif path == "/api/modes":
                self._json(200, {"modes": MODES})
            elif path == "/api/status":
                self._json(200, {"processes": manager.status()})
            elif path == "/api/maps":
                self._json(200, {"maps": list_maps(maps_dir)})
            elif path == "/api/nav/zones":
                self._json(200, nav.zones())
            elif path == "/api/nav/status":
                self._json(200, nav.status())
            elif path.startswith("/api/logs/"):
                mode_id = path[len("/api/logs/"):]
                if mode_id not in MODES_BY_ID:
                    self._json(404, {"error": "unknown mode"})
                    return
                tail = int(qs.get("tail", ["200"])[0])
                self._json(200, {"lines": manager.logs(mode_id, tail)})
            else:
                self.send_error(404)

        def do_POST(self):  # noqa: N802
            parsed = urlparse(self.path)
            path = parsed.path
            try:
                payload = self._read_json()
            except json.JSONDecodeError:
                self._json(400, {"error": "invalid JSON body"})
                return

            if ext is not None and ext.needs_token(path, payload) and not ext.check_token(self.headers.get("X-Token")):
                self._json(401, {"error": "token required (X-Token header); see the panel's start-up message"})
                return
            if ext is not None:
                r = ext.post(path, payload)
                if r is not None:
                    code, ctype, body = r
                    self.send_response(code)
                    self.send_header("Content-Type", ctype)
                    self.send_header("Content-Length", str(len(body)))
                    self.send_header("Access-Control-Allow-Origin", "*")
                    self.end_headers()
                    self.wfile.write(body)
                    return

            if path == "/api/start":
                mode_id = payload.get("mode")
                if mode_id not in MODES_BY_ID:
                    self._json(404, {"error": "unknown mode"})
                    return
                mode = MODES_BY_ID[mode_id]
                err = validate_required(mode, payload)
                if err:
                    self._json(400, {"error": err})
                    return
                args = build_args(mode, payload)
                force = bool(payload.get("force"))
                try:
                    manager.start(mode_id, args, force)
                except ConflictError as exc:
                    self._json(409, {"error": str(exc), "conflicts": exc.conflicts})
                except (RuntimeError, FileNotFoundError) as exc:
                    self._json(400, {"error": str(exc)})
                else:
                    self._json(200, {"ok": True})
            elif path == "/api/stop":
                mode_id = payload.get("mode")
                if mode_id not in MODES_BY_ID:
                    self._json(404, {"error": "unknown mode"})
                    return
                manager.stop(mode_id)
                self._json(200, {"ok": True})
            elif path == "/api/stop_all":
                manager.stop_all()
                self._json(200, {"ok": True})
            elif path == "/api/estop":
                state = bool(payload.get("state", True))
                ok, detail = publish_estop(state)
                self._json(200 if ok else 502, {"ok": ok, "detail": detail})
            elif path == "/api/nav/go":
                zone = str(payload.get("zone", "")).strip()
                if not zone:
                    self._json(400, {"error": "missing zone"})
                    return
                ok, detail = nav.go(zone)
                self._json(200 if ok else 503, {"ok": ok, "detail": detail} if ok else {"error": detail})
            elif path == "/api/nav/cancel":
                ok, detail = nav.cancel()
                self._json(200, {"ok": ok, "detail": detail})
            else:
                self.send_error(404)

        def do_OPTIONS(self):  # noqa: N802 -- basic CORS preflight for LAN clients
            self.send_response(204)
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Content-Type, X-Token")
            self.end_headers()

    return Handler


def main(args=None) -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument(
        "--scripts-dir",
        default=str(Path.home() / "ros2_ws" / "scripts"),
        help="Directory containing mode_*.sh",
    )
    parser.add_argument(
        "--maps-dir",
        default=str(Path.home() / "ros_maps"),
        help="Directory scanned for *.yaml map files",
    )
    # parse_known_args + drop anything from a stray "--ros-args ..." tail:
    # web_ui isn't an rclpy node, but if it's ever invoked in a way that
    # appends ROS args anyway (e.g. `ros2 run` composition), don't hard-fail
    # on them -- just ignore. web_ui.launch.py avoids this by using
    # ExecuteProcess instead of launch_ros.actions.Node in the first place.
    parser.add_argument("--token", default=None, help="shared secret required (X-Token header) for everything that moves or "
                        "starts something; default: generated and saved to ~/.config/robot_web_ui/token when listening "
                        "beyond localhost. Latching the E-STOP never needs it.")
    parser.add_argument("--no-token", action="store_true", help="disable the token (only for a closed network)")
    ns, _unknown = parser.parse_known_args(args=args)

    scripts_dir = Path(ns.scripts_dir).expanduser()
    maps_dir = Path(ns.maps_dir).expanduser()
    if not scripts_dir.is_dir():
        # Not fatal: the "Go to" card and E-STOP don't need the mode scripts. Starting a
        # run mode from the panel will fail with a clear error instead.
        print(f"[web_ui] WARNING: scripts dir not found: {scripts_dir} -- run-mode START buttons "
              "won't work; Go to / E-STOP still do")

    manager = ProcessManager(scripts_dir)
    nav = NavBridge()
    print("[web_ui] Go to: " + ("ROS bridge up" if nav.available else nav.error))
    token = None if ns.no_token else (ns.token or (load_or_create_token() if ns.host not in ("127.0.0.1", "localhost") else None))
    ros = RosBridge(nav)
    ext = Ext(ros, nav, token=token)
    print("[web_ui] drive/map/missions: " + ("ROS bridge up" if ros.available else ros.error))
    if token:
        print(f"[web_ui] TOKEN (needed for drive / missions / modes / body; the E-STOP button works without it): {token}")
        print(f"[web_ui] open once from a new device:  http://<robot-ip>:{ns.port}/?token={token}")
    else:
        print("[web_ui] WARNING: no token -- anyone on this network can drive the robot")
    handler = make_handler(manager, maps_dir, nav, ext, ros)
    httpd = ThreadingHTTPServer((ns.host, ns.port), handler)

    def _shutdown(*_a):
        # httpd.shutdown() blocks until serve_forever's loop notices and
        # exits -- but that loop runs on this same (signal-interrupted)
        # main thread, so calling it directly here deadlocks. Run it from
        # a separate thread instead so serve_forever can actually unblock.
        print("\n[web_ui] shutting down, stopping all running modes...")
        manager.stop_all()
        ext.shutdown()
        nav.shutdown()
        threading.Thread(target=httpd.shutdown, daemon=True).start()

    signal.signal(signal.SIGINT, _shutdown)
    signal.signal(signal.SIGTERM, _shutdown)

    print(f"[web_ui] serving on http://{ns.host}:{ns.port}  (scripts_dir={scripts_dir})")
    httpd.serve_forever()


if __name__ == "__main__":
    main()
