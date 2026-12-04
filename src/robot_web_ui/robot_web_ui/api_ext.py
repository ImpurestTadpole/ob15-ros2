"""HTTP routes for the DRIVE / MAP / MISSIONS / BODY / SYSTEM tabs (stdlib; ROS lives in ros_bridge.py, processes in jobs.py).

`Ext.get(path, qs)` / `Ext.post(path, payload)` return (status, content_type, body bytes) or None when the path is not theirs,
so server.py's handler can try them first. Token checking is done by the caller (`Ext.needs_token`).
"""

from __future__ import annotations

import json
import math
import time
from pathlib import Path

from . import jobs
from . import readiness as rd

# POSTs that never need the token (the e-stop latch is special-cased in needs_token).
OPEN_POSTS: set[str] = set()


def _j(code: int, payload: dict) -> tuple[int, str, bytes]:
    return code, "application/json", json.dumps(payload).encode()


class Ext:
    def __init__(self, bridge, nav, *, token: str | None, missions_dir: Path | None = None) -> None:
        self.bridge, self.nav, self.token = bridge, nav, token
        self.missions_dir = Path(missions_dir or jobs.MISSIONS_DIR).expanduser()
        self.mission = jobs.JobProcess("mission_runner")
        self.teach = jobs.JobProcess("teach_station")
        self.stack = jobs.JobProcess("nav_stack")
        self.started = time.time()
        if hasattr(bridge, "profile_fn"):
            bridge.profile_fn = self.profile

    # ── readiness gate: authoritative for anything that moves the base ──────
    def profile(self) -> tuple[str, str]:
        """(imu, map_mode) this stack is expected to run with: the panel's own launch command, else a guess from the nodes."""
        if self.stack.running():
            imu, mode = rd.profile_from_cmd(" ".join(self.stack.cmd))
            if imu or mode:
                return imu or "none", mode or "unknown"
        b = self.bridge
        try:
            names = {f"{ns.rstrip('/')}/{n}".replace("//", "/") for n, ns in b.node.get_node_names_and_namespaces()}
            return rd.profile_from_nodes(names, b.node.count_publishers("/bno055/imu") > 0)
        except Exception:
            return "bno055", "unknown"

    def gate(self, need: str):
        """None when the base may move, else a 409 response listing what is missing. Never touches the e-stop."""
        b = self.bridge
        if not b.available:
            return _j(503, {"error": b.error})
        miss = b.not_ready(need)
        if miss:
            return _j(409, {"error": "not ready: " + "; ".join(i["detail"] for i in miss), "not_ready": miss})
        return None

    # ── auth ──────────────────────────────────────────────────────────────
    def needs_token(self, path: str, payload: dict) -> bool:
        if self.token is None or path in OPEN_POSTS:
            return False
        if path == "/api/estop" and bool(payload.get("state", True)):      # latching the e-stop is always allowed
            return False
        return True

    def check_token(self, supplied: str | None) -> bool:
        return self.token is None or (supplied is not None and supplied == self.token)

    def shutdown(self) -> None:
        self.mission.stop()
        self.teach.stop()
        # the nav stack is deliberately NOT stopped when the panel exits: restarting the panel must not kill the robot's stack

    def _stack_external(self) -> list[str]:
        """Stack nodes that were started outside this panel (a terminal), so a second launch would fight them."""
        if not self.bridge.available or self.stack.running():
            return []
        names = {f"{ns.rstrip('/')}/{n}".replace("//", "/") for n, ns in self.bridge.node.get_node_names_and_namespaces()}
        return sorted(n for n in names if n in ("/bt_navigator", "/slam_toolbox", "/amcl", "/map_server", "/controller_server"))

    # ── GET ───────────────────────────────────────────────────────────────
    def get(self, path: str, qs: dict):
        b = self.bridge
        if path == "/api/auth":
            return _j(200, {"required": self.token is not None})
        if path == "/api/robot/state":
            st = b.state()
            st["mission_job"] = {k: v for k, v in self.mission.status().items() if k != "log"}
            st["teach_job"] = {k: v for k, v in self.teach.status().items() if k != "log"}
            return _j(200, st)
        if path == "/api/map.png":
            m = getattr(b, "map_png", lambda: None)() if b.available else None
            if not m:
                return _j(404, {"error": "no /map yet (is the nav stack up with a map?)"})
            return 200, "image/png", m[0]
        if path == "/api/waypoints":
            return _j(200, {"waypoints": jobs.read_waypoints(self.missions_dir / "waypoints.yaml")})
        if path == "/api/missions":
            return _j(200, {"missions": jobs.list_missions([self.missions_dir]), "job": self.mission.status()})
        if path == "/api/stations":
            return _j(200, {"stations": jobs.read_stations(self.missions_dir / "stations.yaml"),
                            "waypoints": [w["name"] for w in jobs.read_waypoints(self.missions_dir / "waypoints.yaml")],
                            "teach_job": self.teach.status(), "mission_job": self.mission.status()})
        if path == "/api/stack":
            return _j(200, {"maps": jobs.list_stack_maps(), "job": self.stack.status(), "external": self._stack_external(),
                            "map_info": b.map_info() if b.available else None,
                            "startup": rd.startup_state(b.readiness() if b.available else [],
                                                        (time.time() - self.stack.started_at) if self.stack.started_at else None,
                                                        self.stack.running())})
        if path == "/api/system":
            info = jobs.system_info()
            info["panel_uptime_s"] = round(time.time() - self.started, 1)
            if b.available:
                info["nodes"] = sorted({f"{ns.rstrip('/')}/{n}".replace("//", "/") for n, ns in b.node.get_node_names_and_namespaces()})
            info["ros"] = b.available
            return _j(200, info)
        return None

    # ── POST ──────────────────────────────────────────────────────────────
    def post(self, path: str, p: dict):
        b = self.bridge
        if path == "/api/auth/check":
            return _j(200, {"ok": True})            # reaching here means the token (if any) was accepted by the caller
        if path == "/api/drive":
            if not b.available:
                return _j(503, {"error": b.error})
            if any(abs(float(p.get(k, 0.0) or 0.0)) > 0 for k in ("vx", "vy", "wz")):     # stopping is never gated
                blocked = self.gate("drive")
                if blocked:
                    b.drive(0.0, 0.0, 0.0)           # readiness lost mid-drive: stop at once
                    return blocked
            ok, msg = b.drive(p.get("vx", 0.0), p.get("vy", 0.0), p.get("wz", 0.0), bool(p.get("strafe")))
            return _j(200 if ok else 409, {"ok": ok, "detail": msg})
        if path == "/api/goto":
            if self.mission.running():
                return _j(409, {"error": "a mission is running; stop it first"})
            try:
                if "waypoint" in p:
                    wp = next((w for w in jobs.read_waypoints(self.missions_dir / "waypoints.yaml") if w["name"] == p["waypoint"]), None)
                    if wp is None:
                        return _j(404, {"error": f"unknown waypoint {p['waypoint']!r}"})
                    x, y, yaw = wp["x"], wp["y"], wp["yaw"]
                else:
                    x, y, yaw = float(p["x"]), float(p["y"]), float(p.get("yaw", 0.0))
            except (KeyError, TypeError, ValueError):
                return _j(400, {"error": "need waypoint, or x, y and yaw"})
            if not all(math.isfinite(v) for v in (x, y, yaw)):
                return _j(400, {"error": "pose is not finite"})
            blocked = self.gate("nav")
            if blocked:
                return blocked
            ok, msg = b.goto(x, y, yaw)
            return _j(200 if ok else 409, {"ok": ok, "detail": msg})
        if path == "/api/goto/cancel":
            ok, msg = b.cancel_goal()
            nav_ok, nav_msg = self.nav.cancel() if self.nav.available else (True, "")
            return _j(200, {"ok": ok, "detail": msg, "go_to_zone": nav_msg if nav_ok else ""})
        if path == "/api/initialpose":
            blocked = self.gate("drive")         # the base frame must be trustworthy; AMCL itself is what this pose fixes
            if blocked:
                return blocked
            try:
                ok, msg = b.set_initial_pose(float(p["x"]), float(p["y"]), float(p.get("yaw", 0.0)))
            except (KeyError, TypeError, ValueError):
                return _j(400, {"error": "need x, y, yaw"})
            return _j(200 if ok else 503, {"ok": ok, "detail": msg})
        if path == "/api/waypoints/save":
            name = str(p.get("name", "")).strip()
            pose = (p["x"], p["y"], p.get("yaw", 0.0)) if "x" in p and "y" in p else (b.current_map_pose() if b.available else None)
            if pose is None:
                return _j(409, {"error": "no map->base_link pose: is SLAM/AMCL running?"})
            try:
                jobs.save_waypoint(name, float(pose[0]), float(pose[1]), float(pose[2]), self.missions_dir / "waypoints.yaml")
            except ValueError as exc:
                return _j(400, {"error": str(exc)})
            return _j(200, {"ok": True, "detail": f"saved {name}"})
        if path == "/api/waypoints/delete":
            ok = jobs.delete_waypoint(str(p.get("name", "")), self.missions_dir / "waypoints.yaml")
            return _j(200 if ok else 404, {"ok": ok})
        if path == "/api/mission/run":
            return self._run_mission(p)
        if path == "/api/mission/stop":
            ok, msg = b.mission_stop() if b.available else (False, b.error)
            return _j(200, {"ok": ok, "detail": msg, "running": self.mission.running()})
        if path == "/api/mission/kill":
            self.mission.stop()
            return _j(200, {"ok": True})
        if path == "/api/stations/teach":
            if self.mission.running() or self.teach.running():
                return _j(409, {"error": "a mission or a teach is already running"})
            try:
                cmd = jobs.teach_cmd(str(p.get("name", "")), predock=bool(p.get("predock")), back=float(p.get("back", 0.70)),
                                     region=str(p.get("region", "")), profile=str(p.get("policy_profile", "")),
                                     predock_waypoint=str(p.get("predock_waypoint", "")))
                self.teach.start(cmd)
            except (ValueError, RuntimeError, OSError) as exc:
                return _j(400, {"error": str(exc)})
            return _j(200, {"ok": True, "cmd": " ".join(cmd)})
        if path == "/api/stations/run":
            try:
                graph = jobs.build_station_graph(
                    str(p.get("station", "")), go_predock=str(p.get("go_predock", "")), measure_only=bool(p.get("measure_only")),
                    policy_profile=str(p.get("policy_profile", "")), duration_s=p.get("duration_s"),
                    undock_on_fail=bool(p.get("undock_on_fail", True)))
            except ValueError as exc:
                return _j(400, {"error": str(exc)})
            try:
                from ob15_mission.graph import MissionGraphError, load_graph     # same validation the runner applies
                try:
                    load_graph(graph)
                except MissionGraphError as exc:
                    return _j(400, {"error": f"graph rejected: {exc}"})
            except ImportError:
                pass
            path_ = jobs.write_temp_graph(graph, str(p.get("station")) + ("_measure" if p.get("measure_only") else ""), self.missions_dir)
            return self._run_mission({"file": path_, "_internal": True})
        if path == "/api/stack/start":
            ext_nodes = self._stack_external()
            if ext_nodes:
                return _j(409, {"error": "a nav stack is already running (started outside the panel: " + ", ".join(ext_nodes)
                                         + "). Stop it where it was started, then start it here."})
            if self.stack.running():
                return _j(409, {"error": "the panel already started a stack"})
            if self.mission.running() or self.teach.running():
                return _j(409, {"error": "a mission is running"})
            try:
                cmd = jobs.stack_cmd(str(p.get("mode", "")), str(p.get("map", "")), imu=str(p.get("imu", "bno055")))
                self.stack.start(cmd)
            except (ValueError, RuntimeError, OSError) as exc:
                return _j(400, {"error": str(exc)})
            return _j(200, {"ok": True, "cmd": " ".join(cmd)})
        if path == "/api/stack/stop":
            if not self.stack.running():
                return _j(409, {"error": "the panel did not start the running stack: stop it where it was started"})
            if self.mission.running() or self.bridge._drive_active:
                return _j(409, {"error": "a mission is running or the base is being driven"})
            self.stack.stop(timeout_s=20.0)
            return _j(200, {"ok": True})
        if path == "/api/body":
            ok, msg = b.body_move(str(p.get("kind", "")), p.get("params") or {}, bool(p.get("unlock")))
            return _j(200 if ok else 409, {"ok": ok, "detail": msg})
        return None

    def _run_mission(self, p: dict):
        if not self.bridge.available:
            return _j(503, {"error": self.bridge.error})
        if self.mission.running() or self.teach.running():
            return _j(409, {"error": "a mission or a teach is already running"})
        if self.bridge._drive_active:
            return _j(409, {"error": "manual driving is active"})
        if self.bridge._estop:
            return _j(409, {"error": "e-stop is latched: clear it first"})
        blocked = self.gate("mission")
        if blocked:
            return blocked
        f = str(p.get("file", ""))
        allowed = {m["file"] for m in jobs.list_missions([self.missions_dir])}
        if f not in allowed and not (p.get("_internal") and Path(f).parent == self.missions_dir):
            return _j(404, {"error": "unknown mission file"})
        try:
            self.mission.start(jobs.mission_cmd(f))
        except (RuntimeError, OSError) as exc:
            return _j(400, {"error": str(exc)})
        return _j(200, {"ok": True, "cmd": " ".join(self.mission.cmd)})


def stream_camera(handler, bridge) -> None:
    """multipart/x-mixed-replace MJPEG until the browser disconnects."""
    if not bridge.available:
        handler.send_error(503, bridge.error)
        return
    first = bridge.camera_frame(timeout=3.0)
    if first is None:
        handler.send_error(503, bridge.error or "no camera frames (stream off during a policy run?)")
        return
    handler.send_response(200)
    handler.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
    handler.send_header("Cache-Control", "no-store")
    handler.end_headers()
    frame = first
    try:
        while True:
            handler.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(frame))
            handler.wfile.write(frame)
            handler.wfile.write(b"\r\n")
            nxt = bridge.camera_frame(timeout=2.0)
            if nxt is None:
                break
            frame = nxt
    except (BrokenPipeError, ConnectionResetError):
        pass
