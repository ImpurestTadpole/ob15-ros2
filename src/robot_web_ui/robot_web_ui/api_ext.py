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
OPEN_POSTS: set[str] = {"/api/task/plan"}      # read-only: builds and returns a plan, moves nothing


def _j(code: int, payload: dict) -> tuple[int, str, bytes]:
    return code, "application/json", json.dumps(payload).encode()


class Ext:
    def __init__(self, bridge, nav, *, token: str | None, missions_dir: Path | None = None, maps_dir: Path | None = None) -> None:
        self.bridge, self.nav, self.token = bridge, nav, token
        self.missions_dir = Path(missions_dir or jobs.MISSIONS_DIR).expanduser()
        self.mission = jobs.JobProcess("mission_runner")
        self.teach = jobs.JobProcess("teach_station")
        self.stack = jobs.JobProcess("nav_stack")
        self.explore = jobs.JobProcess("explore")
        self.selftest = jobs.JobProcess("selftest")
        self.selftest_json = self.missions_dir / "selftest.json"
        self.zones_file: str | Path | None = None       # default: robot_zones/config/apartment_zones.yaml (read only)
        self.zones_overlay = self.missions_dir / "zones.yaml"     # zones drawn in the panel
        self.maps_dir = Path(maps_dir or jobs.MAPS_DIR).expanduser()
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

    def current_map_id(self) -> str | None:
        """Id of the map the stack uses now: the loaded map's content hash, `live` for an unsaved SLAM map, None if unknown."""
        b = self.bridge
        if not b.available:
            return None
        info = b.map_info()
        if info.get("source") == "slam":
            return jobs.LIVE
        y = info.get("yaml")
        if info.get("source") == "saved" and y:
            try:
                mt = Path(y).stat().st_mtime
                c = getattr(self, "_mid_cache", None)
                if c is None or c[0] != (y, mt):
                    self._mid_cache = c = ((y, mt), jobs.map_identity(y))
                return c[1]
            except (OSError, KeyError, ValueError):
                return None
        return None

    def _annotated_waypoints(self) -> list[dict]:
        cur = self.current_map_id()
        out = []
        for w in jobs.read_waypoints(self.missions_dir / "waypoints.yaml"):
            verdict, why = jobs.check_map(w["map_id"], cur)
            out.append({**w, "map_status": verdict, "map_why": why})
        return out

    # ── auth ──────────────────────────────────────────────────────────────
    def needs_token(self, path: str, payload: dict) -> bool:
        if self.token is None or path in OPEN_POSTS:
            return False
        if path == "/api/selftest/run" and not payload.get("motion") and not payload.get("estop_roundtrip"):
            return False                                  # read-only checks move nothing and touch nothing
        if path == "/api/estop" and bool(payload.get("state", True)):      # latching the e-stop is always allowed
            return False
        return True

    def check_token(self, supplied: str | None) -> bool:
        return self.token is None or (supplied is not None and supplied == self.token)

    def shutdown(self) -> None:
        self.mission.stop()
        self.teach.stop()
        self.explore.stop(timeout_s=20.0, kill=False)
        self.selftest.stop(timeout_s=10.0, kill=False)       # selftest zeroes the base itself on SIGTERM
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
            st = b.state(joints="joints" in qs)
            st["mission_job"] = {k: v for k, v in self.mission.status().items() if k != "log"}
            st["teach_job"] = {k: v for k, v in self.teach.status().items() if k != "log"}
            return _j(200, st)
        if path == "/api/map.png":
            m = getattr(b, "map_png", lambda: None)() if b.available else None
            if not m:
                return _j(404, {"error": "no /map yet (is the nav stack up with a map?)"})
            return 200, "image/png", m[0]
        if path == "/api/waypoints":
            return _j(200, {"waypoints": self._annotated_waypoints(), "current_map": self.current_map_id()})
        if path == "/api/missions":
            return _j(200, {"missions": jobs.list_missions([self.missions_dir]), "job": self.mission.status()})
        if path == "/api/stations":
            cur = self.current_map_id()
            stations = [{**x, "predock_map_status": jobs.check_map(x.get("predock_map_id"), cur)[0] if x.get("predock", {}).get("x") is not None else "none"}
                        for x in jobs.read_stations(self.missions_dir / "stations.yaml")]
            return _j(200, {"stations": stations, "current_map": cur,
                            "waypoints": [w["name"] for w in jobs.read_waypoints(self.missions_dir / "waypoints.yaml")],
                            "teach_job": self.teach.status(), "mission_job": self.mission.status()})
        if path == "/api/zones":
            return _j(200, self._zones())
        if path == "/api/tasks":
            mods = self._tasks()
            if mods is None:
                return _j(503, {"error": "ob15_mission is not importable here: source the workspace before starting the panel"})
            tasks, do_task = mods
            try:
                return _j(200, tasks.registry(self.missions_dir / "stations.yaml", self.zones_file or tasks.ZONES_FILE,
                                                    do_task._share_policies(), current_map=self.current_map_id(), zones_overlay=self.zones_overlay))
            except Exception as exc:        # a broken yaml must show as an error, not a dead panel
                return _j(500, {"error": f"{type(exc).__name__}: {exc}"})
        if path == "/api/explore":
            return _j(200, {"job": self.explore.status(), "maps": sorted(p.stem for p in self.maps_dir.glob("*.yaml")) if self.maps_dir.is_dir() else [],
                            "slam": self.profile()[1] == "slam" if b.available else False})
        if path == "/api/stack":
            return _j(200, {"maps": jobs.list_stack_maps(), "job": self.stack.status(), "external": self._stack_external(),
                            "map_info": b.map_info() if b.available else None,
                            "startup": rd.startup_state(b.readiness() if b.available else [],
                                                        (time.time() - self.stack.started_at) if self.stack.started_at else None,
                                                        self.stack.running())})
        if path == "/api/selftest":
            return _j(200, {"job": self.selftest.status(), "report": jobs.read_selftest(self.selftest_json),
                            "motion": {k: {"what": v[0], "moves": v[1], "needs": v[2]} for k, v in jobs.SELFTEST_MOTION.items()}})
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
                    wp = next((w for w in self._annotated_waypoints() if w["name"] == p["waypoint"]), None)
                    if wp is None:
                        return _j(404, {"error": f"unknown waypoint {p['waypoint']!r}"})
                    if wp["map_status"] in ("mismatch", "unknown"):      # same rule as the mission runner: never drive to another map's pose
                        return _j(409, {"error": f"waypoint {wp['name']!r}: {wp['map_why']}"})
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
            blocked = self.gate("pose")          # odom / EKF / TF only: setting a pose moves nothing, so the e-stop may be latched
            if blocked:
                return blocked
            try:
                ok, msg = b.set_initial_pose(float(p["x"]), float(p["y"]), float(p.get("yaw", 0.0)))
            except (KeyError, TypeError, ValueError):
                return _j(400, {"error": "need x, y, yaw"})
            return _j(200 if ok else 503, {"ok": ok, "detail": msg})
        if path == "/api/relocalize":
            # matches the live scan to the loaded map and sets AMCL's pose only if unambiguous. Moves nothing, but the robot
            # must stand still, so it is refused while driving / navigating / running a mission.
            blocked = self.gate("pose")
            if blocked:
                return blocked
            if b._drive_active or self.mission.running() or (b.state().get("goal") or {}).get("state") in ("sending", "navigating"):
                return _j(409, {"error": "the robot must stand still: stop driving / navigation / the mission first"})
            ok, out = b.relocalize()
            return _j(200 if ok else 503, {"ok": ok, **out})
        if path == "/api/waypoints/save":
            name = str(p.get("name", "")).strip()
            pose = (p["x"], p["y"], p.get("yaw", 0.0)) if "x" in p and "y" in p else (b.current_map_pose() if b.available else None)
            if pose is None:
                return _j(409, {"error": "no map->base_link pose: is SLAM/AMCL running?"})
            try:
                mid = self.current_map_id() or ""
                jobs.save_waypoint(name, float(pose[0]), float(pose[1]), float(pose[2]), self.missions_dir / "waypoints.yaml", mid)
            except ValueError as exc:
                return _j(400, {"error": str(exc)})
            return _j(200, {"ok": True, "detail": f"saved {name}" + (f" on map {mid}" if mid else " (map unknown: not tagged)")})
        if path == "/api/waypoints/delete":
            ok = jobs.delete_waypoint(str(p.get("name", "")), self.missions_dir / "waypoints.yaml")
            return _j(200 if ok else 404, {"ok": ok})
        if path == "/api/zones/save":
            cur = self.current_map_id()
            if not cur:
                return _j(409, {"error": "cannot tell which map is loaded: a zone is only meaningful on its map"})
            try:
                jobs.save_zone(str(p.get("name", "")).strip(), p.get("polygon"), str(p.get("type") or "manipulation"), cur, self.zones_overlay)
            except (ValueError, OSError) as exc:
                return _j(400, {"error": str(exc)})
            return _j(200, {"ok": True, "detail": f"saved zone {p.get('name')} on map {cur}"})
        if path == "/api/zones/delete":
            ok = jobs.delete_zone(str(p.get("name", "")), self.zones_overlay)
            return _j(200 if ok else 404, {"ok": ok, "detail": "" if ok else "only zones drawn in the panel can be deleted here"})
        if path in ("/api/stations/set_predock", "/api/stations/set_station"):
            from_here = path.endswith("set_station")
            if not b.available:
                return _j(503, {"error": b.error})
            if self.mission.running() or self.teach.running() or self.explore.running() or b._drive_active:
                return _j(409, {"error": "something else is running or moving the robot"})
            blocked = self.gate("pose")
            if blocked:
                return blocked
            name = str(p.get("station", "")).strip()
            if not jobs.NAME_RE.match(name):
                return _j(400, {"error": "bad station name"})
            if not any(s["name"] == name for s in jobs.read_stations(self.missions_dir / "stations.yaml")):
                return _j(404, {"error": f"unknown station {name!r}"})
            if self.current_map_id() in (None,):
                return _j(409, {"error": "cannot tell which map is loaded: the predock would not be tagged"})
            cmd = ["ros2", "run", "ob15_mission", "set_predock", name, "--stations-file", str(self.missions_dir / "stations.yaml")]
            if from_here:
                cmd.append("--from-here")          # relocalize, then target = the map pose (the robot stands ON the working spot)
            try:
                self.mission.start(cmd)
            except (RuntimeError, OSError) as exc:
                return _j(400, {"error": str(exc)})
            return _j(200, {"ok": True, "cmd": " ".join(cmd)})
        if path == "/api/task/plan":
            plan, err = self._plan(p)
            return _j(200, plan.to_dict()) if plan else _j(503, {"error": err})
        if path == "/api/task/run":
            plan, err = self._plan(p)
            if plan is None:
                return _j(503, {"error": err})
            if not plan.ok:
                return _j(409, {"error": "refused: " + "; ".join(plan.reasons), "plan": plan.to_dict()})
            if self.explore.running():
                return _j(409, {"error": "the explorer is running"})
            try:
                cmd = self._task_cmd(p)
            except (TypeError, ValueError) as exc:
                return _j(400, {"error": str(exc)})
            started = self._run_mission({"_task": True, "_cmd": cmd})
            return started if started[0] != 200 else _j(200, {"ok": True, "cmd": " ".join(self.mission.cmd), "plan": plan.to_dict()})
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
                cmd = jobs.stack_cmd(str(p.get("mode", "")), str(p.get("map", "")), imu=str(p.get("imu", "bno055")),
                                     mapping_tuned=bool(p.get("mapping_tuned", True)))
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
        if path == "/api/selftest/run":
            motion = [str(m) for m in (p.get("motion") or [])]
            roundtrip = bool(p.get("estop_roundtrip"))
            if self.selftest.running():
                return _j(409, {"error": "a self-test is already running"})
            if self.mission.running() or self.teach.running() or self.explore.running() or b._drive_active:
                return _j(409, {"error": "something else is moving the robot (mission / teach / explore / manual drive): the self-test needs the base to itself"})
            if motion:
                if not p.get("confirm"):
                    return _j(400, {"error": "tick 'I am at the e-stop and the way is clear' to run motion tests"})
                blocked = self.gate("drive")
                if blocked:
                    return blocked
            try:
                cmd = jobs.selftest_cmd(self.selftest_json, motion, roundtrip, bool(p.get("confirm")))
                self.missions_dir.mkdir(parents=True, exist_ok=True)
                self.selftest.start(cmd)
            except (ValueError, RuntimeError, OSError) as exc:
                return _j(400, {"error": str(exc)})
            return _j(200, {"ok": True, "cmd": " ".join(cmd)})
        if path == "/api/selftest/stop":
            if self.selftest.running():
                self.selftest.stop(timeout_s=10.0, kill=False)      # SIGTERM: the tool publishes zero and exits
            return _j(200, {"ok": True, "running": self.selftest.running()})
        if path == "/api/explore/start":
            if not b.available:
                return _j(503, {"error": b.error})
            if self.profile()[1] != "slam":
                return _j(409, {"error": "exploring needs the stack in SLAM mode (SYSTEM > NAV STACK > MAP: build a new map)"})
            if self.explore.running() or self.mission.running() or self.teach.running() or b._drive_active:
                return _j(409, {"error": "something else is already moving the robot (explore / mission / teach / manual drive)"})
            blocked = self.gate("mission")
            if blocked:
                return blocked
            try:
                name = str(p.get("name", "")).strip()
                if (self.maps_dir / f"{name}.yaml").exists() and not p.get("overwrite"):
                    return _j(409, {"error": f"a map called {name!r} already exists in {self.maps_dir}: pick another name or tick overwrite"})
                cmd = jobs.explore_cmd(name, float(p.get("fence_radius_m", 2.5)), float(p.get("max_duration_s", 900.0)), bool(p.get("dry_run")))
                self.explore.start(cmd)
            except (ValueError, RuntimeError, OSError, TypeError) as exc:
                return _j(400, {"error": str(exc)})
            return _j(200, {"ok": True, "cmd": " ".join(cmd)})
        if path == "/api/explore/stop":
            # the explorer cancels its Nav2 goal and zeroes the base itself; we never SIGKILL it
            ok, msg = b.mission_stop() if b.available else (False, b.error)
            if self.explore.running():
                self.explore.stop(timeout_s=20.0, kill=False)
            return _j(200, {"ok": ok, "detail": msg, "running": self.explore.running()})
        if path == "/api/map/save":
            if not b.available:
                return _j(503, {"error": b.error})
            if self.explore.running():
                return _j(409, {"error": "the explorer saves the map itself when it finishes; stop it first to save now"})
            if self.profile()[1] != "slam":
                return _j(409, {"error": "saving needs the stack in SLAM mode (slam_toolbox running)"})
            name = str(p.get("name", "")).strip()
            if not jobs.NAME_RE.match(name):
                return _j(400, {"error": "map names are letters, digits, _ and - (starting with a letter)"})
            if (self.maps_dir / f"{name}.yaml").exists() and not p.get("overwrite"):
                return _j(409, {"error": f"a map called {name!r} already exists: pick another name or tick overwrite"})
            self.maps_dir.mkdir(parents=True, exist_ok=True)
            out = b.save_map(str(self.maps_dir / name))
            ok = out.get("pgm_yaml") == "ok" and out.get("posegraph") == "ok"
            retagged = []
            if out.get("pgm_yaml") == "ok" and p.get("retag_live", True):
                try:
                    retagged = jobs.retag_live(self.missions_dir / "waypoints.yaml", self.missions_dir / "stations.yaml",
                                               jobs.map_identity(self.maps_dir / f"{name}.yaml"))
                except (OSError, KeyError, ValueError) as exc:
                    out["retag"] = f"failed: {exc}"
            return _j(200 if ok else 502, {"ok": ok, **out, "retagged": retagged})
        if path == "/api/body":
            ok, msg = b.body_move(str(p.get("kind", "")), p.get("params") or {}, bool(p.get("unlock")))
            return _j(200 if ok else 409, {"ok": ok, "detail": msg})
        return None

    # ── do_task: zone -> station -> policy ───────────────────────────────
    def _zones(self) -> dict:
        """Zones for the map: the zones file (read only) + the panel's overlay, each with its polygon, map id and whether that is the loaded map."""
        import yaml
        cur = self.current_map_id()
        try:
            base = yaml.safe_load(Path(self.zones_file or self._default_zones_file()).expanduser().read_text()) or {}
        except (OSError, yaml.YAMLError, TypeError):
            base = {}
        over = {str(z["name"]): z for z in jobs.read_overlay_zones(self.zones_overlay)}
        out = []
        for z in (base.get("zones") or []):
            if isinstance(z, dict) and z.get("name") and str(z["name"]) not in over and z.get("region_polygon"):
                out.append({"name": str(z["name"]), "type": z.get("type", ""), "polygon": z["region_polygon"], "map_id": "", "source": "base"})
        for z in over.values():
            out.append({"name": str(z["name"]), "type": z.get("type", ""), "polygon": z.get("region_polygon") or [], "map_id": str(z.get("map_id") or ""), "source": "overlay"})
        stations = {}
        for s in jobs.read_stations(self.missions_dir / "stations.yaml"):
            stations.setdefault(s.get("region") or "", []).append(s["name"])
        for z in out:
            z["map_status"] = jobs.check_map(z["map_id"], cur)[0] if z["map_id"] else "untagged"
            z["stations"] = stations.get(z["name"], [])
        return {"zones": out, "current_map": cur}

    def _default_zones_file(self):
        mods = self._tasks()
        return mods[0].ZONES_FILE if mods else "~/ros2_ws/src/robot_zones/config/apartment_zones.yaml"

    def _tasks(self):
        """ob15_mission's pure planner (importable once the workspace is sourced), or None."""
        try:
            from ob15_mission import do_task, tasks
            return tasks, do_task
        except ImportError:
            return None

    def _plan(self, p: dict):
        mods = self._tasks()
        if mods is None:
            return None, "ob15_mission is not importable here: source the workspace before starting the panel"
        tasks, do_task = mods
        try:
            dur = p.get("duration_s")
            plan = tasks.plan_task(
                str(p.get("zone", "")), station=str(p.get("station") or "") or None, policy=str(p.get("policy") or "") or None,
                task_text=str(p["task"]) if p.get("task") else None, duration_s=float(dur) if dur not in (None, "") else None,
                return_to=str(p.get("return_to") or "") or None, relocalize=bool(p.get("relocalize", True)), undock=bool(p.get("undock", True)),
                stations_file=self.missions_dir / "stations.yaml", zones_file=self.zones_file or tasks.ZONES_FILE,
                zones_overlay=self.zones_overlay, policies_file=do_task._share_policies())
        except (ValueError, TypeError) as exc:
            return None, str(exc)
        return plan, ""

    def _task_cmd(self, p: dict) -> list[str]:
        cmd = ["ros2", "run", "ob15_mission", "do_task", str(p["zone"])]
        for key, flag in (("station", "--station"), ("policy", "--policy"), ("task", "--task"), ("return_to", "--return-to")):
            if p.get(key):
                cmd += [flag, str(p[key])]
        if p.get("duration_s") not in (None, ""):
            cmd += ["--duration", f"{float(p['duration_s']):g}"]
        if not p.get("relocalize", True):
            cmd.append("--no-relocalize")
        if not p.get("undock", True):
            cmd.append("--no-undock")
        return cmd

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
        if not p.get("_task") and f not in allowed and not (p.get("_internal") and Path(f).parent == self.missions_dir):
            return _j(404, {"error": "unknown mission file"})
        try:
            self.mission.start(p["_cmd"] if p.get("_task") else jobs.mission_cmd(f))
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
