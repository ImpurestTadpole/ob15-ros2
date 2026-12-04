"""Missions, stations, waypoints and the subprocesses behind them (no rclpy: unit-testable).

Everything here goes through the existing tools: `ros2 run ob15_mission mission_runner` (which handles stowed arms,
handoff to LeRobot, undock) and `ros2 run ob15_mission teach_station`. The panel never drives the base itself for these.
"""

from __future__ import annotations

import json
import os
import re
import signal
import subprocess
import threading
import time
from collections import deque
from pathlib import Path
from typing import Any

import yaml

MISSIONS_DIR = Path("~/ob15_missions").expanduser()
NAME_RE = re.compile(r"^[A-Za-z][A-Za-z0-9_-]{0,63}$")


class JobProcess:
    """One subprocess (mission runner or teach_station) with a bounded log, in its own process group."""

    def __init__(self, label: str) -> None:
        self.label = label
        self.proc: subprocess.Popen | None = None
        self.cmd: list[str] = []
        self.started_at: float | None = None
        self.log: deque[str] = deque(maxlen=1500)
        self.lock = threading.Lock()

    def running(self) -> bool:
        return self.proc is not None and self.proc.poll() is None

    def start(self, cmd: list[str], cwd: str | None = None) -> None:
        with self.lock:
            if self.running():
                raise RuntimeError(f"{self.label} is already running")
            self.log.clear()
            self.cmd = cmd
            self.proc = subprocess.Popen(cmd, cwd=cwd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                         bufsize=1, preexec_fn=os.setsid)
            self.started_at = time.time()
            threading.Thread(target=self._pump, args=(self.proc,), daemon=True).start()

    def _pump(self, proc: subprocess.Popen) -> None:
        for line in proc.stdout:
            self.log.append(line.rstrip("\n"))
        self.log.append(f"[web_ui] exited (code={proc.poll()})")

    def stop(self, timeout_s: float = 8.0, kill: bool = True) -> None:
        """SIGINT the group (the mission runner then hands the hardware back and stops the base), SIGKILL after timeout_s
        (kill=False: never SIGKILL, e.g. the explorer, which must cancel its Nav2 goal itself; the log says if it did not exit)."""
        with self.lock:
            if not self.running():
                return
            pgid = os.getpgid(self.proc.pid)
            try:
                os.killpg(pgid, signal.SIGINT)
                self.proc.wait(timeout=timeout_s)
            except subprocess.TimeoutExpired:
                if not kill:
                    self.log.append("[web_ui] did not exit after SIGINT: use the E-STOP")
                    return
                self.log.append("[web_ui] SIGINT timed out, sending SIGKILL")
                try:
                    os.killpg(pgid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
            except ProcessLookupError:
                pass

    def status(self) -> dict:
        run = self.running()
        return {"label": self.label, "running": run, "cmd": " ".join(self.cmd), "started_at": self.started_at if run else None,
                "exit_code": None if run or self.proc is None else self.proc.poll(), "log": list(self.log)[-60:]}


# ── missions ──────────────────────────────────────────────────────────────────
def list_missions(dirs: list[Path] | None = None) -> list[dict]:
    """Mission graph files (*.json with an ob15/ohho taskgraph schema) in ~/ob15_missions and the package examples."""
    out = []
    for d in dirs or [MISSIONS_DIR]:
        for f in sorted(Path(d).expanduser().glob("*.json")) if Path(d).expanduser().is_dir() else []:
            if f.name.startswith("_web_"):
                continue
            try:
                g = json.loads(f.read_text())
            except (OSError, ValueError):
                continue
            if not isinstance(g, dict) or "taskgraph" not in str(g.get("schema", "")):
                continue
            out.append({"file": str(f), "name": str(g.get("name") or f.stem),
                        "subtasks": [{"id": t.get("id"), "backend": t.get("backend")} for t in g.get("subtasks", [])]})
    return out


def mission_cmd(path: str) -> list[str]:
    return ["ros2", "run", "ob15_mission", "mission_runner", "--ros-args", "-p", f"mission:={path}"]


def write_temp_graph(graph: dict, name: str, directory: Path = MISSIONS_DIR) -> str:
    directory.mkdir(parents=True, exist_ok=True)
    p = directory / f"_web_{name}.json"
    p.write_text(json.dumps(graph, indent=2))
    return str(p)


def build_station_graph(station: str, *, go_predock: str = "", measure_only: bool = False, policy_profile: str = "",
                        duration_s: float | None = None, undock_on_fail: bool = True) -> dict:
    """[nav2 predock waypoint] -> station -> [policy]. All steps are existing mission backends."""
    if not NAME_RE.match(station):
        raise ValueError(f"bad station name {station!r}")
    tasks: list[dict[str, Any]] = []
    prev: list[str] = []
    if go_predock:
        tasks.append({"id": "go-predock", "backend": "nav2", "depends_on": [], "params": {"waypoint": go_predock}})
        prev = ["go-predock"]
    tasks.append({"id": "dock", "backend": "station", "depends_on": prev,
                  "params": {"station": station, "measure_only": bool(measure_only), "undock_on_fail": bool(undock_on_fail)}})
    if policy_profile and not measure_only:
        params: dict[str, Any] = {"profile": policy_profile}
        if duration_s:
            params["duration_s"] = float(duration_s)
        tasks.append({"id": "policy", "backend": "policy", "depends_on": ["dock"], "params": params})
    return {"schema": "ob15.taskgraph/v1", "name": f"web_{station}{'_measure' if measure_only else ''}", "subtasks": tasks}


# ── stations / waypoints (YAML written by the ob15_mission tools; read directly so no ROS import is needed) ──
def read_stations(path: Path | None = None) -> list[dict]:
    p = Path(path or MISSIONS_DIR / "stations.yaml").expanduser()
    if not p.exists():
        return []
    try:
        data = yaml.safe_load(p.read_text()) or {}
    except (OSError, yaml.YAMLError):
        return []
    out = []
    for e in data.get("stations") or []:
        sig = p.parent / str(e.get("signature") or "-")
        pre = p.parent / str(e.get("predock_signature") or "-")
        out.append({"name": e.get("name"), "region": e.get("region", ""), "policy_profile": e.get("policy_profile", ""),
                    "predock": e.get("predock") or {}, "predock_map_id": str((e.get("predock") or {}).get("map_id") or ""), "predock_offset": e.get("predock_offset"),
                    "tolerance": e.get("tolerance") or {}, "taught": e.get("taught") or {},
                    "has_signature": sig.is_file(), "has_predock_signature": pre.is_file()})
    return out


# ── map identity (same format as ob15_mission.mapid: "<name>@<12 hex>", or "live" for an unsaved SLAM map) ──
LIVE = "live"


def map_identity(yaml_path: str | Path) -> str:
    import hashlib
    p = Path(yaml_path).expanduser()
    meta = yaml.safe_load(p.read_text(encoding="utf-8"))
    img = Path(meta["image"])
    img = img if img.is_absolute() else p.parent / img
    h = hashlib.sha256(img.read_bytes())
    h.update(f"|{float(meta['resolution']):.6f}|{[round(float(v), 6) for v in meta['origin'][:2]]}".encode())
    return f"{p.stem}@{h.hexdigest()[:12]}"


def check_map(entry_id: str | None, current: str | None) -> tuple[str, str]:
    """("ok" | "untagged" | "mismatch" | "unknown", why): may a landmark recorded on entry_id be used on the loaded map?"""
    entry_id = (entry_id or "").strip()
    sha = lambda i: i.split("@", 1)[1] if "@" in i else ""      # noqa: E731
    if not entry_id:
        return "untagged", "no map id recorded (saved before maps were tracked)"
    if not current:
        return "unknown", "cannot tell which map is loaded"
    if entry_id == current or (sha(entry_id) and sha(entry_id) == sha(current)):
        return "ok", ""
    if entry_id == LIVE:
        return "mismatch", f"recorded in an unsaved live SLAM session, but {current} is loaded"
    if current == LIVE:
        return "mismatch", f"recorded on {entry_id}, but only the live SLAM map is loaded"
    return "mismatch", f"recorded on map {entry_id}, but {current} is loaded"


def read_waypoints(path: Path | None = None) -> list[dict]:
    p = Path(path or MISSIONS_DIR / "waypoints.yaml").expanduser()
    if not p.exists():
        return []
    try:
        data = yaml.safe_load(p.read_text()) or {}
    except (OSError, yaml.YAMLError):
        return []
    out = []
    for w in data.get("waypoints") or []:
        pos = w.get("position") if isinstance(w.get("position"), dict) else w
        try:
            yaw = float(w["yaw"]) if "yaw" in w else float(w.get("yaw_deg", 0.0)) * 3.141592653589793 / 180.0
            out.append({"name": str(w["name"]), "x": float(pos["x"]), "y": float(pos["y"]), "yaw": yaw, "map_id": str(w.get("map_id") or "")})
        except (KeyError, TypeError, ValueError):
            continue
    return out


def save_waypoint(name: str, x: float, y: float, yaw: float, path: Path | None = None, map_id: str = "") -> None:
    """Same file/format as `ros2 run ob15_mission save_waypoint` (atomic replace, other entries kept)."""
    import math
    import tempfile
    if not NAME_RE.match(name):
        raise ValueError("waypoint names are letters, digits, _ and - (starting with a letter)")
    p = Path(path or MISSIONS_DIR / "waypoints.yaml").expanduser()
    data: dict = {}
    if p.exists():
        data = yaml.safe_load(p.read_text()) or {}
    data.setdefault("frame_id", "map")
    wps = [w for w in (data.get("waypoints") or []) if str(w.get("name")) != name]
    entry = {"name": name, "x": round(x, 3), "y": round(y, 3), "yaw_deg": round(math.degrees(yaw), 1)}
    if map_id:
        entry["map_id"] = map_id
    wps.append(entry)
    data["waypoints"] = wps
    p.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(dir=str(p.parent), suffix=".yaml")
    with os.fdopen(fd, "w") as fh:
        yaml.safe_dump(data, fh, sort_keys=False)
    os.replace(tmp, p)


def delete_waypoint(name: str, path: Path | None = None) -> bool:
    p = Path(path or MISSIONS_DIR / "waypoints.yaml").expanduser()
    if not p.exists():
        return False
    import tempfile
    data = yaml.safe_load(p.read_text()) or {}
    before = data.get("waypoints") or []
    after = [w for w in before if str(w.get("name")) != name]
    if len(after) == len(before):
        return False
    data["waypoints"] = after
    fd, tmp = tempfile.mkstemp(dir=str(p.parent), suffix=".yaml")
    with os.fdopen(fd, "w") as fh:
        yaml.safe_dump(data, fh, sort_keys=False)
    os.replace(tmp, p)
    return True


def teach_cmd(name: str, *, predock: bool = False, back: float = 0.70, region: str = "", profile: str = "",
              predock_waypoint: str = "") -> list[str]:
    if not NAME_RE.match(name):
        raise ValueError(f"bad station name {name!r}")
    cmd = ["ros2", "run", "ob15_mission", "teach_station", name]
    if predock:
        cmd += ["--predock", "--back", f"{float(back):.3f}"]
        if predock_waypoint:
            if not NAME_RE.match(predock_waypoint):
                raise ValueError("bad waypoint name")
            cmd += ["--predock-waypoint", predock_waypoint]
    else:
        if region:
            cmd += ["--region", region]
        if profile:
            cmd += ["--policy-profile", profile]
    return cmd


# ── system ────────────────────────────────────────────────────────────────────
def system_info() -> dict:
    info: dict[str, Any] = {"time": time.time()}
    try:
        info["load"] = [round(v, 2) for v in os.getloadavg()]
        info["cpus"] = os.cpu_count()
    except OSError:
        pass
    try:
        mem = {k.strip(): int(v.split()[0]) for k, v in (l.split(":", 1) for l in Path("/proc/meminfo").read_text().splitlines())}
        info["mem_used_pct"] = round(100 * (1 - mem["MemAvailable"] / mem["MemTotal"]), 1)
    except (OSError, KeyError, ValueError):
        pass
    temps = []
    for z in sorted(Path("/sys/class/thermal").glob("thermal_zone*")):
        try:
            temps.append({"zone": (z / "type").read_text().strip(), "c": round(int((z / "temp").read_text()) / 1000, 1)})
        except (OSError, ValueError, TypeError):      # some Jetson thermal zones raise odd errors on read
            continue
    info["temps"] = temps
    try:
        info["uptime_s"] = float(Path("/proc/uptime").read_text().split()[0])
    except (OSError, ValueError):
        pass
    return info


# ── the nav stack (ros2 launch ob15_description nav_bringup.launch.py) ────────────
MAP_DIRS = ["~/maps", "~/ros2_ws/src/robot_zones/maps", "~/ros_maps"]   # ~/maps: slam_toolbox saves (workroom_v1)


def list_stack_maps(dirs: list[str] | None = None) -> list[dict]:
    """Saved maps the stack can localize on (*.yaml with an image, minus the costmap filter masks)."""
    out = []
    for d in dirs or MAP_DIRS:
        d = Path(d).expanduser()
        for f in sorted(d.glob("*.yaml")) if d.is_dir() else []:
            if f.stem.endswith("_mask"):
                continue
            out.append({"name": f.stem, "path": str(f)})
    return out


MAPPING_SLAM_PARAMS = "slam_toolbox_mapping.yaml"      # ob15_description/config: denser pose graph, keeps thin walls (needs the launch arg slam_params:=)


def stack_cmd(mode: str, map_path: str = "", maps: list[dict] | None = None, imu: str = "bno055", mapping_tuned: bool = True) -> list[str]:
    """slam: build a new map while navigating (slam_toolbox with the mapping tuning unless mapping_tuned=False). localize: AMCL on a saved map (needed by Go to / named places)."""
    if imu not in ("none", "icm20948", "bno055"):
        raise ValueError("imu must be none, icm20948 or bno055")
    # bno055 (default since 2026-12-04: working, and calibrated with the wheels) turns the EKF on; none = wheel odometry only.
    base = ["ros2", "launch", "ob15_description", "nav_bringup.launch.py", f"imu_type:={imu}"]
    if mode == "slam":
        return base + ["map_mode:=slam"] + ([f"slam_params:={MAPPING_SLAM_PARAMS}"] if mapping_tuned else [])
    if mode == "localize":
        known = {m["path"] for m in (maps if maps is not None else list_stack_maps())}
        if map_path not in known:
            raise ValueError("pick one of the saved maps")
        cmd = base + ["map_mode:=localize", f"map:={map_path}"]
        if "/robot_zones/maps/" not in map_path:    # only robot_zones apartment maps line up with the costmap masks
            cmd += ["static_map:=none", "use_costmap_filters:=false"]   # an empty static_map:= is rejected by ros2 launch       # the costmap masks only line up with the apartment map
        return cmd
    raise ValueError("mode must be slam or localize")


# ── zones drawn in the panel (an overlay file: the commented apartment_zones.yaml is never rewritten) ──
ZONES_OVERLAY = MISSIONS_DIR / "zones.yaml"


def polygon_problems(poly) -> list[str]:
    """Reasons a zone polygon (list of [x, y] map metres) is not usable: < 3 points, not finite, self-crossing, tiny."""
    import math
    out: list[str] = []
    try:
        pts = [(float(p[0]), float(p[1])) for p in poly]
    except (TypeError, ValueError, IndexError):
        return ["polygon must be a list of [x, y] numbers"]
    if len(pts) < 3 or len(pts) > 64:
        return ["a zone needs 3 to 64 corner points"]
    if not all(math.isfinite(v) for p in pts for v in p):
        return ["polygon points must be finite"]
    area = abs(sum(pts[i][0] * pts[(i + 1) % len(pts)][1] - pts[(i + 1) % len(pts)][0] * pts[i][1] for i in range(len(pts)))) / 2
    if area < 0.1:
        out.append(f"the zone is only {area:.2f} m2: too small (min 0.1 m2)")

    def ccw(a, b, c):
        return (c[1] - a[1]) * (b[0] - a[0]) - (b[1] - a[1]) * (c[0] - a[0])
    n = len(pts)
    for i in range(n):
        for j in range(i + 1, n):
            if j == i + 1 or (i == 0 and j == n - 1):
                continue
            a, b, c, d = pts[i], pts[(i + 1) % n], pts[j], pts[(j + 1) % n]
            if ccw(a, b, c) * ccw(a, b, d) < 0 and ccw(c, d, a) * ccw(c, d, b) < 0:
                out.append("the polygon crosses itself")
                return out
    return out


def read_overlay_zones(path: Path | None = None) -> list[dict]:
    p = Path(path or ZONES_OVERLAY).expanduser()
    try:
        data = yaml.safe_load(p.read_text()) or {} if p.exists() else {}
    except (OSError, yaml.YAMLError):
        return []
    return [z for z in data.get("zones") or [] if isinstance(z, dict) and z.get("name")]


def save_zone(name: str, polygon, ztype: str, map_id: str, path: Path | None = None) -> None:
    import tempfile
    if not NAME_RE.match(name):
        raise ValueError("zone names are letters, digits, _ and - (starting with a letter)")
    bad = polygon_problems(polygon)
    if bad:
        raise ValueError("; ".join(bad))
    if ztype not in ("manipulation", "navigation_only", "passage", "charging"):
        raise ValueError("type must be manipulation, navigation_only, passage or charging")
    p = Path(path or ZONES_OVERLAY).expanduser()
    zones = [z for z in read_overlay_zones(p) if str(z.get("name")) != name]
    zones.append({"name": name, "type": ztype, "region_polygon": [[round(float(x), 3), round(float(y), 3)] for x, y in polygon], "map_id": map_id})
    p.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(dir=str(p.parent), suffix=".yaml")
    with os.fdopen(fd, "w") as fh:
        yaml.safe_dump({"zones": zones}, fh, sort_keys=False)
    os.replace(tmp, p)


def delete_zone(name: str, path: Path | None = None) -> bool:
    import tempfile
    p = Path(path or ZONES_OVERLAY).expanduser()
    zones = read_overlay_zones(p)
    kept = [z for z in zones if str(z.get("name")) != name]
    if len(kept) == len(zones):
        return False
    fd, tmp = tempfile.mkstemp(dir=str(p.parent), suffix=".yaml")
    with os.fdopen(fd, "w") as fh:
        yaml.safe_dump({"zones": kept}, fh, sort_keys=False)
    os.replace(tmp, p)
    return True


# ── exploring and saving maps ─────────────────────────────────────────────────
MAPS_DIR = Path("~/maps").expanduser()


def explore_cmd(name: str, fence_radius_m: float = 2.5, max_duration_s: float = 900.0, dry_run: bool = False) -> list[str]:
    if not NAME_RE.match(name):
        raise ValueError("map names are letters, digits, _ and - (starting with a letter)")
    if not 1.0 <= fence_radius_m <= 6.0:
        raise ValueError("fence radius must be 1 to 6 m")
    if not 60.0 <= max_duration_s <= 1800.0:
        raise ValueError("duration must be 60 to 1800 s")
    cmd = ["ros2", "run", "ob15_mission", "explore", "--ros-args", "-p", f"name:={name}", "-p", f"fence_radius_m:={fence_radius_m:g}",
           "-p", f"max_duration_s:={max_duration_s:g}"]
    return cmd + (["-p", "dry_run:=true"] if dry_run else [])


def retag_live(waypoints_file: Path, stations_file: Path, new_id: str) -> list[str]:
    """Waypoints / station predock poses recorded in the live SLAM session now belong to the map it was saved as."""
    import tempfile
    changed: list[str] = []

    def dump(p: Path, data: dict) -> None:
        fd, tmp = tempfile.mkstemp(dir=str(p.parent), suffix=".yaml")
        with os.fdopen(fd, "w") as fh:
            yaml.safe_dump(data, fh, sort_keys=False)
        os.replace(tmp, p)

    for path, key in ((waypoints_file, "waypoints"), (stations_file, "stations")):
        p = Path(path).expanduser()
        if not p.exists():
            continue
        data = yaml.safe_load(p.read_text()) or {}
        n = len(changed)
        for e in data.get(key) or []:
            holder = e if key == "waypoints" else (e.get("predock") if isinstance(e.get("predock"), dict) else None)
            if holder is not None and str(holder.get("map_id") or "") == LIVE:
                holder["map_id"] = new_id
                changed.append(f"{key[:-1]} {e.get('name')}")
        if len(changed) > n:
            dump(p, data)
    return changed


# ── self-test (ob15_description selftest) ─────────────────────────────────────
SELFTEST_MOTION = {          # name -> (what it does, how far the robot moves, what it needs around it)
    "fwd10": ("10 cm forward: odometry vs the lidar's wall distance", "10 cm", "a wall 0.6 m to 6 m straight ahead"),
    "turn90": ("90 degree turn: wheels vs gyro vs scan match", "turns 90 deg in place", "0.6 m clear all around"),
    "ramp": ("limiter acceleration ramp and watchdog", "about 10 cm", "a wall at least 0.9 m ahead"),
    "linear_scale": ("1 m straight line: checks wheel_radius against the lidar", "1 m", "a wall 1.7 m to 6 m straight ahead"),
    "spin_truth": ("full turns CCW and CW at two speeds, scan match as truth", "4 full turns in place", "0.6 m clear all around"),
    "estop_stop": ("e-stop latched while moving: distance to standstill", "about 10 cm, ENDS WITH THE E-STOP LATCHED", "a wall at least 0.9 m ahead"),
}


def selftest_cmd(json_path: str | Path, motion: list[str] | None = None, estop_roundtrip: bool = False, at_estop: bool = False) -> list[str]:
    cmd = ["ros2", "run", "ob15_description", "selftest", "--json", str(json_path)]
    if estop_roundtrip:
        cmd.append("--estop-roundtrip")
    motion = list(dict.fromkeys(motion or []))
    bad = [m for m in motion if m not in SELFTEST_MOTION]
    if bad:
        raise ValueError(f"unknown self-test: {', '.join(bad)}")
    if motion:
        if not at_estop:
            raise ValueError("motion tests need the confirmation that you are at the e-stop with the way clear")
        if "estop_stop" in motion:                       # it ends with the e-stop latched, so it always runs last
            motion = [m for m in motion if m != "estop_stop"] + ["estop_stop"]
        cmd += ["--motion", *motion, "--i-am-at-the-estop", "--no-countdown"]
    return cmd


def read_selftest(path: str | Path) -> dict | None:
    """The last self-test report (selftest --json), or None. Age in seconds is added as `age_s`."""
    try:
        p = Path(path)
        rep = json.loads(p.read_text())
        rep["age_s"] = round(time.time() - p.stat().st_mtime, 1)
        return rep
    except (OSError, ValueError):
        return None
