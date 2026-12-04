"""Is the robot's odometry / localization good enough to let the panel move the base?  (pure: no rclpy, unit-tested)

`evaluate(snap)` turns a Snapshot of ages/rates/flags into a list of items; `missing(items, need)` returns the failing items that
matter for one kind of motion.  Advisory in the UI (banner), authoritative in the server: motion endpoints return 409 with
these items until they pass.  Nothing here ever clears or sets the e-stop.

Needs:  "drive"  manual drive / applying an initial pose (the base frame must be trustworthy, no map needed)
        "nav"    Nav2 goals (+ a map->odom transform, i.e. SLAM running or AMCL given an initial pose, + Nav2 up)
        "mission" the same as nav (the mission runner sends Nav2 goals and drives the base)
"""

from __future__ import annotations

from dataclasses import dataclass, field

EKF_MIN_HZ = 10.0
FRESH_S = 0.5           # topic freshness (bridge arrival time, not header stamps: immune to clock/sim-time skew)
TF_ODOM_MAX_AGE_S = 0.3
STARTUP_TIMEOUT_S = 90.0
AMCL_SIGMA_WARN_M = 0.35   # advisory only (see evaluate)


@dataclass
class Snapshot:
    imu: str = "bno055"                 # expected IMU for this stack: none | bno055 | icm20948
    map_mode: str = "localize"          # localize | slam | unknown
    odom_age: float | None = None       # seconds since the last /odom message, None = never
    ekf_age: float | None = None        # /odometry/filtered
    ekf_hz: float = 0.0
    imu_age: float | None = None        # /bno055/imu (or /imu for icm20948)
    tf_odom_age: float | None = None    # age of the odom->base_link transform, None = not resolvable
    tf_map_ok: bool = False             # map->odom resolvable
    initialpose_seen: bool = False      # an /initialpose was received since this AMCL started (AMCL publishes map->odom from a
                                        # default pose right away, so the transform alone proves nothing)
    amcl_sigma_m: float | None = None   # sqrt(max(cov_xx, cov_yy)) of /amcl_pose, None = no /amcl_pose yet
    nav_ready: bool = False             # navigate_to_pose action server up (bt_navigator active)
    estop_present: bool = False         # safety_monitor is publishing /e_stop
    estop_latched: bool | None = None


def _item(id_: str, label: str, ok: bool, detail: str, needs: tuple, required: bool = True) -> dict:
    return {"id": id_, "label": label, "ok": bool(ok), "required": required, "detail": detail, "needs": list(needs)}


def _fresh(age: float | None, limit: float = FRESH_S) -> bool:
    return age is not None and age <= limit


def evaluate(s: Snapshot) -> list[dict]:
    base = ("drive", "nav", "mission")
    posebase = base + ("pose",)      # "pose": what setting / finding the robot's pose needs (it moves nothing: no e-stop item)
    nav = ("nav", "mission")
    use_ekf = s.imu != "none"
    items = [
        _item("estop_up", "Safety: /e_stop present", s.estop_present,
              "ok" if s.estop_present else "safety_monitor is not publishing /e_stop: is the stack up?", base),
        _item("estop_clear", "E-stop clear", s.estop_latched is False,
              "clear" if s.estop_latched is False else ("e-stop is LATCHED" if s.estop_latched else "e-stop state unknown"), base),
        _item("odom", "Wheel odometry: /odom", _fresh(s.odom_age),
              "ok" if _fresh(s.odom_age) else ("no /odom yet" if s.odom_age is None else f"/odom stale ({s.odom_age:.1f} s)"), posebase),
    ]
    if use_ekf:
        imu_topic = "/bno055/imu" if s.imu == "bno055" else "/imu"
        items.append(_item("imu", f"IMU: {imu_topic}", _fresh(s.imu_age),
                           "ok" if _fresh(s.imu_age) else ("no IMU data yet" if s.imu_age is None else f"IMU stale ({s.imu_age:.1f} s)"), posebase))
        ekf_ok = _fresh(s.ekf_age) and s.ekf_hz >= EKF_MIN_HZ
        items.append(_item("ekf", "EKF: /odometry/filtered >= 10 Hz", ekf_ok,
                           "ok" if ekf_ok else ("EKF: no /odometry/filtered" if s.ekf_age is None
                                                 else f"EKF too slow or stale ({s.ekf_hz:.0f} Hz, {s.ekf_age:.1f} s old)"), posebase))
    else:
        items.append(_item("ekf", "EKF", True, "off: imu none, wheel odometry only (drifts; no IMU correction)", base, required=False))
    tf_ok = s.tf_odom_age is not None and s.tf_odom_age <= TF_ODOM_MAX_AGE_S
    items.append(_item("tf_odom", "TF odom -> base_link current", tf_ok,
                       "ok" if tf_ok else ("TF odom->base_link missing" if s.tf_odom_age is None
                                           else f"TF odom->base_link stale ({s.tf_odom_age:.2f} s)"), posebase))
    if s.map_mode == "localize":
        loc_label, loc_fix = "AMCL: pose set (map -> odom)", "AMCL: set the initial pose (DRIVE tab: click the map, SET AS INITIAL POSE)"
    elif s.map_mode == "slam":
        loc_label, loc_fix = "SLAM: map -> odom", "SLAM: no map -> odom yet (slam_toolbox still starting?)"
    else:
        loc_label, loc_fix = "Localization: map -> odom", "no map -> odom: SLAM or AMCL not running, or AMCL has no initial pose"
    if s.map_mode == "localize":
        ok = s.tf_map_ok and s.initialpose_seen
        detail = ("ok" if ok else "AMCL: no map -> odom yet (AMCL still starting?)" if not s.tf_map_ok else
                  "AMCL: set the initial pose (map shows the default pose)")
        items.append(_item("tf_map", loc_label, ok, detail, nav))
        # advisory: AMCL's own uncertainty. It stays wide until the robot has moved ~0.25 m after a pose is set, so it can't gate.
        sig = s.amcl_sigma_m
        items.append(_item("amcl_conf", "AMCL: pose confidence", sig is not None and sig <= AMCL_SIGMA_WARN_M,
                           "ok" if sig is not None and sig <= AMCL_SIGMA_WARN_M else
                           "no /amcl_pose yet" if sig is None else f"pose uncertain (sigma {sig:.2f} m): drive a little, or reset the initial pose",
                           nav, required=False))
    else:
        items.append(_item("tf_map", loc_label, s.tf_map_ok, "ok" if s.tf_map_ok else loc_fix, nav))
    items.append(_item("nav2", "Nav2: navigate_to_pose active", s.nav_ready,
                       "ok" if s.nav_ready else "Nav2 not up (bt_navigator inactive or still starting)", nav))
    return items


def missing(items: list[dict], need: str) -> list[dict]:
    return [i for i in items if i["required"] and not i["ok"] and need in i["needs"]]


def summary(items: list[dict]) -> dict:
    out = {}
    for need in ("drive", "nav", "mission"):
        m = missing(items, need)
        out[need] = {"ready": not m, "missing": [i["detail"] for i in m]}
    return out


def startup_state(items: list[dict], elapsed_s: float | None, running: bool) -> dict:
    """The stack card's view while a panel-started stack comes up."""
    if not running:
        return {"state": "idle", "waiting": [], "elapsed": None}
    m = missing(items, "mission")
    if not m:
        return {"state": "ready", "waiting": [], "elapsed": elapsed_s}
    if elapsed_s is not None and elapsed_s > STARTUP_TIMEOUT_S:
        return {"state": "timeout", "waiting": [i["detail"] for i in m], "elapsed": elapsed_s}
    return {"state": "starting", "waiting": [i["detail"] for i in m], "elapsed": elapsed_s}


def profile_from_cmd(cmd: str) -> tuple[str | None, str | None]:
    """(imu, map_mode) from the launch command the panel started, else (None, None)."""
    imu = mode = None
    for tok in cmd.split():
        if tok.startswith("imu_type:="):
            imu = tok.split(":=", 1)[1] or None
        elif tok.startswith("map_mode:="):
            mode = tok.split(":=", 1)[1] or None
    return imu, mode


def profile_from_nodes(nodes: set[str], imu_publishers: bool) -> tuple[str, str]:
    """Best guess for a stack started outside the panel: if an EKF/IMU exists we expect them to work."""
    imu = "bno055" if ("/ekf_filter_node" in nodes or "/bno055" in nodes or imu_publishers) else "none"
    mode = "localize" if "/amcl" in nodes else "slam" if "/slam_toolbox" in nodes else "unknown"
    return imu, mode


@dataclass
class Rate:
    """Arrival times of one topic, on the bridge's own monotonic clock."""
    times: list = field(default_factory=list)

    def add(self, t: float) -> None:
        self.times.append(t)
        if len(self.times) > 200:
            del self.times[:100]

    def age(self, now: float) -> float | None:
        return None if not self.times else max(0.0, now - self.times[-1])

    def hz(self, now: float, window: float = 2.0) -> float:
        recent = [t for t in self.times if now - t <= window]
        if len(recent) < 2 or recent[-1] == recent[0]:
            return 0.0
        return (len(recent) - 1) / (recent[-1] - recent[0])
