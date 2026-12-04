"""Robot self-test: the pass/fail rules and the measurement maths (pure Python + numpy: no ROS, unit-tested).

selftest.py (the runner) gathers numbers from the live graph and hands them to these functions; every check returns a Result with the
number, the limit it was judged against and what to do about it. Statuses: PASS / WARN (works, but look) / FAIL (do not rely on it) /
SKIP (could not be judged: says why, never counts as a pass).
"""

from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass
from typing import Any, Iterable, Mapping, Sequence

import numpy as np

PASS, WARN, FAIL, SKIP = "PASS", "WARN", "FAIL", "SKIP"

# the folded rest pose the mission runner demands before it drives (ob15_mission mission_node defaults, 2026-12-04)
STOWED_LEFT = (0.27, 1.78, 1.66, 1.25, 0.14)
STOWED_RIGHT = (-0.38, -1.77, 1.65, -1.18, -0.02)
STOWED_TOL_RAD = 0.35


@dataclass
class Result:
    id: str
    group: str                    # "read" | "motion"
    title: str
    status: str
    value: Any = None             # the measured number (or short text)
    limit: str = ""               # what it was judged against
    detail: str = ""              # what it means / what to do

    def to_dict(self) -> dict:
        d = asdict(self)
        if isinstance(d["value"], float):
            d["value"] = round(d["value"], 4)
        return d


def _r(id_, group, title, status, value=None, limit="", detail="") -> Result:
    return Result(id_, group, title, status, value, limit, detail)


def worst(*statuses: str) -> str:
    for s in (FAIL, WARN, PASS):
        if s in statuses:
            return s
    return SKIP


def summarize(results: Iterable[Result]) -> dict:
    out = {PASS: 0, WARN: 0, FAIL: 0, SKIP: 0}
    for r in results:
        out[r.status] += 1
    out["ok"] = out[FAIL] == 0
    return out


def to_json(results: Sequence[Result], meta: Mapping[str, Any] | None = None) -> str:
    return json.dumps({"meta": dict(meta or {}), "summary": summarize(results), "results": [r.to_dict() for r in results]}, indent=2)


def table(results: Sequence[Result]) -> str:
    w = max([len(r.title) for r in results] + [5])
    lines = []
    for r in results:
        v = "" if r.value is None else (f"{r.value:.3g}" if isinstance(r.value, float) else str(r.value))
        lines.append(f"{r.status:<4}  {r.title:<{w}}  {v:<14} {r.limit:<24} {r.detail}")
    s = summarize(results)
    lines.append(f"\n{s[PASS]} pass, {s[WARN]} warn, {s[FAIL]} fail, {s[SKIP]} skipped")
    return "\n".join(lines)


# ── read-only checks ──────────────────────────────────────────────────────────
def check_rate(id_: str, title: str, hz: float | None, age_s: float | None, min_hz: float, required: bool = True, note: str = "") -> Result:
    bad = FAIL if required else WARN
    if hz is None or age_s is None:
        return _r(id_, "read", title, bad if required else SKIP, None, f">= {min_hz:g} Hz", note or "no messages")
    if age_s > max(2.0, 3.0 / max(min_hz, 0.1)):
        return _r(id_, "read", title, bad, hz, f">= {min_hz:g} Hz", f"stopped: last message {age_s:.1f} s ago")
    if hz < min_hz:
        return _r(id_, "read", title, WARN if hz >= 0.6 * min_hz else bad, hz, f">= {min_hz:g} Hz", f"too slow ({hz:.1f} Hz)")
    return _r(id_, "read", title, PASS, hz, f">= {min_hz:g} Hz")


def check_tf(id_: str, title: str, ok: bool, age_s: float | None = None, why: str = "", required: bool = True) -> Result:
    if not ok:
        return _r(id_, "read", title, FAIL if required else WARN, None, "resolvable", why or "transform missing")
    if age_s is not None and age_s > 1.0:
        return _r(id_, "read", title, WARN, age_s, "< 1 s old", f"stale ({age_s:.1f} s): the publisher is slow or stopped")
    return _r(id_, "read", title, PASS, age_s, "resolvable")


def check_estop_state(present: bool, latched: bool | None, set_srv: bool, reset_srv: bool) -> Result:
    if not present:
        return _r("estop_present", "read", "Safety: /e_stop published", FAIL, None, "published", "safety_monitor is not running: nothing latches the base")
    if not (set_srv and reset_srv):
        return _r("estop_present", "read", "Safety: /e_stop published", FAIL, None, "set + reset services", "safety_monitor services missing")
    return _r("estop_present", "read", "Safety: /e_stop published", PASS if latched is not True else WARN, "LATCHED" if latched else "clear",
              "published, services up", "the e-stop is latched right now: the wheels will not move until you clear it" if latched else "")


def check_estop_roundtrip(was_clear: bool, latched_seen: bool, cleared_seen: bool, restored: bool) -> Result:
    t = "Safety: e-stop latch -> clear round trip"
    if not was_clear:
        return _r("estop_roundtrip", "read", t, SKIP, None, "", "the e-stop was already latched: not touched (this tool never clears one you latched)")
    if not restored:
        return _r("estop_roundtrip", "read", t, FAIL, None, "back to clear", "THE E-STOP WAS LEFT LATCHED: clear it with the reset service")
    if not latched_seen:
        return _r("estop_roundtrip", "read", t, FAIL, None, "/e_stop true within 1 s", "set_estop(true) did not show up on /e_stop")
    if not cleared_seen:
        return _r("estop_roundtrip", "read", t, FAIL, None, "/e_stop false within 1 s", "clearing did not show up on /e_stop")
    return _r("estop_roundtrip", "read", t, PASS, "latched, cleared", "both seen on /e_stop")


def check_cmd_vel_chain(publishers: Sequence[str], limiter_present: bool, limits: Mapping[str, float] | None) -> Result:
    t = "Limiter: only cmd_vel_limiter publishes /cmd_vel"
    if not limiter_present:
        return _r("limiter", "read", t, FAIL, None, "node present", "cmd_vel_limiter is not running: /cmd_vel is unlimited and has no e-stop gate")
    others = [p for p in publishers if "cmd_vel_limiter" not in p]
    if others:
        return _r("limiter", "read", t, FAIL, ", ".join(others), "only the limiter", "these nodes publish /cmd_vel directly and bypass the limiter / e-stop gate")
    lim = limits or {}
    big = [k for k, cap in (("max_linear_vel", 0.5), ("max_angular_vel", 1.5), ("max_linear_accel", 1.0)) if lim.get(k, 0) > cap]
    if big:
        return _r("limiter", "read", t, WARN, ", ".join(f"{k}={lim[k]}" for k in big), "sane caps", "limits are looser than expected for this base")
    return _r("limiter", "read", t, PASS, ", ".join(f"{k}={v:g}" for k, v in lim.items()), "limiter alone")


def check_arms_stowed(joints: Mapping[str, float], left=STOWED_LEFT, right=STOWED_RIGHT, tol: float = STOWED_TOL_RAD) -> Result:
    t = "Arms stowed (the mission refs)"
    bad, missing = [], []
    for side, ref in (("left", left), ("right", right)):
        for i, r in enumerate(ref, 1):
            name = f"{side}_arm_joint_{i}"
            if name not in joints:
                missing.append(name)
            elif abs(joints[name] - r) > tol:
                bad.append(f"{name} {joints[name] - r:+.2f}")
    if missing:
        return _r("arms", "read", t, SKIP, None, f"within {tol} rad", f"no /joint_states for {', '.join(missing[:4])}")
    if bad:
        return _r("arms", "read", t, FAIL, len(bad), f"within {tol} rad", "off the stowed pose by (rad): " + ", ".join(bad) + ": missions and do_task refuse to drive")
    worst_err = max(abs(joints[f"{s}_arm_joint_{i}"] - r) for s, ref in (("left", left), ("right", right)) for i, r in enumerate(ref, 1))
    return _r("arms", "read", t, PASS, worst_err, f"within {tol} rad")


def lidar_front_stats(angles_base: np.ndarray, ranges: np.ndarray, range_min: float, range_max: float) -> dict:
    """angles_base: beam angle in the BASE frame (rad, 0 = forward). Valid = finite and inside [range_min, range_max]."""
    a = np.arctan2(np.sin(angles_base), np.cos(angles_base))
    valid = np.isfinite(ranges) & (ranges > range_min) & (ranges < range_max)
    front = np.abs(a) <= math.pi / 2
    n_front = int(front.sum())
    return {"n_front": n_front, "front_valid": float(valid[front].mean()) if n_front else 0.0,
            "n_rear": int((~front).sum()), "rear_valid": float(valid[~front].mean()) if (~front).any() else 0.0,
            "front_nearest": float(np.min(ranges[front & valid])) if (front & valid).any() else None}


def check_lidar_crop(stats: Mapping[str, Any]) -> Result:
    t = "Lidar: front 180 deg valid"
    if stats["n_front"] < 60:
        return _r("lidar_crop", "read", t, FAIL, stats["n_front"], ">= 60 beams ahead", "the scan has (almost) no beams in front: wrong mounting yaw or crop")
    fv = stats["front_valid"]
    st = PASS if fv >= 0.85 else WARN if fv >= 0.6 else FAIL
    return _r("lidar_crop", "read", t, st, fv, ">= 85 % valid", "" if st == PASS else "many front beams have no return: dirty/blocked lidar, or the crop removes the front"
              + f" (rear valid {stats['rear_valid']:.0%}: low is normal, the chassis blocks it)")


def tilt_from_quat(x: float, y: float, z: float, w: float) -> tuple[float, float]:
    roll = math.degrees(math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x)))))
    return roll, pitch


def check_tilt(roll_deg: float, pitch_deg: float) -> Result:
    m = max(abs(roll_deg), abs(pitch_deg))
    st = PASS if m <= 3.0 else WARN if m <= 8.0 else FAIL
    return _r("imu_level", "read", "BNO055: base level", st, m, "<= 3 deg", f"roll {roll_deg:+.1f}, pitch {pitch_deg:+.1f} deg"
              + ("" if st == PASS else ": a tilted base or a wrong mounting: the EKF and the lidar plane are off"))


def check_gyro_rest(mean_gz: float, std_gz: float, wheel_moving: bool) -> Result:
    t = "BNO055: gyro z bias at rest"
    if wheel_moving:
        return _r("gyro_bias", "read", t, SKIP, None, "", "the wheels are moving: stand still to judge the bias")
    b = abs(mean_gz)
    st = PASS if b <= 0.003 else WARN if b <= 0.01 else FAIL
    return _r("gyro_bias", "read", t, st, mean_gz, "|bias| <= 0.003 rad/s", f"{math.degrees(mean_gz) * 60:+.1f} deg/min; noise {std_gz:.4f} rad/s"
              + ("" if st == PASS else ": the heading will drift; re-calibrate the BNO055 (it needs a few seconds still after power-up)"))


def check_lifecycle(states: Mapping[str, str | None]) -> Result:
    t = "Nav2 lifecycle: nodes active"
    bad = {n: s for n, s in states.items() if s != "active"}
    if not states:
        return _r("lifecycle", "read", t, SKIP, None, "", "no lifecycle nodes found")
    if bad:
        return _r("lifecycle", "read", t, FAIL, len(bad), "all active", ", ".join(f"{n}: {s or 'not running'}" for n, s in bad.items()))
    return _r("lifecycle", "read", t, PASS, len(states), "all active")


def check_lifecycle_managers(active: Mapping[str, bool | None]) -> Result:
    t = "Nav2 lifecycle managers up (incl. costmap filters)"
    bad = [n for n, a in active.items() if not a]
    if not active:
        return _r("managers", "read", t, SKIP, None, "", "no lifecycle managers found")
    if bad:
        return _r("managers", "read", t, FAIL, len(bad), "is_active", f"not active: {', '.join(bad)} (a manager that died at startup leaves its nodes unconfigured)")
    return _r("managers", "read", t, PASS, len(active), "is_active")


def amcl_sigma(cov: Sequence[float] | None) -> tuple[float, float] | None:
    if not cov or len(cov) != 36:
        return None
    return math.sqrt(max(cov[0], cov[7], 0.0)), math.degrees(math.sqrt(max(cov[35], 0.0)))


def check_amcl(cov: Sequence[float] | None, mode: str) -> Result:
    t = "AMCL: pose set and confident"
    if mode != "localize":
        return _r("amcl", "read", t, SKIP, None, "", "SLAM mode: no AMCL" if mode == "slam" else "no AMCL node in the graph")
    s = amcl_sigma(cov)
    if s is None:
        return _r("amcl", "read", t, FAIL, None, "/amcl_pose seen", "no pose yet: set the initial pose or AUTO-LOCALIZE")
    ok = s[0] <= 0.25 and s[1] <= 10.0
    return _r("amcl", "read", t, PASS if ok else WARN, s[0], "sigma <= 0.25 m / 10 deg", f"sigma {s[0]:.2f} m / {s[1]:.1f} deg" + ("" if ok else ": uncertain; relocalize"))


def check_load(load1: float, ncores: int, node_cpu: Mapping[str, float]) -> Result:
    per = load1 / max(ncores, 1)
    hot = {n: c for n, c in node_cpu.items() if c > 150.0}
    st = PASS if per <= 1.0 and not hot else WARN if per <= 2.0 else FAIL
    d = f"load {load1:.1f} on {ncores} cores"
    if node_cpu:
        d += "; " + ", ".join(f"{n} {c:.0f}%" for n, c in sorted(node_cpu.items(), key=lambda kv: -kv[1])[:4])
    if hot:
        d += f" (> 150 %: {', '.join(hot)})"
    return _r("cpu", "read", "CPU load and key nodes", st, per, "load/cores <= 1.0", d)


def check_disk(free_bytes: int, total_bytes: int) -> Result:
    f = free_bytes / max(total_bytes, 1)
    st = PASS if f >= 0.15 else WARN if f >= 0.05 else FAIL
    return _r("disk", "read", "Disk space free", st, f, ">= 15 %", f"{free_bytes / 2**30:.1f} GB free of {total_bytes / 2**30:.0f} GB"
              + ("" if st == PASS else ": rosbags / lerobot datasets fill it; delete old ones"))


def check_temperature(max_c: float | None) -> Result:
    if max_c is None:
        return _r("temp", "read", "Temperature", SKIP, None, "", "no thermal zones readable")
    st = PASS if max_c < 80 else WARN if max_c < 95 else FAIL
    return _r("temp", "read", "Temperature", st, max_c, "< 80 C", f"hottest zone {max_c:.0f} C")


POWER_WORDS = ("over-current", "overcurrent", "oc event", "under-voltage", "undervoltage", "brownout", "throttl", "power fail", "voltage drop", "usb disconnect")


def check_dmesg(lines: Sequence[str] | None) -> Result:
    t = "Jetson power warnings (dmesg)"
    if lines is None:
        return _r("power", "read", t, SKIP, None, "", "dmesg is not readable by this user (sudo sysctl kernel.dmesg_restrict=0, or run as root)")
    hits = [ln.strip() for ln in lines if any(w in ln.lower() for w in POWER_WORDS)]
    if hits:
        return _r("power", "read", t, WARN, len(hits), "none", f"{len(hits)} line(s), latest: {hits[-1][:110]}")
    return _r("power", "read", t, PASS, 0, "none")


def check_time(ntp_sync: bool | None, scan_skew_s: float | None) -> Result:
    t = "Time sync"
    if scan_skew_s is not None and abs(scan_skew_s) > 0.3:
        return _r("time", "read", t, FAIL, scan_skew_s, "|scan stamp - now| < 0.3 s", "the lidar stamps disagree with this clock: TF lookups will fail")
    if ntp_sync is False:
        return _r("time", "read", t, WARN, "unsynced", "NTP synchronized", "the clock is not NTP-synchronized (fine on a closed network if every machine agrees)")
    if ntp_sync is None:
        return _r("time", "read", t, WARN if scan_skew_s is None else PASS, scan_skew_s, "|skew| < 0.3 s", "NTP state unknown")
    return _r("time", "read", t, PASS, scan_skew_s, "NTP synchronized, |skew| < 0.3 s")


# ── scan maths (points in the base frame, metres) ────────────────────────────
def scan_to_points(ranges: np.ndarray, angle_min: float, inc: float, range_min: float, range_max: float,
                   lidar_xy_yaw: tuple[float, float, float] = (0.0, 0.0, 0.0)) -> np.ndarray:
    ranges = np.asarray(ranges, float)
    ang = angle_min + inc * np.arange(len(ranges))
    ok = np.isfinite(ranges) & (ranges > range_min) & (ranges < range_max)
    x, y, th = lidar_xy_yaw
    a = ang[ok] + th
    return np.column_stack([x + ranges[ok] * np.cos(a), y + ranges[ok] * np.sin(a)])


def front_wall_distance(points: np.ndarray, half_width: float = 0.20, min_x: float = 0.15, min_points: int = 5) -> float | None:
    """Median x of the points in a corridor straight ahead of the base: the distance to the wall in front."""
    if len(points) == 0:
        return None
    sel = points[(np.abs(points[:, 1]) <= half_width) & (points[:, 0] >= min_x)]
    return float(np.median(sel[:, 0])) if len(sel) >= min_points else None


def min_range_all_around(points: np.ndarray) -> float | None:
    return float(np.min(np.hypot(points[:, 0], points[:, 1]))) if len(points) else None


def _normals(pts: np.ndarray, k: int = 6) -> np.ndarray:
    """Unit normals of a 2-D point set from the principal axis of each point's k nearest neighbours."""
    from scipy.spatial import cKDTree
    _d, idx = cKDTree(pts).query(pts, k=min(k, len(pts)))
    nb = pts[idx] - pts[idx].mean(axis=1, keepdims=True)
    cov = np.einsum("nki,nkj->nij", nb, nb)
    w, v = np.linalg.eigh(cov)
    return v[:, :, 0]                               # eigenvector of the smallest eigenvalue = the surface normal


def scan_match(a: np.ndarray, b: np.ndarray, init: tuple[float, float, float] = (0.0, 0.0, 0.0), iters: int = 30,
               radii: Sequence[float] = (1.0, 0.5, 0.25, 0.15)) -> dict:
    """Point-to-line ICP (trimmed to the best 70 % of matches), coarse to fine: the rigid transform T = (x, y, yaw) with
    b ~= R(yaw) a + (x, y), for two point sets of the same static scene. Point-to-line, because two scans sample a wall at different
    places (point-to-point turns the answer by up to a degree); coarse to fine, because a start guess a few degrees off moves a far wall
    by tens of cm. Returns {x, y, yaw (rad), rms, inliers}. Use `robot_yaw_change` for robot scans."""
    from scipy.spatial import cKDTree
    nb = _normals(b)
    tree = cKDTree(b)
    x, y, th = init
    rms, n_in = float("inf"), 0
    for radius in radii:
        for _ in range(iters):
            c, s = math.cos(th), math.sin(th)
            pa = a @ np.array([[c, s], [-s, c]]) + np.array([x, y])
            d, idx = tree.query(pa, distance_upper_bound=radius)
            ok = np.isfinite(d)
            if ok.sum() < 10:
                break
            keep = np.where(ok)[0]
            keep = keep[np.argsort(d[keep])[: max(10, int(0.7 * len(keep)))]]
            p, q, nn = pa[keep], b[idx[keep]], nb[idx[keep]]
            r = np.einsum("ij,ij->i", p - q, nn)                                # signed distance of each point to its matched line
            jac = np.column_stack([nn[:, 0], nn[:, 1], nn[:, 0] * (-p[:, 1]) + nn[:, 1] * p[:, 0]])   # n . (dt + dth * perp(p))
            sol, *_ = np.linalg.lstsq(jac, -r, rcond=None)
            dx, dy, dth = (float(v) for v in sol)
            c0, s0 = math.cos(dth), math.sin(dth)                               # new T = increment o T
            x, y = c0 * x - s0 * y + dx, s0 * x + c0 * y + dy
            th += dth
            rms = float(np.sqrt(np.mean(r ** 2)))
            n_in = int(len(keep))
            if abs(dth) < 1e-6 and math.hypot(dx, dy) < 1e-5:
                break
    return {"x": float(x), "y": float(y), "yaw": math.atan2(math.sin(th), math.cos(th)), "rms": rms, "inliers": n_in}


def robot_yaw_change(before: np.ndarray, after: np.ndarray, guess_deg: float = 0.0) -> dict:
    """How far the robot turned between two scans of a static scene (base-frame points): {yaw_deg (CCW +), rms, inliers}.
    A scene that rotates by phi in the robot frame means the robot turned by -phi. `guess_deg` (the gyro's or the wheels' number) seeds the
    search; ICP on a plain room has local minima a few degrees from the truth, so several starts around the guess are tried and the best
    fit (lowest residual) wins."""
    best = None
    for off in (0.0, -4.0, 4.0, -8.0, 8.0, -14.0, 14.0):
        m = scan_match(before, after, (0.0, 0.0, -math.radians(guess_deg + off)))
        if best is None or m["rms"] < best["rms"] - 1e-4:
            best = m
    return {"yaw_deg": -math.degrees(best["yaw"]), "rms": best["rms"], "inliers": best["inliers"]}


# ── guided-motion analysis ───────────────────────────────────────────────────
def check_distance(id_: str, title: str, commanded: float, odom: Mapping[str, float], lidar: float | None, tol_frac: float = 0.03,
                   tol_abs: float = 0.01) -> Result:
    """odom: {"wheel /odom": m, "EKF": m} forward distance each source reports; lidar: the front wall came closer by this much."""
    if lidar is None:
        return _r(id_, "motion", title, FAIL, None, "", "no wall straight ahead to measure against")
    tol = max(tol_abs, tol_frac * abs(lidar))
    errs = {k: v - lidar for k, v in odom.items()}
    st = PASS if all(abs(e) <= tol for e in errs.values()) else WARN if all(abs(e) <= 2 * tol for e in errs.values()) else FAIL
    scale = {k: lidar / v for k, v in odom.items() if abs(v) > 1e-3}
    d = f"commanded {commanded:+.3f} m; lidar {lidar:+.3f} m; " + ", ".join(f"{k} {v:+.3f} m ({errs[k] * 100:+.1f} cm)" for k, v in odom.items())
    if scale:
        d += "; true/reported: " + ", ".join(f"{k} {v:.3f}" for k, v in scale.items())
    return _r(id_, "motion", title, st, lidar, f"|odom - lidar| <= {tol * 100:.1f} cm", d)


def wheel_radius_from_scale(radius_m: float, true_over_reported: float) -> float:
    """Distance = wheel_radius x (wheel angle): the radius that makes odometry agree with the lidar."""
    return radius_m * true_over_reported


def check_turn(id_: str, title: str, commanded_deg: float, sources_deg: Mapping[str, float], scan_deg: float | None, scan_rms: float | None,
               tol_deg: float = 3.0) -> Result:
    if scan_deg is None or scan_rms is None or scan_rms > 0.05:
        return _r(id_, "motion", title, FAIL, None, "", f"the before/after scans do not match (rms {scan_rms}): the surroundings changed or are too plain")
    errs = {k: v - scan_deg for k, v in sources_deg.items()}
    tol = max(tol_deg, 0.03 * abs(scan_deg))
    st = PASS if all(abs(e) <= tol for e in errs.values()) else WARN if all(abs(e) <= 2 * tol for e in errs.values()) else FAIL
    d = f"commanded {commanded_deg:+.1f} deg; scan match {scan_deg:+.1f} deg; " + ", ".join(f"{k} {v:+.1f} ({errs[k]:+.1f})" for k, v in sources_deg.items())
    ks = {k: scan_deg / v for k, v in sources_deg.items() if abs(v) > 5}
    if ks:
        d += "; true/reported: " + ", ".join(f"{k} {v:.3f}" for k, v in ks.items())
    return _r(id_, "motion", title, st, scan_deg, f"each source within {tol:.1f} deg of the scan match", d)


def spin_truth(reported_deg: float, residual_deg: float) -> float:
    """A full revolution as the source reported it (it stopped at `reported_deg`, e.g. 360) and the scan-match residual
    (true rotation - 360, small): true/reported = (360 + residual) / reported."""
    return (360.0 + residual_deg) / reported_deg


def check_spin_truth(rows: Sequence[Mapping[str, Any]]) -> Result:
    """rows: [{"dir": "CCW", "speed": 0.25, "reported": 360.0, "residual": -9.0, "rms": 0.01}, ...] -> per direction/speed true/reported."""
    t = "Full revolution: scan-match ground truth (CW/CCW, two speeds)"
    good = [r for r in rows if r.get("rms") is not None and r["rms"] <= 0.05]
    if not good:
        return _r("spin_truth", "motion", t, FAIL, None, "", "no revolution could be matched back to its start scan")
    ks = {f"{r['dir']} {r['speed']:g}": spin_truth(r["reported"], r["residual"]) for r in good}
    kv = list(ks.values())
    spread = max(kv) - min(kv)
    mean = float(np.mean(kv))
    st = PASS if abs(mean - 1) <= 0.02 and spread <= 0.02 else WARN if abs(mean - 1) <= 0.05 and spread <= 0.04 else FAIL
    d = "true/reported: " + ", ".join(f"{k}: {v:.3f}" for k, v in ks.items()) + f"; spread {spread:.3f}"
    if spread > 0.02:
        d += " (a direction or speed dependence: slip or a non-linear gyro, not a pure scale)"
    return _r("spin_truth", "motion", t, st, mean, "mean within 2 % of 1.000, spread <= 2 %", d)


def check_ramp(samples: Sequence[tuple[float, float]], target: float, max_accel: float, hold_s: float = 0.0) -> Result:
    """samples: (t, v) of /cmd_vel (the limiter's output) after a step of /cmd_vel_raw from 0 to `target`."""
    t = "Limiter: acceleration ramp"
    if len(samples) < 5:
        return _r("ramp", "motion", t, FAIL, None, "", "too few /cmd_vel samples: is the limiter publishing?")
    ts = np.array([s[0] for s in samples])
    vs = np.array([s[1] for s in samples])
    # slope over >= 0.10 s windows: message arrival times jitter, so two neighbouring samples say nothing about acceleration
    accs = []
    for i in range(len(ts)):
        j = int(np.searchsorted(ts, ts[i] + 0.10))
        if j < len(ts):
            accs.append((vs[j] - vs[i]) / (ts[j] - ts[i]))
    peak = float(np.max(np.abs(accs))) if accs else 0.0
    # rise time 10 % -> 90 % of the target: a limiter that works takes about target / accel; a step takes one sample
    av = np.abs(vs)
    t10 = next((ts[i] for i in range(len(av)) if av[i] >= 0.1 * abs(target)), None)
    t90 = next((ts[i] for i in range(len(av)) if av[i] >= 0.9 * abs(target)), None)
    rise = None if t10 is None or t90 is None else float(t90 - t10)
    expect = 0.8 * abs(target) / max(max_accel, 1e-6)
    if rise is not None and rise < 0.4 * expect:
        peak = max(peak, abs(target) / max(rise, 1e-3))
    over = float(np.max(np.abs(vs))) - abs(target)
    reached = float(np.max(np.abs(vs))) >= 0.9 * abs(target)
    ok_acc = peak <= 1.15 * max_accel + 0.1                      # sampling jitter allowance
    st = PASS if ok_acc and over <= 1e-3 and reached else FAIL if over > 0.01 or peak > 1.5 * max_accel + 0.1 else WARN
    return _r("ramp", "motion", t, st, peak, f"<= {max_accel:g} m/s2", f"peak accel {peak:.2f} m/s2, output max {np.max(np.abs(vs)):.3f} m/s for target {target:g}"
              + ("" if reached else "; never reached the target (limiter too slow or e-stop gating)") + ("" if over <= 1e-3 else f"; OVERSHOOT {over:+.3f}"))


def check_watchdog(t_stop_published: float, t_zero_seen: float | None, timeout_s: float) -> Result:
    t = "Limiter: watchdog zeroes /cmd_vel when commands stop"
    if t_zero_seen is None:
        return _r("watchdog", "motion", t, FAIL, None, f"zero within {timeout_s + 0.3:g} s", "/cmd_vel never returned to zero after the input stopped")
    dt = t_zero_seen - t_stop_published
    st = PASS if dt <= timeout_s + 0.3 else WARN if dt <= 2 * timeout_s + 0.3 else FAIL
    return _r("watchdog", "motion", t, st, dt, f"<= {timeout_s + 0.3:.1f} s", f"zero {dt:.2f} s after the last command")


def stop_distance(odom_xy: Sequence[tuple[float, float, float]], t_latch: float, speed_eps: float = 0.01) -> tuple[float | None, float | None]:
    """odom_xy: (t, x, y). Distance travelled from the latch to standstill, and the time it took. (None, None) when it never stopped."""
    pts = [p for p in odom_xy if p[0] >= t_latch]
    if len(pts) < 3:
        return None, None
    x0, y0 = pts[0][1], pts[0][2]
    for i in range(1, len(pts) - 1):
        dt = pts[i + 1][0] - pts[i][0]
        v = math.hypot(pts[i + 1][1] - pts[i][1], pts[i + 1][2] - pts[i][2]) / max(dt, 1e-3)
        if v < speed_eps and all(math.hypot(pts[j + 1][1] - pts[j][1], pts[j + 1][2] - pts[j][2]) / max(pts[j + 1][0] - pts[j][0], 1e-3) < speed_eps for j in range(i, min(i + 3, len(pts) - 1))):
            return math.hypot(pts[i][1] - x0, pts[i][2] - y0), pts[i][0] - t_latch
    return None, None


def check_stop(dist_m: float | None, t_s: float | None, speed: float, limit_m: float = 0.03) -> Result:
    t = f"E-stop while moving at {speed:g} m/s: stops within {limit_m * 100:.0f} cm"
    if dist_m is None:
        return _r("estop_stop", "motion", t, FAIL, None, f"<= {limit_m * 100:.0f} cm", "the base did not stop after the latch (or odometry stopped): TREAT AS A SAFETY FAILURE")
    st = PASS if dist_m <= limit_m else WARN if dist_m <= 2 * limit_m else FAIL
    return _r("estop_stop", "motion", t, st, dist_m, f"<= {limit_m * 100:.0f} cm", f"{dist_m * 100:.1f} cm in {t_s:.2f} s after the latch")
