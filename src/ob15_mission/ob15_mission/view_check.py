"""Did the camera's view of the table change since the signature was taught? (pure functions, no ROS)

2026-12-04: after a power cut every dock started failing (inliers 325 -> 200 of 330 and rms 7 -> 13 mm once closer than ~0.4 m, fixes
reporting 0.27 m of progress for 0.33 m of odometry) because the head tilt no longer matched the one the signature was taught with.
Nothing recorded that angle, so the failure looked like a bad match. Two independent checks now name it:

  * head angle: teach_station records head_pan_joint / head_tilt_joint (and gantry_axis) with the signature; the dock refuses to start
    when the live angles differ by more than head_tol_deg ("head camera not at the taught angle: tilt X vs Y");
  * table height in view: the live tabletop height is compared with the taught one, interpolated between the target and the predock
    signature by the distance to the table (a camera that is tilted or shifted reads the tabletop too low/high, and more so close up).
"""

from __future__ import annotations

import math
from typing import Any, Mapping

from ob15_mission.shape_match import ShapeConfig, tabletop_z

def pose_to_xyz_quat(pose) -> tuple[float, float, float, float, float, float, float]:
    """A planar pose (x, y, yaw) as (x, y, z, qx, qy, qz, qw) for a PoseStamped / TransformStamped."""
    return (float(pose[0]), float(pose[1]), 0.0, 0.0, 0.0, math.sin(pose[2] / 2.0), math.cos(pose[2] / 2.0))


HEAD_JOINTS = ("head_pan_joint", "head_tilt_joint")
RECORDED_JOINTS = HEAD_JOINTS + ("gantry_axis",)         # gantry_axis is recorded for the post-mortem, never enforced (it is 0 in TF)
HEAD_TOL_DEG = 1.5
TABLE_VIEW_TOL_M = 0.015


def head_from_js(js: Mapping[str, tuple[float, float]], now: float, max_age_s: float = 2.0) -> dict[str, float]:
    """The recorded joints that have fresh feedback, from {joint: (position, receive time)}."""
    out: dict[str, float] = {}
    for j in RECORDED_JOINTS:
        v = js.get(j)
        if v is not None and now - v[1] <= max_age_s and math.isfinite(float(v[0])):
            out[j] = round(float(v[0]), 4)
    return out


def taught_head(station_head: Mapping[str, Any] | None, sig_meta: Mapping[str, Any] | None = None) -> dict[str, float]:
    """The head angles recorded for a signature: stations.yaml first, the signature file's own meta second."""
    for src in (station_head, (sig_meta or {}).get("head")):
        if src:
            out = {j: float(src[j]) for j in RECORDED_JOINTS if j in src and isinstance(src[j], (int, float)) and math.isfinite(float(src[j]))}
            if out:
                return out
    return {}


def compare_head(taught: Mapping[str, float], live: Mapping[str, float], tol_deg: float = HEAD_TOL_DEG) -> tuple[bool, str, dict[str, Any]]:
    """(ok, message, info). No recorded angle = nothing to compare: ok, with checked=False so the caller can say so."""
    info: dict[str, Any] = {"taught": dict(taught), "live": dict(live), "tol_deg": tol_deg, "checked": False}
    todo = [j for j in HEAD_JOINTS if j in taught]
    if not todo:
        return True, "no head angle was recorded with this signature: not checked (re-teach to record it)", info
    info["checked"] = True
    bad, missing = [], []
    diffs: dict[str, float] = {}
    for j in todo:
        if j not in live:
            missing.append(j)
            continue
        d = math.degrees(live[j] - taught[j])
        diffs[j] = round(d, 2)
        if abs(d) > tol_deg:
            name = "tilt" if "tilt" in j else "pan"
            bad.append(f"{name} {math.degrees(live[j]):+.1f} vs {math.degrees(taught[j]):+.1f} deg taught")
    info["diff_deg"] = diffs
    if missing:
        return False, "no fresh feedback for " + ", ".join(missing) + ": cannot confirm the head camera is at the taught angle", info
    if bad:
        return False, "head camera not at the taught angle: " + ", ".join(bad) + f" (limit {tol_deg:.1f} deg)", info
    return True, "head angle matches the taught one", info


def expected_table_z(sig_t, sig_p, rel_x: float, offset_x: float) -> float:
    """Taught tabletop height at the robot's distance from the table: the target signature's at rel x = 0, the predock signature's at the
    predock offset, linear in between (clamped outside)."""
    zt = float(sig_t.table_z)
    if sig_p is None or not math.isfinite(float(sig_p.table_z)) or offset_x >= -1e-6:
        return zt
    s = min(1.0, max(0.0, rel_x / offset_x))
    return zt + s * (float(sig_p.table_z) - zt)


def table_view_check(depth3d, rel: tuple[float, float, float], sig_t, sig_p, offset: tuple[float, float, float],
                     cfg: ShapeConfig = ShapeConfig(), tol_m: float = TABLE_VIEW_TOL_M, min_points: int = 60) -> dict[str, Any]:
    """Live tabletop height vs the taught one at this distance. verdict: ok | differs | unknown (no tabletop in view: arms, too close)."""
    z, n = tabletop_z(depth3d, cfg)
    exp = expected_table_z(sig_t, sig_p, rel[0], offset[0])
    out: dict[str, Any] = {"z": None if z is None else round(float(z), 4), "expected": round(exp, 4), "n": int(n), "verdict": "unknown"}
    if z is None or n < min_points:
        return out
    out["diff_m"] = round(float(z) - exp, 4)
    out["verdict"] = "ok" if abs(z - exp) <= tol_m else "differs"
    return out


class ViewWatch:
    """The table-height check as a debounced stop: `n` CONSECUTIVE 'differs' verdicts (a block on the table or one bad frame is not a
    changed view). Only evaluated while at least min_rem_m from the table (closer, the arms hide the tabletop)."""

    def __init__(self, n: int = 3, min_rem_m: float = 0.15) -> None:
        self.n, self.min_rem_m = n, min_rem_m
        self.streak = 0
        self.seen = 0
        self.max_abs_diff_m = 0.0
        self.last: dict[str, Any] | None = None

    def update(self, res: dict[str, Any], rem_m: float) -> str:
        if rem_m < self.min_rem_m:
            return ""
        v = res.get("verdict")
        if v == "unknown":
            return ""
        self.seen += 1
        self.last = res
        self.max_abs_diff_m = max(self.max_abs_diff_m, abs(res.get("diff_m", 0.0)))
        self.streak = self.streak + 1 if v == "differs" else 0
        if self.streak >= self.n:
            d = res["diff_m"]
            return (f"table height in view differs by {abs(d)*100:.1f} cm (live {res['z']:.3f} m, taught {res['expected']:.3f} m at "
                    f"{rem_m:.2f} m from the table; {'lower' if d < 0 else 'higher'}): the head camera view has changed "
                    f"(tilt / position) or this is not the taught table")
        return ""

    def info(self) -> dict[str, Any]:
        return {"evaluated": self.seen, "max_abs_diff_m": round(self.max_abs_diff_m, 4), "last": self.last}
