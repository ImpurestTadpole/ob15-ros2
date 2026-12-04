"""Align to the predock: a slow holonomic move for the last few centimetres Nav2 cannot do well (no ROS in this module).

The forward-only Nav2 stack reaches the predock by turning to face the path, driving and turning back; it arrives 5-10 cm off,
and the dock then spends most of its 10 cm strafe budget on that error. For a short, mostly sideways offset the base can simply slide:
vx <= 0.05, vy <= 0.03 m/s, wz <= 0.15 rad/s, a P loop on the odometry (the target is fixed in odom once, from the map pose).

Safety rules (all pure functions here, so they are tested):
  * never reverse: the lidar's rear ~170 deg is blocked by the chassis, so a move toward the rear arc is not observed. The robot
    only moves forward and sideways; if the predock is behind it, the step does nothing (the dock needs room ahead anyway);
  * before every command the footprint polygon (plus a margin) is swept along the commanded direction for the next lookahead
    distance (and through the commanded turn) against every lidar return outside the robot's own radius; a hit for two scans in a row
    stops the move ("align_blocked");
  * only short moves: further than max_dist_m or turning more than max_yaw_deg is left to Nav2 (the step reports "skipped")."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from ob15_mission.frontier import OB15_FOOTPRINT, inside_convex
from ob15_mission.shape_match import Pose, compose, inverse

SELF_RADIUS_M = 0.17


@dataclass(frozen=True)
class AlignConfig:
    max_dist_m: float = 0.40
    max_yaw_deg: float = 20.0
    vx_max: float = 0.05
    vy_max: float = 0.03
    w_max: float = 0.12
    kp_xy: float = 1.2                  # 1/s
    kp_yaw: float = 1.5
    min_xy_mps: float = 0.015           # below the base's deadband nothing moves: never command less than this while off target
    min_w: float = 0.05
    tol_xy_m: float = 0.012
    tol_yaw_deg: float = 1.0
    timeout_s: float = 30.0
    margin_m: float = 0.04              # footprint inflation for the swept-area check
    lookahead_m: float = 0.12           # swept distance checked ahead of each command (and never beyond the distance left)
    blocked_scans: int = 2              # consecutive distinct scans with a hit before stopping (LD06 ghosts)


def align_error(robot: Pose, predock: Pose) -> Pose:
    """The predock pose in the robot's frame (ex ahead, ey left, eyaw ccw)."""
    return compose(inverse(robot), predock)


def plan(err: Pose, cfg: AlignConfig = AlignConfig()) -> tuple[str, str]:
    """('go' | 'done' | 'skip', why). done: already within tolerance, or only 'behind' us (never reversed)."""
    ex, ey, eyaw = err
    dist = math.hypot(ex, ey)
    if dist > cfg.max_dist_m:
        return "skip", f"{dist:.2f} m from the predock: too far for the slow align (limit {cfg.max_dist_m:.2f} m), Nav2's job"
    if abs(math.degrees(eyaw)) > cfg.max_yaw_deg:
        return "skip", f"{math.degrees(eyaw):+.0f} deg off the predock heading (limit {cfg.max_yaw_deg:.0f} deg)"
    return ("done", "within tolerance") if finished(err, cfg) else ("go", "")


def finished(err: Pose, cfg: AlignConfig = AlignConfig()) -> bool:
    """Within tolerance. A predock BEHIND the robot beyond tolerance is not chased (no reversing): only the sideways and heading
    errors count then."""
    ex, ey, eyaw = err
    xy_ok = (ex <= cfg.tol_xy_m) and abs(ey) <= cfg.tol_xy_m
    return xy_ok and abs(math.degrees(eyaw)) <= cfg.tol_yaw_deg


def command(err: Pose, cfg: AlignConfig = AlignConfig()) -> tuple[float, float, float]:
    """(vx, vy, wz): P control toward the predock, forward and sideways only, speeds limited, floored above the deadband."""
    ex, ey, eyaw = err
    vx = cfg.kp_xy * max(0.0, ex) if ex > cfg.tol_xy_m else 0.0
    vy = cfg.kp_xy * ey if abs(ey) > cfg.tol_xy_m else 0.0
    # limit each axis, keep the direction of travel (a straight line to the goal), then floor the speed
    k = 1.0
    if abs(vx) > cfg.vx_max:
        k = min(k, cfg.vx_max / abs(vx))
    if abs(vy) > cfg.vy_max:
        k = min(k, cfg.vy_max / abs(vy))
    vx, vy = vx * k, vy * k
    sp = math.hypot(vx, vy)
    if 0.0 < sp < cfg.min_xy_mps:
        vx, vy = vx * cfg.min_xy_mps / sp, vy * cfg.min_xy_mps / sp
    w = 0.0
    if abs(math.degrees(eyaw)) > cfg.tol_yaw_deg:
        w = math.copysign(max(cfg.min_w, min(cfg.w_max, cfg.kp_yaw * abs(eyaw))), eyaw)
    return vx, vy, w


def motion_blocked(lidar_xy: np.ndarray, motion: Pose, cfg: AlignConfig = AlignConfig(), footprint=OB15_FOOTPRINT,
                   steps: int = 8) -> tuple[bool, str]:
    """Would the footprint (inflated by cfg.margin_m) hit a lidar return while moving by `motion` = (dx, dy, dyaw) in the robot's
    current frame? Returns (blocked, nearest hit). Returns outside the robot's own radius only. The path is sampled `steps` times."""
    p = np.asarray(lidar_xy, float).reshape(-1, 2)
    p = p[np.hypot(p[:, 0], p[:, 1]) > SELF_RADIUS_M]
    if not len(p):
        return False, ""
    dx, dy, dth = motion
    for k in range(steps + 1):
        s = k / steps
        c, sn = math.cos(-s * dth), math.sin(-s * dth)
        q = p - np.array([s * dx, s * dy])
        q = np.column_stack((c * q[:, 0] - sn * q[:, 1], sn * q[:, 0] + c * q[:, 1]))
        hit = inside_convex(footprint, q, -cfg.margin_m)
        if hit.any():
            i = int(np.argmax(hit))
            return True, f"lidar return at ({p[i, 0]:+.2f}, {p[i, 1]:+.2f}) m is inside the footprint {s * 100:.0f}% along the move"
    return False, ""


def lookahead_motion(err: Pose, cmd: tuple[float, float, float], cfg: AlignConfig = AlignConfig()) -> Pose:
    """The move to sweep-check for this command: the commanded direction for min(lookahead, distance left), and the turn for the same time."""
    vx, vy, w = cmd
    sp = math.hypot(vx, vy)
    left = math.hypot(err[0], err[1])
    d = min(cfg.lookahead_m, left) if sp > 0 else 0.0
    t = d / sp if sp > 0 else (min(abs(err[2]), math.radians(5.0)) / abs(w) if w else 0.0)
    return ((vx / sp) * d if sp > 0 else 0.0, (vy / sp) * d if sp > 0 else 0.0, w * t)


class BlockDebounce:
    """A hit must repeat in `n` consecutive DISTINCT scans before the move stops (same idea as the dock's lidar stop)."""

    def __init__(self, n: int = 2) -> None:
        self.n, self.last_id, self.streak = n, None, 0

    def update(self, scan_id, blocked: bool) -> bool:
        if scan_id != self.last_id:
            self.last_id = scan_id
            self.streak = self.streak + 1 if blocked else 0
        return self.streak >= self.n
