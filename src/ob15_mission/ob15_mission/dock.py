"""Depth-camera docking at a table (pure numpy, no ROS).

The ``dock`` mission step drives straight ahead slowly and stops when the table edge is
``gap_m`` in front of the robot's front edge. The edge is measured in the head D435i's
self-filtered point cloud (the robot's own arms already removed), in base_link:

  * keep points in the corridor the robot will sweep: |y| <= half_width_m;
  * drop the floor and anything below z_min_m (wheels, cables, floor noise);
  * drop anything behind the robot's front edge (front_x_m), where filter residue of the
    folded arms could remain;
  * the edge is a low percentile of the remaining x, and only counts when enough points
    agree (a few stray points are not a table).

The 13 cm lidar is a second, independent stop: it sees table legs, front panels and anything on
the floor that the camera's view may miss.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class DockConfig:
    front_x_m: float = 0.34        # robot's front edge (folded arms) in base_link
    gap_m: float = 0.05            # stop when the table edge is this far in front of front_x_m
    half_width_m: float = 0.30     # corridor half-width (footprint half-width is 0.31)
    z_min_m: float = 0.10          # ignore the floor
    z_max_m: float = 1.50
    max_range_m: float = 2.0
    min_points: int = 40           # points within edge_band_m of the edge needed to believe it
    edge_band_m: float = 0.05
    percentile: float = 2.0
    speed: float = 0.05            # m/s cruise
    min_speed: float = 0.02        # m/s final approach (still above the base's deadband)
    slow_zone_m: float = 0.15      # start slowing this far before the stop point
    # Docking *under* the table (base between the legs, arms over the top): stop when the table
    # edge is edge_x_m in front of base_link, measured by the camera while the edge is still
    # beyond camera_trust_x_m and finished by odometry. None = the gap_m rule above.
    edge_x_m: float | None = None
    camera_trust_x_m: float = 0.37
    base_front_x_m: float = 0.15   # the wheeled base is ~0.15 m radius; only it is at lidar height
    base_half_width_m: float = 0.20
    base_gap_m: float = 0.05       # lidar stop: anything low within this of the base's front
    arm_z_min_m: float = 0.60      # folded arms occupy z ~0.7-1.0 m (TF: gripper fingers ~0.71): a tabletop in
    arm_z_max_m: float = 1.10      # this band would be hit by the arms, so no docking under it


def edge_distance(points_base: np.ndarray, cfg: DockConfig = DockConfig()) -> tuple[float | None, int]:
    """Distance (m, base_link x) to the nearest solid surface in the corridor, or None if fewer
    than cfg.min_points points support it. Returns (x, supporting point count)."""
    p = np.asarray(points_base, dtype=np.float64)
    if p.size == 0:
        return None, 0
    sel = ((np.abs(p[:, 1]) <= cfg.half_width_m) & (p[:, 2] >= cfg.z_min_m) & (p[:, 2] <= cfg.z_max_m)
           & (p[:, 0] > cfg.front_x_m) & (p[:, 0] <= cfg.max_range_m))
    x = p[sel, 0]
    if len(x) < cfg.min_points:
        return None, int(len(x))
    edge = float(np.percentile(x, cfg.percentile))
    support = int(np.count_nonzero(x <= edge + cfg.edge_band_m))
    if support < cfg.min_points:
        return None, support
    return edge, support


def remaining(edge_x: float | None, lidar_x: float | None, cfg: DockConfig = DockConfig()) -> float | None:
    """How much further (m) the robot may drive: the nearer of camera edge and lidar return,
    minus the front edge and the gap. None if neither sensor sees anything."""
    seen = [v for v in (edge_x, lidar_x) if v is not None]
    if not seen:
        return None
    return min(seen) - cfg.front_x_m - cfg.gap_m


def approach_speed(rem: float, cfg: DockConfig = DockConfig()) -> float:
    """Forward speed for `rem` metres left: cruise, then taper to min_speed, 0 once there."""
    if rem <= 0.0:
        return 0.0
    if rem >= cfg.slow_zone_m:
        return cfg.speed
    return max(cfg.min_speed, cfg.speed * rem / cfg.slow_zone_m)


def lidar_corridor_min(ranges, angle_min: float, angle_inc: float, range_min: float, range_max: float,
                       tx: float, ty: float, tyaw: float, half_width_m: float, front_x_m: float) -> float | None:
    """Nearest lidar return (base_link x) inside the corridor ahead, beyond the front edge."""
    r = np.asarray(ranges, dtype=np.float64)
    a = angle_min + np.arange(len(r)) * angle_inc + tyaw
    ok = np.isfinite(r) & (r > range_min) & (r < range_max)
    x = tx + r * np.cos(a)
    y = ty + r * np.sin(a)
    sel = ok & (np.abs(y) <= half_width_m) & (x > front_x_m)
    return float(x[sel].min()) if sel.any() else None


def straight_trail(start: tuple[float, float, float], end: tuple[float, float, float], step: float = 0.02):
    """Poses along the straight drive from start to end (both map frame), heading of start."""
    d = math.hypot(end[0] - start[0], end[1] - start[1])
    n = max(1, int(math.ceil(d / step)))
    return [(start[0] + (end[0] - start[0]) * k / n, start[1] + (end[1] - start[1]) * k / n, start[2])
            for k in range(n + 1)]


def edge_height(points_base: np.ndarray, edge_x: float, cfg: DockConfig = DockConfig()) -> float | None:
    """Median z of the points that make up the edge (the tabletop height, for a table)."""
    p = np.asarray(points_base, dtype=np.float64)
    sel = ((np.abs(p[:, 1]) <= cfg.half_width_m) & (p[:, 2] >= cfg.z_min_m) & (p[:, 2] <= cfg.z_max_m)
           & (p[:, 0] >= edge_x) & (p[:, 0] <= edge_x + cfg.edge_band_m))
    return float(np.median(p[sel, 2])) if sel.any() else None


def arms_clear_of(table_z: float | None, cfg: DockConfig = DockConfig()) -> bool:
    """True if a surface at table_z is outside the folded arms' height band (safe to go under/over)."""
    return table_z is not None and not (cfg.arm_z_min_m <= table_z <= cfg.arm_z_max_m)


def edge_angle(points_base: np.ndarray, edge_x: float, cfg: DockConfig = DockConfig(), *, depth_m: float = 0.15,
               bin_m: float = 0.04, min_bins: int = 6) -> float | None:
    """Angle (rad) of the table's front edge relative to the robot's y axis: 0 when the robot faces
    the edge squarely, positive when the edge's left end (+y) is further away. Fits x = a + b*y
    through the nearest surface point per y-bin across the corridor. None if too few bins."""
    p = np.asarray(points_base, dtype=np.float64)
    sel = ((np.abs(p[:, 1]) <= cfg.half_width_m) & (p[:, 2] >= cfg.z_min_m) & (p[:, 2] <= cfg.z_max_m)
           & (p[:, 0] >= edge_x - 0.02) & (p[:, 0] <= edge_x + depth_m))
    q = p[sel]
    if len(q) == 0:
        return None
    ys, xs = [], []
    for y0 in np.arange(-cfg.half_width_m, cfg.half_width_m, bin_m):
        b = q[(q[:, 1] >= y0) & (q[:, 1] < y0 + bin_m)]
        if len(b) >= 5:
            ys.append(y0 + bin_m / 2)
            xs.append(float(np.percentile(b[:, 0], 5)))
    if len(ys) < min_bins:
        return None
    slope = np.polyfit(np.asarray(ys), np.asarray(xs), 1)[0]
    return float(math.atan(slope))


def check_station(edge_x: float | None, table_z: float | None, angle: float | None, *, edge_min_m: float,
                  edge_max_m: float, table_z_m: float, table_z_tol_m: float, max_angle_deg: float) -> str:
    """'' if what the camera sees matches the expected table, else the reason it doesn't."""
    if edge_x is None:
        return "no table edge seen"
    if not edge_min_m <= edge_x <= edge_max_m:
        return f"edge at {edge_x:.2f} m, expected {edge_min_m:.2f}-{edge_max_m:.2f} m"
    if table_z is None or abs(table_z - table_z_m) > table_z_tol_m:
        return f"surface height {table_z if table_z is None else round(table_z, 3)} m, expected {table_z_m:.2f} +- {table_z_tol_m:.2f} m"
    if angle is None:
        return "couldn't fit the table's front edge"
    if abs(math.degrees(angle)) > max_angle_deg:
        return f"table edge is at {math.degrees(angle):+.1f} deg to the robot (max {max_angle_deg:.0f}): not facing it squarely"
    return ""
