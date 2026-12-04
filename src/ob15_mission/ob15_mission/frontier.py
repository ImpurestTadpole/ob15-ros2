"""Frontier detection on an occupancy grid (pure numpy/scipy, no ROS).

A frontier is free space bordering unknown space. For each frontier cluster we pick a *standing
spot*: a free cell that keeps `clearance_m` from every occupied cell and `standoff_m` from unknown
space, and that lies in the same clearance-respecting region as the robot -- so the goal can be
reached without squeezing past anything. The robot faces the frontier from there, which points the
head camera into the unexplored area.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from scipy import ndimage

FREE_MAX = 25   # occupancy values 0..FREE_MAX are free (slam_toolbox publishes 0 / 100 / -1)
OCC_MIN = 65    # values >= OCC_MIN are occupied

_CROSS = np.array([[0, 1, 0], [1, 1, 1], [0, 1, 0]], bool)
_SQUARE = np.ones((3, 3), bool)


@dataclass(frozen=True)
class Frontier:
    cx: float          # frontier centroid (world)
    cy: float
    size_m: float      # frontier length (cells * resolution)
    gx: float          # standing spot (world)
    gy: float
    yaw: float         # heading from the standing spot towards the frontier centroid


@dataclass(frozen=True)
class GridInfo:
    resolution: float
    origin_x: float
    origin_y: float

    def to_world(self, row: float, col: float) -> tuple[float, float]:
        return self.origin_x + (col + 0.5) * self.resolution, self.origin_y + (row + 0.5) * self.resolution

    def to_cell(self, x: float, y: float) -> tuple[int, int]:
        return int(math.floor((y - self.origin_y) / self.resolution)), int(math.floor((x - self.origin_x) / self.resolution))


def find_frontiers(grid: np.ndarray, info: GridInfo, robot_xy: tuple[float, float], *,
                   clearance_m: float = 0.45, standoff_m: float = 0.30, min_size_m: float = 0.30,
                   max_goal_from_frontier_m: float = 1.0) -> list[Frontier]:
    """Frontiers reachable from the robot, each with a safe standing spot. grid is (rows, cols) int."""
    grid = np.asarray(grid)
    res = info.resolution
    unknown = grid < 0
    occ = grid >= OCC_MIN
    free = (grid >= 0) & (grid <= FREE_MAX)

    frontier_cells = free & ndimage.binary_dilation(unknown, structure=_CROSS)
    labels, n = ndimage.label(frontier_cells, structure=_SQUARE)
    if n == 0:
        return []

    d_occ = ndimage.distance_transform_edt(~occ) * res if occ.any() else np.full(grid.shape, np.inf)
    d_unk = ndimage.distance_transform_edt(~unknown) * res
    safe = free & (d_occ >= clearance_m) & (d_unk >= standoff_m)
    if not safe.any():
        return []

    # The robot's region: the safe component nearest the robot's cell.
    safe_lab, _ = ndimage.label(safe, structure=_SQUARE)
    r0, c0 = info.to_cell(*robot_xy)
    rows, cols = np.nonzero(safe)
    k = int(np.argmin((rows - r0) ** 2 + (cols - c0) ** 2))
    region = safe_lab == safe_lab[rows[k], cols[k]]
    rr, rc = np.nonzero(region)

    out: list[Frontier] = []
    for lab in range(1, n + 1):
        fr, fc = np.nonzero(labels == lab)
        size_m = len(fr) * res
        if size_m < min_size_m:
            continue
        cr, cc = fr.mean(), fc.mean()
        d2 = (rr - cr) ** 2 + (rc - cc) ** 2
        j = int(np.argmin(d2))
        if math.sqrt(d2[j]) * res > max_goal_from_frontier_m:
            continue  # nowhere safe near this frontier
        cx, cy = info.to_world(cr, cc)
        gx, gy = info.to_world(rr[j], rc[j])
        out.append(Frontier(cx, cy, size_m, gx, gy, math.atan2(cy - gy, cx - gx)))
    return out


def rank(frontiers: list[Frontier], robot_xy: tuple[float, float], start_xy: tuple[float, float], *,
         fence_radius_m: float, avoid: list[tuple[float, float]] = (), avoid_radius_m: float = 0.35,
         min_goal_dist_m: float = 0.25, distance_weight: float = 1.0) -> list[Frontier]:
    """Usable frontiers, best first: bigger and closer wins; drops goals outside the fence, already
    tried, or too close to the robot."""
    scored = []
    for f in frontiers:
        if math.hypot(f.gx - start_xy[0], f.gy - start_xy[1]) > fence_radius_m:
            continue
        if any(math.hypot(f.gx - ax, f.gy - ay) < avoid_radius_m for ax, ay in avoid):
            continue
        d = math.hypot(f.gx - robot_xy[0], f.gy - robot_xy[1])
        if d < min_goal_dist_m:
            continue
        scored.append((f.size_m - distance_weight * d, f))
    return [f for _, f in sorted(scored, key=lambda t: -t[0])]


def choose(frontiers: list[Frontier], robot_xy: tuple[float, float], start_xy: tuple[float, float],
           **kw) -> Frontier | None:
    """The best frontier from rank(), or None."""
    r = rank(frontiers, robot_xy, start_xy, **kw)
    return r[0] if r else None


def costmap_clear(data: np.ndarray, info: GridInfo, x: float, y: float, radius_m: float, lethal: int = 99) -> bool | None:
    """True if no cell within radius_m of (x, y) (costmap frame) is >= lethal (OccupancyGrid scale:
    99 inscribed, 100 lethal). None if (x, y) is outside the costmap, so the caller can't judge."""
    rows, cols = data.shape
    r0, c0 = info.to_cell(x, y)
    if not (0 <= r0 < rows and 0 <= c0 < cols):
        return None
    k = int(math.ceil(radius_m / info.resolution))
    r1, r2, c1, c2 = max(0, r0 - k), min(rows, r0 + k + 1), max(0, c0 - k), min(cols, c0 + k + 1)
    win = data[r1:r2, c1:c2]
    rr, cc = np.mgrid[r1:r2, c1:c2]
    near = (rr - r0) ** 2 + (cc - c0) ** 2 <= k * k
    return not bool(((win >= lethal) & near).any())


# ── backing away without a rear sensor ────────────────────────────────────────
# The lidar's rear ~170 deg is blocked by the chassis, so nothing can *see* behind the robot. What
# is known to be free is the space the robot's own body occupied a moment ago. backoff_distance()
# allows reversing only as far as the whole footprint stays inside that space.

OB15_FOOTPRINT = ((0.34, 0.31), (0.34, -0.31), (0.0, -0.31), (-0.16, -0.12), (-0.16, 0.12), (0.0, 0.31))


def parse_footprint(s: str) -> tuple[tuple[float, float], ...]:
    """Nav2-style footprint string "[[x, y], ...]" -> tuple of (x, y)."""
    import json
    return tuple((float(a), float(b)) for a, b in json.loads(s))


def footprint_samples(poly, step: float = 0.04) -> np.ndarray:
    """(N, 2) points covering a convex footprint polygon (robot frame): its edges plus an interior grid."""
    poly = np.asarray(poly, float)
    pts = []
    for a, b in zip(poly, np.roll(poly, -1, axis=0)):
        n = max(1, int(math.ceil(np.hypot(*(b - a)) / step)))
        pts.extend(a + (b - a) * t for t in np.arange(n) / n)
    xs = np.arange(poly[:, 0].min(), poly[:, 0].max(), step)
    ys = np.arange(poly[:, 1].min(), poly[:, 1].max(), step)
    grid = np.array([(x, y) for x in xs for y in ys])
    if len(grid):
        pts.extend(grid[inside_convex(poly, grid, 0.0)])
    return np.asarray(pts)


def inside_convex(poly, pts: np.ndarray, margin: float) -> np.ndarray:
    """Bool per point: inside the convex polygon (either winding) by at least `margin` metres."""
    poly = np.asarray(poly, float)
    a, b = poly, np.roll(poly, -1, axis=0)
    e = b - a
    ln = np.hypot(e[:, 0], e[:, 1])
    area2 = np.sum(a[:, 0] * b[:, 1] - b[:, 0] * a[:, 1])
    sign = 1.0 if area2 > 0 else -1.0
    # signed distance of each point to each edge, positive on the inner side
    d = sign * (e[None, :, 0] * (pts[:, None, 1] - a[None, :, 1]) - e[None, :, 1] * (pts[:, None, 0] - a[None, :, 0])) / ln
    return np.all(d >= margin, axis=1)


def to_world(pts: np.ndarray, x: float, y: float, yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.column_stack((x + c * pts[:, 0] - s * pts[:, 1], y + s * pts[:, 0] + c * pts[:, 1]))


def to_local(pts: np.ndarray, x: float, y: float, yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = pts[:, 0] - x, pts[:, 1] - y
    return np.column_stack((c * dx + s * dy, -s * dx + c * dy))


def covered(trail, poly, pts_world: np.ndarray, margin: float) -> np.ndarray:
    """Bool per world point: inside (by `margin`) the footprint at some trail pose (x, y, yaw)."""
    ok = np.zeros(len(pts_world), bool)
    for x, y, yaw in trail:
        todo = ~ok
        if not todo.any():
            break
        ok[todo] = inside_convex(poly, to_local(pts_world[todo], x, y, yaw), margin)
    return ok


def backoff_distance(trail, pose, poly=OB15_FOOTPRINT, *, max_dist: float = 0.30, step: float = 0.02,
                     margin: float = 0.03, side_tolerance: float = 0.0, extra_ok=None) -> float:
    """How far (m) the robot at pose (x, y, yaw) can reverse straight back, heading unchanged, while its
    whole footprint stays inside space it occupied at some earlier trail pose. Each step is checked
    `margin` further back than it goes (overshoot / pose error along the reverse direction); sideways
    error is the caller's job (hold heading, stop on lateral drift), since a swept lane is exactly the
    robot's width. `extra_ok`, if given, is called with the (N, 2) world points of each candidate
    footprint and must return True for the step to be allowed (e.g. a costmap check).
    `side_tolerance` lets footprint points lie that far outside the swept space (odometry noise and
    millimetre wander of a "straight" drive); the caller must still stop on real lateral drift."""
    x, y, yaw = pose
    local = footprint_samples(poly)
    dist = 0.0
    while dist + step <= max_dist + 1e-9:
        d = dist + step
        dm = d + margin
        w = to_world(local, x - dm * math.cos(yaw), y - dm * math.sin(yaw), yaw)
        if not covered(trail, poly, w, -1e-6 - side_tolerance).all():
            break
        if extra_ok is not None and not extra_ok(w):
            break
        dist = d
    return round(dist, 3)
