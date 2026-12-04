"""Synthetic table scenes for the station tests (not a test module).

World frame == the TAUGHT base_link frame (x forward at the taught pose). The robot's pose in it is
(x, y, yaw); `observe` returns what the lidar and the head depth camera would measure, in the
robot's own base_link, so tests can drive a simulated robot and check what the code recovers.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from ob15_mission.shape_match import inverse, transform


@dataclass
class Scene:
    table_z: float = 0.74
    edge_x: float = 0.25            # front edge of the tabletop (taught frame)
    depth_m: float = 0.80
    half_width: float = 0.50
    leg_xy: tuple = ((0.30, 0.46), (0.30, -0.46), (1.00, 0.46), (1.00, -0.46))
    leg_r: float = 0.03
    wall_x: float | None = 2.0      # plain back wall (None: no wall)
    wall_only: bool = False         # no table at all, just the wall
    extra_boxes: list = field(default_factory=list)   # (x0, x1, y0, y1, z0, z1) solid boxes (cups, people, ...)
    cam_h_fov_deg: float = 43.0
    cam_min_x: float = 0.10
    noise_m: float = 0.003
    cam_pitch_offset_deg: float = 0.0   # the camera is really pitched this much (+ = down) from the angle its TF assumes (a changed head tilt)
    cam_x: float = 0.05                 # the camera's position in base_link (the pitch axis)
    cam_z: float = 1.0


def _box_points(x0, x1, y0, y1, z0, z1, step=0.02):
    xs, ys, zs = (np.arange(a, b + 1e-9, step) for a, b in ((x0, x1), (y0, y1), (z0, z1)))
    g = np.array(np.meshgrid(xs, ys, zs, indexing="ij")).reshape(3, -1).T
    edge = (np.isclose(g[:, 0], x0) | np.isclose(g[:, 0], x1) | np.isclose(g[:, 1], y0) | np.isclose(g[:, 1], y1)
            | np.isclose(g[:, 2], z0) | np.isclose(g[:, 2], z1))
    return g[edge]


_WORLD: dict = {}


def world_points(s: Scene) -> np.ndarray:
    key = repr(s)
    if key not in _WORLD:
        _WORLD[key] = _world_points(s)
    return _WORLD[key]


def _world_points(s: Scene) -> np.ndarray:
    """(N, 3) surface points of everything the depth camera could see."""
    pts = []
    if not s.wall_only:
        gx = np.arange(s.edge_x, s.edge_x + s.depth_m, 0.03)
        gy = np.arange(-s.half_width, s.half_width + 1e-9, 0.03)
        gx, gy = np.meshgrid(gx, gy)
        pts.append(np.column_stack((gx.ravel(), gy.ravel(), np.full(gx.size, s.table_z))))
        # the edge itself, densely, so the front edge is sharp
        ey = np.arange(-s.half_width, s.half_width + 1e-9, 0.01)
        pts.append(np.column_stack((np.full(ey.size, s.edge_x), ey, np.full(ey.size, s.table_z))))
        for lx, ly in s.leg_xy:
            for a in np.linspace(0, 2 * math.pi, 24, endpoint=False):
                for z in np.arange(0.05, s.table_z, 0.04):
                    pts.append(np.array([[lx + s.leg_r * math.cos(a), ly + s.leg_r * math.sin(a), z]]))
    if s.wall_x is not None:
        wy, wz = np.meshgrid(np.arange(-2.0, 2.0, 0.03), np.arange(0.05, 1.8, 0.04))
        pts.append(np.column_stack((np.full(wy.size, s.wall_x), wy.ravel(), wz.ravel())))
    for b in s.extra_boxes:
        pts.append(_box_points(*b))
    return np.vstack(pts)


def observe(s: Scene, pose, rng: np.random.Generator | None = None):
    """-> (lidar (n, 2), depth cloud (m, 3)), both in base_link at `pose` (robot in the taught frame)."""
    rng = rng or np.random.default_rng(0)
    inv = inverse(tuple(pose))
    w = world_points(s)
    loc = np.column_stack((transform(inv, w[:, :2]), w[:, 2]))
    ang = np.degrees(np.arctan2(loc[:, 1], loc[:, 0]))
    rng_m = np.hypot(loc[:, 0], loc[:, 1])
    vis = (np.abs(ang) <= s.cam_h_fov_deg) & (loc[:, 0] >= s.cam_min_x) & (rng_m <= 2.5)
    depth = loc[vis] + rng.normal(0, s.noise_m, (int(vis.sum()), 3))
    if s.cam_pitch_offset_deg:
        a = math.radians(s.cam_pitch_offset_deg)
        dx, dz = depth[:, 0] - s.cam_x, depth[:, 2] - s.cam_z
        depth = np.column_stack((s.cam_x + dx * math.cos(a) + dz * math.sin(a), depth[:, 1], s.cam_z - dx * math.sin(a) + dz * math.cos(a)))

    # lidar: 1 degree rays over the front 180 degrees, hits on the leg circles, the wall and low boxes
    lid = []
    lidar_z = 0.13
    for a in np.radians(np.arange(-90, 90.01, 1.0)):
        d = np.array([math.cos(a), math.sin(a)])
        best = None
        circles = [] if s.wall_only else [(lx, ly, s.leg_r) for lx, ly in s.leg_xy]
        for cx, cy, r in circles:
            c = np.array(transform(inv, np.array([[cx, cy]]))[0])
            b = float(d @ c)
            disc = b * b - (c @ c - r * r)
            if disc >= 0:
                t = b - math.sqrt(disc)
                if t > 0.05 and (best is None or t < best):
                    best = t
        if s.wall_x is not None:
            # wall: world line x = wall_x
            c, sn = math.cos(pose[2]), math.sin(pose[2])
            dwx = c * d[0] - sn * d[1]
            if dwx > 1e-6:
                t = (s.wall_x - pose[0]) / dwx
                if t > 0.05 and (best is None or t < best):
                    best = t
        for (x0, x1, y0, y1, z0, z1) in s.extra_boxes:
            if z0 <= lidar_z <= z1:
                for t in np.arange(0.05, 3.0, 0.01):
                    wp = transform(tuple(pose), np.array([[t * d[0], t * d[1]]]))[0]
                    if x0 <= wp[0] <= x1 and y0 <= wp[1] <= y1:
                        if best is None or t < best:
                            best = t
                        break
        if best is not None and best < 3.0:
            lid.append(best * d + rng.normal(0, s.noise_m, 2))
    return np.array(lid).reshape(-1, 2), depth
