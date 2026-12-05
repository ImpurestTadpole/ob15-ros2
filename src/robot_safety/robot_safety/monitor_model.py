"""A Python model of nav2_collision_monitor's decision (Humble 1.1.x: polygon.cpp getCollisionTime / processStopSlowdown / processApproach, kinematics.cpp), used by
tests to check what the config in ob15_description/config/collision_monitor.yaml does to a commanded velocity near an obstacle. A MODEL of the upstream source (read on
2026-12-04), not the node: robot_safety/test/test_collision_monitor_node.py runs the real monitor where it is installed.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence

Point = tuple[float, float]


@dataclass(frozen=True)
class Vel:
    x: float
    y: float
    tw: float

    def __mul__(self, k: float) -> "Vel":
        return Vel(self.x * k, self.y * k, self.tw * k)

    def norm2(self) -> float:
        return self.x * self.x + self.y * self.y + self.tw * self.tw


@dataclass(frozen=True)
class Zone:
    name: str
    action: str                       # stop | slowdown | approach
    points: tuple[Point, ...]
    max_points: int = 3
    slowdown_ratio: float = 0.5
    time_before_collision: float = 2.0
    simulation_time_step: float = 0.1


def zones_from_params(cfg: dict, footprint_polygon: str = "PolygonStop") -> list[Zone]:
    """An approach polygon has no points of its own in Humble: it reads the footprint topic, which footprint_pub fills from `footprint_polygon`'s points."""
    out = []
    for name in cfg["polygons"]:
        z = cfg[name]
        f = z["points"] if "points" in z else cfg[footprint_polygon]["points"]
        out.append(Zone(name, z["action_type"], tuple(zip(map(float, f[0::2]), map(float, f[1::2]))), int(z.get("max_points", 3)), float(z.get("slowdown_ratio", 0.0)),
                        float(z.get("time_before_collision", 2.0)), float(z.get("simulation_time_step", 0.1))))
    return out


def inside(pt: Point, poly: Sequence[Point]) -> bool:
    """Ray casting, like nav2_util::geometry_utils::isPointInsidePolygon."""
    n, c = len(poly), False
    j = n - 1
    for i in range(n):
        xi, yi = poly[i]
        xj, yj = poly[j]
        if (yi > pt[1]) != (yj > pt[1]) and pt[0] < (xj - xi) * (pt[1] - yi) / (yj - yi) + xi:
            c = not c
        j = i
    return c


def count_inside(points: Sequence[Point], poly: Sequence[Point]) -> int:
    return sum(1 for p in points if inside(p, poly))


def collision_time(zone: Zone, points: Sequence[Point], v: Vel) -> float:
    """-1 = no collision within time_before_collision; 0 = already in; else seconds. Same loop, same >= / > quirks as Humble."""
    if count_inside(points, zone.points) >= zone.max_points:
        return 0.0
    px = py = th = 0.0
    vx, vy, tw = v.x, v.y, v.tw
    t = 0.0
    dt = zone.simulation_time_step
    while t <= zone.time_before_collision + 1e-12:
        a = tw * dt                                    # projectState
        px, py, th = px + vx * dt, py + vy * dt, th + a
        vx, vy = vx * math.cos(a) - vy * math.sin(a), vx * math.sin(a) + vy * math.cos(a)
        c, s = math.cos(th), math.sin(th)              # transformPoints(pose, points)
        moved = [((x - px) * c + (y - py) * s, -(x - px) * s + (y - py) * c) for x, y in points]
        if count_inside(moved, zone.points) > zone.max_points:
            return t
        t += dt
    return -1.0


def decide(zones: Sequence[Zone], points: Sequence[Point], cmd: Vel) -> tuple[Vel, str]:
    """(output velocity, "" | zone name that acted) for a command and the obstacle points in base_link."""
    out, acted = cmd, ""
    for z in zones:
        if z.action == "stop":
            if count_inside(points, z.points) > z.max_points:
                return Vel(0.0, 0.0, 0.0), z.name
        elif z.action == "slowdown":
            if count_inside(points, z.points) > z.max_points:
                safe = cmd * z.slowdown_ratio
                if safe.norm2() < out.norm2():
                    out, acted = safe, z.name
        elif z.action == "approach":
            t = collision_time(z, points, cmd)
            if t >= 0.0:
                safe = cmd * (t / z.time_before_collision)
                if safe.norm2() < out.norm2():
                    out, acted = safe, z.name
    return out, acted
