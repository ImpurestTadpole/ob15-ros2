"""Pure functions for the lidar self-filter (no ROS): which beams of a LaserScan end inside a known self-return box on the robot's own body.

Why a mask box and not 'drop everything inside the footprint': a point inside the footprint is either a reflection of the robot itself or an obstacle that ALREADY touches/penetrates the
body; dropping the second kind would hide a collision from the monitor's static stop check. A small box around the one measured self-return (OB15, 2026-12-04: a steady point at
base_link x +0.129..0.133, y +0.290..0.291, 2 cm inside the front-left edge) removes only that return. Every box is validated at start: it must lie completely inside the footprint
with at least `MIN_INSET_M` to the edge (so nothing between the body and the +1 cm ring, and nothing outside the body, can ever be dropped) and be small (`MAX_AREA_M2`).
"""
from __future__ import annotations

import math
from typing import Sequence

OB15_FOOTPRINT = [(0.34, 0.31), (0.34, -0.31), (0.0, -0.31), (-0.16, -0.12), (-0.16, 0.12), (0.0, 0.31)]   # base_link, metres (the monitor's PolygonStop is this + 1 cm)
DEFAULT_BOXES = [0.10, 0.26, 0.16, 0.30]                      # x_min y_min x_max y_max, flat list of 4 per box
MIN_INSET_M = 0.005
MAX_AREA_M2 = 0.01

Box = tuple[float, float, float, float]


def boxes_from_flat(flat: Sequence[float]) -> list[Box]:
    if len(flat) % 4:
        raise ValueError("mask_boxes must be a flat list of x_min,y_min,x_max,y_max groups (length a multiple of 4)")
    out = []
    for i in range(0, len(flat), 4):
        x0, y0, x1, y1 = (float(v) for v in flat[i:i + 4])
        if not (x0 < x1 and y0 < y1):
            raise ValueError(f"mask box {i // 4}: needs x_min < x_max and y_min < y_max")
        out.append((x0, y0, x1, y1))
    return out


def _dist_inside(poly: Sequence[tuple[float, float]], p: tuple[float, float]) -> float:
    """Smallest distance from p to the polygon's edges, positive when p is inside (convex polygon), negative outside."""
    n = len(poly)
    sgn = 1.0 if sum(poly[i][0] * poly[(i + 1) % n][1] - poly[(i + 1) % n][0] * poly[i][1] for i in range(n)) > 0 else -1.0
    best = math.inf
    for i in range(n):
        a, b = poly[i], poly[(i + 1) % n]
        ex, ey = b[0] - a[0], b[1] - a[1]
        L = math.hypot(ex, ey)
        best = min(best, sgn * (ex * (p[1] - a[1]) - ey * (p[0] - a[0])) / L)     # signed distance to the edge line, positive on the inner side
    return best


def validate_boxes(boxes: Sequence[Box], footprint=OB15_FOOTPRINT, min_inset: float = MIN_INSET_M, max_area: float = MAX_AREA_M2) -> None:
    for i, (x0, y0, x1, y1) in enumerate(boxes):
        if (x1 - x0) * (y1 - y0) > max_area:
            raise ValueError(f"mask box {i} is larger than {max_area} m2: a mask must stay small")
        for c in ((x0, y0), (x0, y1), (x1, y0), (x1, y1)):
            if _dist_inside(footprint, c) < min_inset:
                raise ValueError(f"mask box {i}: corner {c} is not at least {min_inset} m inside the robot footprint (a mask may never reach outside the body)")


def masked(x: float, y: float, boxes: Sequence[Box]) -> bool:
    return any(x0 <= x <= x1 and y0 <= y <= y1 for x0, y0, x1, y1 in boxes)


def filter_ranges(ranges: Sequence[float], angle_min: float, angle_inc: float, tf: tuple[float, float, float], boxes: Sequence[Box]) -> tuple[list[float], int]:
    """Replace the beams that end inside a mask box with +inf (= no return). `tf` = (tx, ty, yaw) of the scan frame in base_link. Returns (ranges, number dropped)."""
    tx, ty, yaw = tf
    c, s = math.cos(yaw), math.sin(yaw)
    out = list(ranges)
    n = 0
    for i, r in enumerate(ranges):
        if not math.isfinite(r):
            continue
        a = angle_min + i * angle_inc
        lx, ly = r * math.cos(a), r * math.sin(a)
        if masked(tx + c * lx - s * ly, ty + s * lx + c * ly, boxes):
            out[i] = math.inf
            n += 1
    return out, n
