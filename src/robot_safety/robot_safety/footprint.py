"""Grow a convex footprint polygon outward by a margin (pure Python): the collision monitor's emergency stop ring (+ 1 cm; also the approach shape) and slowdown zone (+ 15 cm) are the robot footprint grown by a margin."""
from __future__ import annotations

import math
from typing import Sequence

Pt = tuple[float, float]


def _signed_area(p: Sequence[Pt]) -> float:
    return 0.5 * sum(p[i][0] * p[(i + 1) % len(p)][1] - p[(i + 1) % len(p)][0] * p[i][1] for i in range(len(p)))


def is_convex(p: Sequence[Pt]) -> bool:
    n = len(p)
    sign = 0
    for i in range(n):
        o, a, b = p[i], p[(i + 1) % n], p[(i + 2) % n]
        c = (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
        if abs(c) < 1e-12:
            continue
        s = 1 if c > 0 else -1
        if sign and s != sign:
            return False
        sign = s
    return sign != 0


def offset_polygon(points: Sequence[Pt], margin: float) -> list[Pt]:
    """Every edge moved outward by `margin` metres, neighbours joined at their intersection (mitre). Same vertex order as the input. Convex polygons only."""
    p = [(float(x), float(y)) for x, y in points]
    if len(p) < 3 or not is_convex(p):
        raise ValueError("offset_polygon needs a convex polygon with at least 3 vertices")
    if margin < 0:
        raise ValueError("margin must be >= 0")
    ccw = _signed_area(p) > 0
    n = len(p)
    lines = []                                         # (point on the moved edge, direction)
    for i in range(n):
        a, b = p[i], p[(i + 1) % n]
        dx, dy = b[0] - a[0], b[1] - a[1]
        ln = math.hypot(dx, dy)
        if ln < 1e-12:
            raise ValueError("degenerate edge")
        nx, ny = (dy / ln, -dx / ln) if ccw else (-dy / ln, dx / ln)      # outward normal
        lines.append(((a[0] + nx * margin, a[1] + ny * margin), (dx / ln, dy / ln)))
    out: list[Pt] = []
    for i in range(n):
        (p0, d0), (p1, d1) = lines[i - 1], lines[i]           # the corner p[i] is where edge i-1 meets edge i
        den = d0[0] * d1[1] - d0[1] * d1[0]
        if abs(den) < 1e-12:
            raise ValueError("parallel neighbouring edges")
        t = ((p1[0] - p0[0]) * d1[1] - (p1[1] - p0[1]) * d1[0]) / den
        out.append((p0[0] + t * d0[0], p0[1] + t * d0[1]))
    return out


def flat(points: Sequence[Pt], digits: int = 3) -> list[float]:
    """[x0, y0, x1, y1, ...] as nav2_collision_monitor's `points` parameter wants it."""
    return [round(v, digits) for xy in points for v in xy]
