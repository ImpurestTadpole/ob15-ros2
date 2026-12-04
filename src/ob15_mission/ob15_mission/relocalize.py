"""Relocalize on load: find where the robot is on a SAVED map from one lidar scan (no motion, pure numpy/scipy).

Productised from ~/ob15_ros_checks/match_to_apartment.py. The live scan points (base_link) are moved by every candidate
pose and scored by how close they land to the map's walls (distance transform). For each heading the score of every
position is one FFT correlation, so a whole 12 x 7 m map at 3 degrees takes ~1-2 s on the Orin (the template looped in
Python). The best candidates are refined locally, and the result carries a MARGIN to the best candidate that is
genuinely different (> 0.3 m or > 20 degrees away): in a corridor or a symmetric room the margin collapses and the
result is refused instead of published.

    m = load_map("/home/jetson/maps/workroom_v1.yaml")
    res = match(points_base_link, m, near=(x, y, yaw))     # or region=(xmin, xmax, ymin, ymax), or neither: whole map
    if res.trusted: publish /initialpose(res.pose)
    else:           show res.reasons and res.candidates
"""

from __future__ import annotations

import math
import os
from dataclasses import dataclass, field

import numpy as np
import yaml
from scipy import ndimage, signal

Pose = tuple  # (x, y, yaw)


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


@dataclass(frozen=True)
class MatchConfig:
    heading_step_deg: float = 3.0
    wall_sigma_m: float = 0.08            # score ~1 on a wall, ~0 beyond 0.2 m
    wall_clip_m: float = 0.30
    stand_off_m: float = 0.25             # the robot cannot stand closer than this to an occupied cell
    cell_m: float = 0.05                  # live points are de-duplicated into cells of this size
    min_points: int = 30
    refine_top: int = 5
    peaks: int = 60                       # raw candidates kept before refinement
    distinct_m: float = 0.30              # candidates closer than this (and within distinct_deg) are the same place
    distinct_deg: float = 20.0               # real run (workroom_v2): a runner-up 0.13 m / 16.5 deg away is the same ridge, not another place
    # trust thresholds (the template's TRUST rule, plus an inlier requirement)
    min_score: float = 0.50
    min_margin: float = 0.08
    min_inlier_frac: float = 0.50         # fraction of points within 0.10 m of a wall at the winning pose
    near_radius_m: float = 1.5
    near_heading_deg: float = 180.0       # +- window around the AMCL heading when searching near it


@dataclass
class MapScore:
    path: str
    resolution: float
    origin: tuple
    score: np.ndarray                     # (H, W) 0..1, row 0 = lowest y
    dist: np.ndarray                      # metres to the nearest occupied cell
    occ_frac: float = 0.0

    @property
    def shape(self):
        return self.score.shape

    def bounds(self):
        h, w = self.shape
        return (self.origin[0], self.origin[0] + w * self.resolution, self.origin[1], self.origin[1] + h * self.resolution)


def load_map(yaml_path: str, cfg: MatchConfig = MatchConfig()) -> MapScore:
    """Occupancy yaml (+ pgm) -> wall-proximity score map. Works for the map_server format (negate / thresholds respected)."""
    from PIL import Image
    meta = yaml.safe_load(open(yaml_path))
    img = np.array(Image.open(os.path.join(os.path.dirname(yaml_path), meta["image"])).convert("L")).astype(float)
    occ_p = (img / 255.0) if meta.get("negate", 0) else (1.0 - img / 255.0)
    occ = np.flipud(occ_p > float(meta.get("occupied_thresh", 0.65)))
    res = float(meta["resolution"])
    dist = ndimage.distance_transform_edt(~occ) * res
    score = np.exp(-((np.minimum(dist, cfg.wall_clip_m) / cfg.wall_sigma_m) ** 2))
    return MapScore(yaml_path, res, tuple(meta["origin"][:2]), score, dist, float(occ.mean()))


def dedupe(points: np.ndarray, cell: float) -> np.ndarray:
    """One point per `cell` x `cell` square (stationary robot: many scans, same walls)."""
    if len(points) == 0:
        return points.reshape(0, 2)
    return np.unique(np.round(points / cell) * cell, axis=0)


@dataclass
class Candidate:
    x: float
    y: float
    yaw: float
    score: float
    inliers: float = 0.0

    def pose(self) -> Pose:
        return (self.x, self.y, self.yaw)

    def as_dict(self) -> dict:
        return {"x": round(self.x, 3), "y": round(self.y, 3), "yaw_deg": round(math.degrees(self.yaw), 1),
                "score": round(self.score, 3)}


@dataclass
class MatchResult:
    trusted: bool
    best: Candidate | None = None
    margin: float | None = None
    candidates: list = field(default_factory=list)       # distinct candidates, best first
    reasons: list = field(default_factory=list)          # why it is NOT trusted
    notes: list = field(default_factory=list)            # informational (e.g. the near search was refused first)
    searched: str = "map"                                  # "near", "region" or "map"
    n_points: int = 0
    seconds: float = 0.0

    @property
    def pose(self) -> Pose | None:
        return self.best.pose() if self.best else None

    def summary(self) -> dict:
        return {"trusted": self.trusted, "pose": None if not self.best else self.best.as_dict(),
                "margin": None if self.margin is None else round(self.margin, 3), "searched": self.searched,
                "n_points": self.n_points, "seconds": round(self.seconds, 2), "reasons": self.reasons, "notes": self.notes,
                "candidates": [c.as_dict() for c in self.candidates[:5]]}


def _score_at(points: np.ndarray, m: MapScore, x: float, y: float, th: float) -> float:
    c, s = math.cos(th), math.sin(th)
    wx = x + c * points[:, 0] - s * points[:, 1]
    wy = y + s * points[:, 0] + c * points[:, 1]
    col = ((wx - m.origin[0]) / m.resolution).astype(int)
    row = ((wy - m.origin[1]) / m.resolution).astype(int)
    h, w = m.shape
    ok = (col >= 0) & (col < w) & (row >= 0) & (row < h)
    return float(m.score[row[ok], col[ok]].sum() / len(points))


def _inliers(points: np.ndarray, m: MapScore, x: float, y: float, th: float, tol: float = 0.10) -> float:
    c, s = math.cos(th), math.sin(th)
    wx = x + c * points[:, 0] - s * points[:, 1]
    wy = y + s * points[:, 0] + c * points[:, 1]
    col = ((wx - m.origin[0]) / m.resolution).astype(int)
    row = ((wy - m.origin[1]) / m.resolution).astype(int)
    h, w = m.shape
    ok = (col >= 0) & (col < w) & (row >= 0) & (row < h)
    d = np.full(len(points), 9.0)
    d[ok] = m.dist[row[ok], col[ok]]
    return float((d <= tol).mean())


def _distinct(a: Candidate, b: Candidate, cfg: MatchConfig) -> bool:
    return math.hypot(a.x - b.x, a.y - b.y) > cfg.distinct_m or abs(wrap(a.yaw - b.yaw)) > math.radians(cfg.distinct_deg)


def _search_mask(m: MapScore, cfg: MatchConfig, region, near) -> np.ndarray:
    """(H, W) bool: positions worth scoring (standable, and inside the region / near the given pose)."""
    h, w = m.shape
    ok = m.dist >= cfg.stand_off_m
    cols = m.origin[0] + (np.arange(w) + 0.5) * m.resolution
    rows = m.origin[1] + (np.arange(h) + 0.5) * m.resolution
    X, Y = np.meshgrid(cols, rows)
    if region is not None:
        x0, x1, y0, y1 = region
        ok &= (X >= x0) & (X <= x1) & (Y >= y0) & (Y <= y1)
    if near is not None:
        ok &= np.hypot(X - near[0], Y - near[1]) <= cfg.near_radius_m
    return ok


def match(points: np.ndarray, m: MapScore, cfg: MatchConfig = MatchConfig(), region=None, near: Pose | None = None) -> MatchResult:
    """Best pose of the live points (base_link) on the saved map, with a trust decision."""
    import time
    t0 = time.perf_counter()
    pts = dedupe(np.asarray(points, float).reshape(-1, 2), cfg.cell_m)
    res = MatchResult(False, n_points=len(pts), searched="near" if near is not None else "region" if region is not None else "map")
    if len(pts) < cfg.min_points:
        res.reasons.append(f"too few scan points ({len(pts)} < {cfg.min_points}): nothing to match")
        res.seconds = time.perf_counter() - t0
        return res
    mask = _search_mask(m, cfg, region, near)
    if not mask.any():
        res.reasons.append("search area has no standable cells")
        res.seconds = time.perf_counter() - t0
        return res

    h, w = m.shape
    rad = int(math.ceil(float(np.max(np.hypot(pts[:, 0], pts[:, 1]))) / m.resolution)) + 1
    thetas = np.radians(np.arange(0.0, 360.0, cfg.heading_step_deg))
    if near is not None and cfg.near_heading_deg < 180.0:
        thetas = np.array([t for t in thetas if abs(wrap(t - near[2])) <= math.radians(cfg.near_heading_deg)])
    flat_scores, flat_idx = [], []
    S = m.score
    for ti, th in enumerate(thetas):
        c, s = math.cos(th), math.sin(th)
        px = c * pts[:, 0] - s * pts[:, 1]
        py = s * pts[:, 0] + c * pts[:, 1]
        K = np.zeros((2 * rad + 1, 2 * rad + 1), np.float32)
        np.add.at(K, (np.round(py / m.resolution).astype(int) + rad, np.round(px / m.resolution).astype(int) + rad), 1.0)
        # out[r, c] = sum K[i, j] * S[r + i - rad, c + j - rad]  (correlation, same size as S)
        out = signal.fftconvolve(S, K[::-1, ::-1], mode="same") / len(pts)
        out = np.where(mask, out, -1.0)
        k = min(cfg.peaks, int(mask.sum()))
        idx = np.argpartition(out.ravel(), -k)[-k:]
        flat_scores.append(out.ravel()[idx])
        flat_idx.append(np.column_stack((np.full(k, ti), idx)))
    scores = np.concatenate(flat_scores)
    idxs = np.concatenate(flat_idx)
    order = np.argsort(scores)[::-1]

    # distinct raw peaks (non-maximum suppression), then local refinement of the best few
    raw: list[Candidate] = []
    for o in order:
        ti, flat = idxs[o]
        r, cc = divmod(int(flat), w)
        cand = Candidate(m.origin[0] + (cc + 0.5) * m.resolution, m.origin[1] + (r + 0.5) * m.resolution, float(thetas[int(ti)]), float(scores[o]))
        if all(_distinct(cand, q, cfg) for q in raw):
            raw.append(cand)
        if len(raw) >= max(cfg.refine_top * 2, 8):
            break
    refined: list[Candidate] = []
    for cand in raw[: cfg.refine_top * 2]:
        x, y, th, sc = cand.x, cand.y, cand.yaw, _score_at(pts, m, cand.x, cand.y, cand.yaw)
        for step in (0.05, 0.02, 0.01):
            local = [(_score_at(pts, m, x + dx, y + dy, th + dt), x + dx, y + dy, th + dt)
                     for dx in (-step, 0, step) for dy in (-step, 0, step) for dt in np.radians((-1.5, 0, 1.5))]
            sc, x, y, th = max(local)
        refined.append(Candidate(x, y, wrap(th), sc, _inliers(pts, m, x, y, th)))
    refined.sort(key=lambda c: -c.score)
    distinct: list[Candidate] = []
    for c in refined:
        if all(_distinct(c, q, cfg) for q in distinct):
            distinct.append(c)
    res.candidates = distinct
    res.best = distinct[0]
    res.margin = (distinct[0].score - distinct[1].score) if len(distinct) > 1 else None
    best = res.best
    if best.score < cfg.min_score:
        res.reasons.append(f"best score {best.score:.2f} < {cfg.min_score}: the scan does not fit this map")
    if res.margin is not None and res.margin < cfg.min_margin:
        res.reasons.append(f"ambiguous: next different place scores within {res.margin:.3f} (needs > {cfg.min_margin}): "
                           f"({distinct[1].x:.2f}, {distinct[1].y:.2f}, {math.degrees(distinct[1].yaw):.0f} deg)")
    if best.inliers < cfg.min_inlier_frac:
        res.reasons.append(f"only {100 * best.inliers:.0f}% of scan points sit on a map wall (needs {100 * cfg.min_inlier_frac:.0f}%)")
    res.trusted = not res.reasons
    res.seconds = time.perf_counter() - t0
    return res


def match_with_fallback(points: np.ndarray, m: MapScore, cfg: MatchConfig = MatchConfig(), region=None, near: Pose | None = None) -> MatchResult:
    """Search near `near` (AMCL's current pose) first: cheap, and the usual case. If that is not trusted, search the whole
    region/map; the refused near attempt is kept in `notes`."""
    if near is None:
        return match(points, m, cfg, region=region)
    first = match(points, m, cfg, region=region, near=near)
    if first.trusted:
        return first
    full = match(points, m, cfg, region=region)
    full.notes.append(f"near-AMCL search refused: {'; '.join(first.reasons)}")
    return full
