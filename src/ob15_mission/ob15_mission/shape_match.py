"""Tagless station localisation by matching the scene's own shape (pure numpy/scipy, no ROS).

A *signature* is what the robot sees from the exact pose the policy was recorded at, in base_link
there: the 13 cm lidar points (table legs and edge), a "virtual scan" of the depth cloud's table
band (front edge, other edges, legs) with the tabletop height, and the 3 cm voxels of everything
inside the footprint+arm region (the expected occupancy: the tabletop under the arms).

``localize`` registers live points to a signature with point-to-line ICP and returns the robot's
pose in the taught frame (so the target is always (0, 0, 0)). It refuses (``reliable=False``,
with reasons) when the match is weak, degenerate (a wall alone does not fix the lateral
position), outside the gate around the initial guess, or when the surface at the matched edge is
not at the taught tabletop height.

Conventions: poses are (x, y, yaw) tuples; ``pose`` of a Fix is base_link-now expressed in the
taught base_link frame. All points are in base_link of the moment they were measured.
"""

from __future__ import annotations

import json
import math
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from ob15_mission.frontier import OB15_FOOTPRINT, inside_convex

Pose = tuple[float, float, float]


# ── SE(2) helpers ────────────────────────────────────────────────────────────
def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def compose(a: Pose, b: Pose) -> Pose:
    """Pose b (given in the frame of a) expressed in a's parent frame."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inverse(a: Pose) -> Pose:
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-(c * a[0] + s * a[1]), -(-s * a[0] + c * a[1]), wrap(-a[2]))


def transform(pose: Pose, pts: np.ndarray) -> np.ndarray:
    """(N, 2) points from the frame of `pose` into its parent frame."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    p = np.asarray(pts, float)
    return np.column_stack((pose[0] + c * p[:, 0] - s * p[:, 1], pose[1] + s * p[:, 0] + c * p[:, 1]))


def quat_to_rot(x: float, y: float, z: float, w: float) -> np.ndarray:
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def scan_to_xy(ranges, angle_min: float, angle_inc: float, range_min: float, range_max: float,
               tx: float, ty: float, tyaw: float, max_range: float = 3.0) -> np.ndarray:
    """LaserScan -> (N, 2) points in base_link (sensor pose tx, ty, tyaw in base_link)."""
    r = np.asarray(ranges, dtype=np.float64)
    a = angle_min + np.arange(len(r)) * angle_inc + tyaw
    ok = np.isfinite(r) & (r > range_min) & (r < min(range_max, max_range))
    return np.column_stack((tx + r[ok] * np.cos(a[ok]), ty + r[ok] * np.sin(a[ok])))


@dataclass(frozen=True)
class ShapeConfig:
    # sensing
    z_lo: float = 0.10                # depth band (the footprint/arm region is 0.1-1.2 m)
    z_hi: float = 1.20
    max_range_m: float = 2.5
    bearing_res_deg: float = 1.0      # virtual-scan bins
    view_min_x_m: float = 0.12        # the head camera sees the tabletop down to ~0.1 m ahead: points nearer
                                      # than this (+margin) may be the edge of the view, not of the table
    landmark_gap_m: float = 0.045     # lidar points closer than this form one cluster
    landmark_max_size_m: float = 0.15 # a cluster up to this wide is a leg-like landmark (point feature)
    landmark_weight: float = 6.0
    landmark_gate_m: float = 0.06
    max_points: int = 600             # live points used by ICP (lidar + depth virtual scan)
    # signature building
    cell_m: float = 0.03
    min_frames: int = 20
    min_frame_frac: float = 0.5       # a cell must be seen in this share of the frames
    max_spread_rms_m: float = 0.012   # RMS of per-frame points to the consensus
    min_frame_support: float = 0.70   # worst frame: share of its points on the consensus
    max_table_z_std_m: float = 0.010
    min_table_points: int = 150
    min_signature_points: int = 15
    # ICP
    iters: int = 30
    d_start_m: float = 0.25
    d_end_m: float = 0.06
    inlier_m: float = 0.03
    normal_radius_m: float = 0.08
    # reliability
    min_pairs: int = 20
    min_inlier_ratio: float = 0.50
    max_rms_m: float = 0.015
    min_coverage: float = 0.25        # share of the taught points that find a live inlier
    min_eig: float = 0.2              # absolute floor on the information in the weakest direction
    max_sigma_m: float = 0.012        # predicted position sigma = max(rms, 4 mm) / sqrt(information) must stay below this
    gate_xy_m: float = 0.25           # refuse a result further than this from the initial guess
    gate_yaw_deg: float = 15.0
    # tabletop height check
    height_tol_m: float = 0.03
    height_min_frac: float = 0.30
    # ... or the tabletop peak is this many times denser than the average over the heights seen. Up close the
    # table's front panel/legs below the top dominate the view (13 % share at 0.37 m on the robot); a tabletop
    # still piles up in one 1 cm bin, a wall spreads evenly (ratio ~1).
    height_min_peak_ratio: float = 3.0
    # The height check confirms the station's identity (not a wall/shelf). It is enforced only while the robot is
    # further than this from the target (robot x < -this in the target frame), where the camera sees the tabletop
    # cleanly; closer in the arms hide the top and the front panel dominates (failed at 0.37 m on the robot with
    # the right height but a 13 % share). Close-up fixes still need the full shape match and odometry consistency.
    height_enforce_beyond_m: float = 0.45
    height_min_points: int = 5
    height_radius_m: float = 0.04
    # consistency between fixes (beyond the robot's own odometry motion)
    jump_xy_m: float = 0.03
    jump_yaw_deg: float = 3.0


# ── depth cloud -> table-band virtual scan ────────────────────────────────────
def band_points(pts3d: np.ndarray, cfg: ShapeConfig = ShapeConfig()) -> np.ndarray:
    p = np.asarray(pts3d, float).reshape(-1, 3)
    if not len(p):
        return p
    sel = (p[:, 2] >= cfg.z_lo) & (p[:, 2] <= cfg.z_hi) & (np.hypot(p[:, 0], p[:, 1]) <= cfg.max_range_m)
    return p[sel]


def depth_to_scan(pts3d: np.ndarray, cfg: ShapeConfig = ShapeConfig(), keep_all_x: bool = False) -> np.ndarray:
    """Nearest surface per bearing bin of the table band, as (N, 3) points (x, y, z) in base_link.

    Like a 2D scan of the camera's table band: the front edge, other edges and legs. The 2nd nearest
    return of a bin is used (a lone early flying pixel is not an edge) and bins with <3 returns are
    skipped. Points nearer than cfg.view_min_x_m are dropped: the nearest visible tabletop there may be
    the edge of the camera's view, which moves with the robot instead of with the table."""
    p = band_points(pts3d, cfg)
    if not len(p):
        return np.zeros((0, 3))
    if not keep_all_x:
        p = p[p[:, 0] >= cfg.view_min_x_m - 1e-9]
        if not len(p):
            return np.zeros((0, 3))
    ang = np.degrees(np.arctan2(p[:, 1], p[:, 0]))
    rng = np.hypot(p[:, 0], p[:, 1])
    b = np.floor(ang / cfg.bearing_res_deg).astype(np.int64)
    order = np.lexsort((rng, b))
    bs = b[order]
    starts = np.flatnonzero(np.r_[True, bs[1:] != bs[:-1]])
    counts = np.diff(np.r_[starts, len(bs)])
    ok = counts >= 3
    pick = order[starts[ok] + 1]
    out = p[pick]
    if not keep_all_x:   # the view-limit margin applies to the chosen (nearest) surface point too
        out = out[out[:, 0] >= cfg.view_min_x_m + 0.03]
    return out


def tabletop_z(pts3d: np.ndarray, cfg: ShapeConfig = ShapeConfig(), half_width_m: float = 0.35,
               z_min_m: float = 0.25) -> tuple[float | None, int]:
    """Height of the dominant horizontal surface ahead: the peak of a 1 cm histogram of z.
    Vertical things (legs, walls) spread over all heights; a tabletop piles up in one bin."""
    p = band_points(pts3d, cfg)
    if not len(p):
        return None, 0
    p = p[(np.abs(p[:, 1]) <= half_width_m) & (p[:, 0] >= cfg.view_min_x_m) & (p[:, 2] >= z_min_m)]
    if len(p) < 20:
        return None, 0
    bins = np.floor(p[:, 2] / 0.01).astype(np.int64)
    lo = bins.min()
    h = np.bincount(bins - lo).astype(float)
    sm = np.convolve(h, [1.0, 1.0, 1.0], mode="same")
    k = int(np.argmax(sm))
    z0 = (k + lo + 0.5) * 0.01
    near = np.abs(p[:, 2] - z0) <= 0.015
    return float(np.median(p[near, 2])), int(near.sum())


# ── signature ────────────────────────────────────────────────────────────────
def _keys(ix: np.ndarray, iy: np.ndarray, iz: np.ndarray | None = None) -> np.ndarray:
    off = 1 << 15
    k = (ix.astype(np.int64) + off) * (1 << 20) + (iy.astype(np.int64) + off)
    if iz is not None:
        k = k * (1 << 12) + (iz.astype(np.int64) + 64)
    return k


def voxel_keys(pts3d: np.ndarray, cell: float) -> np.ndarray:
    i = np.floor(np.asarray(pts3d, float) / cell).astype(np.int64)
    return _keys(i[:, 0], i[:, 1], i[:, 2])


def dilate_keys(vox: np.ndarray) -> np.ndarray:
    """Keys of the voxels (N, 3 ints) and their 26 neighbours."""
    if not len(vox):
        return np.zeros(0, np.int64)
    d = np.array([(a, b, c) for a in (-1, 0, 1) for b in (-1, 0, 1) for c in (-1, 0, 1)])
    allv = (vox[:, None, :] + d[None, :, :]).reshape(-1, 3)
    return np.unique(_keys(allv[:, 0], allv[:, 1], allv[:, 2]))


def estimate_normals(pts: np.ndarray, radius: float, kmin: int = 3) -> np.ndarray:
    """Unit normals of the local line through each point's neighbours (zeros where undefined)."""
    pts = np.asarray(pts, float)
    n = np.zeros((len(pts), 2))
    if len(pts) < kmin:
        return n
    tree = cKDTree(pts)
    for i, nb in enumerate(tree.query_ball_point(pts, radius)):
        if len(nb) < kmin:
            continue
        q = pts[nb] - pts[nb].mean(axis=0)
        w, v = np.linalg.eigh(q.T @ q)
        if w[1] <= 1e-12:
            continue
        n[i] = v[:, 0]
    return n


def lidar_landmarks(pts: np.ndarray, gap_m: float, max_size_m: float, min_pts: int = 2) -> np.ndarray:
    """Centroids of small compact clusters of lidar points (table legs, posts): point features that fix the position
    along a wall/edge, which a point-to-line match alone cannot."""
    pts = np.asarray(pts, float).reshape(-1, 2)
    if len(pts) < min_pts:
        return np.zeros((0, 2))
    tree = cKDTree(pts)
    pairs = tree.query_pairs(gap_m, output_type="ndarray")
    parent = np.arange(len(pts))

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    for a, b in pairs:
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[ra] = rb
    roots = np.array([find(i) for i in range(len(pts))])
    out = []
    for r in np.unique(roots):
        c = pts[roots == r]
        if len(c) >= min_pts and np.ptp(c, axis=0).max() <= max_size_m:
            out.append(c.mean(axis=0))
    return np.array(out).reshape(-1, 2)


@dataclass
class Signature:
    lidar: np.ndarray                 # (N, 2) base_link at the taught pose
    depth2d: np.ndarray               # (M, 2) depth virtual-scan points
    depth2d_z: np.ndarray             # (M,) their heights
    table_z: float
    occ: np.ndarray                   # (K, 3) int voxel indices (cfg.cell_m) of footprint+arm region contents
    meta: dict = field(default_factory=dict)
    _cache: dict = field(default_factory=dict, repr=False, compare=False)

    @property
    def points(self) -> np.ndarray:
        return np.vstack((self.lidar, self.depth2d)) if len(self.depth2d) else self.lidar.copy()

    def model(self, cfg: ShapeConfig = ShapeConfig()):
        """(points, normals, KD-tree) of the lidar + depth points; normals are computed per source so a
        line is never fitted across the lidar/depth boundary."""
        if "model" not in self._cache:
            parts = [self.lidar, self.depth2d] if len(self.depth2d) else [self.lidar]
            pts = np.vstack(parts)
            nrm = np.vstack([estimate_normals(a, cfg.normal_radius_m) for a in parts])
            self._cache["model"] = (pts, nrm, cKDTree(pts))
        return self._cache["model"]

    def landmarks(self, cfg: ShapeConfig = ShapeConfig()) -> np.ndarray:
        if "lm" not in self._cache:
            self._cache["lm"] = lidar_landmarks(self.lidar, cfg.landmark_gap_m, cfg.landmark_max_size_m)
        return self._cache["lm"]

    def lidar_tree(self) -> cKDTree:
        if "lt" not in self._cache:
            self._cache["lt"] = cKDTree(self.lidar) if len(self.lidar) else None
        return self._cache["lt"]

    def occ_keys(self) -> np.ndarray:
        if "occ" not in self._cache:
            self._cache["occ"] = dilate_keys(self.occ)
        return self._cache["occ"]

    def top_edge(self, cfg: ShapeConfig = ShapeConfig()) -> np.ndarray:
        """Depth points at the tabletop height: the table's own edges."""
        if not len(self.depth2d):
            return np.zeros((0, 2))
        return self.depth2d[np.abs(self.depth2d_z - self.table_z) <= cfg.height_tol_m]

    def save(self, path: str | Path) -> None:
        p = Path(path).expanduser()
        p.parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(p, lidar=self.lidar, depth2d=self.depth2d, depth2d_z=self.depth2d_z,
                            table_z=np.array(self.table_z), occ=self.occ.astype(np.int32),
                            meta=np.array(json.dumps(self.meta)))

    @staticmethod
    def load(path: str | Path) -> "Signature":
        d = np.load(Path(path).expanduser(), allow_pickle=False)
        return Signature(d["lidar"], d["depth2d"], d["depth2d_z"], float(d["table_z"]), d["occ"].astype(np.int64),
                         json.loads(str(d["meta"])))


def consensus(frames: list[np.ndarray], radius_m: float, min_frac: float,
              merge_m: float = 0.02) -> tuple[np.ndarray, np.ndarray, float]:
    """Average per-frame point sets (each (n, d>=2)): keep the pooled points that have a neighbour within radius_m in
    at least min_frac of the frames (the same edge, leg or surface seen again and again), merged on a merge_m grid.
    Returns (points (K, d), per-frame share of its points that lie on the consensus, RMS distance of the frames'
    points to it). Neighbour support, not fixed cells: the sample an edge returns hops between neighbouring
    points from frame to frame, and a cell/bearing grid turns that into a false disagreement."""
    nf = len(frames)
    d = 3 if any(np.asarray(f).ndim == 2 and np.asarray(f).shape[1] > 2 and len(f) for f in frames) else 2
    fr = [np.asarray(f, float).reshape(-1, d) for f in frames]
    if not any(len(f) for f in fr):
        return np.zeros((0, d)), np.zeros(nf), float("inf")
    pooled = np.vstack([f for f in fr if len(f)])
    q = np.floor(pooled[:, :2] / merge_m).astype(np.int64)
    _, first = np.unique(_keys(q[:, 0], q[:, 1]), return_index=True)       # candidates: one per grid cell
    cand = pooled[first]
    support = np.zeros(len(cand), int)
    for f in fr:
        if len(f):
            dd, _ = cKDTree(f[:, :2]).query(cand[:, :2], distance_upper_bound=radius_m)
            support += np.isfinite(dd)
    keep = support >= max(1, int(math.ceil(min_frac * nf)))
    if not keep.any():
        return np.zeros((0, d)), np.zeros(nf), float("inf")
    # replace each kept candidate by the mean of all pooled points near it (averages the noise out)
    pt_tree = cKDTree(pooled[:, :2])
    nb = pt_tree.query_ball_point(cand[keep][:, :2], radius_m * 0.6)
    pts = np.array([pooled[i].mean(axis=0) for i in nb])
    ptree = cKDTree(pts[:, :2])
    sup, sq, cnt = np.zeros(nf), 0.0, 0
    for i, f in enumerate(fr):
        if not len(f):
            continue
        dd, _ = ptree.query(f[:, :2], distance_upper_bound=radius_m)
        on = np.isfinite(dd)
        sup[i] = float(on.mean())
        sq += float(np.sum(dd[on] ** 2))
        cnt += int(on.sum())
    return pts, sup, (math.sqrt(sq / cnt) if cnt else float("inf"))


@dataclass
class TeachReport:
    ok: bool
    problems: list[str]
    stats: dict


def build_signature(lidar_frames: list[np.ndarray], depth_frames: list[np.ndarray],
                    cfg: ShapeConfig = ShapeConfig(), footprint=OB15_FOOTPRINT) -> tuple[Signature | None, TeachReport]:
    """Average >= cfg.min_frames frames of (lidar (n,2), depth cloud (m,3)) taken while the robot stood
    still at the taught pose. Refuses (None) when the frames disagree, the tabletop height wanders, the
    signature is too small or degenerate (a wall alone)."""
    problems: list[str] = []
    n = min(len(lidar_frames), len(depth_frames))
    stats: dict = {"frames": n}
    if n < cfg.min_frames:
        problems.append(f"{n} frames < {cfg.min_frames}")
        return None, TeachReport(False, problems, stats)
    lidar_frames, depth_frames = lidar_frames[:n], depth_frames[:n]

    lid_frames = [np.asarray(f, float).reshape(-1, 2) for f in lidar_frames]
    scans = [depth_to_scan(f, cfg) for f in depth_frames]
    lid_pts, lid_sup, lid_rms = consensus(lid_frames, cfg.cell_m, cfg.min_frame_frac)
    if any(len(x) for x in scans):
        dep_pts, dep_sup, dep_rms = consensus(scans, cfg.cell_m, cfg.min_frame_frac)
    else:
        dep_pts, dep_sup, dep_rms = np.zeros((0, 3)), np.zeros(n), 0.0
    stats["lidar_points"], stats["depth_points"] = len(lid_pts), len(dep_pts)
    sup = [x for x, f in zip(lid_sup, lid_frames) if len(f)] + [x for x, f in zip(dep_sup, scans) if len(f)]
    stats["worst_frame_support"] = round(float(min(sup)), 3) if sup else 0.0
    stats["rms_spread_m"] = round(max(lid_rms if math.isfinite(lid_rms) else 0.0, dep_rms if math.isfinite(dep_rms) else 0.0), 4)
    if stats["worst_frame_support"] < cfg.min_frame_support:
        problems.append(f"frames disagree: worst frame has only {stats['worst_frame_support']:.2f} of its points on the average")
    if stats["rms_spread_m"] > cfg.max_spread_rms_m:
        problems.append(f"point spread {stats['rms_spread_m']*1000:.1f} mm > {cfg.max_spread_rms_m*1000:.0f} mm")

    zs, counts = [], []
    for f in depth_frames:
        z, c = tabletop_z(f, cfg)
        if z is not None and c >= cfg.min_table_points:
            zs.append(z), counts.append(c)
    stats["table_z_frames"] = len(zs)
    if len(zs) < max(3, n // 2):
        problems.append("no tabletop (a horizontal surface with enough points) in most frames")
        table_z = float("nan")
    else:
        table_z = float(np.median(zs))
        stats["table_z_m"] = round(table_z, 3)
        stats["table_z_std_m"] = round(float(np.std(zs)), 4)
        if np.std(zs) > cfg.max_table_z_std_m:
            problems.append(f"tabletop height wanders (std {np.std(zs)*1000:.1f} mm)")
    if len(lid_pts) + len(dep_pts) < cfg.min_signature_points:
        problems.append(f"only {len(lid_pts) + len(dep_pts)} signature points")

    # expected occupancy: voxels in the footprint+arm region seen in enough frames
    poly = np.asarray(footprint, float)
    vox_frames = []
    for f in depth_frames:
        p = np.asarray(f, float).reshape(-1, 3)
        p = p[(p[:, 2] >= cfg.z_lo) & (p[:, 2] <= cfg.z_hi)]
        if len(p):
            p = p[inside_convex(poly, p[:, :2], 0.0)]
        vox_frames.append(np.unique(voxel_keys(p, cfg.cell_m)) if len(p) else np.zeros(0, np.int64))
    if any(len(v) for v in vox_frames):
        allk, cnt = np.unique(np.concatenate(vox_frames), return_counts=True)
        keepk = allk[cnt >= max(1, int(math.ceil(cfg.min_frame_frac * n)))]
    else:
        keepk = np.zeros(0, np.int64)
    occ = _decode_keys(keepk)
    # The camera only sees the tabletop inside its field of view, but the tabletop under the footprint is wider
    # than that (and the part at the sides comes into view as the robot approaches): add the tabletop slab -- the
    # footprint region behind the front edge, within +-3 cm of the tabletop height -- to the expected occupancy.
    edge_x = float("nan")
    if not math.isnan(table_z):
        ex = []
        for f in depth_frames:
            p = band_points(f, cfg)
            p = p[(np.abs(p[:, 1]) <= 0.35) & (p[:, 0] >= cfg.view_min_x_m) & (np.abs(p[:, 2] - table_z) <= 0.02)]
            if len(p) >= 20:
                ex.append(float(np.percentile(p[:, 0], 5)))
        if ex:
            edge_x = float(np.median(ex))
            stats["table_edge_x_m"] = round(edge_x, 3)
            c = cfg.cell_m
            ixs = np.arange(math.floor(edge_x / c), math.floor(poly[:, 0].max() / c) + 1)
            iys = np.arange(math.floor(poly[:, 1].min() / c), math.floor(poly[:, 1].max() / c) + 1)
            izs = np.arange(math.floor((table_z - 0.03) / c), math.floor((table_z + 0.03) / c) + 1)
            gx, gy = np.meshgrid(ixs, iys)
            ctr = np.column_stack(((gx.ravel() + 0.5) * c, (gy.ravel() + 0.5) * c))
            inside = inside_convex(poly, ctr, -0.5 * c)
            cells = np.column_stack((gx.ravel()[inside], gy.ravel()[inside]))
            slab = np.array([(a, b, z) for a, b in cells for z in izs], np.int64).reshape(-1, 3)
            occ = np.unique(np.vstack((occ, slab)), axis=0) if len(occ) else slab
    stats["occupied_voxels"] = len(occ)

    sig = Signature(lid_pts[:, :2].copy(), dep_pts[:, :2].copy(), dep_pts[:, 2].copy() if len(dep_pts) else np.zeros(0),
                    table_z, occ, {"frames": n, **{k: v for k, v in stats.items() if k != "frames"}})
    if len(lid_pts) + len(dep_pts) >= 3:
        info = signature_information(sig, cfg)
        stats["min_eig"], stats["weak_axis"] = round(info[0], 2), info[1]
        sigma = max(stats["rms_spread_m"], 0.004) / math.sqrt(max(info[0], 1e-9))
        if info[0] < cfg.min_eig or sigma > cfg.max_sigma_m:
            problems.append(f"signature is degenerate along {info[1]} (information {info[0]:.2f}, predicted sigma "
                            f"{min(sigma, 9.99)*1000:.0f} mm > {cfg.max_sigma_m*1000:.0f} mm): it needs legs or other "
                            "features across the edge, not a flat edge alone")
    sig.meta.update(stats)
    return (sig if not problems else None), TeachReport(not problems, problems, stats)


def _decode_keys(k: np.ndarray) -> np.ndarray:
    if not len(k):
        return np.zeros((0, 3), np.int64)
    off = 1 << 15
    iz = k % (1 << 12) - 64
    r = k // (1 << 12)
    iy = r % (1 << 20) - off
    ix = r // (1 << 20) - off
    return np.column_stack((ix, iy, iz))


# ── ICP ───────────────────────────────────────────────────────────────────────
def _information(pts_live: np.ndarray, normals_live: np.ndarray) -> tuple[float, str]:
    """Smallest eigenvalue of J^T J (translation columns unitless, rotation per metre of lever arm) and the
    axis it belongs to."""
    if not len(pts_live):
        return 0.0, "none"
    rot = -normals_live[:, 0] * pts_live[:, 1] + normals_live[:, 1] * pts_live[:, 0]
    j = np.column_stack((normals_live, rot))
    w, v = np.linalg.eigh(j.T @ j)
    axis = int(np.argmax(np.abs(v[:, 0])))
    return float(w[0]), ("x" if axis == 0 else "y" if axis == 1 else "yaw")


def signature_information(sig: Signature, cfg: ShapeConfig = ShapeConfig()) -> tuple[float, str]:
    pts, nrm, _ = sig.model(cfg)
    ok = np.linalg.norm(nrm, axis=1) > 0.5
    return _information(pts[ok], nrm[ok])


@dataclass
class Fix:
    pose: Pose                         # base_link-now in the taught frame
    reliable: bool
    reasons: list[str] = field(default_factory=list)
    n_live: int = 0
    n_inliers: int = 0
    inlier_ratio: float = 0.0
    rms_m: float = float("inf")
    coverage: float = 0.0
    min_eig: float = 0.0
    weak_axis: str = ""
    height_m: float | None = None
    height_frac: float = 0.0
    height_ok: bool = False
    height_skipped: bool = False
    iters: int = 0
    seeded: bool = False               # the first-fix job that made this fix was seeded from the map pose (set by the caller)
    sig: str = ""                      # which signature this fix was matched against: "predock" | "target" (set by StationLocalizer)
    n_live_lidar: int = 0              # live points by source and how many of each are inliers (a changed camera view eats the depth ones)
    n_live_depth: int = 0
    n_in_lidar: int = 0
    n_in_depth: int = 0
    timing: dict = field(default_factory=dict)      # seconds per stage of localize()

    @property
    def gate_only(self) -> bool:
        """Refused ONLY because the result lies outside the gate around the initial guess (everything else about the fit was acceptable)."""
        return bool(self.reasons) and all(r.startswith("result is outside the gate") for r in self.reasons)

    def summary(self) -> str:
        return (f"pose ({self.pose[0]:+.3f}, {self.pose[1]:+.3f}, {math.degrees(self.pose[2]):+.1f} deg) "
                f"inliers {self.n_inliers}/{self.n_live} rms {self.rms_m*1000:.1f} mm coverage {self.coverage:.2f} "
                f"info {self.min_eig:.1f}({self.weak_axis}) height {self.height_m} "
                f"{'OK' if self.reliable else 'REFUSED: ' + '; '.join(self.reasons)}")


def _icp(live: np.ndarray, sig: Signature, init: Pose, cfg: ShapeConfig, live_lm: np.ndarray | None = None):
    ref, nrm, tree = sig.model(cfg)
    mlm = sig.landmarks(cfg)
    mtree = cKDTree(mlm) if len(mlm) and live_lm is not None and len(live_lm) else None
    valid = np.linalg.norm(nrm, axis=1) > 0.5
    pose = np.array(init, float)
    n_it = 0
    for it in range(cfg.iters):
        n_it = it + 1
        thr = cfg.d_start_m * (cfg.d_end_m / cfg.d_start_m) ** (it / max(1, cfg.iters - 1))
        pw = transform(tuple(pose), live)
        d, idx = tree.query(pw, distance_upper_bound=thr)
        m = np.isfinite(d)
        m[m] = valid[idx[m]]
        if m.sum() < 3:
            break
        q, n = ref[idx[m]], nrm[idx[m]]
        r = np.einsum("ij,ij->i", n, pw[m] - q)
        w = np.minimum(1.0, cfg.inlier_m / np.maximum(np.abs(r), 1e-9))
        c, s = math.cos(pose[2]), math.sin(pose[2])
        nl = np.column_stack((c * n[:, 0] + s * n[:, 1], -s * n[:, 0] + c * n[:, 1]))   # normals in the live frame
        pl = live[m]
        j = np.column_stack((nl, -nl[:, 0] * pl[:, 1] + nl[:, 1] * pl[:, 0]))
        h = j.T @ (j * w[:, None])
        g = j.T @ (w * r)
        if mtree is not None:                  # landmark (leg) point constraints: both coordinates
            pl_w = transform(tuple(pose), live_lm)
            dl, il = mtree.query(pl_w, distance_upper_bound=cfg.landmark_gate_m)
            okl = np.isfinite(dl)
            if okl.any():
                rl = pl_w[okl] - mlm[il[okl]]
                for (lx, ly), rr in zip(live_lm[okl], rl):
                    jx = np.array([c, -s, -c * ly - s * lx])        # d p'/d(dx, dy, dtheta) rows (R @ [I | perp(p)])
                    jy = np.array([s, c, -s * ly + c * lx])
                    h += cfg.landmark_weight * (np.outer(jx, jx) + np.outer(jy, jy))
                    g += cfg.landmark_weight * (jx * rr[0] + jy * rr[1])
        delta = -np.linalg.lstsq(h + 1e-9 * np.eye(3), g, rcond=1e-6)[0]
        step = np.hypot(delta[0], delta[1])
        if step > 0.08:
            delta[:2] *= 0.08 / step
        delta[2] = max(-0.1, min(0.1, delta[2]))
        pose = np.array(compose(tuple(pose), (float(delta[0]), float(delta[1]), float(delta[2]))))
        if step < 2e-4 and abs(delta[2]) < 2e-4 and thr <= cfg.d_end_m * 1.01:
            break
    return tuple(float(v) for v in pose), n_it


def _evaluate(live: np.ndarray, sig: Signature, pose: Pose, cfg: ShapeConfig, want_mask: bool = False):
    ref, nrm, tree = sig.model(cfg)
    valid = np.linalg.norm(nrm, axis=1) > 0.5
    pw = transform(pose, live)
    d, idx = tree.query(pw, distance_upper_bound=cfg.inlier_m * 2)
    m = np.isfinite(d)
    m[m] = valid[idx[m]]
    res = np.zeros(len(live))
    res[m] = np.abs(np.einsum("ij,ij->i", nrm[idx[m]], pw[m] - ref[idx[m]]))
    inl = m & (res <= cfg.inlier_m)
    rms = float(math.sqrt(np.mean(res[inl] ** 2))) if inl.any() else float("inf")
    live_tree = cKDTree(pw[inl]) if inl.any() else None
    cov = 0.0
    if live_tree is not None:
        dd, _ = live_tree.query(ref, distance_upper_bound=cfg.inlier_m)
        cov = float(np.isfinite(dd).mean())
    info, axis = (0.0, "none")
    if inl.any():
        c, s = math.cos(pose[2]), math.sin(pose[2])
        n = nrm[idx[inl]]
        nl = np.column_stack((c * n[:, 0] + s * n[:, 1], -s * n[:, 0] + c * n[:, 1]))
        info, axis = _information(live[inl], nl)
    if want_mask:
        return int(inl.sum()), rms, cov, info, axis, inl
    return int(inl.sum()), rms, cov, info, axis


def height_check(depth3d_live: np.ndarray, pose: Pose, sig: Signature, cfg: ShapeConfig = ShapeConfig()):
    """Is the surface at the matched table edge at the taught tabletop height?  -> (ok, median z, share, n)"""
    top = sig.top_edge(cfg)
    p = band_points(depth3d_live, cfg)
    if len(top) < 3 or not len(p):
        return False, None, 0.0, 0
    q = transform(pose, p[:, :2])
    d, _ = cKDTree(top).query(q, distance_upper_bound=cfg.height_radius_m)
    near = np.isfinite(d)
    if near.sum() < cfg.height_min_points:
        return False, None, 0.0, int(near.sum())
    z = p[near, 2]
    # Objects ON the table (the policy's block, a cup) sit above the tabletop and must not hide it: only
    # surfaces up to the taught height (+ tolerance) compete for the peak. A different object still fails:
    # a lower table peaks at the wrong height, a higher shelf/bench leaves nothing here, a wall spreads
    # its points over all heights (no 30 % peak).
    z = z[z <= sig.table_z + cfg.height_tol_m]
    if len(z) < cfg.height_min_points:
        return False, None, 0.0, int(near.sum())
    # the dominant height near the matched edge (a 1 cm histogram peak): legs and a wall behind add points at
    # every height, a tabletop piles up in one bin
    bins = np.floor(z / 0.01).astype(np.int64)
    h = np.bincount(bins - bins.min()).astype(float)
    k = int(np.argmax(np.convolve(h, [1.0, 1.0, 1.0], mode="same")))
    peak = (k + bins.min() + 0.5) * 0.01
    sel = np.abs(z - peak) <= 0.015
    med = float(np.median(z[sel]))
    frac = float(sel.mean())
    nbins = int(bins.max() - bins.min() + 1)
    ratio = frac / min(1.0, 3.0 / nbins)   # peak share vs. the share a flat distribution would put in 3 bins
    sharp = frac >= cfg.height_min_frac or (nbins >= 6 and ratio >= cfg.height_min_peak_ratio)
    return (abs(med - sig.table_z) <= cfg.height_tol_m and sharp), med, frac, int(near.sum())


def live_points_src(lidar_xy: np.ndarray, depth3d: np.ndarray, cfg: ShapeConfig = ShapeConfig()) -> tuple[np.ndarray, np.ndarray]:
    """live_points plus a bool per point: True = lidar return, False = depth virtual-scan point."""
    parts, src = [], []
    lx = np.asarray(lidar_xy, float).reshape(-1, 2)
    if len(lx):
        parts.append(lx)
        src.append(np.ones(len(lx), bool))
    ds = depth_to_scan(depth3d, cfg)
    if len(ds):
        parts.append(ds[:, :2])
        src.append(np.zeros(len(ds), bool))
    if not parts:
        return np.zeros((0, 2)), np.zeros(0, bool)
    p, s = np.vstack(parts), np.concatenate(src)
    if len(p) > cfg.max_points:
        idx = np.linspace(0, len(p) - 1, cfg.max_points).astype(int)
        p, s = p[idx], s[idx]
    return p, s


def live_points(lidar_xy: np.ndarray, depth3d: np.ndarray, cfg: ShapeConfig = ShapeConfig()) -> np.ndarray:
    """The 2D points ICP registers: lidar returns plus the depth virtual scan (capped, evenly thinned)."""
    return live_points_src(lidar_xy, depth3d, cfg)[0]


def localize(lidar_xy: np.ndarray, depth3d: np.ndarray, sig: Signature, init: Pose = (0.0, 0.0, 0.0),
             cfg: ShapeConfig = ShapeConfig(), search: bool = False, close_up: bool = False,
             wide: bool = False, gate_xy_m: float | None = None, gate_yaw_deg: float | None = None,
             gate_axes_m: tuple[float, float] | None = None) -> Fix:
    """Robot pose in the taught frame from live points. `init` is the best guess (odometry-propagated
    previous fix, or the taught predock offset). search=True also tries a small grid of starting poses
    around it (use for the first fix). wide=True (with search) uses +-0.20 m along the approach / +-14 deg (lateral stays +-6 cm) instead of the fine
    +-6 cm / +-4 deg grid, for a robot that stopped well off its predock pose; gate_xy_m / gate_yaw_deg override the config's
    gate around `init`; gate_axes_m=(along, across) replaces the circular gate by a box in the target frame (the approach direction
    is well observed from the table edge, the lateral position is not: a fit can slide along a flat edge and still look good).
    Never raises on bad data: returns reliable=False with reasons."""
    t0 = time.perf_counter()
    live, is_lid = live_points_src(lidar_xy, depth3d, cfg)
    t_live = time.perf_counter() - t0
    reasons: list[str] = []
    if len(live) < cfg.min_pairs:
        return Fix(init, False, [f"only {len(live)} live points"], n_live=len(live))
    starts = [init]
    if search:
        sx, sy, sth = (0.20, 0.06, math.radians(14)) if wide else (0.06, 0.06, math.radians(4))
        for dx in (-sx, 0.0, sx):
            for dy in (-sy, 0.0, sy):
                for dth in (-sth, 0.0, sth):
                    if (dx, dy, dth) != (0.0, 0.0, 0.0):
                        starts.append((init[0] + dx, init[1] + dy, wrap(init[2] + dth)))
    best = None
    t_icp = t_eval = 0.0
    live_lm = lidar_landmarks(np.asarray(lidar_xy, float).reshape(-1, 2), cfg.landmark_gap_m, cfg.landmark_max_size_m)
    for s in starts:
        t1 = time.perf_counter()
        pose, n_it = _icp(live, sig, s, cfg, live_lm)
        t2 = time.perf_counter()
        n_in, rms, cov, info, axis, inl = _evaluate(live, sig, pose, cfg, want_mask=True)
        t_icp += t2 - t1
        t_eval += time.perf_counter() - t2
        score = n_in - 400.0 * (rms if math.isfinite(rms) else 1.0)
        if best is None or score > best[0]:
            best = (score, pose, n_it, n_in, rms, cov, info, axis, inl)
    _, pose, n_it, n_in, rms, cov, info, axis, inl = best
    fix = Fix(pose, True, reasons, n_live=len(live), n_inliers=n_in, inlier_ratio=n_in / len(live), rms_m=rms,
              coverage=cov, min_eig=info, weak_axis=axis, iters=n_it,
              n_live_lidar=int(is_lid.sum()), n_live_depth=int((~is_lid).sum()),
              n_in_lidar=int((inl & is_lid).sum()), n_in_depth=int((inl & ~is_lid).sum()))
    if n_in < cfg.min_pairs:
        reasons.append(f"only {n_in} inlier points")
    if fix.inlier_ratio < cfg.min_inlier_ratio:
        reasons.append(f"inlier ratio {fix.inlier_ratio:.2f} < {cfg.min_inlier_ratio}")
    if rms > cfg.max_rms_m:
        reasons.append(f"rms {rms*1000:.1f} mm > {cfg.max_rms_m*1000:.0f} mm")
    if cov < cfg.min_coverage:
        reasons.append(f"only {cov:.2f} of the taught shape is seen (< {cfg.min_coverage})")
    sigma = max(rms if math.isfinite(rms) else 1.0, 0.004) / math.sqrt(max(info, 1e-9))
    if info < cfg.min_eig or sigma > cfg.max_sigma_m:
        reasons.append(f"degenerate along {axis} (information {info:.2f}, predicted sigma {min(sigma, 9.99)*1000:.0f} mm "
                       f"> {cfg.max_sigma_m*1000:.0f} mm): a flat edge/wall alone does not fix the position")
    g_xy = cfg.gate_xy_m if gate_xy_m is None else gate_xy_m
    g_yaw = cfg.gate_yaw_deg if gate_yaw_deg is None else gate_yaw_deg
    off_x, off_y = abs(pose[0] - init[0]), abs(pose[1] - init[1])
    out_xy = (off_x > gate_axes_m[0] or off_y > gate_axes_m[1]) if gate_axes_m else math.hypot(off_x, off_y) > g_xy
    if out_xy or abs(wrap(pose[2] - init[2])) > math.radians(g_yaw):
        reasons.append("result is outside the gate around the initial guess")
    t3 = time.perf_counter()
    ok, med, frac, _n = height_check(depth3d, pose, sig, cfg)
    fix.timing = {"live": t_live, "icp": t_icp, "eval": t_eval, "height": time.perf_counter() - t3, "starts": len(starts)}
    fix.height_m, fix.height_frac, fix.height_ok = med, frac, ok
    # close_up is decided by the CALLER from its independent target-frame estimate (odometry / previous fix),
    # never from this fix (a wrong object can match to a wrong, close pose; the predock signature's own frame
    # puts the robot near 0 even when it is 0.7 m out).
    if not ok and close_up:
        fix.height_skipped = True          # close up: logged, not enforced (identity was confirmed further out)
    elif not ok:
        reasons.append(f"tabletop height mismatch (taught {sig.table_z:.3f} m, here "
                       f"{'none' if med is None else f'{med:.3f}'} m, {frac:.2f} of the edge points in tolerance): different object")
    fix.reliable = not reasons
    return fix


def consistent(prev_pred: Pose, new: Pose, cfg: ShapeConfig = ShapeConfig()) -> tuple[bool, str]:
    """Is `new` within the jump limits of the pose predicted from the previous fix + odometry?"""
    dxy = math.hypot(new[0] - prev_pred[0], new[1] - prev_pred[1])
    dyaw = abs(wrap(new[2] - prev_pred[2]))
    if dxy > cfg.jump_xy_m or dyaw > math.radians(cfg.jump_yaw_deg):
        return False, f"pose jumped {dxy*100:.1f} cm / {math.degrees(dyaw):.1f} deg beyond the robot's motion"
    return True, ""


# ── safety checks against the signature ───────────────────────────────────────
def extended_footprint(footprint=OB15_FOOTPRINT, ahead_m: float = 0.03) -> np.ndarray:
    """The footprint with its front edge pushed `ahead_m` forward."""
    poly = np.asarray(footprint, float).copy()
    front = poly[:, 0] >= poly[:, 0].max() - 1e-9
    poly[front, 0] += ahead_m
    return poly


def unexpected_in_envelope(depth3d: np.ndarray, rel_pose: Pose, sig: Signature, cfg: ShapeConfig = ShapeConfig(),
                           footprint=OB15_FOOTPRINT, ahead_m: float = 0.03) -> np.ndarray:
    """Depth points (base_link-now, (n, 3)) inside the footprint extended `ahead_m` ahead, z 0.1-1.2 m, that are
    NOT in the signature's expected occupancy (moved by the current pose estimate, +-1 voxel = 3 cm)."""
    p = np.asarray(depth3d, float).reshape(-1, 3)
    p = p[(p[:, 2] >= cfg.z_lo) & (p[:, 2] <= cfg.z_hi)]
    if not len(p):
        return np.zeros((0, 3))
    p = p[inside_convex(extended_footprint(footprint, ahead_m), p[:, :2], 0.0)]
    if not len(p):
        return p
    q = transform(rel_pose, p[:, :2])
    keys = voxel_keys(np.column_stack((q, p[:, 2])), cfg.cell_m)
    expected = np.isin(keys, sig.occ_keys()) if len(sig.occ) else np.zeros(len(p), bool)
    return p[~expected]


SELF_RADIUS_M = 0.17   # base (0.15 m radius) + 2 cm: lidar returns inside are the robot's own wheels/chassis


def unexpected_lidar_ahead(lidar_xy: np.ndarray, rel_pose: Pose, sig: Signature, *, half_width_m: float = 0.20,
                           front_x_m: float = 0.15, gap_m: float = 0.05, tol_m: float = 0.03,
                           left_extra_m: float = 0.0, right_extra_m: float = 0.0) -> np.ndarray:
    """Lidar returns in the base corridor (|y| <= half_width, x up to base front + gap) that are not part of the
    taught lidar signature (within tol after moving by the pose estimate). While strafing the corridor is widened on
    the side the base moves toward (left = +y)."""
    p = np.asarray(lidar_xy, float).reshape(-1, 2)
    # Returns inside the robot's own base (within SELF_RADIUS_M of base_link) are the robot itself: on the robot
    # (2026-12-04) a strafe-widened corridor caught the left wheel/chassis at (0.07-0.095, 0.13-0.19) in 2
    # consecutive scans and stopped the dock. Nothing outside the robot can be there without already touching it.
    sel = (p[:, 1] <= half_width_m + left_extra_m) & (p[:, 1] >= -(half_width_m + right_extra_m)) & (p[:, 0] > 0.0) & (p[:, 0] <= front_x_m + gap_m)
    sel &= np.hypot(p[:, 0], p[:, 1]) > SELF_RADIUS_M
    p = p[sel]
    if not len(p):
        return p
    t = sig.lidar_tree()
    if t is None:
        return p
    d, _ = t.query(transform(rel_pose, p), distance_upper_bound=tol_m)
    return p[~np.isfinite(d)]


def sweep_clearance(lidar_xy: np.ndarray, depth3d: np.ndarray, rel_pose: Pose, sig: Signature, cfg: ShapeConfig = ShapeConfig(),
                    footprint=OB15_FOOTPRINT, margin_m: float = 0.02, max_deg: float = 20.0, step_deg: float = 0.5,
                    self_radius_m: float = 0.17) -> tuple[float, float]:
    """How far can the base turn in place, counter-clockwise and clockwise, before its footprint sweeps over an obstacle?
    Returns (ccw_deg, cw_deg), each capped at max_deg. Obstacles: EVERY lidar return outside the robot's own radius (the table's legs
    and edge count: they are real) and the depth points that are not in the signature's expected occupancy (the tabletop under the
    arms is expected). The footprint polygon grows by margin_m. A 5 deg turn sweeps a corner arc of only ~4 cm, so 9 cm from a table is
    fine when nothing is there; the old rule asked the whole 0.46 m circle to be empty for any turn above 3 deg.
    The lidar sees only the front half and the camera a cone: the rear sweep is not observed, which is why the caller uses this only
    for small turns."""
    lp = np.asarray(lidar_xy, float).reshape(-1, 2)
    lp = lp[np.hypot(lp[:, 0], lp[:, 1]) > self_radius_m]
    parts = [lp]
    d3 = band_points(depth3d, cfg) if len(np.asarray(depth3d).reshape(-1, 3)) else np.zeros((0, 3))
    if len(d3):
        d3 = d3[np.hypot(d3[:, 0], d3[:, 1]) <= 0.7]
    if len(d3):
        keys = voxel_keys(np.column_stack((transform(rel_pose, d3[:, :2]), d3[:, 2])), cfg.cell_m)
        unexpected = ~np.isin(keys, sig.occ_keys()) if len(sig.occ) else np.ones(len(d3), bool)
        parts.append(d3[unexpected][:, :2])
    pts = np.vstack(parts) if parts else np.zeros((0, 2))
    out = []
    for sign in (1.0, -1.0):
        limit = max_deg
        if len(pts):
            for k in range(0, int(round(max_deg / step_deg)) + 1):
                phi = math.radians(k * step_deg) * sign
                c, s = math.cos(phi), math.sin(phi)
                # a point p is hit at angle phi if rotating it back by phi lands inside the footprint
                q = np.column_stack((c * pts[:, 0] + s * pts[:, 1], -s * pts[:, 0] + c * pts[:, 1]))
                if inside_convex(footprint, q, -margin_m).any():
                    limit = max(0.0, (k - 1) * step_deg)
                    break
        out.append(limit)
    return out[0], out[1]


def turn_clearance(lidar_xy: np.ndarray, depth3d: np.ndarray, rel_pose: Pose, sig: Signature,
                   cfg: ShapeConfig = ShapeConfig(), radius_m: float = 0.46, tol_m: float = 0.03) -> tuple[bool, bool]:
    """(strict, ignoring_signature): is the 0.46 m corner-sweep circle clear of every lidar/depth point, or of every
    one that is not part of the signature?  The lidar only sees the front 180 deg and the camera a cone: the circle's
    rear half is NOT observed -- the caller limits turns to a few degrees for that reason."""
    lp = np.asarray(lidar_xy, float).reshape(-1, 2)
    dp = band_points(depth3d, cfg)[:, :2] if len(depth3d) else np.zeros((0, 2))
    lp = lp[np.hypot(lp[:, 0], lp[:, 1]) <= radius_m]
    dp = dp[np.hypot(dp[:, 0], dp[:, 1]) <= radius_m]
    strict = not len(lp) and not len(dp)
    if strict:
        return True, True
    bad = 0
    if len(lp):
        t = sig.lidar_tree()
        if t is None:
            bad += len(lp)
        else:
            d, _ = t.query(transform(rel_pose, lp), distance_upper_bound=tol_m)
            bad += int((~np.isfinite(d)).sum())
    if len(dp):
        d3 = band_points(depth3d, cfg)
        d3 = d3[np.hypot(d3[:, 0], d3[:, 1]) <= radius_m]
        keys = voxel_keys(np.column_stack((transform(rel_pose, d3[:, :2]), d3[:, 2])), cfg.cell_m)
        bad += int((~np.isin(keys, sig.occ_keys())).sum()) if len(sig.occ) else len(d3)
    return False, bad == 0
