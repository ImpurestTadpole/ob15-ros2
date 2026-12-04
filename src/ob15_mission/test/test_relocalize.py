"""Relocalize-on-load on synthetic maps: a distinctive room (trusted, accurate), a plain corridor and a symmetric room
(ambiguous: must be refused), near-vs-whole-map search, and thresholds."""
import math

import numpy as np
import yaml
from PIL import Image

from ob15_mission.relocalize import MatchConfig, load_map, match, match_with_fallback, wrap

RES = 0.05
CFG = MatchConfig()


def write_map(tmp_path, grid, name="m"):
    """grid: (H, W) bool occupied, row 0 = LOWEST y (flipped when written, as map_server expects)."""
    img = np.where(np.flipud(grid), 0, 254).astype(np.uint8)
    Image.fromarray(img).save(tmp_path / f"{name}.pgm")
    (tmp_path / f"{name}.yaml").write_text(yaml.safe_dump({"image": f"{name}.pgm", "resolution": RES, "origin": [0.0, 0.0, 0.0],
                                                             "negate": 0, "occupied_thresh": 0.65, "free_thresh": 0.25}))
    return str(tmp_path / f"{name}.yaml")


def box(w_m, h_m):
    g = np.zeros((int(h_m / RES), int(w_m / RES)), bool)
    g[:2, :] = g[-2:, :] = True
    g[:, :2] = g[:, -2:] = True
    return g


def rect(g, x0, x1, y0, y1):
    g[int(y0 / RES): int(y1 / RES), int(x0 / RES): int(x1 / RES)] = True


def distinctive_room():
    g = box(7.0, 5.0)
    rect(g, 2.0, 2.4, 0.0, 1.8)        # a wall stub from the south wall
    rect(g, 4.6, 5.4, 3.2, 3.6)        # a bench
    rect(g, 6.2, 7.0, 1.0, 1.4)        # a shelf on the east wall
    rect(g, 0.0, 1.0, 3.6, 4.2)        # a cupboard in the north-west corner
    rect(g, 5.0, 7.0, 3.8, 5.0)        # the north-east corner is cut off (a non-rectangular room)
    rect(g, 3.0, 3.25, 2.9, 3.15)      # a free-standing pillar
    return g


def scan(grid, pose, fov_deg=180.0, max_r=6.0, noise=0.0, seed=0):
    """Ray-cast base_link points (front `fov_deg`) of `grid` seen from pose = (x, y, yaw)."""
    rng = np.random.default_rng(seed)
    x, y, yaw = pose
    pts = []
    for a in np.radians(np.arange(-fov_deg / 2, fov_deg / 2 + 1e-9, 1.0)):
        for r in np.arange(0.1, max_r, 0.02):
            wx, wy = x + r * math.cos(yaw + a), y + r * math.sin(yaw + a)
            c, rr = int(wx / RES), int(wy / RES)
            if not (0 <= rr < grid.shape[0] and 0 <= c < grid.shape[1]):
                break
            if grid[rr, c]:
                rn = r + (rng.normal(0, noise) if noise else 0.0)
                pts.append((rn * math.cos(a), rn * math.sin(a)))
                break
    return np.array(pts)


def err(res, pose):
    return math.hypot(res.best.x - pose[0], res.best.y - pose[1]), abs(math.degrees(wrap(res.best.yaw - pose[2])))


def test_a_distinctive_room_is_localized_accurately_and_trusted(tmp_path):
    g = distinctive_room()
    m = load_map(write_map(tmp_path, g))
    for pose in ((3.2, 2.5, 0.4), (5.5, 1.5, 2.9), (4.0, 1.2, 1.7)):
        r = match(scan(g, pose, noise=0.01), m)
        d, a = err(r, pose)
        assert r.trusted, (pose, r.reasons)
        assert d < 0.08 and a < 3.0, (pose, d, a)


def test_a_plain_corridor_is_ambiguous_and_refused(tmp_path):
    g = box(12.0, 1.4)                                  # a featureless corridor: sliding along it changes nothing
    m = load_map(write_map(tmp_path, g, "corr"))
    r = match(scan(g, (6.0, 0.7, 0.0), fov_deg=180.0), m)
    assert not r.trusted and any("ambiguous" in x or "wall" in x for x in r.reasons), r.reasons
    assert len(r.candidates) >= 2                      # the refusal comes with the competing places


def test_a_symmetric_room_is_ambiguous(tmp_path):
    g = box(6.0, 4.0)
    rect(g, 2.0, 2.4, 0.0, 1.0)                        # the same stub top and bottom, left and right: 180 degree symmetry
    rect(g, 3.6, 4.0, 3.0, 4.0)
    m = load_map(write_map(tmp_path, g, "sym"))
    r = match(scan(g, (3.0, 2.0, 0.0)), m)             # standing exactly at the centre
    assert not r.trusted and any("ambiguous" in x for x in r.reasons), r.reasons


def test_a_scan_that_does_not_belong_to_the_map_is_refused(tmp_path):
    m = load_map(write_map(tmp_path, distinctive_room()))
    other = distinctive_room()
    other[:, :] = box(7.0, 5.0)
    rect(other, 3.0, 3.2, 0.0, 4.9)
    rect(other, 1.0, 6.5, 2.4, 2.6)                    # a different layout
    r = match(scan(other, (5.0, 1.2, 1.0)), m)
    assert not r.trusted


def test_too_few_points_is_refused(tmp_path):
    m = load_map(write_map(tmp_path, distinctive_room()))
    r = match(np.zeros((5, 2)), m)
    assert not r.trusted and "too few" in r.reasons[0]


def test_near_search_finds_the_pose_and_is_not_slower(tmp_path):
    g = distinctive_room()
    m = load_map(write_map(tmp_path, g))
    pose = (3.2, 2.5, 0.4)
    pts = scan(g, pose, noise=0.01)
    near = match(pts, m, near=(3.0, 2.4, 0.3))
    full = match(pts, m)
    assert near.trusted and err(near, pose)[0] < 0.08 and near.searched == "near"
    assert near.seconds <= full.seconds * 1.5


def test_a_wrong_near_pose_falls_back_to_the_whole_map(tmp_path):
    g = distinctive_room()
    m = load_map(write_map(tmp_path, g))
    pose = (5.5, 1.5, 2.9)
    pts = scan(g, pose, noise=0.01)
    r = match_with_fallback(pts, m, near=(1.5, 4.0, 0.0))        # AMCL still at its default pose, far from the truth
    assert r.trusted and err(r, pose)[0] < 0.08 and r.searched == "map" and r.notes


def test_region_restriction_excludes_other_places(tmp_path):
    g = distinctive_room()
    m = load_map(write_map(tmp_path, g))
    pose = (5.5, 1.5, 2.9)
    r = match(scan(g, pose), m, region=(0.0, 2.0, 0.0, 5.0))      # the truth is outside the region
    assert not r.trusted or err(r, pose)[0] > 1.0


def test_negate_maps_and_origin_are_read_like_map_server(tmp_path):
    g = distinctive_room()
    y = write_map(tmp_path, g)
    meta = yaml.safe_load(open(y))
    meta["negate"] = 1
    img = np.array(Image.open(tmp_path / "m.pgm"))
    Image.fromarray(255 - img).save(tmp_path / "m.pgm")
    open(y, "w").write(yaml.safe_dump(meta))
    m = load_map(y)
    pose = (3.2, 2.5, 0.4)
    assert match(scan(g, pose), m).trusted


def test_a_runner_up_on_the_same_ridge_is_not_a_competing_place():
    """Seen on the robot (workroom_v2): top pose (0.175, 0.155, 46.5 deg), runner-up 0.13 m / 16.5 deg away at 0.69 vs 0.77."""
    from ob15_mission.relocalize import Candidate, _distinct
    a = Candidate(0.175, 0.155, math.radians(46.5), 0.774)
    b = Candidate(0.285, 0.085, math.radians(30.0), 0.691)
    far = Candidate(-1.195, 0.015, math.radians(-40.5), 0.402)
    cfg = MatchConfig()
    assert not _distinct(a, b, cfg) and _distinct(a, far, cfg)
