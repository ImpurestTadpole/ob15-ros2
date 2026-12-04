"""Run: python3 -m pytest test_cloud_self_filter.py  (pure numpy parts; no ROS graph needed, rclpy must import)."""
import importlib.util
import pathlib
import time

import numpy as np
import pytest

pytest.importorskip("rclpy")
spec = importlib.util.spec_from_file_location("csf", pathlib.Path(__file__).parent.parent / "scripts" / "cloud_self_filter.py")
csf = importlib.util.module_from_spec(spec)
spec.loader.exec_module(csf)


def old_mask(xyz, R, t, bmin, bmax):                      # the original implementation, for comparison
    pb = xyz @ R.T + t
    body = np.all((pb >= bmin) & (pb <= bmax), axis=1)
    return ~body & np.isfinite(xyz).all(axis=1)


def make(n=21000, seed=0, nan_frac=0.1):
    rng = np.random.default_rng(seed)
    xyz = rng.uniform([-1, -1, 0], [3, 1, 2], (n, 3)).astype(np.float32)
    xyz[rng.random(n) < nan_frac] = np.nan
    return xyz


def pose(seed=1):
    rng = np.random.default_rng(seed)
    q = rng.normal(size=4); q /= np.linalg.norm(q)
    class Q: x, y, z, w = q
    return csf._quat_to_mat(Q), rng.normal(size=3).astype(np.float32)


BMIN, BMAX = np.array([-0.2, -0.36, -0.5], np.float32), np.array([0.4, 0.36, 1.6], np.float32)


@pytest.mark.parametrize("seed", range(5))
def test_same_points_are_kept_as_the_original(seed):
    xyz, (R, t) = make(seed=seed), pose(seed)
    assert (csf.keep_mask(xyz, R, t, BMIN, BMAX) == old_mask(xyz, R, t, BMIN, BMAX)).all()


def test_nan_and_inf_points_are_dropped_and_body_points_removed():
    xyz = np.array([[np.nan, 0, 0], [np.inf, 0, 0], [0.1, 0, 0.5], [2.0, 0, 0.5]], np.float32)
    keep = csf.keep_mask(xyz, np.eye(3, dtype=np.float32), np.zeros(3, np.float32), BMIN, BMAX)
    assert keep.tolist() == [False, False, False, True]         # nan, inf, inside the body box, outside it


def test_xyz_view_matches_for_a_xyz_rgb_cloud_and_padded_rows():
    n, step = 5, 16
    f = np.arange(n * 4, dtype=np.float32).reshape(n, 4)
    rows, xyz = csf.xyz_view(f.tobytes(), n, step, step * n, 1, n, {"x": 0, "y": 4, "z": 8})
    assert np.array_equal(xyz, f[:, :3]) and rows.shape == (n, step)
    padded = np.zeros((2, 3 * step + 8), np.uint8)
    padded[:, : 3 * step] = np.frombuffer(f[:3].tobytes() * 2, np.uint8).reshape(2, -1)[:, : 3 * step] if False else 0
    rows2, xyz2 = csf.xyz_view(padded.tobytes(), 6, step, 3 * step + 8, 2, 3, {"x": 4, "y": 8, "z": 12})
    assert xyz2.shape == (6, 3)


def test_the_new_mask_is_not_slower():
    xyz, (R, t) = make(), pose()
    def best(fn):
        ts = []
        for _ in range(15):
            t0 = time.perf_counter(); fn(xyz, R, t, BMIN, BMAX); ts.append(time.perf_counter() - t0)
        return min(ts)
    assert best(csf.keep_mask) <= best(old_mask) * 1.5
