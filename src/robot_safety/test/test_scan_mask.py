import math
from pathlib import Path

import pytest
import yaml

from robot_safety.footprint import offset_polygon
from robot_safety.scan_mask import DEFAULT_BOXES, OB15_FOOTPRINT, boxes_from_flat, filter_ranges, masked, validate_boxes

CFG = Path(__file__).resolve().parents[2] / "ob15_description" / "config" / "collision_monitor.yaml"
BOXES = boxes_from_flat(DEFAULT_BOXES)


def scan_with(points, tf=(0.0, 0.0, 0.0)):
    """A LaserScan-like (ranges, angle_min, inc) in the scan frame whose beams hit the given base_link points exactly, 1 degree apart over 360 degrees."""
    tx, ty, yaw = tf
    n = 360
    inc = math.radians(1.0)
    ranges = [math.inf] * n
    idx = {}
    for (px, py) in points:
        dx, dy = px - tx, py - ty
        lx, ly = math.cos(-yaw) * dx - math.sin(-yaw) * dy, math.sin(-yaw) * dx + math.cos(-yaw) * dy
        a = math.atan2(ly, lx)
        i = round((a + math.pi) / inc) % n
        ranges[i] = math.hypot(lx, ly)
        idx[(px, py)] = i
    return ranges, -math.pi, inc, idx


def kept(points, tf=(0.0, 0.0, 0.0)):
    ranges, a0, inc, idx = scan_with(points, tf)
    out, _n = filter_ranges(ranges, a0, inc, tf, BOXES)
    return {p: math.isfinite(out[i]) for p, i in idx.items()}


def test_the_measured_self_return_is_removed():
    k = kept([(0.129, 0.290), (0.133, 0.291), (0.131, 0.2905)])
    assert not any(k.values())


def test_a_box_2cm_outside_the_footprint_is_kept():
    k = kept([(0.20, 0.33), (0.35, 0.20), (0.13, 0.33), (-0.18, 0.0), (0.2, -0.33)])
    assert all(k.values())


def test_points_between_the_footprint_and_the_1cm_ring_are_kept():
    ring = offset_polygon(OB15_FOOTPRINT, 0.01)
    assert (0.13, 0.315) and ring[0] == pytest.approx((0.35, 0.32), abs=1e-6)
    k = kept([(0.13, 0.311), (0.13, 0.315), (0.13, 0.319), (0.345, 0.2), (0.349, 0.0)])
    assert all(k.values())


def test_everything_else_inside_the_body_is_kept_so_a_real_penetration_is_never_hidden():
    k = kept([(0.20, 0.20), (0.05, 0.28), (0.13, 0.25), (0.13, 0.305), (0.0, 0.0), (0.3, 0.29)])
    assert all(k.values())


def test_the_mask_follows_the_lidar_pose_not_the_scan_frame():
    tf = (0.10, 0.0, math.radians(90))                                   # lidar 10 cm forward, turned 90 degrees
    k = kept([(0.13, 0.29), (0.13, 0.33)], tf)
    assert k[(0.13, 0.29)] is False and k[(0.13, 0.33)] is True


def test_the_shipped_mask_is_valid_and_small():
    validate_boxes(BOXES)
    assert sum((x1 - x0) * (y1 - y0) for x0, y0, x1, y1 in BOXES) < 0.005
    assert masked(0.13, 0.29, BOXES) and not masked(0.13, 0.31, BOXES)


@pytest.mark.parametrize("flat", [[0.10, 0.26, 0.16, 0.31],       # touches the footprint edge (needs 5 mm inset)
                                  [0.10, 0.26, 0.16, 0.33],       # reaches outside
                                  [0.30, 0.20, 0.36, 0.25],       # sticks out of the front
                                  [-0.1, -0.2, 0.3, 0.2],         # inside but huge
                                  [0.1, 0.2, 0.1, 0.3]])          # degenerate
def test_a_mask_that_could_hide_a_real_obstacle_is_refused(flat):
    with pytest.raises(ValueError):
        validate_boxes(boxes_from_flat(flat))


def test_a_bad_flat_list_is_refused():
    with pytest.raises(ValueError):
        boxes_from_flat([0.1, 0.2, 0.3])


def test_the_footprint_constant_is_the_one_the_monitor_ring_is_built_from():
    ring = yaml.safe_load(CFG.read_text())["collision_monitor"]["ros__parameters"]["PolygonStop"]["points"]
    grown = [c for p in offset_polygon(OB15_FOOTPRINT, 0.01) for c in p]
    assert ring == pytest.approx(grown, abs=6e-4)
