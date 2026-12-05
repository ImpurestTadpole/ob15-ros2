"""The offset polygon, and the collision monitor config = OB15_FOOTPRINT grown by 1 cm (emergency stop ring; footprint_pub publishes it as the approach shape) and 15 cm (slowdown)."""
import importlib.util
import math
import sys
from pathlib import Path

import pytest
import yaml

from robot_safety.footprint import flat, is_convex, offset_polygon

SRC = Path(__file__).resolve().parents[2]
FRONTIER = SRC / "ob15_mission" / "ob15_mission" / "frontier.py"
CFG = SRC / "ob15_description" / "config" / "collision_monitor.yaml"
SQUARE = [(1.0, 1.0), (1.0, -1.0), (-1.0, -1.0), (-1.0, 1.0)]


def dist_to_polygon_edges(pt, poly):
    best = 1e9
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        dx, dy = b[0] - a[0], b[1] - a[1]
        t = max(0.0, min(1.0, ((pt[0] - a[0]) * dx + (pt[1] - a[1]) * dy) / (dx * dx + dy * dy)))
        best = min(best, math.hypot(pt[0] - a[0] - t * dx, pt[1] - a[1] - t * dy))
    return best


def test_a_square_grows_by_the_margin_on_every_side_and_keeps_its_order():
    out = offset_polygon(SQUARE, 0.1)
    assert out == [pytest.approx(p) for p in [(1.1, 1.1), (1.1, -1.1), (-1.1, -1.1), (-1.1, 1.1)]]
    ccw = offset_polygon(SQUARE[::-1], 0.1)
    assert sorted(map(lambda p: (round(p[0], 6), round(p[1], 6)), ccw)) == sorted(map(lambda p: (round(p[0], 6), round(p[1], 6)), out))


def test_zero_margin_is_the_polygon_and_bad_input_is_refused():
    assert offset_polygon(SQUARE, 0.0) == [pytest.approx(p) for p in SQUARE]
    with pytest.raises(ValueError):
        offset_polygon(SQUARE, -0.1)
    with pytest.raises(ValueError):
        offset_polygon([(0, 0), (1, 0)], 0.1)
    with pytest.raises(ValueError):
        offset_polygon([(0, 0), (2, 0), (1, 0.5), (2, 1), (0, 1)], 0.1)       # not convex


@pytest.mark.skipif(not (FRONTIER.is_file() and CFG.is_file()), reason="sibling packages not present")
def test_the_monitor_polygons_are_the_footprint_and_plus_1_and_15_cm():
    spec = importlib.util.spec_from_file_location("frontier_t", FRONTIER)
    fr = importlib.util.module_from_spec(spec)
    sys.modules["frontier_t"] = fr                                   # dataclasses look the module up by name
    spec.loader.exec_module(fr)
    fp = [tuple(p) for p in fr.OB15_FOOTPRINT]
    cfg = yaml.safe_load(CFG.read_text())["collision_monitor"]["ros__parameters"]
    assert cfg["polygons"] == ["PolygonStop", "FootprintApproach", "PolygonSlow"]
    assert "points" not in cfg["FootprintApproach"] and cfg["FootprintApproach"]["footprint_topic"] == "/ob15/collision_footprint"   # Humble: approach reads the topic
    for name, margin in (("PolygonStop", 0.01), ("PolygonSlow", 0.15)):
        pts = cfg[name]["points"]
        assert pts == flat(offset_polygon(fp, margin)), name
        poly = list(zip(pts[0::2], pts[1::2]))
        assert is_convex(poly)
        for v in fp:                                                            # every footprint corner is `margin` inside the zone's edges (>= margin)
            assert dist_to_polygon_edges(v, poly) >= margin - 2e-3, (name, v)
    assert cfg["PolygonStop"]["action_type"] == "stop" and cfg["PolygonSlow"]["action_type"] == "slowdown" and cfg["PolygonSlow"]["slowdown_ratio"] == 0.5
    ap = cfg["FootprintApproach"]
    assert ap["action_type"] == "approach" and ap["time_before_collision"] == 1.0 and ap["simulation_time_step"] == 0.05 and ap["max_points"] == 3


@pytest.mark.skipif(not (FRONTIER.is_file() and CFG.is_file()), reason="sibling packages not present")
def test_footprint_pub_publishes_the_stop_ring_which_is_the_footprint_plus_1_cm():
    from robot_safety.footprint_pub import ring_points
    spec = importlib.util.spec_from_file_location("frontier_t2", FRONTIER)
    fr = importlib.util.module_from_spec(spec)
    sys.modules["frontier_t2"] = fr
    spec.loader.exec_module(fr)
    pts = ring_points(yaml.safe_load(CFG.read_text()))
    assert [p for xy in pts for p in xy] == pytest.approx(flat(offset_polygon([tuple(p) for p in fr.OB15_FOOTPRINT], 0.01)))
