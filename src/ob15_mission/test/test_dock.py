import numpy as np

from ob15_mission.dock import (DockConfig, approach_speed, edge_distance, lidar_corridor_min, remaining,
                               straight_trail)
from ob15_mission.frontier import backoff_distance

CFG = DockConfig()


def table(edge_x=0.8, height=0.75, depth=0.6, n=4000, seed=0):
    """Tabletop points from edge_x to edge_x + depth, 1 m wide, at `height`, plus a floor."""
    rng = np.random.default_rng(seed)
    top = np.column_stack((rng.uniform(edge_x, edge_x + depth, n), rng.uniform(-0.5, 0.5, n), np.full(n, height)))
    floor = np.column_stack((rng.uniform(0.3, 2.0, n), rng.uniform(-0.8, 0.8, n), rng.normal(0.0, 0.01, n)))
    return np.vstack((top, floor))


def test_edge_found_and_floor_ignored():
    x, support = edge_distance(table(0.8))
    assert x is not None and abs(x - 0.8) < 0.02 and support >= CFG.min_points
    floor_only = table(0.8)[4000:]
    assert edge_distance(floor_only)[0] is None


def test_stray_points_are_not_a_table():
    stray = np.array([[0.5, 0.0, 0.5]] * 5)
    assert edge_distance(np.vstack((table(1.5)[4000:], stray)))[0] is None


def test_points_outside_corridor_or_behind_front_ignored():
    side = np.column_stack((np.full(500, 0.5), np.full(500, 0.6), np.full(500, 0.7)))   # 0.6 m to the side
    arms = np.column_stack((np.full(500, 0.2), np.zeros(500), np.full(500, 0.6)))       # inside the footprint
    x, _ = edge_distance(np.vstack((table(0.9), side, arms)))
    assert abs(x - 0.9) < 0.02


def test_remaining_and_speed():
    assert abs(remaining(0.8, None) - (0.8 - 0.34 - 0.05)) < 1e-9
    assert abs(remaining(0.8, 0.6) - (0.6 - 0.39)) < 1e-9       # lidar nearer -> lidar wins
    assert remaining(None, None) is None
    assert approach_speed(0.5) == CFG.speed
    assert CFG.min_speed <= approach_speed(0.05) < CFG.speed
    assert approach_speed(0.0) == 0.0 and approach_speed(-0.01) == 0.0


def test_lidar_corridor():
    # one return straight ahead at 0.7 m, one 0.5 m to the side
    ranges = [float("inf")] * 360
    ranges[0] = 0.7
    ranges[90] = 0.5
    import math
    x = lidar_corridor_min(ranges, 0.0, math.radians(1), 0.05, 12.0, 0.0, 0.0, 0.0, 0.30, 0.34)
    assert abs(x - 0.7) < 1e-6


def test_undock_trail_allows_reversing_the_docked_distance():
    trail = straight_trail((0.0, 0.0, 0.0), (0.4, 0.0, 0.0))
    d = backoff_distance(trail, (0.4, 0.0, 0.0), max_dist=0.4)
    assert 0.34 <= d <= 0.4        # all of it, less the 3 cm look-behind margin


def test_undock_tolerates_millimetre_wander_but_not_real_offset():
    import math
    trail = [(x, 0.003 * math.sin(x * 20), 0.002 * math.sin(x * 15)) for x in np.arange(0.0, 0.41, 0.01)]
    assert backoff_distance(trail, (0.4, 0.004, 0.003), max_dist=0.4, side_tolerance=0.015) >= 0.3
    assert backoff_distance(trail, (0.4, 0.004, 0.003), max_dist=0.4) < 0.1           # strict: blocked
    assert backoff_distance(trail, (0.4, 0.05, 0.0), max_dist=0.4, side_tolerance=0.015) == 0.0


def test_tabletop_height_and_arm_band():
    from ob15_mission.dock import arms_clear_of, edge_height
    pts = table(0.8, height=0.45)
    z = edge_height(pts, 0.8)
    assert abs(z - 0.45) < 0.02 and arms_clear_of(z)
    assert not arms_clear_of(edge_height(table(0.8, height=0.75), 0.8))     # in the arms' band
    assert not arms_clear_of(None)


def test_edge_angle_and_station_check():
    import math
    from ob15_mission.dock import check_station, edge_angle
    pts = table(0.8, height=0.62)
    a = edge_angle(pts, 0.8)
    assert a is not None and abs(math.degrees(a)) < 2.0
    # rotate the table 20 deg about the robot's z axis -> edge seen at ~20 deg
    th = math.radians(20)
    rot = np.array([[math.cos(th), -math.sin(th), 0], [math.sin(th), math.cos(th), 0], [0, 0, 1]])
    pr = (pts - [0.8, 0, 0]) @ rot.T + [0.8, 0, 0]
    a2 = edge_angle(pr, 0.8 - 0.3 * math.sin(th))
    assert a2 is not None and abs(math.degrees(a2)) > 12
    ok = dict(edge_min_m=0.6, edge_max_m=1.0, table_z_m=0.62, table_z_tol_m=0.04, max_angle_deg=8)
    assert check_station(0.8, 0.62, 0.0, **ok) == ""
    assert "expected" in check_station(0.45, 0.62, 0.0, **ok)            # too close / wrong thing
    assert "height" in check_station(0.8, 0.75, 0.0, **ok)               # wrong height (e.g. a shelf)
    assert "squarely" in check_station(0.8, 0.62, math.radians(15), **ok)
    assert check_station(None, None, None, **ok) == "no table edge seen"
