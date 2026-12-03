import math

import numpy as np

from ob15_mission.frontier import GridInfo, choose, costmap_clear, find_frontiers, rank

INFO = GridInfo(0.05, 0.0, 0.0)


def room(rows=60, cols=80):
    """Walled 3 x 4 m box, explored on the left (cols < 40), unknown on the right."""
    g = np.full((rows, cols), -1, np.int8)
    g[:, :40] = 0
    g[0, :40] = g[-1, :40] = 100
    g[:, 0] = 100
    return g


def test_single_frontier_with_safe_goal_facing_unknown():
    fr = find_frontiers(room(), INFO, robot_xy=(0.8, 1.5))
    assert len(fr) == 1
    f = fr[0]
    assert abs(f.cx - 1.98) < 0.06            # frontier is the col-39 boundary
    assert 2.025 - f.gx >= 0.30 - 1e-9        # standoff_m from the first unknown cell centre (x = 2.025)
    assert abs(f.yaw) < math.radians(20)      # facing +x, into the unknown
    g = room()
    r, c = INFO.to_cell(f.gx, f.gy)
    assert g[r, c] == 0
    # clearance from the top/bottom/left walls
    assert 0.45 <= f.gy <= 3.0 - 0.45 and f.gx >= 0.45


def test_frontier_behind_a_wall_is_unreachable():
    g = room()
    g[:, 20] = 100                            # full wall splits the explored area
    fr = find_frontiers(g, INFO, robot_xy=(0.5, 1.5))
    assert fr == []                           # the only frontier is on the far side


def test_narrow_gap_is_not_used():
    g = room()
    g[:, 20] = 100
    g[28:32, 20] = 0                          # 0.2 m gap: smaller than the clearance
    assert find_frontiers(g, INFO, robot_xy=(0.5, 1.5)) == []
    g[15:45, 20] = 0                          # 1.5 m opening: passable
    assert len(find_frontiers(g, INFO, robot_xy=(0.5, 1.5))) == 1


def test_fully_explored_has_no_frontiers():
    g = np.zeros((40, 40), np.int8)
    g[0, :] = g[-1, :] = g[:, 0] = g[:, -1] = 100
    assert find_frontiers(g, INFO, robot_xy=(1.0, 1.0)) == []


def test_choose_respects_fence_avoid_and_min_distance():
    fr = find_frontiers(room(), INFO, robot_xy=(0.8, 1.5))
    f = fr[0]
    assert choose(fr, (0.8, 1.5), (0.8, 1.5), fence_radius_m=3.0) == f
    assert choose(fr, (0.8, 1.5), (0.8, 1.5), fence_radius_m=0.3) is None          # outside the fence
    assert choose(fr, (0.8, 1.5), (0.8, 1.5), fence_radius_m=3.0, avoid=[(f.gx, f.gy)]) is None
    assert choose(fr, (f.gx, f.gy), (0.8, 1.5), fence_radius_m=3.0) is None         # already there


def test_rank_orders_and_choose_is_first():
    g = room(60, 80)
    g[:, 40:60] = 0                            # explored further right too ...
    g[30:, 59] = -1                            # ... with a second, smaller frontier
    fr = find_frontiers(g, INFO, robot_xy=(0.8, 1.5))
    r = rank(fr, (0.8, 1.5), (0.8, 1.5), fence_radius_m=5.0)
    assert len(r) >= 1 and choose(fr, (0.8, 1.5), (0.8, 1.5), fence_radius_m=5.0) == r[0]


def test_costmap_clear():
    cm = np.zeros((40, 40), np.int8)
    cm[20, 30] = 100                           # one lethal cell at x=1.525, y=1.025
    assert costmap_clear(cm, INFO, 1.2, 1.0, 0.45) is False     # 0.33 m from the lethal cell
    assert costmap_clear(cm, INFO, 0.9, 1.0, 0.45) is True      # 0.63 m away
    assert costmap_clear(cm, INFO, 5.0, 5.0, 0.45) is None     # outside the costmap


def test_backoff_only_into_space_the_robot_occupied():
    from ob15_mission.frontier import backoff_distance
    # drove forward along +x from 0 to 0.6, then stopped
    trail = [(x, 0.0, 0.0) for x in np.arange(0.0, 0.61, 0.02)]
    assert backoff_distance(trail, (0.6, 0.0, 0.0), max_dist=0.3) == 0.3           # straight back along its path
    assert backoff_distance(trail, (0.0, 0.0, 0.0), max_dist=0.3) == 0.0            # nothing behind the start
    # turned round (yaw pi) at the far end: "back" is only where its front was (0.94 - 0.76 = 0.18 m)
    assert 0.1 <= backoff_distance(trail, (0.6, 0.0, math.pi), max_dist=0.3) <= 0.15
    # turned 90 deg: the rear (-0.16) has 0.15 m of the 0.31 m half-lane behind it, minus the margin
    assert 0.1 <= backoff_distance(trail, (0.6, 0.0, math.pi / 2), max_dist=0.3) <= 0.12
    # outside the lane altogether -> nothing
    assert backoff_distance(trail, (0.6, 0.6, math.pi / 2), max_dist=0.3) == 0.0
    # a costmap veto stops it
    assert backoff_distance(trail, (0.6, 0.0, 0.0), max_dist=0.3, extra_ok=lambda w: w[:, 0].min() > 0.2) < 0.3


def test_backoff_margin_rejects_sideways_offset():
    from ob15_mission.frontier import backoff_distance
    trail = [(x, 0.0, 0.0) for x in np.arange(0.0, 0.61, 0.02)]
    assert backoff_distance(trail, (0.6, 0.05, 0.0), max_dist=0.3) == 0.0            # 5 cm off the swept lane


def test_backoff_stops_short_of_trail_start():
    from ob15_mission.frontier import backoff_distance
    trail = [(x, 0.0, 0.0) for x in np.arange(0.0, 0.21, 0.02)]   # only drove 0.2 m
    d = backoff_distance(trail, (0.2, 0.0, 0.0), max_dist=0.3)
    assert 0.14 <= d <= 0.18                                      # 0.2 minus the 3 cm margin, in 2 cm steps
