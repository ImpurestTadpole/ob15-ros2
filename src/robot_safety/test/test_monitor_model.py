"""What the monitor config does near a table leg 1.7 cm ahead of the front-left corner (the 2026-12-04 incident), with the model of the Humble monitor."""
from pathlib import Path

import pytest
import yaml

from robot_safety.monitor_model import Vel, collision_time, count_inside, decide, zones_from_params

CFG = Path(__file__).resolve().parents[2] / "ob15_description" / "config" / "collision_monitor.yaml"
pytestmark = pytest.mark.skipif(not CFG.is_file(), reason="ob15_description is not next to robot_safety")
ZONES = zones_from_params(yaml.safe_load(CFG.read_text())["collision_monitor"]["ros__parameters"]) if CFG.is_file() else []
LEG = [(0.357 + dx, 0.297 + dy) for dx, dy in ((0, 0), (0.004, 0), (-0.004, 0.003), (0.003, -0.004), (0, 0.005))]      # 5 lidar points on the leg, 1.7 cm in front of (0.34, 0.31)
BY = {z.name: z for z in ZONES}


def test_the_leg_is_outside_the_footprint_but_inside_the_slow_zone_only():
    assert count_inside(LEG, BY["FootprintApproach"].points) == 0
    assert count_inside(LEG, BY["PolygonStop"].points) == 0                          # +1 cm ring: the +3 cm one held 5 points
    assert count_inside(LEG, BY["PolygonSlow"].points) == 5


def test_reverse_and_the_counter_clockwise_turn_away_pass_and_forward_and_the_clockwise_turn_into_it_stop():
    rev, who = decide(ZONES, LEG, Vel(-0.10, 0.0, 0.0))
    assert rev.x < 0 and abs(rev.x) >= 0.05 and who == "PolygonSlow"                # only the 50 % slow zone acts: the way out is open
    away, _ = decide(ZONES, LEG, Vel(0.0, 0.0, 0.12))                               # counter-clockwise: front-left corner swings back and left, away from the leg
    assert away.tw >= 0.06
    fwd, who = decide(ZONES, LEG, Vel(0.10, 0.0, 0.0))
    assert abs(fwd.x) <= 0.02 and who == "FootprintApproach"                        # ~ stopped at contact (< 0.12 turn threshold... and far below any useful speed)
    cw, who = decide(ZONES, LEG, Vel(0.0, 0.0, -0.12))
    assert abs(cw.tw) <= 0.03 and who == "FootprintApproach"                           # the final turn that swings the corner into the leg is held back


def test_the_bare_footprint_would_have_called_the_clockwise_turn_clear():
    # the reason the approach polygon is footprint + 1 cm: the corner (r 0.4607) skims the leg points (r >= 0.4637) by 3 mm
    from robot_safety.monitor_model import Zone
    bare = Zone("bare", "approach", ((0.34, 0.31), (0.34, -0.31), (0.0, -0.31), (-0.16, -0.12), (-0.16, 0.12), (0.0, 0.31)), 3, 0.0, 1.0, 0.05)
    assert collision_time(bare, LEG, Vel(0, 0, -0.12)) == -1.0
    assert collision_time(BY["FootprintApproach"], LEG, Vel(0, 0, -0.12)) > 0.0


def test_rotation_is_projected_in_both_directions_on_a_pure_spin():
    ap = BY["FootprintApproach"]
    left_front = [(0.36, 0.25 + 0.003 * i) for i in range(5)]                       # just ahead of the front edge, left half
    right_front = [(0.36, -0.25 - 0.003 * i) for i in range(5)]
    assert collision_time(ap, left_front, Vel(0, 0, -0.3)) > 0.0                    # clockwise: the left half of the front edge moves forward into them
    assert collision_time(ap, left_front, Vel(0, 0, 0.3)) == -1.0                   # counter-clockwise: it moves away
    assert collision_time(ap, right_front, Vel(0, 0, 0.3)) > 0.0                    # mirror image
    assert collision_time(ap, right_front, Vel(0, 0, -0.3)) == -1.0


def test_an_already_touching_obstacle_still_blocks_every_direction_the_known_limit():
    inside_pts = [(0.30, 0.0), (0.31, 0.02), (0.29, -0.02), (0.30, 0.03)]            # 4 points INSIDE the footprint (e.g. a leg touching the front)
    for v in (Vel(-0.1, 0, 0), Vel(0, 0, 0.12), Vel(0.1, 0, 0)):
        out, who = decide(ZONES, inside_pts, v)
        assert out == Vel(0.0, 0.0, 0.0), (v, who)


def test_a_clear_floor_changes_nothing():
    out, who = decide(ZONES, [], Vel(0.15, 0.0, -0.2))
    assert out == Vel(0.15, 0.0, -0.2) and who == ""
