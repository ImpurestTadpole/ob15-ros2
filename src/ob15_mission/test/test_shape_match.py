import math

import numpy as np
import pytest

from ob15_mission.shape_match import (ShapeConfig, Signature, build_signature,
                                      consistent, localize, turn_clearance, unexpected_in_envelope, unexpected_lidar_ahead)
from station_scene import Scene, observe

CFG = ShapeConfig()


def teach(scene, pose=(0.0, 0.0, 0.0), n=25, seed=0):
    rng = np.random.default_rng(seed)
    fr = [observe(scene, pose, rng) for _ in range(n)]
    return build_signature([f[0] for f in fr], [f[1] for f in fr], CFG)


@pytest.fixture(scope="module")
def sig():
    s, rep = teach(Scene(), seed=1)
    assert s is not None, rep.problems
    return s


@pytest.mark.parametrize("true", [(-0.70, 0.0, 0.0), (-0.70, 0.05, math.radians(3)), (-0.5, -0.04, math.radians(-2)),
                                  (-0.30, 0.02, math.radians(1)), (-0.03, -0.01, 0.0)])
def test_icp_recovers_a_known_offset_within_1cm_1deg(sig, true):
    rng = np.random.default_rng(7)
    lid, dep = observe(Scene(), true, rng)
    f = localize(lid, dep, sig, init=(true[0] + 0.04, true[1] - 0.03, true[2] + math.radians(3)), cfg=CFG)
    assert f.reliable, f.summary()
    assert math.hypot(f.pose[0] - true[0], f.pose[1] - true[1]) < 0.01
    assert abs(math.degrees(f.pose[2] - true[2])) < 1.0


def test_first_fix_can_search_around_a_poor_guess(sig):
    true = (-0.70, 0.04, math.radians(2))
    lid, dep = observe(Scene(), true, np.random.default_rng(3))
    f = localize(lid, dep, sig, init=(-0.70, 0.0, 0.0), cfg=CFG, search=True)
    assert f.reliable and abs(f.pose[1] - true[1]) < 0.01


def test_a_wall_alone_is_flagged_degenerate(sig):
    wall = Scene(wall_only=True)
    lid, dep = observe(wall, (-0.7, 0.0, 0.0), np.random.default_rng(1))
    f = localize(lid, dep, sig, init=(-0.7, 0.0, 0.0), cfg=CFG)
    assert not f.reliable and any("degenerate" in r for r in f.reasons), f.summary()


def test_a_wall_only_signature_cannot_be_taught():
    s, rep = teach(Scene(wall_only=True))
    assert s is None and not rep.ok
    assert any("degenerate" in p or "tabletop" in p for p in rep.problems)


@pytest.mark.parametrize("z", [0.55, 0.82])
def test_a_surface_at_the_wrong_height_is_refused(sig, z):
    other = Scene(table_z=z)
    lid, dep = observe(other, (-0.7, 0.0, 0.0), np.random.default_rng(1))
    f = localize(lid, dep, sig, init=(-0.7, 0.0, 0.0), cfg=CFG)
    assert not f.reliable and any("height" in r for r in f.reasons), f.summary()


def test_height_within_tolerance_is_accepted(sig):
    near = Scene(table_z=0.75)         # 1 cm: within +-3 cm
    lid, dep = observe(near, (-0.7, 0.0, 0.0), np.random.default_rng(1))
    assert localize(lid, dep, sig, init=(-0.7, 0.0, 0.0), cfg=CFG).reliable


def test_a_result_far_from_the_guess_is_refused(sig):
    lid, dep = observe(Scene(), (-0.7, 0.0, 0.0), np.random.default_rng(1))
    f = localize(lid, dep, sig, init=(-0.7 + 0.45, 0.0, 0.0), cfg=CFG)
    assert not f.reliable


def test_first_fix_wide_capture_finds_a_robot_0_35_m_short_and_25_deg_off(sig):
    true = (-0.35, 0.03, math.radians(25))           # Nav2 stopped 0.35 m short of the predock pose, turned 25 deg
    lid, dep = observe(Scene(), true, np.random.default_rng(5))
    guess = (-0.70, 0.0, 0.0)
    assert not localize(lid, dep, sig, init=guess, cfg=CFG, search=True).reliable                  # the circular +-25 cm / +-15 deg gate refuses it
    f = localize(lid, dep, sig, init=guess, cfg=CFG, search=True, wide=True, gate_axes_m=(0.5, 0.25), gate_yaw_deg=30.0)
    assert f.reliable, f.summary()
    assert math.hypot(f.pose[0] - true[0], f.pose[1] - true[1]) < 0.02 and abs(math.degrees(f.pose[2] - true[2])) < 2.0


def test_lateral_position_is_not_observable_far_out(sig):
    """Why the capture is wide only along the approach: 0.7 m out, a fit sliding sideways along the flat table edge looks as good
    as the truth (rms ~5 mm, 70 inliers), so a wide lateral gate would accept a pose up to 0.3 m off. The gate across stays tight."""
    true = (-0.70, 0.35, math.radians(25))
    lid, dep = observe(Scene(), true, np.random.default_rng(5))
    f = localize(lid, dep, sig, init=(-0.70, 0.0, 0.0), cfg=CFG, search=True, wide=True, gate_axes_m=(0.5, 0.25), gate_yaw_deg=30.0)
    assert abs(f.pose[1] - true[1]) > 0.1 or not f.reliable        # documents the ambiguity: the fit may not recover y


def test_wide_capture_does_not_accept_a_wall(sig):
    lid, dep = observe(Scene(wall_only=True), (-0.7, 0.0, 0.0), np.random.default_rng(2))
    assert not localize(lid, dep, sig, init=(-0.7, 0.2, 0.2), cfg=CFG, search=True, wide=True, gate_axes_m=(0.5, 0.25), gate_yaw_deg=30.0).reliable


def test_pose_jump_beyond_the_robots_motion_is_rejected():
    ok, _ = consistent((-0.5, 0.0, 0.0), (-0.49, 0.01, math.radians(1)), CFG)
    assert ok
    bad, why = consistent((-0.5, 0.0, 0.0), (-0.5, 0.045, 0.0), CFG)
    assert not bad and "jumped" in why
    bad, _ = consistent((-0.5, 0.0, 0.0), (-0.5, 0.0, math.radians(4)), CFG)
    assert not bad


def test_noisy_or_short_teaching_is_refused():
    s, rep = teach(Scene(), n=10)
    assert s is None and "frames" in rep.problems[0]
    s, rep = teach(Scene(noise_m=0.03))
    assert s is None


def test_signature_round_trip(sig, tmp_path):
    sig.save(tmp_path / "s" / "x.npz")
    back = Signature.load(tmp_path / "s" / "x.npz")
    assert np.allclose(back.lidar, sig.lidar) and back.table_z == pytest.approx(sig.table_z) and len(back.occ) == len(sig.occ)


def test_expected_occupancy_allows_the_tabletop_under_the_arms(sig):
    rng = np.random.default_rng(2)
    _, dep = observe(Scene(), (0.0, 0.0, 0.0), rng)           # at the taught pose, exactly as demonstrated
    assert len(unexpected_in_envelope(dep, (0.0, 0.0, 0.0), sig, CFG)) == 0
    _, dep = observe(Scene(), (-0.10, 0.0, 0.0), rng)         # on the way in
    assert len(unexpected_in_envelope(dep, (-0.10, 0.0, 0.0), sig, CFG)) == 0


def test_expected_occupancy_stops_for_a_new_object(sig):
    cup = Scene(extra_boxes=[(0.10, 0.17, -0.04, 0.04, 0.76, 0.90)])
    _, dep = observe(cup, (0.0, 0.0, 0.0), np.random.default_rng(2))
    assert len(unexpected_in_envelope(dep, (0.0, 0.0, 0.0), sig, CFG)) > 5
    person = Scene(extra_boxes=[(-0.1, 0.1, -0.2, 0.2, 0.1, 1.1)])
    _, dep = observe(person, (-0.3, 0.0, 0.0), np.random.default_rng(2))
    assert len(unexpected_in_envelope(dep, (-0.3, 0.0, 0.0), sig, CFG)) > 5


def test_a_point_just_ahead_of_the_footprint_is_inside_the_envelope(sig):
    ahead = np.array([[0.365, 0.0, 0.9]])           # 3 cm beyond the 0.34 m front
    assert len(unexpected_in_envelope(ahead, (-0.5, 0.0, 0.0), sig, CFG)) == 1
    beyond = np.array([[0.40, 0.0, 0.9]])
    assert len(unexpected_in_envelope(beyond, (-0.5, 0.0, 0.0), sig, CFG)) == 0


def test_lidar_corridor_stop_ignores_the_signature_only(sig):
    leg_like = np.array([[0.18, 0.0]])
    assert len(unexpected_lidar_ahead(leg_like, (-0.5, 0.0, 0.0), sig)) == 1          # nothing there when taught
    assert len(unexpected_lidar_ahead(np.array([[0.18, 0.0]]), (0.0, 0.0, 0.0), sig)) == 1
    assert len(unexpected_lidar_ahead(np.array([[0.30, 0.0]]), (-0.5, 0.0, 0.0), sig)) == 0       # beyond base front+gap


def test_turning_circle(sig):
    clear = turn_clearance(np.array([[1.2, 0.0]]), np.zeros((0, 3)), (-0.7, 0.0, 0.0), sig, CFG)
    assert clear == (True, True)
    strict, expected = turn_clearance(np.array([[0.40, 0.1]]), np.zeros((0, 3)), (-0.7, 0.0, 0.0), sig, CFG)
    assert not strict and not expected


@pytest.mark.parametrize("pose", [(-0.70, 0.0, 0.0), (-0.36, 0.008, 0.0)])
def test_objects_on_the_table_do_not_fail_the_height_check(sig, pose):
    # 2026-12-04 on the robot: the policy's block at the table edge made the most common height near the edge
    # the block's top, and the dock refused the right table as "a different object"
    tz, ex = Scene().table_z, Scene().edge_x
    blocks = [(ex, ex + 0.08, -0.20, 0.20, tz, tz + 0.09),          # a wide row of blocks along the edge
              (ex + 0.05, ex + 0.12, 0.25, 0.32, tz, tz + 0.12)]
    lid, dep = observe(Scene(extra_boxes=blocks), pose, np.random.default_rng(3))
    f = localize(lid, dep, sig, init=pose, cfg=CFG)
    assert f.reliable, f.summary()


def test_a_higher_shelf_is_still_refused_with_objects_on_it(sig):
    tz = 0.85                                                     # 11 cm above the taught table
    lid, dep = observe(Scene(table_z=tz, extra_boxes=[(0.25, 0.33, -0.2, 0.2, tz, tz + 0.09)]),
                       (-0.7, 0.0, 0.0), np.random.default_rng(4))
    f = localize(lid, dep, sig, init=(-0.7, 0.0, 0.0), cfg=CFG)
    assert not f.reliable and any("height" in r for r in f.reasons), f.summary()


def test_localize_reports_stage_timing_and_a_single_start_is_cheap(sig):
    import time
    lid, dep = observe(Scene(), (-0.5, 0.0, 0.0), np.random.default_rng(5))
    t = time.perf_counter()
    one = localize(lid, dep, sig, init=(-0.5, 0.0, 0.0), cfg=CFG)
    dt_one = time.perf_counter() - t
    many = localize(lid, dep, sig, init=(-0.5, 0.0, 0.0), cfg=CFG, search=True)
    assert set(one.timing) >= {"live", "icp", "eval", "height", "starts"} and one.timing["starts"] == 1
    assert many.timing["starts"] == 27 and many.timing["icp"] > 5 * one.timing["icp"]     # the search is what costs
    assert dt_one < 0.5 and one.reliable


def test_tabletop_still_recognised_when_its_front_panel_fills_the_view(sig):
    # 2026-12-04 on the robot at 0.37 m out: height right (0.625 vs 0.626) but only 13 % of the edge points at it,
    # because the front apron/legs below the top filled the view
    tz, ex = Scene().table_z, Scene().edge_x
    apron = [(ex - 0.01, ex + 0.01, -0.45, 0.45, 0.30, tz - 0.02)]     # solid panel under the front edge
    lid, dep = observe(Scene(extra_boxes=apron), (-0.36, 0.0, 0.0), np.random.default_rng(5))
    f = localize(lid, dep, sig, init=(-0.36, 0.0, 0.0), cfg=CFG)
    assert f.reliable, f.summary()


def test_ratio_does_not_let_a_flat_spread_pass():
    from ob15_mission.shape_match import ShapeConfig
    cfg = ShapeConfig()
    z = np.linspace(0.10, 0.65, 400)                   # a wall: evenly spread over heights
    bins = np.floor(z / 0.01).astype(int)
    h = np.bincount(bins - bins.min())
    frac = np.convolve(h, [1, 1, 1], mode="same").max() / len(z)
    nb = bins.max() - bins.min() + 1
    assert frac / min(1.0, 3.0 / nb) < cfg.height_min_peak_ratio


def test_height_is_enforced_far_out_and_only_logged_close_up(sig):
    from ob15_mission.shape_match import ShapeConfig
    strict = ShapeConfig(height_tol_m=1e-6)   # force the height check to fail
    lid, dep = observe(Scene(), (-0.70, 0.0, 0.0), np.random.default_rng(6))
    far = localize(lid, dep, sig, init=(-0.70, 0.0, 0.0), cfg=strict)
    assert not far.reliable and any("height" in r for r in far.reasons)
    lid, dep = observe(Scene(), (-0.30, 0.0, 0.0), np.random.default_rng(6))
    close = localize(lid, dep, sig, init=(-0.30, 0.0, 0.0), cfg=strict, close_up=True)
    assert close.height_skipped and not any("height" in r for r in close.reasons)


def test_a_wrong_table_matching_to_a_close_pose_is_still_height_checked(sig):
    # the guess says far out: even if the ICP lands on a (wrong) close pose, the height check is enforced
    from ob15_mission.shape_match import ShapeConfig
    lid, dep = observe(Scene(table_z=0.55), (-0.70, 0.0, 0.0), np.random.default_rng(7))
    f = localize(lid, dep, sig, init=(-0.70, 0.0, 0.0), cfg=CFG)
    assert not f.reliable


def test_lidar_corridor_is_widened_only_on_the_strafe_side(sig):
    p = np.array([[0.18, 0.23]])                                   # 23 cm to the left: outside the normal +-0.20 corridor
    assert len(unexpected_lidar_ahead(p, (0.0, 0.0, 0.0), sig)) == 0
    assert len(unexpected_lidar_ahead(p, (0.0, 0.0, 0.0), sig, left_extra_m=0.05)) == 1       # strafing left
    assert len(unexpected_lidar_ahead(p, (0.0, 0.0, 0.0), sig, right_extra_m=0.05)) == 0      # strafing right: the left side is unchanged
    q = np.array([[0.18, -0.23]])
    assert len(unexpected_lidar_ahead(q, (0.0, 0.0, 0.0), sig, right_extra_m=0.05)) == 1


def test_lidar_returns_on_the_robots_own_wheel_are_ignored(sig):
    # 2026-12-04 on the robot: these points (left wheel/chassis, ~0.15 m from base_link) stopped a strafing dock
    # of the logged points, those within 0.17 m of base_link are the robot's own base/wheel and are ignored;
    # the ones at 0.17-0.21 m were something just outside the base edge and still count (not explained away)
    own = np.array([[0.073, 0.127], [0.071, 0.137], [0.10, 0.10]])
    assert len(unexpected_lidar_ahead(own, (-0.5, 0.0, 0.0), sig, left_extra_m=0.05)) == 0
    outside = np.array([[0.095, 0.187], [0.09, 0.171]])
    assert len(unexpected_lidar_ahead(outside, (-0.5, 0.0, 0.0), sig, left_extra_m=0.05)) == 2
    # a real obstacle just outside the body, beside the front, still counts
    assert len(unexpected_lidar_ahead(np.array([[0.12, 0.17]]), (-0.5, 0.0, 0.0), sig, left_extra_m=0.05)) == 1
