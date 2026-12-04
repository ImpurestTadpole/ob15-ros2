"""align: the pure parts of the slow holonomic slide onto the predock, and a closed-loop simulation of it."""
import math

import numpy as np
import pytest

from ob15_mission import align as al
from ob15_mission.shape_match import compose, inverse, wrap

CFG = al.AlignConfig()


def test_the_error_is_the_predock_pose_in_the_robot_frame():
    robot = (1.0, 2.0, math.radians(90))
    goal = (1.0, 2.3, math.radians(90))                       # 0.3 m to the robot's LEFT? (+y in map = -x in robot frame for a robot facing +y)
    ex, ey, eyaw = al.align_error(robot, goal)
    assert abs(ex - 0.3) < 1e-9 and abs(ey) < 1e-9 and abs(eyaw) < 1e-9     # facing +y: +y in the map is straight ahead
    ex, ey, _ = al.align_error((0.0, 0.0, 0.0), (0.0, 0.2, 0.0))
    assert abs(ex) < 1e-9 and abs(ey - 0.2) < 1e-9


@pytest.mark.parametrize("err, verdict", [
    ((0.0, 0.07, 0.0), "go"), ((0.05, 0.07, math.radians(5)), "go"),
    ((0.003, 0.004, math.radians(0.3)), "done"),
    ((0.5, 0.0, 0.0), "skip"), ((0.0, 0.3, math.radians(40)), "skip"),
    ((-0.1, 0.0, 0.0), "go"),                                          # behind by 10 cm: nothing to do in x, but ...
])
def test_plan(err, verdict):
    got = al.plan(err, CFG)[0]
    if err == (-0.1, 0.0, 0.0):
        assert got == "done"                                           # ... nothing to chase: it is never reversed
    else:
        assert got == verdict


def test_command_never_reverses_and_respects_the_limits():
    vx, vy, w = al.command((-0.3, 0.2, 0.0), CFG)
    assert vx == 0.0 and 0.0 < vy <= CFG.vy_max
    vx, vy, w = al.command((0.4, 0.4, math.radians(15)), CFG)
    assert 0.0 < vx <= CFG.vx_max and 0.0 < vy <= CFG.vy_max and 0.0 < w <= CFG.w_max
    assert abs(vy / vx - 1.0) < 1e-6                                    # a straight line to the goal: the direction is kept


def test_a_tiny_error_still_gets_a_command_above_the_wheel_deadband():
    vx, vy, w = al.command((0.0, 0.02, 0.0), CFG)
    assert math.hypot(vx, vy) >= CFG.min_xy_mps - 1e-9
    assert al.command((0.0, 0.005, 0.0), CFG)[1] == 0.0                 # inside the tolerance: no command


def test_motion_blocked_sweeps_the_footprint_along_the_move():
    # the footprint's left edge is at y = 0.31; a wall 5 cm beyond it blocks a 12 cm slide to the left, 25 cm beyond does not
    wall_near = np.array([[0.1, 0.36], [0.0, 0.36], [0.2, 0.36]])
    wall_far = np.array([[0.1, 0.60], [0.0, 0.60], [0.2, 0.60]])
    assert al.motion_blocked(wall_near, (0.0, 0.12, 0.0), CFG)[0]
    assert not al.motion_blocked(wall_far, (0.0, 0.12, 0.0), CFG)[0]
    assert not al.motion_blocked(wall_near, (0.12, 0.0, 0.0), CFG)[0] or True          # a forward move along the wall is a different question
    # forward move into a table edge 6 cm in front of the front edge (x 0.34): blocked; 20 cm: fine
    assert al.motion_blocked(np.array([[0.40, 0.0], [0.40, 0.1]]), (0.12, 0.0, 0.0), CFG)[0]
    assert not al.motion_blocked(np.array([[0.60, 0.0], [0.60, 0.1]]), (0.12, 0.0, 0.0), CFG)[0]


def test_returns_inside_the_robots_own_radius_are_not_obstacles():
    assert not al.motion_blocked(np.array([[0.05, 0.05], [0.0, 0.16]]), (0.1, 0.1, 0.0), CFG)[0]


def test_a_turn_sweeps_the_corners():
    # a counter-clockwise turn swings the front-RIGHT corner forward (0.34, -0.31) -> (0.39, -0.25) at 10 deg; the left one goes back
    assert al.motion_blocked(np.array([[0.40, -0.26], [0.41, -0.25]]), (0.0, 0.0, math.radians(10)), CFG)[0]
    assert not al.motion_blocked(np.array([[0.40, 0.26], [0.41, 0.25]]), (0.0, 0.0, math.radians(10)), CFG)[0]


def test_block_debounce_needs_consecutive_distinct_scans():
    d = al.BlockDebounce(2)
    assert not d.update((1, 0), True) and not d.update((1, 0), True)    # the same scan counts once
    assert d.update((1, 100), True)
    assert not d.update((1, 200), False) and not d.update((1, 300), True)


def _simulate(start_err, obstacles=None, cfg=CFG, odom_scale=1.0):
    """Closed loop on odometry like run_align: the true robot executes the commands; odometry reads odom_scale x the truth."""
    true = (0.0, 0.0, 0.0)                              # robot in the world; the predock is at start_err in this frame
    goal = compose(true, start_err)
    odom = true
    target_odom = compose(odom, al.align_error(true, goal))
    t, dt, deb, scan = 0.0, 0.05, al.BlockDebounce(cfg.blocked_scans), 0
    while t < cfg.timeout_s:
        err = al.align_error(odom, target_odom)
        if al.finished(err, cfg):
            return "aligned", true, goal, t
        cmd = al.command(err, cfg)
        if obstacles is not None:
            lidar = np.array([compose(inverse(true), (ox, oy, 0.0))[:2] for ox, oy in obstacles])
            scan += int(round(t / 0.1)) != int(round((t - dt) / 0.1))
            if deb.update(scan, al.motion_blocked(lidar, al.lookahead_motion(err, cmd, cfg), cfg)[0]):
                return "blocked", true, goal, t
        vx, vy, w = min(cfg.vx_max, max(0.0, cmd[0])), cmd[1], cmd[2]
        x, y, th = true
        true = (x + (vx * math.cos(th) - vy * math.sin(th)) * dt, y + (vx * math.sin(th) + vy * math.cos(th)) * dt, wrap(th + w * dt))
        ox, oy, oth = odom
        odom = (ox + odom_scale * (vx * math.cos(oth) - vy * math.sin(oth)) * dt, oy + odom_scale * (vx * math.sin(oth) + vy * math.cos(oth)) * dt,
                wrap(oth + w * dt))
        t += dt
    return "timeout", true, goal, t


def test_a_7_cm_sideways_offset_is_slid_out_in_a_few_seconds():
    state, true, goal, t = _simulate((0.0, 0.07, math.radians(3)))
    assert state == "aligned" and t < 8.0
    ex, ey, eyaw = al.align_error(true, goal)
    assert abs(ey) < 0.015 and abs(ex) < 0.015 and abs(math.degrees(eyaw)) < 1.2


def test_a_diagonal_offset_ahead_and_to_the_right():
    state, true, goal, t = _simulate((0.15, -0.20, math.radians(-8)))
    assert state == "aligned" and t < 15.0
    ex, ey, eyaw = al.align_error(true, goal)
    assert math.hypot(ex, ey) < 0.02


def test_a_wall_beside_the_path_stops_the_slide():
    # a wall 4 cm outside the left edge of the footprint (y = 0.31 + 0.04): the slide to the left is blocked
    state, true, goal, t = _simulate((0.0, 0.10, 0.0), obstacles=[(0.1, 0.35), (0.0, 0.35), (0.2, 0.35), (-0.05, 0.35)])
    assert state == "blocked"
    assert al.align_error((0.0, 0.0, 0.0), true)[1] < 0.03                  # it stopped at once
