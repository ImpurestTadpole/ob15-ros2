"""The Nav2 final in-place turn from standstill, as a closed-loop model of Humble RPP rotateToHeading + the OPEN_LOOP velocity_smoother + a base that only turns
when the command is above its threshold. Reads the real values from nav2_params.yaml. (Model of the source, not of the hardware: the threshold is unmeasured.)

Humble RPP (nav2_regulated_pure_pursuit_controller): angular = sign*rotate_to_heading_angular_vel, clamped to curr_wz +- max_angular_accel*dt (curr_wz = MEASURED odom),
then capped at sqrt(2*max_angular_accel*|angle|). velocity_smoother (OPEN_LOOP): moves its own last output toward the command by max_accel/hz (or max_decel/hz when slowing).
"""
import math
from pathlib import Path

import pytest
import yaml

P = yaml.safe_load((Path(__file__).resolve().parents[1] / "config" / "nav2_params.yaml").read_text())
CTL = P["controller_server"]["ros__parameters"]
RPP = CTL["FollowPath"]
SM = P["velocity_smoother"]["ros__parameters"]
HZ = float(CTL["controller_frequency"])
TOL = CTL["general_goal_checker"]["yaw_goal_tolerance"]
OLD = {"rotate_to_heading_angular_vel": 0.4, "max_angular_accel": 0.6}


def run(err0, wmax, a_ctl, stiction, secs=6.0, a_acc=None, a_dec=None):
    """Seconds until |yaw error| <= TOL (None = never), and the largest overshoot past the goal heading (rad)."""
    a_acc = SM["max_accel"][2] if a_acc is None else a_acc
    a_dec = -SM["max_decel"][2] if a_dec is None else a_dec
    dt = 1.0 / HZ
    err, speed, sm, t, over = err0, 0.0, 0.0, 0.0, 0.0           # err > 0: robot yaw is ahead of the goal heading, so wz must be negative
    while t < secs:
        ang = -err
        sign = 1.0 if ang > 0 else -1.0
        cmd = sign * wmax
        cmd = min(max(cmd, speed - a_ctl * dt), speed + a_ctl * dt)
        stop = math.sqrt(2 * a_ctl * abs(ang))
        if abs(cmd) > stop:
            cmd = sign * stop
        accel = abs(cmd) >= abs(sm) and sm * cmd >= 0.0
        step = (a_acc if accel else a_dec) * dt
        sm += min(max(cmd - sm, -step), step)
        speed = sm if abs(sm) >= stiction else 0.0
        err += speed * dt
        t += dt
        over = max(over, -err)
        if abs(err) <= TOL:
            return t, over
    return None, over


def test_the_yaml_carries_the_h5_values_and_leaves_the_smoother_and_tolerances_alone():
    assert RPP["max_angular_accel"] == 2.4 and RPP["rotate_to_heading_angular_vel"] == 0.25
    assert SM["max_accel"][2] == 0.6 and SM["max_decel"][2] == -0.8                  # the tip-over limit stays the smoother's
    assert TOL == 0.087 and CTL["general_goal_checker"]["xy_goal_tolerance"] == 0.08 and HZ == 20.0


@pytest.mark.parametrize("stiction", [0.06, 0.12])
@pytest.mark.parametrize("err0", [0.147, 0.3, 0.6])
def test_the_old_values_deadlock_from_standstill_above_the_tolerance(stiction, err0):
    t, _ = run(err0, OLD["rotate_to_heading_angular_vel"], OLD["max_angular_accel"], stiction)
    assert t is None


@pytest.mark.parametrize("stiction", [0.03, 0.06, 0.09, 0.12])
@pytest.mark.parametrize("err0", [0.147, 0.3, 0.6])
def test_the_new_values_turn_in_time_without_overshooting_the_tolerance(stiction, err0):
    t, over = run(err0, RPP["rotate_to_heading_angular_vel"], RPP["max_angular_accel"], stiction)
    assert t is not None and t < 2.0 + err0 / RPP["rotate_to_heading_angular_vel"] - 0.5, (stiction, err0, t)    # < 2 s for the 8-17 deg corrections; larger turns are cruise-speed limited
    assert over <= TOL                                                               # never ends up further past the goal than the tolerance


def test_a_base_that_needs_more_than_0_12_still_stalls_and_the_test_says_so():
    # the model's limit: the first command is max_angular_accel/hz = 0.12. Measure the real threshold (turn-threshold test) before trusting 0.12.
    t, _ = run(0.147, RPP["rotate_to_heading_angular_vel"], RPP["max_angular_accel"], 0.15)
    assert t is None
