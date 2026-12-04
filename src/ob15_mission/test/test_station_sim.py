"""Closed-loop tests: the planner, the localiser and the stop rules driving a simulated robot in a synthetic scene."""
import math
import numpy as np
import pytest

from ob15_mission.shape_match import build_signature, compose, wrap
from ob15_mission.station import (FixObs, Obs, StationConfig, StationLocalizer, StationPlanner, check_stops)
from station_scene import Scene, observe

SCENE = Scene()
DT = 0.05
CLOUD_DT = 0.3


def teach(scene, pose, n=25, seed=0):
    rng = np.random.default_rng(seed)
    fr = [observe(scene, pose, rng) for _ in range(n)]
    sig, rep = build_signature([f[0] for f in fr], [f[1] for f in fr])
    assert sig is not None, rep.problems
    return sig


@pytest.fixture(scope="module")
def sigs():
    return teach(SCENE, (0.0, 0.0, 0.0), seed=1), teach(SCENE, (-0.7, 0.0, 0.0), seed=2)


class Sim:
    """True robot pose in the target frame + an odometry frame with an arbitrary origin and a 7 % yaw scale error."""

    def __init__(self, scene, start, sigs, odom0=(3.0, -2.0, 0.6), yaw_scale=1.07, seed=5, cfg=None, extra_after=None):
        self.scene, self.true = scene, tuple(start)
        self.odom0 = odom0
        self.yaw_scale = yaw_scale
        self.rng = np.random.default_rng(seed)
        self.odom = compose(odom0, self.true)
        self.t = 0.0
        self.next_cloud = 0.0
        self.cfg = cfg or StationConfig()
        self.loc = StationLocalizer(sigs[0], sigs[1], (-0.7, 0.0, 0.0), self.cfg.shape)
        self.target_sig = sigs[0]
        self.planner = StationPlanner(self.cfg, 0.0)
        self.est = (-0.7, 0.0, 0.0)           # the first guess: the taught predock offset
        self.driven = 0.0
        self.log = []
        self.max_speed = 0.0
        self.max_w = 0.0
        self.extra_after = extra_after        # (time, Scene) the world changes to

    def step(self):
        scene = self.scene
        if self.extra_after and self.t >= self.extra_after[0]:
            scene = self.extra_after[1]
        fixobs, lid, dep = None, None, None
        if self.t >= self.next_cloud:
            self.next_cloud = self.t + CLOUD_DT
            lid, dep = observe(scene, self.true, self.rng)
            init = self.planner.rel or self.est
            fx = self.loc.fix(lid, dep, init, search=self.planner.target_in_odom is None)
            fixobs = FixObs(fx, self.odom, self.t)
            self._lid, self._dep = lid, dep
        rel = self.planner.rel or self.est
        stops = check_stops(self._lid, self._dep, rel, self.target_sig, self.cfg.shape, strafe_side=self.planner.strafe_side) if getattr(self, "_lid", None) is not None else None
        o = Obs(self.t, self.odom, fixobs, 0.1, stops.lidar if stops else "", stops.camera if stops else "",
                stops.turn_strict if stops else True, stops.turn_expected if stops else True)
        a = self.planner.step(o)
        self.max_speed = max(self.max_speed, abs(a.v))
        self.max_w = max(self.max_w, abs(a.w))
        # move the true robot (and its odometry, with a yaw scale error)
        x, y, th = self.true
        nx = x + (a.v * math.cos(th) - a.vy * math.sin(th)) * DT
        ny = y + (a.v * math.sin(th) + a.vy * math.cos(th)) * DT
        self.strafed = getattr(self, "strafed", 0.0) + abs(a.vy) * DT
        nth = wrap(th + a.w * DT)
        self.driven += abs(a.v) * DT
        self.true = (nx, ny, nth)
        c, s = math.cos(self.odom[2]), math.sin(self.odom[2])
        # odometry integrates body-frame motion: v along the (odom) heading, yaw rate scaled
        ox = self.odom[0] + (a.v * c - a.vy * s) * DT
        oy = self.odom[1] + (a.v * s + a.vy * c) * DT
        self.odom = (ox, oy, wrap(self.odom[2] + a.w * DT * self.yaw_scale))
        self.t += DT
        return a

    def run(self, max_t=150.0):
        a = None
        while self.t < max_t:
            a = self.step()
            if a.done:
                return a
        raise AssertionError("did not finish")


def final_error(sim):
    x, y, th = sim.true
    return x, y, math.degrees(th)


def test_docks_from_the_predock_within_tolerance(sigs):
    sim = Sim(SCENE, (-0.70, 0.004, math.radians(0.6)), sigs)
    a = sim.run()
    assert a.ok, (a.reason, a.message)
    x, y, th = final_error(sim)
    assert abs(x) < 0.02 and abs(y) < 0.02 and abs(th) < 2.0, (x, y, th)
    assert sim.max_speed <= 0.05 + 1e-9 and sim.max_w <= 0.15 + 1e-9
    assert sim.driven <= 0.70 + 0.05 + 1e-6            # the hard travel cap


def test_speed_drops_to_20mm_per_s_near_the_end(sigs):
    sim = Sim(SCENE, (-0.70, 0.0, 0.0), sigs)
    speeds = []
    while True:
        a = sim.step()
        if a.phase == "approach" and sim.planner.rel is not None:
            speeds.append((-sim.planner.rel[0], a.v))
        if a.done:
            break
    near = [v for r, v in speeds if r < 0.14]
    assert near and max(near) <= 0.05 * 0.14 / 0.15 + 1e-6 and min(near) >= 0.02 - 1e-9


def test_small_lateral_error_is_strafed_out_on_the_way_in_with_real_fixes(sigs):
    sim = Sim(SCENE, (-0.70, 0.04, math.radians(-2.0)), sigs)
    a = sim.run()
    assert a.ok, (a.reason, a.message)
    x, y, th = final_error(sim)
    assert abs(x) < 0.02 and abs(y) < 0.02 and abs(th) < 2.0, (x, y, th)
    assert a.data["corrections"] == 0 and 0.02 <= sim.strafed <= 0.10 + 1e-6      # no turn/leg/turn: a gentle diagonal
    assert sim.driven <= 0.70 + 0.05 + 1e-6


def test_larger_lateral_error_is_fixed_with_turns_from_far_out(sigs):
    sim = Sim(SCENE, (-0.75, 0.13, math.radians(-2.0)), sigs)
    a = sim.run()
    assert a.ok, (a.reason, a.message)
    x, y, th = final_error(sim)
    assert abs(x) < 0.02 and abs(y) < 0.02 and abs(th) < 2.0, (x, y, th)
    assert 1 <= a.data["corrections"] <= 2


def test_lateral_error_close_to_the_table_fails_instead_of_strafing(sigs):
    sim = Sim(SCENE, (-0.30, 0.09, 0.0), sigs)
    sim.est = (-0.3, 0.0, 0.0)
    a = sim.run()
    assert not a.ok and a.reason == "lateral_error" and "too close to strafe" in a.message


def test_unexpected_object_in_the_envelope_stops_the_robot(sigs):
    cup = Scene(extra_boxes=[(0.05, 0.12, -0.04, 0.04, 0.74, 0.90)])      # a cup on the tabletop under the arms
    sim = Sim(SCENE, (-0.70, 0.0, 0.0), sigs, extra_after=(0.0, cup))
    a = sim.run()
    assert not a.ok and a.reason in ("camera_stop", "lidar_stop"), (a.reason, a.message)
    assert sim.true[0] < -0.05         # stopped well before the table


def test_a_person_stepping_in_midway_stops_the_robot(sigs):
    person = Scene(extra_boxes=[(-0.25, -0.05, -0.15, 0.15, 0.10, 1.10)])
    sim = Sim(SCENE, (-0.70, 0.0, 0.0), sigs, extra_after=(6.0, person))
    a = sim.run()
    assert not a.ok and a.reason in ("camera_stop", "lidar_stop")
    assert sim.true[0] < 0.0


def test_wrong_height_table_is_refused(sigs):
    wrong = Scene(table_z=0.55)
    sim = Sim(wrong, (-0.70, 0.0, 0.0), sigs)
    a = sim.run()
    assert not a.ok and a.reason == "localization"
    assert abs(sim.true[0] + 0.70) < 1e-6          # it never moved


def test_wall_only_is_refused(sigs):
    sim = Sim(Scene(wall_only=True), (-0.70, 0.0, 0.0), sigs)
    a = sim.run()
    assert not a.ok and a.reason == "localization"
    assert abs(sim.true[0] + 0.70) < 1e-6


def test_a_seeded_first_fix_lands_on_the_truth_for_a_robot_well_off_the_line(sigs):
    """The robot stopped 17 cm to the side of the docking line. With the map pose as the start guess and a +-10 cm / +-8 deg gate the
    first fix finds the truth (the wide grid without a seed is what accepted a wrong +25 deg / -14 cm basin on the real robot)."""
    from ob15_mission.station import StationConfig
    cfg = StationConfig()
    loc = StationLocalizer(sigs[0], sigs[1], (-0.7, 0.0, 0.0), cfg.shape)
    truth = (-0.55, -0.17, math.radians(2.0))
    lid, dep = observe(SCENE, truth, np.random.default_rng(3))
    seed = (-0.545, -0.165, math.radians(1.5))                 # the map pose is a few cm / degrees off
    fx = loc.fix(lid, dep, seed, search=True, wide=False,
                 gate=(cfg.seed_gate_along_m, cfg.seed_gate_across_m, cfg.seed_gate_yaw_deg))
    assert fx.reliable, fx.summary()
    assert abs(fx.pose[0] - truth[0]) < 0.03 and abs(fx.pose[1] - truth[1]) < 0.03 and abs(math.degrees(fx.pose[2] - truth[2])) < 3.0, fx.pose
    # and a fix that would have to leave the window is refused rather than followed
    far = loc.fix(lid, dep, (-0.55, 0.0, math.radians(25.0)), search=True, wide=False, gate=(0.10, 0.10, 8.0))
    assert not far.reliable or (abs(far.pose[1] - 0.0) <= 0.10 + 1e-6 and abs(math.degrees(far.pose[2]) - 25.0) <= 8.0 + 1e-6)
