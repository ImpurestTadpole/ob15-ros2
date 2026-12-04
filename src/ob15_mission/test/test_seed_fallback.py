"""A wrong map seed must not decide the dock: seed fallback to an unseeded wide search; the unseeded job really is wide (no ROS)."""
import math

import pytest

from ob15_mission.shape_match import Fix
from ob15_mission.station import StationConfig, StationPlanner, make_fix_job
from station_scene import Scene
from test_station import World, good
from test_station_sim import SCENE, Sim, final_error, teach

PREDOCK = (-0.7, 0.0, 0.0)


@pytest.fixture(scope="module")
def sigs():
    return teach(SCENE, (0.0, 0.0, 0.0), seed=1), teach(SCENE, (-0.7, 0.0, 0.0), seed=2)


class JobLoc:
    """Stands in for StationLocalizer in the closed-loop Sim: takes its jobs from make_fix_job exactly like the mission node."""

    def __init__(self, sim, loc, seed):
        self.sim, self.loc, self.seed, self.last_good, self.jobs = sim, loc, seed, None, []

    def fix(self, lid, dep, init, search=False, **kw):
        fj = make_fix_job(self.sim.planner, self.sim.cfg, self.seed, self.last_good, PREDOCK)
        f = self.loc.fix(lid, dep, fj.guess, search=fj.search, wide=fj.wide, gate=fj.gate, force_target=fj.force_target)
        f.seeded = fj.seeded
        self.last_good = f.pose if f.reliable else None
        self.jobs.append(fj)
        return f


def _sim(sigs, start, seed, scene=SCENE, cfg=None):
    sim = Sim(scene, start, sigs, cfg=cfg)
    sim.loc = JobLoc(sim, sim.loc, seed)
    sim.planner.seed_rel = seed
    return sim


# ── the job: seeded vs unseeded (regression for the job[5] / job[7] index) ────────
def test_no_seed_means_the_wide_search_and_the_acquisition_gate():
    cfg = StationConfig()
    p = StationPlanner(cfg, 0.0)
    j = make_fix_job(p, cfg, None, None, PREDOCK)
    assert j.search and j.wide and not j.seeded and j.guess == PREDOCK
    assert j.gate == (cfg.acq_gate_along_m, cfg.acq_gate_across_m, cfg.acq_gate_yaw_deg) == (0.5, 0.25, 30.0)


def test_a_seed_means_the_narrow_search_and_the_seed_gate_and_later_fixes_track_without_a_search():
    cfg = StationConfig()
    p = StationPlanner(cfg, 0.0)
    seed = (-0.55, 0.01, 0.02)
    j = make_fix_job(p, cfg, seed, None, PREDOCK)
    assert j.search and not j.wide and j.seeded and j.guess == seed
    assert j.gate == (cfg.seed_gate_along_m, cfg.seed_gate_across_m, cfg.seed_gate_yaw_deg)
    j = make_fix_job(p, cfg, seed, (-0.54, 0.0, 0.0), PREDOCK)                  # a reliable fix exists: track from it, no search, default gate
    assert not j.search and not j.wide and j.gate is None and j.guess == (-0.54, 0.0, 0.0) and not j.seeded
    p.target_in_odom = (1.0, 1.0, 0.0)
    p.rel = (-0.5, 0.0, 0.0)
    j = make_fix_job(p, cfg, seed, None, PREDOCK)
    assert not j.search and j.gate is None and j.guess == p.rel


def test_after_the_seed_is_dropped_the_job_is_unseeded_and_wide():
    cfg = StationConfig()
    p = StationPlanner(cfg, 0.0)
    p.seed_distrusted = True
    j = make_fix_job(p, cfg, (-0.55, 0.0, 0.0), None, PREDOCK)
    assert j.search and j.wide and not j.seeded and j.guess == PREDOCK and j.gate[0] == cfg.acq_gate_along_m


def test_the_target_signature_is_forced_from_the_handover_on():
    cfg = StationConfig()
    p = StationPlanner(cfg, 0.0)
    assert not make_fix_job(p, cfg, None, None, PREDOCK).force_target
    p.handover_done = True
    assert make_fix_job(p, cfg, None, None, PREDOCK).force_target


def test_an_unseeded_dock_from_20_cm_off_the_predock_offset_docks(sigs):
    sim = _sim(sigs, (-0.50, 0.0, 0.0), None)                                  # 20 cm from where the predock offset guesses: needs the wide search
    a = sim.run()
    assert a.ok, (a.reason, a.message)
    assert sim.loc.jobs[0].wide and a.data["seed_fallback"] is None


# ── the fallback ───────────────────────────────────────────────────────────────────
def test_a_seed_14_cm_and_7_deg_off_falls_back_to_the_unseeded_search_and_docks_in_tolerance(sigs):
    start = (-0.70, 0.0, 0.0)
    seed = (start[0] + 0.14, 0.0, math.radians(7.0))
    sim = _sim(sigs, start, seed)
    a = sim.run()
    assert a.ok, (a.reason, a.message, a.data.get("seed_fallback"))
    x, y, th = final_error(sim)
    assert abs(x) < 0.02 and abs(y) < 0.02 and abs(th) < 2.0, (x, y, th)
    sf = a.data["seed_fallback"]
    assert sf is not None and a.data["seed_fallbacks"] == 1
    assert 0.10 < sf["diff_xy_m"] < 0.18 and 4.0 < abs(sf["diff_yaw_deg"]) < 10.0
    assert sf["seed"][0] == pytest.approx(seed[0], abs=1e-3) and sf["consensus"][0] == pytest.approx(-0.70, abs=0.03)
    assert sf["gate_consensus"] is not None
    jobs = sim.loc.jobs
    assert jobs[0].seeded and not jobs[0].wide
    assert any(j.wide and not j.seeded and j.search for j in jobs)             # after the drop: unseeded and wide


def test_a_good_seed_does_not_trigger_the_fallback(sigs):
    start = (-0.70, 0.004, 0.0)
    sim = _sim(sigs, start, (start[0] + 0.03, 0.0, math.radians(1.0)))        # 3 cm / 1 deg: inside the seed gate
    a = sim.run()
    assert a.ok, (a.reason, a.message)
    assert a.data["seed_fallback"] is None and a.data["seed_fallbacks"] == 0
    assert all(j.seeded for j in sim.loc.jobs if j.search)


def test_a_wrong_seed_with_a_scene_that_cannot_localize_still_fails_and_never_falls_back(sigs):
    wall = Scene(wall_only=True)                                               # the table is gone: every fix is refused for real reasons
    start = (-0.70, 0.0, 0.0)
    sim = _sim(sigs, start, (start[0] + 0.14, 0.0, math.radians(7.0)), scene=wall)
    a = sim.run()
    assert not a.ok and a.reason == "localization"
    assert a.data["seed_fallbacks"] == 0 and a.data["seed_fallback"] is None


# ── the fallback's rules, with fabricated fixes ────────────────────────────────────
def _gate_only(pose):
    f = Fix(tuple(pose), False, ["result is outside the gate around the initial guess"], n_live=100, n_inliers=95, inlier_ratio=0.95,
            rms_m=0.005, coverage=0.6, min_eig=5.0)
    f.seeded = True
    return f


def test_gate_refusals_that_disagree_with_each_other_do_not_drop_the_seed():
    box = {"i": 0}

    def fn(t, true):
        box["i"] += 1
        return _gate_only((-0.55 - 0.05 * (box["i"] % 4), 0.0, 0.0))        # a different pose every time: nothing to trust
    w = World((-0.70, 0.0, 0.0), fix_fn=fn)
    w.p.seed_rel = (-0.6, 0.0, 0.0)
    a = w.run()
    assert not a.ok and a.reason == "localization"
    assert a.data["seed_fallbacks"] == 0 and not w.p.seed_distrusted


def test_other_refusals_mixed_in_reset_the_run():
    box = {"i": 0}

    def fn(t, true):
        box["i"] += 1
        if box["i"] % 3 == 0:
            f = Fix((-0.55, 0.0, 0.0), False, ["rms 30.0 mm > 12 mm"], n_live=100)
            f.seeded = True
            return f
        return _gate_only((-0.55, 0.0, 0.0))
    w = World((-0.70, 0.0, 0.0), fix_fn=fn)
    w.p.seed_rel = (-0.6, 0.0, 0.0)
    a = w.run()
    assert not a.ok and a.data["seed_fallbacks"] == 0                          # never two consecutive gate-only refusals x acq_n


def test_the_fallback_happens_at_most_once_and_seeded_fixes_after_it_are_ignored():
    w = World((-0.70, 0.0, 0.0), fix_fn=lambda t, true: _gate_only((-0.55, 0.0, 0.0)))           # the seed keeps being "wrong" whatever the node does
    w.p.seed_rel = (-0.6, 0.0, 0.0)
    a = w.run()
    assert not a.ok and a.reason == "localization"
    assert a.data["seed_fallbacks"] == 1 and w.p.seed_distrusted
    assert any("ignored: seeded fix" in e["state"] for e in w.p.fix_log)


def test_an_unseeded_consensus_outside_the_start_range_fails_with_bad_start():
    box = {"w": None}

    def fn(t, true):
        if box["w"].p.seed_distrusted:
            return good((-0.15, 0.0, 0.0))                                      # the table is 15 cm away: closer than start_min_m
        return _gate_only((-0.55, 0.0, 0.0))
    w = World((-0.70, 0.0, 0.0), fix_fn=fn)
    box["w"] = w
    w.p.seed_rel = (-0.6, 0.0, 0.0)
    a = w.run()
    assert not a.ok and a.reason == "bad_start", (a.reason, a.message)
    assert a.data["seed_fallbacks"] == 1


def test_the_unseeded_fixes_after_the_drop_keep_every_reliability_rule():
    box = {"w": None}

    def fn(t, true):
        if box["w"].p.seed_distrusted:
            f = Fix((-0.55, 0.0, 0.0), False, ["inlier ratio 0.31 < 0.5"], n_live=100)       # unseeded, but a bad fit: refused as ever
            return f
        return _gate_only((-0.55, 0.0, 0.0))
    w = World((-0.70, 0.0, 0.0), fix_fn=fn)
    box["w"] = w
    w.p.seed_rel = (-0.6, 0.0, 0.0)
    a = w.run()
    assert not a.ok and a.reason == "localization" and "inlier ratio" in a.message
    assert a.data["seed_fallback"] is None                                      # no consensus ever came: nothing was accepted
