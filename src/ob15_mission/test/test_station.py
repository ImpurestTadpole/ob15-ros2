"""The station planner against a noiseless fake world (no sensors), the station file and the graph backend."""
import math

import pytest
import yaml

from ob15_mission.graph import MissionGraphError, load_graph
from ob15_mission.shape_match import Fix, compose, wrap
from ob15_mission.station import (FixObs, Obs, StationConfig, StationPlanner, load_stations, resolve_station,
                                  upsert_station, StationError)

DT = 0.05


def good(pose):
    return Fix(tuple(pose), True, [], n_live=100, n_inliers=95, inlier_ratio=0.95, rms_m=0.005, coverage=0.6, min_eig=5.0)


def bad(pose, why="inlier ratio 0.2"):
    return Fix(tuple(pose), False, [why])


class World:
    """True robot pose in the target frame; odometry with its own origin; a fix every 0.3 s from fix_fn."""

    def __init__(self, start, fix_fn=None, cfg=None, cloud_age=0.1, odom0=(2.0, 1.0, 0.4)):
        self.true = tuple(start)
        self.odom0 = odom0
        self.t = 0.0
        self.cfg = cfg or StationConfig()
        self.p = StationPlanner(self.cfg, 0.0)
        self.fix_fn = fix_fn or (lambda t, true: good(true))
        self.next_fix = 0.0
        self.cloud_age = cloud_age
        self.lidar = ""
        self.camera = ""
        self.strict = True
        self.expected = True
        self.driven = 0.0
        self.vmax = 0.0
        self.wmax = 0.0
        self.trace = []

    @property
    def odom(self):
        return compose(self.odom0, self.true)

    def step(self):
        fx = None
        if self.t >= self.next_fix:
            self.next_fix = self.t + 0.3
            fx = FixObs(self.fix_fn(self.t, self.true), self.odom, self.t)
        a = self.p.step(Obs(self.t, self.odom, fx, self.cloud_age(self.t) if callable(self.cloud_age) else self.cloud_age,
                            self.lidar, self.camera, self.strict, self.expected))
        self.vmax, self.wmax = max(self.vmax, abs(a.v)), max(self.wmax, abs(a.w))
        x, y, th = self.true
        self.true = (x + a.v * DT * math.cos(th), y + a.v * DT * math.sin(th), wrap(th + a.w * DT))
        self.driven += abs(a.v) * DT
        self.t += DT
        self.trace.append((self.t, a))
        return a

    def run(self, max_t=120.0):
        while self.t < max_t:
            a = self.step()
            if a.done:
                return a
        raise AssertionError("did not finish")


def test_clean_approach_and_limits():
    w = World((-0.70, 0.0, 0.0))
    a = w.run()
    assert a.ok and a.reason == "docked"
    x, y, th = w.true
    assert abs(x) < 0.02 and abs(y) < 0.02 and abs(th) < math.radians(2)
    assert w.vmax <= 0.05 + 1e-9 and w.wmax <= 0.15 + 1e-9
    assert w.driven <= 0.70 + 0.05           # hard travel cap = first distance + 5 cm


def test_speed_is_20mm_per_s_at_the_end():
    w = World((-0.70, 0.0, 0.0))
    w.run()
    near = [a.v for _t, a in w.trace if a.phase == "approach" and a.data.get("rem_m", 1) < 0.14 and a.v > 0]
    assert near and min(near) >= 0.02 - 1e-9 and max(near) < 0.05


def test_target_never_grows_gradual_drift_hits_the_travel_cap():
    # every fix claims the target is 1.5 cm further than the odometry says: each jump is under 3 cm, the sum is not
    state = {"extra": 0.0}

    def drifting(t, true):
        if t > 4.0:
            state["extra"] += 0.015
        return good((true[0] - state["extra"], true[1], true[2]))

    w = World((-0.70, 0.0, 0.0), fix_fn=drifting)
    a = w.run()
    assert not a.ok and a.reason == "travel_cap", (a.reason, a.message)
    assert w.driven <= 0.75 + 0.02            # never drives further than first distance + 5 cm
    assert w.true[0] < 0.0                    # and never reached/overshot the target


def test_lateral_correction_leg_does_not_eat_the_travel_cap():
    # 2026-12-04 on the robot: d0 0.68 m, a lateral correction, then travel_cap 4.5 cm short of the target,
    # because the cap counted path length (leg included) instead of advance along the docking line
    w = World((-0.68, 0.10, math.radians(9.0)))
    a = w.run()
    assert a.ok and a.reason == "docked", (a.reason, a.message)
    assert a.data["corrections"] >= 1
    assert a.data["advance_m"] <= 0.68 + 0.05 + 1e-6
    assert w.true[0] <= 0.02                  # never past the target


def test_target_cannot_move_away_even_in_one_jump_within_tolerance():
    # one fix says the target is 4 cm further away: a jump > 3 cm -> rejected, robot holds, fails after 1 s
    def one_jump(t, true):
        return good((true[0] - 0.04, true[1], true[2])) if t > 5.0 else good(true)

    w = World((-0.70, 0.0, 0.0), fix_fn=one_jump)
    a = w.run()
    assert not a.ok and a.reason == "localization" and "jumped" in a.message


def test_a_single_rejected_fix_only_pauses_the_robot():
    def blip(t, true):
        return good((true[0], true[1] + 0.06, true[2])) if 5.0 < t < 5.4 else good(true)

    w = World((-0.70, 0.0, 0.0), fix_fn=blip)
    a = w.run()
    assert a.ok, (a.reason, a.message)
    acts = [act for _t, act in w.trace]
    i = next(k for k, act in enumerate(acts) if act.data["fixes_rejected"] == 1)
    j = next(k for k in range(i, len(acts)) if acts[k].data["fixes_used"] > acts[i].data["fixes_used"])
    assert j > i and all(act.v == 0.0 and act.w == 0.0 for act in acts[i:j])      # held still until a good fix came


def test_unreliable_localisation_for_more_than_1s_fails():
    w = World((-0.70, 0.0, 0.0), fix_fn=lambda t, true: bad(true) if t > 6.0 else good(true))
    a = w.run()
    assert not a.ok and a.reason == "localization"
    assert w.vmax <= 0.05


def test_never_starts_without_a_reliable_fix():
    w = World((-0.70, 0.0, 0.0), fix_fn=lambda t, true: bad(true))
    a = w.run()
    assert not a.ok and a.reason == "localization" and abs(w.true[0] + 0.70) < 1e-9


def test_stale_cloud_pauses_then_fails_after_3s():
    w = World((-0.70, 0.0, 0.0), cloud_age=lambda t: 0.9 if 7.0 < t < 7.8 else 0.1)
    a = w.run()
    assert a.ok                                             # a 0.8 s gap only paused it
    paused = [act for _t, act in w.trace if act.phase == "paused_stale_cloud"]
    assert paused and all(act.v == 0.0 and act.w == 0.0 for act in paused)
    w = World((-0.70, 0.0, 0.0), cloud_age=lambda t: 5.0 if t > 7.0 else 0.1)
    a = w.run()
    assert not a.ok and a.reason == "no_sensor"


@pytest.mark.parametrize("kind", ["lidar", "camera"])
def test_stop_rules_stop_and_fail(kind):
    w = World((-0.70, 0.0, 0.0))
    for _ in range(400):
        a = w.step()
        if a.done:
            break
        if w.true[0] > -0.5:
            setattr(w, kind, "something in the way")
    assert a.done and not a.ok and a.reason == f"{kind}_stop"
    assert a.v == 0.0 and a.w == 0.0


def test_lateral_error_is_corrected_with_turns_only():
    w = World((-0.70, 0.04, math.radians(-1.0)))
    a = w.run()
    assert a.ok, (a.reason, a.message)
    assert a.data["corrections"] == 1 and w.driven <= 0.75 + 1e-6
    assert any(act.phase == "turn1" and act.v == 0.0 and act.w != 0.0 for _t, act in w.trace)       # turned in place
    assert all(act.v >= 0.0 for _t, act in w.trace)         # forward only: it never reverses


def test_lateral_error_too_close_to_the_table_fails_instead_of_strafing():
    w = World((-0.32, 0.05, 0.0))
    a = w.run()
    assert not a.ok and a.reason == "lateral_error" and "no strafe" in a.message
    assert abs(w.true[0] + 0.32) < 1e-9                     # it did not move at all


@pytest.mark.parametrize("start", [(-0.40, 0.05, 0.0), (-0.45, -0.08, math.radians(4)), (-0.42, 0.10, math.radians(-10))])
def test_lateral_error_is_now_corrected_from_0_4_m_out(start):
    """Nav2 may stop the robot 0.35-0.5 m from the target, not at the 0.7 m predock pose."""
    w = World(start)
    a = w.run()
    assert a.ok, (a.reason, a.message)
    assert all(act.v >= 0.0 for _t, act in w.trace) and w.wmax <= 0.15 + 1e-9 and w.vmax <= 0.05 + 1e-9    # forward only, speed limits kept


def test_lateral_correction_needs_room_after_the_leg():
    w = World((-0.41, 0.15, 0.0))        # 15 cm needs a ~0.36 m leg, leaving < 0.15 m
    a = w.run()
    assert not a.ok and a.reason == "lateral_error"


def test_heading_error_is_turned_out_in_place():
    w = World((-0.70, 0.0, math.radians(5.0)))
    a = w.run()
    assert a.ok and a.data["turn_fixes"] == 1 and abs(math.degrees(w.true[2])) < 2.0


def test_blocked_turn_fails():
    w = World((-0.70, 0.0, math.radians(8.0)))
    w.strict = False
    a = w.run()
    assert not a.ok and a.reason == "turn_blocked"
    # a tiny turn only needs the circle clear of everything not in the signature
    w = World((-0.70, 0.0, math.radians(2.5)))
    w.strict, w.expected = False, True
    assert w.run().ok


def test_too_near_or_too_far_to_start_and_overshoot():
    assert World((-0.15, 0.0, 0.0)).run().reason == "bad_start"
    assert World((-1.6, 0.0, 0.0)).run().reason == "bad_start"
    assert World((0.06, 0.0, 0.0)).run().reason == "bad_start"


def _biased_while_settling(dx, n=3):
    """fix_fn reading the target `dx` metres off for the first n fixes taken while the robot is standing at the end."""
    box = {"w": None, "n": 0}

    def fn(t, true):
        if box["w"].p.phase == "settle" and box["n"] < n:
            box["n"] += 1
            return good((true[0] + dx, true[1], true[2]))
        return good(true)

    return fn, box


def test_final_check_short_of_the_target_reapproaches_once():
    fn, box = _biased_while_settling(-0.025, n=6)          # the first fixes at the end read 2.5 cm short
    w = World((-0.70, 0.0, 0.0), fix_fn=fn)
    box["w"] = w
    a = w.run()
    assert a.ok and a.data["reapproach"] == 1, (a.reason, a.message, a.data)
    assert w.driven <= 0.75 + 1e-6 and abs(w.true[0]) < 0.02


def test_past_the_target_is_overshoot_and_the_robot_never_reverses():
    fn, box = _biased_while_settling(+0.025, n=6)
    w = World((-0.70, 0.0, 0.0), fix_fn=fn)
    box["w"] = w
    a = w.run()
    assert not a.ok and a.reason == "overshoot"
    assert all(act.v >= 0.0 for _t, act in w.trace)


def test_lateral_error_at_the_end_cannot_be_strafed_out():
    def lateral(t, true):
        return good((true[0], true[1] + 0.03, true[2])) if true[0] > -0.06 else good(true)

    w = World((-0.70, 0.0, 0.0), fix_fn=lateral)
    a = w.run()
    assert not a.ok and a.reason == "lateral_error"
    assert w.driven <= 0.75 + 1e-6 and all(act.v >= 0.0 for _t, act in w.trace)


# ── station file + graph ───────────────────────────────────────────────────────
def test_station_file_round_trip(tmp_path):
    f = tmp_path / "stations.yaml"
    upsert_station(f, "packing", region="packing_zone", policy_profile="blockpass", signature="stations/packing.npz",
                   tolerance={"xy_m": 0.02, "yaw_deg": 2.0}, checks={"see_table_at_predock": True, "table_z_m": 0.742})
    upsert_station(f, "packing", predock_signature="stations/packing_predock.npz",
                   predock_offset={"x": -0.71, "y": 0.01, "yaw_deg": 0.5},
                   predock={"waypoint": "packing_predock", "x": 1.25, "y": -0.4, "yaw_deg": 90.0, "frame_id": "map"})
    upsert_station(f, "shelf", region="shelf_zone")
    st = resolve_station("packing", f)
    assert st.region == "packing_zone" and st.policy_profile == "blockpass" and st.tol_xy_m == 0.02
    assert st.predock_offset == pytest.approx((-0.71, 0.01, math.radians(0.5)))
    assert st.predock["waypoint"] == "packing_predock" and st.checks["table_z_m"] == 0.742
    assert set(load_stations(f)) == {"packing", "shelf"}
    with pytest.raises(StationError):
        resolve_station("nope", f)
    with pytest.raises(StationError):
        resolve_station("shelf", f).sig_path()
    assert yaml.safe_load(f.read_text())["stations"][0]["name"] == "packing"


def test_graph_accepts_the_station_backend():
    g = {"schema": "ob15.taskgraph/v1", "subtasks": [
        {"id": "go", "backend": "nav2", "params": {"waypoint": "packing_predock"}},
        {"id": "dock", "depends_on": ["go"], "backend": "station", "params": {"station": "packing"}},
        {"id": "run", "depends_on": ["dock"], "backend": "policy", "params": {"profile": "blockpass"}}]}
    assert load_graph(g)["subtasks"][1]["backend"] == "station"
    g["subtasks"][1]["params"] = {}
    with pytest.raises(MissionGraphError):
        load_graph(g)


def test_a_30_degree_heading_error_from_nav2_is_turned_out_in_place():
    w = World((-0.70, 0.0, math.radians(28.0)))
    a = w.run()
    assert a.ok and a.data["turn_fixes"] >= 1 and abs(math.degrees(w.true[2])) < 2.0


def test_acquisition_gate_defaults():
    c = StationConfig()
    assert (c.acq_gate_along_m, c.acq_gate_across_m, c.acq_gate_yaw_deg) == (0.50, 0.25, 30.0) and c.shape.gate_xy_m == 0.25 and c.shape.gate_yaw_deg == 15.0   # moving fixes keep the tight gate
