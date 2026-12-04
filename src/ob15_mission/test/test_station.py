"""The station planner against a noiseless fake world (no sensors), the station file and the graph backend."""
import math

import pytest
import yaml

from ob15_mission.graph import MissionGraphError, load_graph
from ob15_mission.shape_match import Fix, compose, wrap
from ob15_mission.station import (LidarDebounce, FixObs, Obs, StationConfig, StationPlanner, load_stations, resolve_station, seed_rel,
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
        self.sweep_ccw, self.sweep_cw = 180.0, 180.0          # footprint sweep clearance (deg) each way
        self.coupling = 0.0                                   # yaw rate (rad/s) the base picks up per m/s of vy
        self.w_deadband = 0.0                                 # |wz| below this does not turn the base at all
        self.psi_true_max = 0.0
        self.driven = 0.0
        self.vmax = 0.0
        self.wmax = 0.0
        self.vymax = 0.0
        self.strafed = 0.0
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
                            self.lidar, self.camera, self.strict, self.expected, self.sweep_ccw, self.sweep_cw))
        self.vmax, self.wmax = max(self.vmax, abs(a.v)), max(self.wmax, abs(a.w))
        self.vymax = max(self.vymax, abs(a.vy))
        self.strafed += abs(a.vy) * DT
        x, y, th = self.true
        w_eff = (a.w if abs(a.w) >= self.w_deadband else 0.0) + self.coupling * a.vy
        self.true = (x + (a.v * math.cos(th) - a.vy * math.sin(th)) * DT, y + (a.v * math.sin(th) + a.vy * math.cos(th)) * DT, wrap(th + w_eff * DT))
        if a.phase in ("approach", "leg"):
            self.psi_true_max = max(self.psi_true_max, abs(math.degrees(self.true[2])))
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
    # the fixes say the table never gets closer while the odometry advances: stopped for the stall (or, failing that, by the travel cap), never docked
    assert not a.ok and a.reason in ("travel_cap", "wheel_slip"), (a.reason, a.message)
    assert w.driven <= 0.75 + 1e-6
    assert w.driven <= 0.75 + 0.02            # never drives further than first distance + 5 cm
    assert w.true[0] < 0.0                    # and never reached/overshot the target


def test_lateral_correction_leg_does_not_eat_the_travel_cap():
    # 2026-12-04 on the robot: d0 0.68 m, a lateral correction, then travel_cap 4.5 cm short of the target,
    # because the cap counted path length (leg included) instead of advance along the docking line
    w = World((-0.68, 0.15, math.radians(9.0)))       # 15 cm is more than the 10 cm strafe budget: turn / leg / turn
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


def test_a_large_lateral_error_is_still_corrected_with_turns():
    w = World((-0.70, 0.12, math.radians(-1.0)))                  # > 10 cm: beyond the strafe budget
    a = w.run()
    assert a.ok, (a.reason, a.message)
    assert a.data["corrections"] == 1 and w.driven <= 0.75 + 1e-6 and w.strafed == 0.0
    assert any(act.phase == "turn1" and act.v == 0.0 and act.w != 0.0 for _t, act in w.trace)       # turned in place
    assert all(act.v >= 0.0 for _t, act in w.trace)         # forward only: it never reverses


def test_6_cm_lateral_at_0_6_m_is_strafed_out_without_turns():
    w = World((-0.60, 0.06, 0.0))
    a = w.run()
    assert a.ok, (a.reason, a.message)
    assert a.data["corrections"] == 0 and not any(act.phase in ("turn1", "leg", "turn2") for _t, act in w.trace)
    assert 0.05 <= w.strafed <= 0.10 + 1e-6 and a.data["strafe_m"] <= 0.10 + 1e-6      # moved sideways about 6 cm, within the cap
    assert w.vymax <= 0.02 + 1e-9 and abs(w.true[1]) <= 0.02                              # gentle, and on the line at the end
    assert all(act.v >= 0.0 for _t, act in w.trace)
    # a diagonal, never a slide: every sideways command comes with forward motion, and none in the last 10 cm
    assert all(act.v > 0.0 for _t, act in w.trace if act.vy != 0.0)


def test_negative_lateral_error_strafes_the_other_way():
    w = World((-0.60, -0.05, 0.0))
    a = w.run()
    assert a.ok and any(act.vy > 0 for _t, act in w.trace) and not any(act.vy < 0 for _t, act in w.trace)


def test_no_strafe_in_the_last_10_cm_and_never_without_forward_motion():
    w = World((-0.60, 0.06, 0.0))
    seen = []
    while w.t < 120:
        a = w.step()
        if a.vy != 0.0:
            seen.append((-w.true[0], a.v))
        if a.done:
            break
    assert seen and min(r for r, _v in seen) > 0.10 - 0.01 and all(v > 0.0 for _r, v in seen)
    # strafe only while approaching: a stationary decision (turn / settle / wait) never carries vy
    assert all(act.vy == 0.0 for _t, act in w.trace if act.phase != "approach")


def test_strafe_budget_is_never_exceeded_even_with_a_lateral_bias_in_the_fixes():
    def lateral(t, true):                                    # the fixes keep claiming the robot is 8 cm off the line
        return good((true[0], true[1] + 0.08, true[2])) if true[0] > -0.4 else good(true)
    w = World((-0.70, 0.0, 0.0), fix_fn=lateral)
    w.run()
    assert w.strafed <= 0.10 + 1e-6


def test_strafe_needs_forward_room_to_converge():
    cfg = StationConfig()
    p = StationPlanner(cfg, 0.0)
    assert p._can_strafe(0.06, 0.60)[0]
    ok, why = p._can_strafe(0.06, 0.25)
    assert not ok and "forward drive" in why
    ok, why = p._can_strafe(0.11, 0.9)
    assert not ok and "budget" in why
    p.strafe_used = 0.06
    assert not p._can_strafe(0.06, 0.9)[0]                # only 4 cm of budget left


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
    # a 8 deg turn up to 10 deg is judged by the swept footprint area only: blocked when the sweep is clear to less than turn + 1 deg
    w = World((-0.70, 0.0, math.radians(8.0)))
    w.sweep_ccw, w.sweep_cw = 4.0, 4.0
    a = w.run()
    assert not a.ok and a.reason == "turn_blocked" and "8.0 deg turn" in a.message
    # the same turn is fine when the sweep is clear, whatever the 0.46 m circle holds (a table 9 cm ahead, say)
    w = World((-0.70, 0.0, math.radians(8.0)))
    w.strict, w.expected, w.sweep_ccw, w.sweep_cw = False, False, 20.0, 20.0
    assert w.run().ok
    # a big turn (over 10 deg) keeps the old rule: the whole circle must be clear
    w = World((-0.70, 0.0, math.radians(15.0)))
    w.strict, w.sweep_ccw, w.sweep_cw = False, 20.0, 20.0
    a = w.run()
    assert not a.ok and a.reason == "turn_blocked" and "circle" in a.message


def test_the_sweep_limit_is_per_direction():
    w = World((-0.70, 0.0, math.radians(5.0)))        # needs a clockwise turn (back toward the line)
    w.sweep_ccw, w.sweep_cw = 0.0, 20.0               # something on the left side only
    assert w.run().ok
    w = World((-0.70, 0.0, math.radians(5.0)))
    w.sweep_ccw, w.sweep_cw = 20.0, 0.0
    assert w.run().reason == "turn_blocked"


def test_turn_blocked_is_retryable_after_the_retreat():
    from ob15_mission.station import RETRYABLE, should_retry
    assert "turn_blocked" in RETRYABLE
    assert should_retry("turn_blocked", {"retreat": {"ok": True}}, 1, 1)[0]
    assert not should_retry("turn_blocked", {"retreat": {"ok": False}}, 1, 1)[0]


def test_heading_is_held_below_1_5_deg_while_strafing_with_yaw_coupling_and_a_wheel_deadband():
    w = World((-0.65, 0.09, 0.0))
    w.coupling, w.w_deadband = 0.6, 0.04               # vy 0.02 m/s turns the base 0.7 deg/s; wz under 0.04 rad/s does nothing
    a = w.run()
    assert a.ok and a.data["turn_fixes"] == 0 and w.psi_true_max < 1.5, (w.psi_true_max, a.data)
    assert a.data["psi_max_deg"] < 1.5
    # the old gains (P 1.5, no integral) drift past 4 deg and need a turn in place near the table
    old = StationConfig(hold_kp=1.5, hold_ki=0.0)
    w = World((-0.65, 0.09, 0.0), cfg=old)
    w.coupling, w.w_deadband = 0.6, 0.04
    try:
        w.run()
    except AssertionError:
        pass
    assert w.psi_true_max > 1.5


def test_strafe_yaw_feed_forward_is_added_to_the_heading_command():
    w = World((-0.65, 0.05, 0.0), cfg=StationConfig(strafe_yaw_ff=-0.6))
    w.coupling = 0.6
    a = w.run()
    assert a.ok and w.psi_true_max < 0.8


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
    w = World((-0.70, 0.0, 0.0), fix_fn=fn, cfg=StationConfig(freeze_m=0.0))        # (freeze off: the fixes steer to the end)
    box["w"] = w
    a = w.run()
    assert a.ok and a.data["reapproach"] == 1, (a.reason, a.message, a.data)
    assert w.driven <= 0.75 + 1e-6 and abs(w.true[0]) < 0.02


def test_past_the_target_is_overshoot_and_the_robot_never_reverses():
    fn, box = _biased_while_settling(+0.025, n=6)
    w = World((-0.70, 0.0, 0.0), fix_fn=fn, cfg=StationConfig(freeze_m=0.0))
    box["w"] = w
    a = w.run()
    assert not a.ok and a.reason == "overshoot"
    assert all(act.v >= 0.0 for _t, act in w.trace)


def test_lateral_error_at_the_end_cannot_be_strafed_out():
    def lateral(t, true):
        return good((true[0], true[1] + 0.03, true[2])) if true[0] > -0.06 else good(true)

    w = World((-0.70, 0.0, 0.0), fix_fn=lateral, cfg=StationConfig(freeze_m=0.0))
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


# ── seeding the first fix from the map pose ──────────────────────────────────
PREDOCK = {"x": 0.236, "y": 0.258, "yaw_deg": -95.0, "map_id": "m@abc"}


def test_seed_is_the_robots_pose_in_the_target_frame_from_the_map():
    # the robot AMCL had in the failed run: ~18 cm to the side of the docking line, heading within 2 deg
    seed, why = seed_rel(PREDOCK, (-0.70, 0.0, 0.0), (0.055, 0.115, math.radians(-93.0)), "ok", False)
    assert why == "" and abs(seed[1] + 0.168) < 0.01 and abs(math.degrees(seed[2]) - 2.0) < 0.1 and abs(seed[0] + 0.70 - 0.158) < 0.01
    at_predock, _ = seed_rel(PREDOCK, (-0.70, 0.0, 0.0), (0.236, 0.258, math.radians(-95.0)), "ok", False)
    assert all(abs(a - b) < 1e-9 for a, b in zip(at_predock, (-0.70, 0.0, 0.0)))      # standing on the predock = the taught offset


@pytest.mark.parametrize("pre, here, verdict, poor, word", [
    (PREDOCK, None, "ok", False, "no map"),
    ({}, (0, 0, 0), "ok", False, "no predock pose"),
    (PREDOCK, (0, 0, 0), "mismatch", False, "not usable"),
    (PREDOCK, (0, 0, 0), "untagged", False, "not usable"),
    (PREDOCK, (0, 0, 0), "ok", True, "not trusted"),
])
def test_no_seed_when_the_map_pose_cannot_be_trusted(pre, here, verdict, poor, word):
    seed, why = seed_rel(pre, (-0.70, 0.0, 0.0), here, verdict, poor, "sigma 0.4 m")
    assert seed is None and word in why


def test_fix_log_records_every_fix_with_the_verdict():
    w = World((-0.60, 0.04, 0.0), fix_fn=lambda t, true: bad(true) if 0.5 < t < 1.0 else good(true))
    w.run()
    log = w.p.fix_log
    assert len(log) >= 5 and all({"t", "pose", "inliers", "rms_mm", "odom", "reliable", "accepted", "state", "why"} <= set(e) for e in log)
    assert any(e["state"] == "consensus" for e in log) and any(not e["reliable"] and "inlier ratio" in e["why"] for e in log)
    assert any(e["mode"] == "moving" and e["accepted"] for e in log)


# ── lidar stop debounce ───────────────────────────────────────────────────────
def pts(*xy):
    import numpy as np
    return np.array(xy, float).reshape(-1, 2)


def test_lidar_stop_needs_two_points_in_two_consecutive_scans():
    d = LidarDebounce()
    assert d.update((1, 0), pts((0.20, 0.0))) == ""                       # a single stray return
    assert d.update((1, 100), pts((0.20, 0.0), (0.21, 0.01))) == ""       # two points but only one scan
    assert d.update((1, 100), pts((0.20, 0.0), (0.21, 0.01))) == ""       # the SAME scan fed again (20 Hz loop, 10 Hz lidar) counts once
    msg = d.update((1, 200), pts((0.20, 0.0), (0.21, -0.01)))
    assert "2 consecutive scans" in msg and "nearest x=0.20" in msg
    assert d.info["streak"] == 2 and d.info["scans"][-1]["points"] == [[0.2, 0.0], [0.21, -0.01]] and d.info["scans"][-1]["scan"] == [1, 200]
    assert d.update((1, 200), pts()) == msg                               # same scan: the decision does not flap
    assert d.update((1, 300), pts()) == ""                                # the next scan is clear: released


def test_a_ghost_that_comes_and_goes_never_stops_the_dock_and_is_logged():
    d = LidarDebounce()
    for i in range(10):
        assert d.update((2, i), pts((0.20, 0.0), (0.2, 0.02)) if i % 2 == 0 else pts()) == ""      # every other scan
    assert d.info is None and d.ignored and d.ignored[0]["n"] == 0 or d.ignored


def test_check_stops_exposes_the_unexpected_points_of_the_scan():
    import numpy as np
    from ob15_mission.station import check_stops
    from ob15_mission.shape_match import ShapeConfig, build_signature
    from station_scene import Scene, observe
    rng = np.random.default_rng(0)
    fr = [observe(Scene(), (0.0, 0.0, 0.0), rng) for _ in range(20)]
    sig, _ = build_signature([f[0] for f in fr], [f[1] for f in fr])
    lid = np.array([[0.18, 0.0], [0.19, 0.02], [3.0, 3.0]])
    sc = check_stops(lid, np.zeros((0, 3)), (-0.5, 0.0, 0.0), sig, ShapeConfig())
    assert len(sc.lidar_pts) == 2 and sc.lidar and sc.lidar_pts[:, 0].max() < 0.2


# ── exact swept-area turn check ───────────────────────────────────────────────
_SIG = []


def _sweep(lidar, depth=None, rel=(-0.09, 0.0, 0.0)):
    import numpy as np
    from ob15_mission.shape_match import ShapeConfig, build_signature, sweep_clearance
    from station_scene import Scene, observe
    if not _SIG:
        rng = np.random.default_rng(0)
        fr = [observe(Scene(), (0.0, 0.0, 0.0), rng) for _ in range(20)]
        _SIG.append(build_signature([f[0] for f in fr], [f[1] for f in fr])[0])
    return sweep_clearance(np.array(lidar, float).reshape(-1, 2), np.zeros((0, 3)) if depth is None else depth, rel, _SIG[0], ShapeConfig())


def test_nothing_around_means_the_sweep_is_clear_to_the_cap():
    ccw, cw = _sweep([])
    assert ccw == 20.0 and cw == 20.0


def test_a_table_leg_9_cm_in_front_does_not_block_a_5_deg_turn():
    # footprint front corners are at x 0.34, y +-0.31 (radius 0.46). A counter-clockwise turn swings the FRONT-RIGHT corner forward.
    # A leg 12 cm beyond that corner stays clear for a 5 deg turn (the corner moves about 4 cm) ...
    ccw, cw = _sweep([(0.34 + 0.12, -0.28)])
    assert ccw >= 10.0
    # ... the same leg 3 cm ahead of the corner blocks it after a few degrees
    ccw2, _ = _sweep([(0.34 + 0.03, -0.30)])
    assert ccw2 < 5.0


def test_an_obstacle_sweeps_only_on_its_own_side():
    ccw, cw = _sweep([(0.38, 0.30)])               # in front of the front-left corner: only a clockwise turn swings it there
    assert cw < ccw and ccw >= 20.0


def test_returns_inside_the_robots_own_radius_are_ignored():
    ccw, cw = _sweep([(0.10, 0.10), (0.0, 0.15)])
    assert ccw == 20.0 and cw == 20.0


def test_check_stops_reports_the_sweep_limits():
    import numpy as np
    from ob15_mission.station import check_stops
    from ob15_mission.shape_match import ShapeConfig, build_signature
    from station_scene import Scene, observe
    rng = np.random.default_rng(0)
    fr = [observe(Scene(), (0.0, 0.0, 0.0), rng) for _ in range(20)]
    sig, _ = build_signature([f[0] for f in fr], [f[1] for f in fr])
    sc = check_stops(np.array([[0.37, 0.30]]), np.zeros((0, 3)), (-0.5, 0.0, 0.0), sig, ShapeConfig())
    assert sc.sweep_cw_deg < sc.sweep_ccw_deg


# ── close-range fixes drift: freeze the target and dead-reckon ─────────────────
def _sliding_closeup(true):
    """The fit slides inside ~0.2 m (2026-12-04 fix_log): reported x stuck, +5 deg of yaw, +1.5 cm sideways, while the robot is really straight."""
    x, y, th = true
    d = max(0.0, min(1.0, (x + 0.20) / 0.06))
    return (x + 0.03 * d, y + 0.015 * d, th + math.radians(5.0) * d)


def test_closeup_fixes_that_slide_in_yaw_and_x_do_not_cause_a_turn_in_place():
    w = World((-0.70, 0.0, 0.0), fix_fn=lambda t, true: good(_sliding_closeup(true)))
    a = w.run()
    assert a.ok, (a.reason, a.message, a.data)
    assert a.data["turn_fixes"] == 0 and a.data["reapproach"] == 0 and a.data["frozen"] is True
    assert a.data["closeup"]["n"] > 3 and a.data["closeup"]["max_yaw_deg"] > 3.0       # they were seen, compared and ignored
    assert abs(math.degrees(w.true[2])) < 0.5 and abs(w.true[0]) < 0.02 and "frozen" in a.data["plan"]
    # without the freeze the same fixes abort the approach and order a turn in place against the table (what the robot did)
    w2 = World((-0.70, 0.0, 0.0), fix_fn=lambda t, true: good(_sliding_closeup(true)), cfg=StationConfig(freeze_m=0.0))
    try:
        a2 = w2.run()
        turned = a2.data.get("turn_fixes", 0) >= 1 or not a2.ok
    except AssertionError:
        turned = True
    assert turned


def test_a_closeup_fix_far_from_the_odometry_prediction_is_a_localization_failure():
    def wild(t, true):
        return good((true[0] + 0.09, true[1], true[2])) if true[0] > -0.15 else good(true)
    w = World((-0.70, 0.0, 0.0), fix_fn=wild)
    a = w.run()
    assert not a.ok and a.reason == "localization" and "odometry prediction" in a.message


def test_a_few_odd_close_up_fixes_do_not_move_the_target_but_consistent_ones_do():
    # two odd fixes (fewer than closeup_corr_n): advisory only, no re-approach (the old rule)
    fn, box = _biased_while_settling(-0.025, n=2)
    w = World((-0.70, 0.0, 0.0), fix_fn=fn)
    box["w"] = w
    a = w.run()
    assert a.ok and a.data["reapproach"] == 0 and abs(w.true[0]) < 0.02 and a.data["closeup_correction"]["events"] == []
    # six consistent fixes that all read 2.5 cm short are evidence, no longer ignored: the target is moved by their median (within the travel cap)
    fn, box = _biased_while_settling(-0.025, n=6)
    w = World((-0.70, 0.0, 0.0), fix_fn=fn)
    box["w"] = w
    a = w.run()
    ev = a.data["closeup_correction"]["events"]
    assert ev and ev[0]["applied_mm"] == pytest.approx(-25.0, abs=1.0) and a.data["closeup_correction"]["total_m"] >= -0.06
    assert w.driven <= 0.75 + 1e-6



# ── close-up evidence: slip, correction, verdict (2026-12-04: docked "within (-1,-1) mm" by odometry, ~10 cm short in fact) ──────────────
class SlipWorld(World):
    """Odometry counts the commanded motion; inside `slip_from` only `keep` of it really happens (a slipping wheel / the mains cable pulling)."""

    def __init__(self, start, keep=0.0, slip_from=-0.14, noise=0.0, **kw):
        self.slip_x = 0.0
        self.keep, self.slip_from, self.noise = keep, slip_from, noise
        self.rng = __import__("random").Random(3)
        super().__init__(start, **kw)

    @property
    def odom(self):
        return compose(self.odom0, (self.true[0] + self.slip_x, self.true[1], self.true[2]))

    def step(self):
        x0 = self.true[0]
        a = super().step()
        if a.phase == "approach" and a.v > 0 and self.true[0] > self.slip_from:
            lost = (self.true[0] - max(x0, self.slip_from)) * (1.0 - self.keep)
            self.true = (self.true[0] - lost, self.true[1], self.true[2])
            self.slip_x += lost
        return a


def _noisy(w, sigma):
    base = w.fix_fn
    return lambda t, true: (lambda f: good((f.pose[0] + w.rng.gauss(0, sigma), f.pose[1], f.pose[2])))(base(t, true))


def test_the_log_case_a_stalled_base_is_stopped_and_reported_not_docked():
    # predock-to-target 0.382 m; the base stops moving 14 cm out while the odometry keeps counting (matches plateau, gaps grow 1 -> 41 mm)
    w = SlipWorld((-0.382, 0.0, 0.0), keep=0.0, slip_from=-0.14)
    a = w.run()
    assert not a.ok and a.reason == "wheel_slip" and "odometry advanced" in a.message and "moved only" in a.message
    assert w.trace[-1][1].v == 0.0 and w.true[0] < -0.10                       # stopped, and never reported "docked"
    assert w.slip_x < 0.07                                                     # the odometry had not run on for long


def test_partial_slip_is_corrected_from_the_matches_and_ends_within_tolerance():
    # a wheel that gives 85% of the commanded motion over the last 18 cm: the gap grows slowly, the matches still move (no stall)
    w = SlipWorld((-0.382, 0.0, 0.0), keep=0.85, slip_from=-0.18)
    a = w.run()
    assert a.ok and abs(w.true[0]) <= 0.02, (a.reason, a.message, w.true)
    ev = a.data["closeup_correction"]["events"]
    assert ev and all(e["applied_mm"] < 0 for e in ev) and w.driven <= 0.382 + 0.05 + 1e-6
    assert a.data["verdict"] is not None and a.data["verdict"]["ok"] and "shape matches say" in a.message
    # the same slip with the correction and the verdict switched off ends short (what happened on the robot)
    off = StationConfig(closeup_corr_n=10**6, final_verify_n=10**6)
    w2 = SlipWorld((-0.382, 0.0, 0.0), keep=0.85, slip_from=-0.18, cfg=off)
    a2 = w2.run()
    assert a2.ok and w2.true[0] < -0.025 and abs(w.true[0]) < abs(w2.true[0])


def test_an_honest_run_is_untouched_by_the_new_rules():
    w = World((-0.382, 0.0, 0.0))
    a = w.run()
    assert a.ok and a.data["closeup_correction"]["events"] == [] and a.data["verdict"]["ok"]
    assert "odometry within" in a.message and "shape matches say" in a.message and abs(w.true[0]) < 0.02


def test_noisy_matches_neither_trigger_a_stall_nor_a_correction():
    for seed_sigma in (0.002, 0.004):
        w = World((-0.382, 0.0, 0.0))
        w.rng = __import__("random").Random(11)
        w.fix_fn = _noisy(w, seed_sigma)
        a = w.run()
        assert a.ok, (seed_sigma, a.reason, a.message)
        assert a.data["closeup_correction"]["events"] == [] and abs(w.true[0]) < 0.02


def test_noisy_matches_do_not_hide_a_stall():
    w = SlipWorld((-0.382, 0.0, 0.0), keep=0.0, slip_from=-0.14)
    w.rng = __import__("random").Random(5)
    w.fix_fn = _noisy(w, 0.002)
    a = w.run()
    assert not a.ok and a.reason == "wheel_slip"


def test_a_wheel_slip_failure_is_not_retried():
    from ob15_mission.station import should_retry
    assert should_retry("wheel_slip", {}, 0, 1)[0] is False


def test_never_docked_while_really_short_or_past_over_slip_levels_and_match_noise():
    """Sweep: whatever the slip and the (realistic, <= 3 mm) match noise, "docked" is only claimed when the robot really is within 3.5 cm short / 2.5 cm past;
    a mild slip is never mistaken for a stall."""
    import random
    for keep in (0.0, 0.3, 0.5, 0.7, 0.85, 0.95, 1.0):
        for sigma in (0.0, 0.003):
            for seed in range(4):
                w = SlipWorld((-0.382, 0.0, 0.0), keep=keep, slip_from=-0.18)
                w.rng = random.Random(seed)
                w.fix_fn = _noisy(w, sigma)
                a = w.run()
                if a.ok:
                    assert -0.035 <= w.true[0] <= 0.025, (keep, sigma, seed, w.true, a.message)
                if keep >= 0.85:
                    assert a.ok or a.reason != "wheel_slip", (keep, sigma, seed, a.message)
                assert w.driven <= 0.382 + 0.05 + 1e-6 and all(act.v >= 0.0 for _t, act in w.trace)


def test_the_verdict_passes_matches_inside_tol_plus_10_mm_and_reports_both_numbers():
    def fn(t, true):
        return good((true[0] - 0.012, true[1], true[2])) if true[0] > -0.012 else good(true)      # a constant 12 mm short reading at the end: below every threshold
    w = World((-0.382, 0.0, 0.0), fix_fn=fn)
    a = w.run()
    assert a.ok and a.data["verdict"]["ok"] and "by odometry within" in a.message and "shape matches say" in a.message


def test_verdict_failure_branch_re_approaches_once_then_fails_with_both_numbers():
    # drive the planner directly: odometry says docked, the last 3 matches (consistent in spread? no: scattered) say 3.3 cm short
    p = StationPlanner(StationConfig(), 0.0)
    p.target_in_odom = (2.0, 1.0, 0.4)
    p.d0, p.cap, p.axis, p.start_odom = 0.38, 0.43, 0.4, compose((2.0, 1.0, 0.4), (-0.38, 0.0, 0.0))
    odom = compose(p.target_in_odom, (-0.003, 0.0, 0.0))
    p.last_odom = odom
    p.rel = (-0.003, 0.0, 0.0)
    p.final, p.phase, p.handover_done, p.frozen = True, "settle", True, True
    for k, dx in enumerate((-0.031, -0.045, -0.033)):
        p.matches.append((9.0 + 0.3 * k, odom, (-0.003 + dx, 0.0, 0.0)))
    a = p.step(Obs(10.5, odom, None, 0.1))
    assert not a.done and p.reapproach == 1 and p.phase == "approach" and p.closeup_events[-1]["why"] == "final verdict", (a.reason, a.message, p.phase)
    assert p.rel[0] == pytest.approx(-0.036, abs=0.003) and a.v > 0
    # the same evidence again after the re-approach: failed, with both residuals in the message
    p.final, p.phase = True, "settle"
    p.last_odom = odom
    p.matches[:] = [(9.5 + 0.3 * k, odom, (-0.003 + dx, 0.0, 0.0)) for k, dx in enumerate((-0.031, -0.045, -0.033))]
    p.rel = (-0.003, 0.0, 0.0)
    p.target_in_odom = (2.0, 1.0, 0.4)
    a = p.step(Obs(11.0, odom, None, 0.1))
    assert a.done and not a.ok and a.reason == "final_error" and "shape matches say" in a.message and "after a re-approach" in a.message, (a.reason, a.message)
    assert "odometry" in a.message


def test_correction_never_exceeds_the_travel_cap_or_the_closeup_limit():
    def far(t, true):
        return good((true[0] - 0.05, true[1], true[2])) if true[0] > -0.16 else good(true)        # a constant 5 cm "short" reading
    w = World((-0.382, 0.0, 0.0), fix_fn=far, cfg=StationConfig(cap_extra_m=0.02))
    a = w.run()
    assert w.driven <= 0.382 + 0.02 + 1e-6
    assert abs(a.data["closeup_correction"]["total_m"]) <= 0.06 + 1e-9
