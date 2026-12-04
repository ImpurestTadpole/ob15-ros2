"""Signature handover (predock signature -> target signature at far_m): stop, settle, re-anchor; stale predock offsets (no ROS)."""
import math

import pytest

from ob15_mission.station import StationConfig, load_stations, predock_older_than_target, upsert_station
from test_station import World, good


def _world(shift=(0.0, 0.0, 0.0), start=(-0.70, 0.0, 0.0), cfg=None, predock_for_first_n_target_fixes=0):
    """Predock-signature fixes (true x < -far_m, before the handover) read the pose off by `shift` (a stale predock_offset);
    target-signature fixes read the true pose."""
    box = {"w": None, "extra": predock_for_first_n_target_fixes}

    def fn(t, true):
        w = box["w"]
        pre = true[0] + shift[0] < -0.40 and not w.p.use_target                # the real localizer picks the signature from its own pose estimate
        if not pre and w.p.phase == "handover" and box["extra"] > 0:       # an in-flight predock-signature fix arriving after the stop
            box["extra"] -= 1
            f = good((true[0] + shift[0], true[1] + shift[1], true[2] + shift[2]))
            f.sig = "predock"
            return f
        if pre:
            f = good((true[0] + shift[0], true[1] + shift[1], true[2] + shift[2]))
            f.sig = "predock"
        else:
            f = good(true)
            f.sig = "target"
        return f

    w = World(start, fix_fn=fn, cfg=cfg)
    box["w"] = w
    return w


def test_a_normal_run_hands_over_with_a_near_zero_jump_and_docks():
    w = _world()
    a = w.run()
    assert a.ok, (a.reason, a.message)
    h = a.data["handover"]
    assert h is not None and h["jump_xy_m"] < 0.005 and abs(h["jump_yaw_deg"]) < 0.5
    assert a.data["handover_done"] is True and abs(h["rem_before_m"] - 0.40) < 0.03
    modes = [e["mode"] for e in w.p.fix_log]
    assert "handover" in modes
    assert {e["sig"] for e in w.p.fix_log if e["mode"] == "handover"} == {"target"}
    assert {e["sig"] for e in w.p.fix_log if e["phase"] == "approach"} <= {"predock", "target"}
    assert abs(w.true[0]) < 0.02


def test_the_robot_stops_at_the_handover_and_only_then_goes_on():
    w = _world()
    a = w.run()
    stopped = [(t, act) for t, act in w.trace if act.phase == "handover"]
    assert stopped and all(act.v == 0.0 and act.w == 0.0 and act.vy == 0.0 for _t, act in stopped)
    assert stopped[-1][0] - stopped[0][0] >= w.cfg.settle_s


def test_a_stale_predock_offset_of_4_cm_and_2_deg_is_re_anchored_and_still_docks_in_tolerance():
    shift = (0.04, 0.0, math.radians(2.0))
    w = _world(shift)
    a = w.run()
    assert a.ok, (a.reason, a.message, a.data.get("handover"))
    h = a.data["handover"]
    assert 0.03 < h["jump_xy_m"] < 0.05 and abs(abs(h["jump_yaw_deg"]) - 2.0) < 0.5
    assert abs(w.true[0]) <= 0.02 and abs(w.true[1]) <= 0.02 and abs(math.degrees(w.true[2])) <= 2.0
    assert a.data["advance_m"] <= a.data["cap_m"] + 1e-6                     # the handover never extended the travel cap


def test_the_same_stale_offset_without_the_handover_fails_like_on_the_robot():
    shift = (0.04, 0.0, math.radians(2.5))
    w = _world(shift, cfg=StationConfig(far_m=0.0))                           # handover off: the first target fix is judged against the predock prediction
    a = w.run()
    assert not a.ok and a.reason == "localization", (a.reason, a.message)


def test_an_offset_over_the_limit_fails_with_signature_offset_stale_and_says_what_to_do():
    w = _world((0.0, 0.08, 0.0))                                              # 8 cm sideways
    a = w.run()
    assert not a.ok and a.reason == "signature_offset_stale"
    assert "predock" in a.message and "teach_station NAME --predock" in a.message and "8.0 cm" in a.message
    assert a.data["handover"]["jump_xy_m"] == pytest.approx(0.08, abs=0.01)
    assert w.driven <= 0.35                                                    # stopped at the handover: nothing driven past it
    w = _world((0.0, 0.0, math.radians(6.0)))
    a = w.run()
    assert not a.ok and a.reason == "signature_offset_stale" and "deg" in a.message


def test_a_reanchor_that_would_need_more_than_the_travel_cap_fails_as_stale_not_as_travel_cap():
    w = _world((0.058, 0.0, 0.0))                                             # under the 6 cm limit, but the table is 5.8 cm farther than the cap allows
    a = w.run()
    assert not a.ok and a.reason == "signature_offset_stale" and "travel cap" in a.message


def test_a_closer_table_after_the_handover_is_fine():
    w = _world((-0.03, 0.0, 0.0))
    a = w.run()
    assert a.ok and abs(w.true[0]) < 0.02 and a.data["handover"]["jump_xy_m"] == pytest.approx(0.03, abs=0.01)


def test_predock_signature_fixes_arriving_after_the_stop_are_ignored_for_the_re_anchor():
    w = _world((0.04, 0.0, 0.0), predock_for_first_n_target_fixes=3)
    a = w.run()
    assert a.ok, (a.reason, a.message)
    assert a.data["handover"]["jump_xy_m"] == pytest.approx(0.04, abs=0.01)
    assert any("still a predock-signature fix" in e["state"] for e in w.p.fix_log)


def test_a_dock_that_starts_inside_far_m_never_hands_over():
    w = _world(start=(-0.35, 0.0, 0.0))
    a = w.run()
    assert a.ok and a.data["handover"] is None and a.data["handover_done"] is True
    assert all(act.phase != "handover" for _t, act in w.trace)


def test_far_m_is_a_config_parameter():
    w = _world(cfg=StationConfig(far_m=0.55))
    # (the fake localizer above still switches signature at 0.40, which is irrelevant: the planner's handover distance is what is tested)
    a = w.run()
    assert a.ok and abs(a.data["handover"]["rem_before_m"] - 0.55) < 0.03


# ── the taught-times check ──────────────────────────────────────────────────────
def test_predock_older_than_target_from_the_taught_times(tmp_path):
    f = tmp_path / "stations.yaml"
    upsert_station(f, "t", signature="stations/t.npz", taught={"time": "2026-12-04 20:00:00"},
                   predock_signature="stations/t_predock.npz", predock_taught={"time": "2026-12-04 08:00:00"})
    stale, why = predock_older_than_target(load_stations(f)["t"])
    assert stale and "teach_station t --predock" in why
    upsert_station(f, "t", predock_taught={"time": "2026-12-04 20:05:00"})
    assert predock_older_than_target(load_stations(f)["t"]) == (False, "")
    upsert_station(f, "old", signature="a.npz", predock_signature="b.npz", taught={"time": "2026-12-04 20:00:00"})     # no predock time recorded
    assert predock_older_than_target(load_stations(f)["old"])[0]
    upsert_station(f, "nopre", signature="a.npz", taught={"time": "2026-12-04 20:00:00"})
    assert predock_older_than_target(load_stations(f)["nopre"]) == (False, "")
    upsert_station(f, "untimed", signature="a.npz", predock_signature="b.npz")                                       # taught before times were stored
    assert predock_older_than_target(load_stations(f)["untimed"]) == (False, "")
