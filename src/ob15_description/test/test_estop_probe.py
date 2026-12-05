"""The e-stop latency probe's analysis (pure): when each channel stopped, 'never', 'was not moving', and the limiter budget."""
import importlib.util
from pathlib import Path

spec = importlib.util.spec_from_file_location("estop_probe_t", Path(__file__).resolve().parents[1] / "scripts" / "estop_probe.py")
ep = importlib.util.module_from_spec(spec)
spec.loader.exec_module(ep)


def series(ch, pairs):
    return [(t, ch, v) for t, v in pairs]


def stream(ch, t0, t1, v, dt=0.02):
    n = int(round((t1 - t0) / dt))
    return [(t0 + i * dt, ch, v) for i in range(n + 1)]


def test_everything_stops_and_the_limiter_is_within_budget():
    ev = [(5.0, "e_stop", 1.0)] + stream("cmd_vel", 4.0, 5.05, 0.1) + stream("cmd_vel", 5.06, 7.0, 0.0) \
        + stream("odom", 4.0, 5.4, 0.1) + stream("odom", 5.42, 8.0, 0.0) + stream("joints", 4.0, 5.2, 0.2) + stream("joints", 5.22, 8.0, 0.0)
    r = ep.analyze(ev)
    assert r["channels"]["cmd_vel"]["status"] == "stopped" and r["channels"]["cmd_vel"]["ms"] <= 100.0 and r["limiter_within_budget"]
    assert 400 < r["channels"]["odom"]["ms"] < 460
    assert r["verdict"] == "everything that moved stopped"


def test_a_channel_that_keeps_moving_is_never_and_the_verdict_names_it():
    ev = [(5.0, "e_stop", 1.0)] + stream("cmd_vel", 4.0, 6.0, 0.0) + stream("joints", 4.0, 9.0, 0.3) + stream("odom", 4.0, 9.0, 0.0)
    ev = [e for e in ev if not (e[1] == "cmd_vel" and e[0] < 5.0)] + stream("cmd_vel", 4.0, 4.98, 0.1)
    r = ep.analyze(ev)
    assert r["channels"]["joints"]["status"] == "NEVER" and "joints" in r["verdict"]


def test_a_channel_that_was_not_moving_is_reported_as_such():
    ev = [(5.0, "e_stop", 1.0)] + stream("odom", 3.5, 9.0, 0.0) + stream("cmd_vel", 3.5, 9.0, 0.0) + stream("joints", 3.5, 9.0, 0.0)
    r = ep.analyze(ev)
    assert all(c["status"] == "was not moving" for c in r["channels"].values())


def test_no_edge_and_no_data():
    assert ep.analyze(stream("odom", 0, 1, 0.1))["edge"] is None
    r = ep.analyze([(5.0, "e_stop", 1.0)] + stream("odom", 4.0, 4.9, 0.1))
    assert r["channels"]["odom"]["status"] == "no data after the edge"


def test_a_brief_pause_shorter_than_the_hold_does_not_count_as_stopped():
    ev = [(5.0, "e_stop", 1.0)] + stream("odom", 4.0, 5.1, 0.1) + stream("odom", 5.12, 5.3, 0.0) + stream("odom", 5.32, 6.0, 0.1)
    assert ep.analyze(ev)["channels"]["odom"]["status"] == "NEVER"
