"""Pure-Python tests for the mission core (no ROS needed): python3 -m pytest test -q"""
import math
from pathlib import Path

import pytest
import yaml

from ob15_mission.graph import MissionGraphError, load_graph, order_subtasks
from ob15_mission.profiles import ProfileError, build_run, load_profiles
from ob15_mission.runner import Outcome, StopRequested, execute_graph, run_and_restore
from ob15_mission.waypoints import NavGoalError, NavPose, load_waypoints, resolve_nav_goal, upsert_waypoint

PKG = Path(__file__).resolve().parents[1]


def graph(*subtasks, schema="ob15.taskgraph/v1"):
    return {"schema": schema, "name": "t", "subtasks": list(subtasks)}


def st(i, backend="nav2", deps=(), **params):
    return {"id": i, "backend": backend, "depends_on": list(deps), "params": params}


# ── graph ─────────────────────────────────────────────────────────────────────
def test_ohho_example_graph_loads():
    g = load_graph(graph(st("a"), st("b", deps=["a"]), schema="ohho.taskgraph/v1"))
    assert [t["id"] for t in order_subtasks(g["subtasks"])] == ["a", "b"]


@pytest.mark.parametrize("bad, msg", [
    ({"schema": "x", "subtasks": [st("a")]}, "schema"),
    (graph(), "non-empty"),
    (graph(st("a"), st("a")), "duplicate"),
    (graph(st("a", deps=["zz"])), "unknown id"),
    (graph(st("a", deps=["b"]), st("b", deps=["a"])), "cycle"),
    (graph(st("1bad")), "must match"),
])
def test_graph_rejects(bad, msg):
    with pytest.raises(MissionGraphError, match=msg):
        load_graph(bad)


def test_example_mission_file_is_valid():
    g = load_graph(PKG / "config/missions/example_station_loop.json")
    assert [t["backend"] for t in g["subtasks"]] == ["nav2", "policy", "nav2", "policy", "nav2"]


# ── runner ────────────────────────────────────────────────────────────────────
def test_runs_in_order_and_emits_events():
    calls, events = [], []
    ex = {b: (lambda t, p, b=b: (calls.append(t["id"]), p(0.5), Outcome(True, "ok"))[-1]) for b in ("nav2", "policy")}
    rec = execute_graph(graph(st("go"), st("pick", "policy", ["go"]), st("back", deps=["pick"])), ex, on_event=events.append)
    assert rec.ok and calls == ["go", "pick", "back"]
    statuses = [(e["subtask"], e["status"]) for e in events if "progress" not in e]
    assert statuses[:3] == [("go", "queued"), ("pick", "queued"), ("back", "queued")]
    assert ("pick", "running") in statuses and ("back", "done") in statuses


def test_failure_replans_once_and_skips_rest():
    replans = []
    ex = {"nav2": lambda t, p: Outcome(True, "ok"), "policy": lambda t, p: Outcome(False, "exit_code", "boom")}
    rec = execute_graph(graph(st("go"), st("pick", "policy", ["go"]), st("back", deps=["pick"]), st("home")),
                        ex, on_replan=replans.append)
    assert not rec.ok and rec.failed_subtask == "pick"
    assert [s.status for s in rec.subtasks] == ["done", "failed", "skipped", "skipped"]
    assert len(replans) == 1 and replans[0]["remaining"] == ["back", "home"]


def test_unknown_backend_fails_as_unavailable():
    rec = execute_graph(graph(st("x", "rl_nav")), {})
    assert rec.subtasks[0].status == "failed" and rec.subtasks[0].message == "backend unavailable"


def test_executor_exception_is_a_failure_not_a_crash():
    rec = execute_graph(graph(st("go")), {"nav2": lambda t, p: 1 / 0})
    assert rec.subtasks[0].status == "failed" and rec.subtasks[0].reason == "error"


def test_stop_skips_rest_without_replan():
    replans = []
    rec = execute_graph(graph(st("go"), st("b")),
                        {"nav2": lambda t, p: (_ for _ in ()).throw(StopRequested("x"))}, on_replan=replans.append)
    assert [s.status for s in rec.subtasks] == ["failed", "skipped"] and not replans


def test_restore_runs_on_failure_and_retries_until_confirmed():
    tries = []
    def restore():
        tries.append(1)
        return (len(tries) >= 3, "ok" if len(tries) >= 3 else "not yet")
    rec = run_and_restore(graph(st("go")), {"nav2": lambda t, p: Outcome(False, "aborted")}, restore, retry_delay_s=0)
    assert len(tries) == 3 and rec.restore_confirmed and not rec.ok


def test_restore_runs_on_keyboard_interrupt_then_reraises():
    ran = []
    def boom(t, p):
        raise KeyboardInterrupt
    with pytest.raises(KeyboardInterrupt):
        run_and_restore(graph(st("go")), {"nav2": boom}, lambda: (ran.append(1) or True, "ok"), retry_delay_s=0)
    assert ran


def test_bad_graph_still_restores():
    ran = []
    rec = run_and_restore({"schema": "nope"}, {}, lambda: (ran.append(1) or True, "ok"), retry_delay_s=0)
    assert ran and not rec.ok


# ── waypoints ─────────────────────────────────────────────────────────────────
def test_waypoint_round_trip_and_ohho_format(tmp_path):
    f = tmp_path / "wp.yaml"
    upsert_waypoint(f, NavPose("a", 1.0, 2.0, math.pi / 2))
    upsert_waypoint(f, NavPose("b", -1.0, 0.5, 0.0))
    upsert_waypoint(f, NavPose("a", 3.0, 4.0, 0.0))  # replace
    wps = load_waypoints(f)
    assert set(wps) == {"a", "b"} and wps["a"].x == 3.0
    ohho = {"frame_id": "map", "waypoints": [{"name": "kitchen", "yaw_deg": 180.0, "position": {"x": -1.9, "y": 0.7}}]}
    f.write_text(yaml.safe_dump(ohho))
    k = load_waypoints(f)["kitchen"]
    assert (k.x, k.y) == (-1.9, 0.7) and abs(k.yaw - math.pi) < 1e-9


def test_resolve_nav_goal():
    wps = {"a": NavPose("a", 1, 2, 0)}
    assert resolve_nav_goal({"waypoint": "a"}, wps).x == 1
    p = resolve_nav_goal({"x": 0.2, "y": 1.6, "yaw_deg": -90}, wps)
    assert abs(p.yaw + math.pi / 2) < 1e-9
    with pytest.raises(NavGoalError, match="unknown waypoint"):
        resolve_nav_goal({"waypoint": "zz"}, wps)
    with pytest.raises(NavGoalError):
        resolve_nav_goal({"x": "nan", "y": 0}, wps)


# ── profiles ──────────────────────────────────────────────────────────────────
def test_shipped_profiles_build(monkeypatch):
    monkeypatch.setenv("OB15_POLICY_HOST", "policy.example")
    data = load_profiles(PKG / "config/policies.yaml")
    for name in data["profiles"]:
        run = build_run(data, {"profile": name})
        assert run.argv[:2] == ["bash", "-c"] and run.timeout_s > run.duration_s
    run = build_run(data, {"profile": "blockpass_pi05", "duration_s": 45, "task": "do x"})
    script = run.argv[2]
    assert "--interactive=false" in script and "--duration=45" in script and "'--task=do x'" in script
    assert "--robot.type=ob15_arms" in script and "--return_to_initial_position=true" in script
    assert "unset PYTHONPATH" in script and "cam_check.py tune" in script
    assert "--inference.endpoint=tcp/policy.example:7447" in script and "${" not in script


def test_policy_host_comes_from_the_environment_and_is_never_empty(monkeypatch):
    from ob15_mission.profiles import expand_env
    data = load_profiles(PKG / "config/policies.yaml")
    monkeypatch.delenv("OB15_POLICY_HOST", raising=False)
    with pytest.raises(ProfileError, match="OB15_POLICY_HOST is not set"):
        build_run(data, {"profile": "blockpass_pi05"})
    monkeypatch.setenv("OB15_POLICY_HOST", "")
    with pytest.raises(ProfileError, match="OB15_POLICY_HOST is not set"):
        build_run(data, {"profile": "blockpass_pi05"})
    assert expand_env("tcp/${H}:1", {"H": "h"}) == "tcp/h:1" and expand_env("no refs $H {H}", {}) == "no refs $H {H}"
    assert "10.0." not in (PKG / "config/policies.yaml").read_text()


def test_profile_errors():
    data = load_profiles(PKG / "config/policies.yaml")
    with pytest.raises(ProfileError, match="unknown policy profile"):
        build_run(data, {"profile": "nope"})
    with pytest.raises(ProfileError, match="duration_s"):
        build_run(data, {"profile": "blockpass_pi05", "duration_s": 0})
