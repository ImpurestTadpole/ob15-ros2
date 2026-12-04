"""do_task planning: zones -> stations -> policies, refusals, preflight rules, graph execution (no ROS)."""
import json

import pytest
import yaml

from ob15_mission import do_task
from ob15_mission.graph import load_graph
from ob15_mission.runner import Outcome, execute_graph
from ob15_mission.tasks import amcl_is_poor, plan_task, preflight_problems, registry

PROFILES = {"defaults": {}, "profiles": {"blockpass": {"task": "pass the block", "duration_s": 60, "rollout_args": []},
                                         "tidy": {"task": "tidy up", "duration_s": 30, "rollout_args": []}}}


@pytest.fixture
def files(tmp_path):
    (tmp_path / "stations").mkdir()
    for n in ("tbl", "tbl_predock", "desk", "desk_predock"):
        (tmp_path / "stations" / f"{n}.npz").write_bytes(b"x")
    st = {"stations": [
        {"name": "tbl", "region": "workroom", "policy_profile": "blockpass", "signature": "stations/tbl.npz",
         "predock_signature": "stations/tbl_predock.npz", "predock": {"x": 0.5, "y": 0.35, "yaw_deg": -95.7, "map_id": "wr@abc"}},
        {"name": "desk", "region": "office", "policy_profile": "tidy", "task": "tidy the desk", "duration_s": 45,
         "signature": "stations/desk.npz", "predock": {"x": 2.0, "y": 1.0, "yaw_deg": 0.0}},
        {"name": "desk2", "region": "office", "policy_profile": "tidy", "signature": "stations/desk.npz", "predock": {"x": 3.0, "y": 1.0, "yaw_deg": 0.0}},
        {"name": "untaught", "region": "kitchen", "policy_profile": "tidy"},
    ]}
    (tmp_path / "stations.yaml").write_text(yaml.safe_dump(st))
    (tmp_path / "zones.yaml").write_text(yaml.safe_dump({"zones": [
        {"name": "office", "type": "manipulation", "default_station": ""}, {"name": "kitchen", "type": "navigation_only"},
        {"name": "hall", "type": "passage"}]}))
    return dict(stations_file=tmp_path / "stations.yaml", zones_file=tmp_path / "zones.yaml", profiles=PROFILES)


def test_zone_to_station_to_policy_and_graph_order(files):
    p = plan_task("workroom", **files)
    assert p.ok and p.station == "tbl" and p.policy == "blockpass" and p.duration_s == 60 and p.task_text == "pass the block"
    steps = [(t["id"], t["backend"]) for t in p.graph["subtasks"]]
    assert steps == [("preflight", "preflight"), ("relocalize", "relocalize"), ("go-predock", "nav2"), ("dock", "station"), ("policy", "policy"), ("undock", "undock")]
    load_graph(p.graph)                                                                       # valid, acyclic, chained
    nav = p.graph["subtasks"][2]["params"]
    assert (nav["x"], nav["y"], nav["yaw_deg"]) == (0.5, 0.35, -95.7) and nav["yaw_mode"] == "travel"
    assert p.graph["subtasks"][0]["params"]["predock_map_id"] == "wr@abc"
    assert p.graph["subtasks"][3]["params"] == {"station": "tbl", "undock_on_fail": True, "retries": 1}


def test_station_defaults_and_per_task_overrides(files):
    p = plan_task("office", station="desk", **files)
    assert p.policy == "tidy" and p.task_text == "tidy the desk" and p.duration_s == 45        # the station's own defaults
    p = plan_task("office", station="desk", policy="blockpass", task_text="do it", duration_s=12, **files)
    pol = [t for t in p.graph["subtasks"] if t["backend"] == "policy"][0]["params"]
    assert pol == {"profile": "blockpass", "duration_s": 12.0, "task": "do it"}


def test_optional_steps(files):
    p = plan_task("workroom", relocalize=False, undock=False, return_to="start", **files)
    ids = [t["id"] for t in p.graph["subtasks"]]
    assert "relocalize" not in ids and "undock" not in ids and p.graph["subtasks"][-1]["params"] == {"mission_start": True}
    assert plan_task("workroom", return_to="home", **files).graph["subtasks"][-1]["params"] == {"waypoint": "home"}


@pytest.mark.parametrize("kwargs, text", [
    (dict(zone="nowhere"), "unknown zone"),
    (dict(zone="hall"), "no taught station"),
    (dict(zone="office"), "several stations"),
    (dict(zone="office", station="tbl"), "belongs to zone 'workroom'"),
    (dict(zone="office", station="ghost"), "unknown station"),
    (dict(zone="workroom", policy="nope"), "unknown policy profile"),
    (dict(zone="kitchen"), "no signature"),
])
def test_refusals_say_why(files, kwargs, text):
    p = plan_task(**kwargs, **files)
    assert not p.ok and not p.graph and text in "; ".join(p.reasons)


def test_missing_files_are_reported_together(files, tmp_path):
    (tmp_path / "stations" / "tbl.npz").unlink()
    raw = yaml.safe_load(files["stations_file"].read_text())
    raw["stations"][0].pop("predock")
    raw["stations"][0]["policy_profile"] = ""
    files["stations_file"].write_text(yaml.safe_dump(raw))
    p = plan_task("workroom", **files)
    text = "; ".join(p.reasons)
    assert "signature file" in text and "no predock pose" in text and "no policy_profile" in text      # all of them, not just the first


def test_default_station_picks_one_of_several(files, tmp_path):
    (tmp_path / "zones.yaml").write_text(yaml.safe_dump({"zones": [{"name": "office", "default_station": "desk2"}]}))
    assert plan_task("office", **files).station == "desk2"


def test_zone_file_can_list_stations(files, tmp_path):
    (tmp_path / "zones.yaml").write_text(yaml.safe_dump({"zones": [{"name": "lounge", "stations": ["tbl"]}]}))
    assert plan_task("lounge", **files).station == "tbl"


def test_amcl_confidence():
    def cov(sxy, syaw_deg):
        c = [0.0] * 36
        c[0] = c[7] = sxy ** 2
        c[35] = (syaw_deg * 3.14159265 / 180) ** 2
        return c
    assert amcl_is_poor(cov(0.05, 2))[0] is False
    assert amcl_is_poor(cov(0.5, 2))[0] is True and amcl_is_poor(cov(0.05, 30))[0] is True
    assert amcl_is_poor(None)[0] is True and amcl_is_poor([float("nan")] * 36)[0] is True


GOOD = dict(estop=False, arms_ok=True, nav2=True, tf_map=True, scan_age_s=0.1, cloud_age_s=0.5, map_current="wr@abc", predock_map_id="wr@abc")


def test_preflight_passes_when_everything_is_fine():
    assert preflight_problems(GOOD) == []


@pytest.mark.parametrize("change, text", [
    (dict(estop=True), "E-STOP"), (dict(estop=None), "no /e_stop"),
    (dict(arms_ok=False, arms_why="left_arm_joint_2 off by 0.9 rad"), "arms not stowed: left_arm_joint_2"),
    (dict(nav2=False), "Nav2"), (dict(tf_map=False), "map->base_link"),
    (dict(scan_age_s=None), "/scan is not arriving"), (dict(cloud_age_s=9.0), "depth cloud"),
    (dict(map_current="other@zzz"), "recorded on map wr@abc"), (dict(map_current=None), "cannot tell which map"),
])
def test_preflight_names_each_problem(change, text):
    assert text in "; ".join(preflight_problems({**GOOD, **change}))


def test_untagged_predock_is_allowed_unless_required():
    f = {**GOOD, "predock_map_id": ""}
    assert preflight_problems(f) == []
    assert "no map id" in "; ".join(preflight_problems({**f, "require_map_id": True}))


def test_failed_preflight_stops_everything_before_motion(files):
    p = plan_task("workroom", **files)
    ran = []

    def ex(name, out):
        return lambda task, prog: (ran.append(name), out)[1]
    execs = {b: ex(b, Outcome(True, "ok")) for b in ("nav2", "station", "policy", "undock", "relocalize")}
    execs["preflight"] = ex("preflight", Outcome(False, "preflight", "arms not stowed"))
    rec = execute_graph(p.graph, execs)
    assert not rec.ok and ran == ["preflight"] and rec.failed_subtask == "preflight"
    assert all(s.status == "skipped" for s in rec.subtasks[1:])


def test_a_failed_dock_never_starts_the_policy(files):
    p = plan_task("workroom", **files)
    ran = []

    def ex(name, ok=True):
        return lambda task, prog: (ran.append(name), Outcome(ok, "x"))[1]
    execs = {b: ex(b) for b in ("preflight", "relocalize", "nav2", "policy", "undock")}
    execs["station"] = ex("station", ok=False)
    rec = execute_graph(p.graph, execs)
    assert ran == ["preflight", "relocalize", "nav2", "station"] and "policy" not in ran and not rec.ok


def test_registry_lists_what_can_run(files):
    r = registry(files["stations_file"], files["zones_file"], None, current_map="wr@abc")
    assert {z["name"] for z in r["zones"]} == {"workroom", "office", "kitchen", "hall"}
    assert r["stations"]["tbl"]["predock_map"] == "ok" and r["stations"]["desk"]["predock_map"] == "untagged"
    assert r["stations"]["untaught"]["taught"] is False and r["stations"]["untaught"]["predock"] is False
    assert registry(files["stations_file"], files["zones_file"], None, current_map="x@1")["stations"]["tbl"]["predock_map"] == "mismatch"


def test_cli_dry_run_and_refusal(files, tmp_path, capsys):
    pol = tmp_path / "policies.yaml"
    pol.write_text(yaml.safe_dump(PROFILES))
    base = ["--stations-file", str(files["stations_file"]), "--zones-file", str(files["zones_file"]), "--policies-file", str(pol)]
    do_task.main(["workroom", "--dry-run", "--json", *base])
    out = json.loads(capsys.readouterr().out)
    assert out["ok"] and [s["id"] for s in out["steps"]][:3] == ["preflight", "relocalize", "go-predock"]
    with pytest.raises(SystemExit) as e:
        do_task.main(["hall", "--dry-run", *base])
    assert e.value.code == 2 and "REFUSED" in capsys.readouterr().out
    do_task.main(["--list", "--json", *base])
    assert "tbl" in json.loads(capsys.readouterr().out)["stations"]


def test_travel_yaw_avoids_the_final_turn_only_when_the_station_can_fix_it():
    import math
    from ob15_mission.waypoints import NavPose, travel_yaw
    goal = NavPose("p", 0.0, 1.0, math.radians(-90))                     # predock facing -y (toward the table)
    near = travel_yaw((0.2, 2.5), goal)                                   # coming from above, slightly right: bearing ~ -97 deg
    assert abs(math.degrees(near) - (-97.6)) < 1.0
    assert travel_yaw((3.0, 1.0), goal) == goal.yaw                       # bearing 180 deg is far from -90: keep the wanted heading
    assert travel_yaw((0.0, 1.3), goal) == goal.yaw                       # already within 0.6 m: no tinkering
    assert travel_yaw((1.5, 2.0), goal, max_dev_deg=10.0) == goal.yaw    # deviation 56 deg > limit


# ── skip the Nav2 leg when already at the predock; retry the dock once after a confirmed retreat ──
def test_already_there():
    import math
    from ob15_mission.waypoints import NavPose, already_there
    goal = NavPose("p", 1.0, 2.0, math.radians(-90))
    assert already_there((1.1, 2.1, math.radians(-80)), goal, 0.3, 15)[0]
    assert not already_there((1.4, 2.0, math.radians(-90)), goal, 0.3, 15)[0]          # too far
    assert not already_there((1.0, 2.0, math.radians(-60)), goal, 0.3, 15)[0]          # 30 deg off
    assert already_there((1.0, 2.0, math.radians(270 + 5)), goal, 0.3, 15)[0]          # wraps around +-180


def test_do_task_graph_asks_for_the_skip_and_one_retry(files):
    p = plan_task("workroom", **files)
    nav = [t for t in p.graph["subtasks"] if t["backend"] == "nav2"][0]["params"]
    dock = [t for t in p.graph["subtasks"] if t["backend"] == "station"][0]["params"]
    assert nav["skip_if_within_m"] == 0.30 and nav["skip_if_within_deg"] == 15.0 and dock["retries"] == 1


@pytest.mark.parametrize("reason, data, attempt, retries, ok", [
    ("localization", {}, 1, 1, True),
    ("lateral_error", {"retreat": {"ok": True}}, 1, 1, True),
    ("localization", {}, 2, 1, False),                                      # only one retry
    ("localization", {"retreat": {"ok": False, "reason": "lidar_stop"}}, 1, 1, False),   # the retreat did not confirm: not at the predock
    ("lidar_stop", {}, 1, 1, False), ("camera_stop", {}, 1, 1, False),      # something is in the way
    ("overshoot", {}, 1, 1, False), ("travel_cap", {}, 1, 1, False),        # e-stop reasons
    ("localization", {"estop_latched": True}, 1, 1, False),
    ("no_sensor", {}, 1, 1, False), ("localization", {}, 1, 0, False),
])
def test_dock_retry_rules(reason, data, attempt, retries, ok):
    from ob15_mission.station import should_retry
    assert should_retry(reason, data, attempt, retries, ("travel_cap", "overshoot"))[0] is ok


def test_run_station_retries_once_then_reports_every_attempt():
    pytest.importorskip("rclpy")
    from ob15_mission.mission_node import MissionNode

    class Fake:
        cfg = {"station_estop_reasons": ["travel_cap", "overshoot"]}
        calls = 0

        def __init__(self, outcomes):
            self.outcomes = outcomes

        def get_logger(self):
            import logging
            lg = logging.getLogger("x")
            lg.warning = lg.info
            return lg

        def zero_base(self, s):
            pass

        def _run_station_once(self, task, progress):
            self.calls += 1
            return self.outcomes.pop(0)

    f = Fake([Outcome(False, "localization", "no fixes", {}), Outcome(True, "docked", "ok", {})])
    out = MissionNode.run_station(f, {"params": {"retries": 1}}, lambda p: None)
    assert out.ok and f.calls == 2 and out.data["attempts"][0]["reason"] == "localization"
    f = Fake([Outcome(False, "localization", "a", {}), Outcome(False, "lateral_error", "b", {})])
    out = MissionNode.run_station(f, {"params": {"retries": 1}}, lambda p: None)
    assert not out.ok and f.calls == 2 and [a["reason"] for a in out.data["attempts"]] == ["localization", "lateral_error"]
    f = Fake([Outcome(False, "overshoot", "past", {})])
    assert not MissionNode.run_station(f, {"params": {"retries": 1}}, lambda p: None).ok and f.calls == 1     # e-stop reason: never retried
    f = Fake([Outcome(False, "localization", "a", {})])
    MissionNode.run_station(f, {"params": {}}, lambda p: None)
    assert f.calls == 1                                                                                          # default: no retry
