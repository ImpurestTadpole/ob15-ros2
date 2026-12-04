import math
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
    assert steps == [("preflight", "preflight"), ("relocalize", "relocalize"), ("go-predock", "nav2"), ("relocalize-predock", "relocalize"), ("align-predock", "align"), ("dock", "station"), ("policy", "policy"), ("undock", "undock")]
    load_graph(p.graph)                                                                       # valid, acyclic, chained
    nav = p.graph["subtasks"][2]["params"]
    assert (nav["x"], nav["y"], nav["yaw_deg"]) == (0.5, 0.35, -95.7) and nav["yaw_mode"] == "travel"
    assert p.graph["subtasks"][0]["params"]["predock_map_id"] == "wr@abc"
    assert p.graph["subtasks"][5]["params"] == {"station": "tbl", "undock_on_fail": True, "retries": 1}
    al = p.graph["subtasks"][4]
    assert al["backend"] == "align" and (al["params"]["x"], al["params"]["y"], al["params"]["yaw_deg"]) == (nav["x"], nav["y"], nav["yaw_deg"])
    assert p.graph["subtasks"][3]["params"] == {"only_if_poor": True}                  # a stationary relocalize at the predock (only if AMCL has grown unsure)


def test_station_defaults_and_per_task_overrides(files):
    p = plan_task("office", station="desk", **files)
    assert p.policy == "tidy" and p.task_text == "tidy the desk" and p.duration_s == 45        # the station's own defaults
    p = plan_task("office", station="desk", policy="blockpass", task_text="do it", duration_s=12, **files)
    pol = [t for t in p.graph["subtasks"] if t["backend"] == "policy"][0]["params"]
    assert pol == {"profile": "blockpass", "duration_s": 12.0, "task": "do it"}


def test_optional_steps(files):
    p = plan_task("workroom", relocalize=False, undock=False, return_to="start", **files)
    ids = [t["id"] for t in p.graph["subtasks"]]
    assert "relocalize" not in ids and "relocalize-predock" not in ids and "undock" not in ids and p.graph["subtasks"][-1]["params"] == {"mission_start": True}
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
    execs = {b: ex(b) for b in ("preflight", "relocalize", "nav2", "align", "policy", "undock")}
    execs["station"] = ex("station", ok=False)
    rec = execute_graph(p.graph, execs)
    assert ran == ["preflight", "relocalize", "nav2", "relocalize", "align", "station"] and "policy" not in ran and not rec.ok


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
    assert nav["skip_if_within_m"] == 0.30 and nav["skip_if_within_deg"] == 10.0 and nav["skip_if_lateral_m"] == 0.05 and dock["retries"] == 1


@pytest.mark.parametrize("reason, data, attempt, retries, ok", [
    ("localization", {}, 1, 1, True),
    ("lateral_error", {"retreat": {"ok": True}}, 1, 1, True),
    ("localization", {}, 2, 1, False),                                      # only one retry
    ("localization", {"retreat": {"ok": False, "reason": "lidar_stop"}}, 1, 1, False),   # the retreat did not confirm: not at the predock
    ("turn_blocked", {"retreat": {"ok": True}}, 1, 1, True),                # backing up 0.15 m clears the turn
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


# ── piece 5: panel-drawn zones and "set predock from here" ───────────────────
def test_overlay_zones_replace_base_zones_and_reach_the_planner(files, tmp_path):
    from ob15_mission.tasks import load_zones
    overlay = tmp_path / "overlay.yaml"
    overlay.write_text(yaml.safe_dump({"zones": [{"name": "office", "type": "manipulation", "region_polygon": [[0, 0], [1, 0], [1, 1]], "map_id": "wr@abc"},
                                                  {"name": "garage", "region_polygon": [[0, 0], [2, 0], [2, 2]], "stations": ["tbl"]}]}))
    z = load_zones(files["zones_file"], overlay)
    assert z["office"]["source"] == "overlay" and z["office"]["map_id"] == "wr@abc" and "hall" in z and z["garage"]["stations"] == ["tbl"]
    assert plan_task("garage", zones_overlay=overlay, **files).station == "tbl"                    # an overlay zone can own a station
    assert "garage" not in [q["name"] for q in registry(files["stations_file"], files["zones_file"], None, zones_overlay=None)["zones"]]


def test_set_predock_writes_the_measured_pose_tagged_with_the_map(tmp_path):
    pytest.importorskip("rclpy")
    import math
    from ob15_mission.landmarks import predock_from_measure
    from ob15_mission.mission_node import MissionNode
    from ob15_mission.station import resolve_station
    stations = tmp_path / "stations.yaml"
    stations.write_text(yaml.safe_dump({"stations": [{"name": "tbl", "region": "workroom", "predock_offset": {"x": -0.7, "y": 0.0, "yaw_deg": 0.0},
                                                      "predock": {"x": 9.0, "y": 9.0, "yaw_deg": 0.0, "map_id": "live", "waypoint": "tbl_predock"}}]}))
    wps = tmp_path / "waypoints.yaml"

    class Fake:
        cfg = {"stations_file": str(stations), "waypoints_file": str(wps)}
        _amcl_cov = [0.0] * 36
        here = (0.236, 0.258, math.radians(-95.0))
        mid = "workroom_v2@dbe6f5cae870"

        def robot_pose(self, frame="map"):
            return self.here

        def _current_map_id(self):
            return self.mid

    f = Fake()
    f._amcl_cov[0] = f._amcl_cov[7] = 0.01 ** 2
    f._amcl_cov[35] = math.radians(1.0) ** 2
    rel = (-0.178, -0.057, math.radians(9.1))                             # a measure within 0.30 m of the target
    st = resolve_station("tbl", stations)
    out = MissionNode._set_predock(f, st, rel, 5, 5, {})
    assert out.ok and out.reason == "predock_set" and out.data["previous_predock"]["map_id"] == "live"
    _t, want = predock_from_measure(f.here, rel, (-0.7, 0.0, 0.0))
    got = resolve_station("tbl", stations).predock
    assert abs(got["x"] - want[0]) < 1e-3 and abs(got["y"] - want[1]) < 1e-3 and got["map_id"] == f.mid and got["waypoint"] == "tbl_predock"
    assert yaml.safe_load(wps.read_text())["waypoints"][0]["map_id"] == f.mid                     # the predock waypoint follows
    # an unsure AMCL pose must not be written into the file
    f._amcl_cov[0] = 1.0
    stations_before = stations.read_text()
    bad = MissionNode._set_predock(f, st, rel, 5, 5, {})
    assert not bad.ok and bad.reason == "localization_poor" and stations.read_text() == stations_before
    f._amcl_cov[0] = 0.0001
    f.mid = None
    assert MissionNode._set_predock(f, st, rel, 5, 5, {}).reason == "no_map"
    # far measure (the 2026-12-04 reading at 0.68 m was 16.8 cm off): refused before anything is written
    f.mid = "workroom_v2@dbe6f5cae870"
    before = stations.read_text()
    far = MissionNode._set_predock(f, st, (-0.678, -0.157, math.radians(9.1)), 5, 5, {})
    assert not far.ok and far.reason == "measure_far" and "SET STATION FROM HERE" in far.message and stations.read_text() == before
    # from the working spot: rel = 0, target = the map pose
    here = MissionNode._set_predock(f, st, (0.0, 0.0, 0.0), 1, 1, {}, from_here=True)
    assert here.ok
    got = resolve_station("tbl", stations).predock
    _t, want = predock_from_measure(f.here, (0.0, 0.0, 0.0), (-0.7, 0.0, 0.0))
    assert abs(got["x"] - want[0]) < 1e-3 and abs(got["y"] - want[1]) < 1e-3


def test_from_here_needs_a_fresh_trusted_relocalize():
    pytest.importorskip("rclpy")
    from ob15_mission.mission_node import MissionNode

    class Fake:
        def __init__(self, ok):
            self.ok, self.calls = ok, []

        def _relocalized_recently(self, max_age_s=180.0):
            self.calls.append(max_age_s)
            return self.ok

        def _set_predock(self, st, rel, n_good, n_fix, data, allow_far=False, from_here=False):
            return ("written", rel, from_here)
    f = Fake(False)
    out = MissionNode._station_from_here(f, None, {}, {})
    assert not out.ok and out.reason == "relocalize_first" and f.calls == [60.0]
    assert MissionNode._station_from_here(Fake(True), None, {}, {}) == ("written", (0.0, 0.0, 0.0), True)


def test_set_predock_graph_and_refusal(files, capsys):
    from ob15_mission import set_predock
    g = set_predock.build_graph("tbl")
    load_graph(g)
    assert g["subtasks"][0]["params"] == {"station": "tbl", "measure_only": True, "set_predock": True}
    with pytest.raises(SystemExit) as e:
        set_predock.main(["ghost", "--stations-file", str(files["stations_file"]), "--dry-run"])
    assert "unknown station" in str(e.value)
    set_predock.main(["tbl", "--stations-file", str(files["stations_file"]), "--dry-run"])
    assert "set_predock" in capsys.readouterr().out
    h = set_predock.build_graph("tbl", from_here=True)
    load_graph(h)
    assert [(t["id"], t["backend"]) for t in h["subtasks"]] == [("relocalize", "relocalize"), ("set-station", "station")]
    assert h["subtasks"][0]["params"] == {"only_if_poor": False}                                   # a fresh scan match every time
    assert h["subtasks"][1]["params"] == {"station": "tbl", "from_here": True, "set_predock": True}
    set_predock.main(["tbl", "--from-here", "--stations-file", str(files["stations_file"]), "--dry-run"])
    assert "set_station" in capsys.readouterr().out


def test_already_there_needs_the_lateral_offset_small_too():
    """Robot run 2026-12-05: it skipped Nav2 although 18 cm to the side of the docking line (0.30 m radius was met)."""
    from ob15_mission.waypoints import NavPose, already_there
    goal = NavPose("p", 0.236, 0.258, math.radians(-95))
    here = (0.055, 0.115, math.radians(-93))                  # the pose the robot had
    near, how = already_there(here, goal, 0.30, 10, 0.05)
    assert not near and "sideways" in how
    assert already_there(here, goal, 0.30, 10)[0]                 # without the lateral rule the old test passed
    on_line = (goal.x + 0.15 * math.cos(goal.yaw) + 0.03 * -math.sin(goal.yaw), goal.y + 0.15 * math.sin(goal.yaw) + 0.03 * math.cos(goal.yaw), goal.yaw + 0.05)
    assert already_there(on_line, goal, 0.30, 10, 0.05)[0]        # 15 cm short but on the line
    assert not already_there((goal.x, goal.y, goal.yaw + math.radians(12)), goal, 0.30, 10, 0.05)[0]   # 12 deg off


def test_a_recent_relocalize_vouches_for_a_wide_amcl_until_the_robot_moves():
    from ob15_mission.tasks import reloc_still_valid
    done = (100.0, (1.0, 2.0, 0.5))
    assert reloc_still_valid(done, (1.05, 2.0, 0.55), 130.0)
    assert not reloc_still_valid(done, (1.4, 2.0, 0.5), 130.0)                     # drove 40 cm
    assert not reloc_still_valid(done, (1.0, 2.0, 0.5 + math.radians(20)), 130.0)  # turned 20 deg
    assert not reloc_still_valid(done, (1.0, 2.0, 0.5), 400.0)                     # too old
    assert not reloc_still_valid(None, (1.0, 2.0, 0.5), 130.0) and not reloc_still_valid(done, None, 130.0)


def test_preflight_needs_the_relocalize_service_only_when_the_plan_uses_it():
    assert "/ob15/relocalize is not running" in "; ".join(preflight_problems({**GOOD, "relocalize_needed": True, "relocalize_ok": False}))
    assert "/ob15/relocalize is not running" in "; ".join(preflight_problems({**GOOD, "relocalize_needed": True}))
    assert preflight_problems({**GOOD, "relocalize_needed": True, "relocalize_ok": True}) == []
    assert preflight_problems({**GOOD, "relocalize_needed": False, "relocalize_ok": None}) == []


def test_the_plan_tells_preflight_whether_relocalize_is_needed(files):
    assert plan_task("workroom", **files).graph["subtasks"][0]["params"]["relocalize_needed"] is True
    assert plan_task("workroom", relocalize=False, **files).graph["subtasks"][0]["params"]["relocalize_needed"] is False


def test_no_align_option_and_the_align_step_comes_right_before_the_dock(files):
    p = plan_task("workroom", align=False, **files)
    assert "align-predock" not in [t["id"] for t in p.graph["subtasks"]]
    ids = [t["id"] for t in plan_task("workroom", **files).graph["subtasks"]]
    assert ids.index("align-predock") == ids.index("dock") - 1 and ids.index("align-predock") > ids.index("relocalize-predock")


def test_from_here_refuses_a_target_signature_taught_somewhere_else():
    pytest.importorskip("rclpy")
    from ob15_mission.mission_node import MissionNode

    class Fake:
        def __init__(self, reading):
            self.reading, self.written = reading, []

        def _relocalized_recently(self, max_age_s=180.0):
            return True

        def _signature_reading(self, loc, scfg):
            return self.reading

        def _set_predock(self, st, rel, n_good, n_fix, data, allow_far=False, from_here=False):
            self.written.append(rel)
            return "written"
    f = Fake((0.0, -0.157, 0.0))
    out = MissionNode._station_from_here(f, None, {}, {}, loc=object(), scfg=object())
    assert not out.ok and out.reason == "signature_mismatch" and not f.written and out.data["signature_reading"][1] == -0.157
    assert MissionNode._station_from_here(f, None, {}, {"allow_mismatch": True}, loc=object(), scfg=object()) == "written"
    f = Fake((0.004, 0.01, 0.01))
    assert MissionNode._station_from_here(f, None, {}, {}, loc=object(), scfg=object()) == "written"
    f = Fake(None)                                                          # signature cannot localise from here: written, with a note
    d = {}
    assert MissionNode._station_from_here(f, None, d, {}, loc=object(), scfg=object()) == "written" and "not cross-checked" in d["signature_reading_note"]


# ── task-first: a task names its station, policy, text, duration ─────────────────────────────────────────
from ob15_mission.tasks import load_task_defs, resolve_target   # noqa: E402


@pytest.fixture
def tfiles(files, tmp_path):
    tf = tmp_path / "tasks.yaml"
    tf.write_text(yaml.safe_dump({"tasks": [
        {"name": "pass", "station": "tbl", "policy": "blockpass", "task": "pass it", "duration_s": 20},
        {"name": "pass_long", "station": "tbl", "policy": "blockpass", "return_to": "start"},          # shares the station, text + duration from the profile
        {"name": "tidy_desk", "station": "desk", "policy": "tidy"},
        {"name": "ghost_station", "station": "nowhere", "policy": "tidy"},
        {"name": "ghost_policy", "station": "tbl", "policy": "nope"},
        {"name": "bad name", "station": "tbl", "policy": "tidy"},
        {"name": "no_policy", "station": "tbl"},
    ]}))
    return {**files, "tasks_file": tf}


def test_task_file_is_validated_entry_by_entry(tfiles):
    tasks, bad = load_task_defs(tfiles["tasks_file"])
    assert set(tasks) == {"pass", "pass_long", "tidy_desk", "ghost_station", "ghost_policy"}
    assert any("bad name" in b for b in bad) and any("no_policy" in b and "policy" in b for b in bad)
    assert load_task_defs(None) == ({}, [])


def test_packaged_default_has_the_seed_task_when_the_operator_file_is_missing(tmp_path):
    tasks, bad = load_task_defs(tmp_path / "missing.yaml")
    assert bad == [] and tasks["blockpass"]["station"] == "blockpass_table" and tasks["blockpass"]["policy"] == "blockpass_jepa_smooth"
    assert tasks["blockpass"]["duration_s"] == 60.0 and tasks["blockpass"]["task"]


def test_a_task_plans_the_same_graph_as_its_zone(tfiles):
    byzone = plan_task("workroom", **{k: v for k, v in tfiles.items() if k != "tasks_file"})
    bytask = plan_task(task_name="pass_long", **tfiles)
    assert bytask.ok and bytask.task_name == "pass_long" and bytask.zone == "workroom" and bytask.station == "tbl"
    ids = lambda p: [(t["id"], t["backend"]) for t in p.graph["subtasks"]]   # noqa: E731
    assert ids(bytask)[:8] == ids(byzone)[:8] and ids(bytask)[-1] == ("go-back", "nav2")     # only the return leg is new
    assert bytask.graph["name"].startswith("do_task_pass_long_") and bytask.to_dict()["task_name"] == "pass_long"


def test_a_task_brings_its_policy_text_and_duration_and_a_call_may_override(tfiles):
    p = plan_task(task_name="pass", **tfiles)
    pol = [t for t in p.graph["subtasks"] if t["backend"] == "policy"][0]["params"]
    assert pol == {"profile": "blockpass", "duration_s": 20.0, "task": "pass it"}
    p = plan_task(task_name="pass", duration_s=5, task_text="x", **tfiles)
    assert [t for t in p.graph["subtasks"] if t["backend"] == "policy"][0]["params"] == {"profile": "blockpass", "duration_s": 5.0, "task": "x"}
    p = plan_task(task_name="tidy_desk", **tfiles)                      # nothing in the task: the station's own defaults (then the profile's)
    assert p.task_text == "tidy the desk" and p.duration_s == 45
    p = plan_task(task_name="pass_long", **tfiles)                      # a station without any: the profile's
    assert p.task_text == "pass the block" and p.duration_s == 60


def test_two_tasks_can_share_one_station(tfiles):
    a, b = plan_task(task_name="pass", **tfiles), plan_task(task_name="pass_long", **tfiles)
    assert a.ok and b.ok and a.station == b.station == "tbl" and a.duration_s != b.duration_s


@pytest.mark.parametrize("args,text", [
    (dict(task_name="nope"), "unknown task 'nope'"),
    (dict(task_name="ghost_station"), "station 'nowhere' does not exist"),
    (dict(task_name="ghost_policy"), "nope"),
    (dict(task_name="pass", station="desk"), "runs at station 'tbl'"),
    (dict(task_name="pass", zone="office"), "not zone 'office'"),
    (dict(task_name="pass", current_map="other@123"), "recorded on map wr@abc, but other@123 is loaded"),
    (dict(task_name="no_policy"), "`policy` is required"),
])
def test_task_refusals_say_why(tfiles, args, text):
    zone = args.pop("zone", "")
    p = plan_task(zone, **args, **tfiles)
    assert not p.ok and text in "; ".join(p.reasons) and not p.graph


def test_the_current_map_decides_whether_the_task_may_run(tfiles):
    assert plan_task(task_name="pass", current_map="wr@abc", **tfiles).ok
    assert plan_task(task_name="pass", current_map="renamed@abc", **tfiles).ok         # same map content under another name (same hash)
    untagged = plan_task(task_name="tidy_desk", current_map="wr@abc", **tfiles)         # the desk predock has no map id: allowed, with a note
    assert untagged.ok and any("no map id" in n for n in untagged.notes)
    assert plan_task("workroom", current_map="x@1", **{k: v for k, v in tfiles.items() if k != "tasks_file"}).reasons    # zone runs get the same check


def test_task_name_wins_over_a_zone_of_the_same_name():
    assert resolve_target("pass", {"pass": {}}) == ("task", "pass") and resolve_target("office", {"pass": {}}) == ("zone", "office")


def test_registry_lists_tasks_with_runnable_and_why(tfiles):
    r = registry(tfiles["stations_file"], tfiles["zones_file"], None, current_map="wr@abc", tasks_file=tfiles["tasks_file"])
    rows = {t["name"]: t for t in r["tasks"]}
    assert rows["pass"]["runnable"] and rows["pass"]["reason"] == "" and rows["pass"]["station"] == "tbl" and rows["pass"]["zone"] == "workroom"
    assert rows["pass"]["policy"] == "blockpass" and rows["pass"]["duration_s"] == 20.0 and rows["pass"]["predock_map"] == "ok"
    assert not rows["ghost_station"]["runnable"] and "does not exist" in rows["ghost_station"]["reason"]
    assert r["task_errors"] and r["current_map"] == "wr@abc"
    other = registry(tfiles["stations_file"], tfiles["zones_file"], None, current_map="x@1", tasks_file=tfiles["tasks_file"])
    assert {t["name"]: t for t in other["tasks"]}["pass"]["runnable"] is False and "x@1" in {t["name"]: t for t in other["tasks"]}["pass"]["reason"]


def test_cli_runs_a_task_by_plain_name_or_flag(tfiles, tmp_path, capsys):
    pol = tmp_path / "policies.yaml"
    pol.write_text(yaml.safe_dump(PROFILES))
    base = ["--stations-file", str(tfiles["stations_file"]), "--zones-file", str(tfiles["zones_file"]), "--policies-file", str(pol),
            "--tasks-file", str(tfiles["tasks_file"])]
    for argv in (["pass", "--dry-run", "--json"], ["--task-name", "pass", "--dry-run", "--json"]):
        do_task.main([*argv, *base])
        out = json.loads(capsys.readouterr().out)
        assert out["ok"] and out["task_name"] == "pass" and out["station"] == "tbl" and out["duration_s"] == 20
    do_task.main(["workroom", "--dry-run", "--json", *base])                    # not a task name: a zone, as before
    assert json.loads(capsys.readouterr().out)["task_name"] == ""
    with pytest.raises(SystemExit) as e:
        do_task.main(["--task-name", "nope", "--dry-run", *base])
    assert e.value.code == 2 and "unknown task" in capsys.readouterr().out
    do_task.main(["--list", *base])
    assert "task    pass" in capsys.readouterr().out
