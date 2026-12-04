"""Landmarks tied to maps: map ids, refusing waypoints from another map, re-tagging, re-deriving a predock from a measure."""
import math
import shutil

import numpy as np
import pytest
import yaml
from PIL import Image

from ob15_mission import mapid
from ob15_mission.landmarks import measure_is_usable, predock_from_measure, rederive_predock, retag
from ob15_mission.shape_match import compose
from ob15_mission.station import load_stations, upsert_station
from ob15_mission.waypoints import NavGoalError, NavPose, load_waypoints, resolve_nav_goal, upsert_waypoint


def make_map(d, name="a", fill=0, res=0.05, origin=(0.0, 0.0)):
    img = np.full((20, 30), 254, np.uint8)
    img[5:8, 5:8] = fill
    Image.fromarray(img).save(d / f"{name}.pgm")
    (d / f"{name}.yaml").write_text(yaml.safe_dump({"image": f"{name}.pgm", "resolution": res, "origin": [origin[0], origin[1], 0.0],
                                                     "negate": 0, "occupied_thresh": 0.65, "free_thresh": 0.25}))
    return str(d / f"{name}.yaml")


# ── ids ───────────────────────────────────────────────────────────────────────
def test_map_id_follows_the_content_not_the_name(tmp_path):
    a = mapid.map_id(make_map(tmp_path, "a"))
    other = tmp_path / "moved"
    other.mkdir()
    for ext in ("yaml", "pgm"):
        shutil.copy(tmp_path / f"a.{ext}", other / f"renamed.{ext}")
    meta = yaml.safe_load((other / "renamed.yaml").read_text())
    meta["image"] = "renamed.pgm"
    (other / "renamed.yaml").write_text(yaml.safe_dump(meta))
    b = mapid.map_id(str(other / "renamed.yaml"))
    assert a.startswith("a@") and b.startswith("renamed@") and mapid.sha_of(a) == mapid.sha_of(b)
    assert mapid.check(a, b)[0] == "ok"
    assert mapid.map_id(make_map(tmp_path, "c", fill=100)) != a                 # a different image
    assert mapid.sha_of(mapid.map_id(make_map(tmp_path, "d", origin=(1.0, 0.0)))) != mapid.sha_of(a)   # same image, other origin


def test_check_verdicts(tmp_path):
    a, b = mapid.map_id(make_map(tmp_path, "a")), mapid.map_id(make_map(tmp_path, "b", fill=100))
    assert mapid.check(a, a)[0] == "ok"
    assert mapid.check(a, b)[0] == "mismatch" and "recorded on map" in mapid.check(a, b)[1]
    assert mapid.check("", a)[0] == "untagged" and mapid.check(None, a)[0] == "untagged"
    assert mapid.check(a, None)[0] == "unknown"
    assert mapid.check(mapid.LIVE, a)[0] == "mismatch" and "live" in mapid.check(mapid.LIVE, a)[1]
    assert mapid.check(a, mapid.LIVE)[0] == "mismatch"
    assert mapid.check(mapid.LIVE, mapid.LIVE)[0] == "ok"


# ── waypoints ─────────────────────────────────────────────────────────────────
def test_waypoints_keep_their_map_id_and_a_different_map_is_refused(tmp_path):
    a, b = mapid.map_id(make_map(tmp_path, "a")), mapid.map_id(make_map(tmp_path, "b", fill=100))
    f = tmp_path / "waypoints.yaml"
    upsert_waypoint(f, NavPose("packing", 1.0, 2.0, 0.5, "map", a))
    upsert_waypoint(f, NavPose("old", 3.0, 4.0, 0.0))                           # untagged
    wps = load_waypoints(f)
    assert wps["packing"].map_id == a and wps["old"].map_id == ""
    assert resolve_nav_goal({"waypoint": "packing"}, wps, a, check_map=True).x == 1.0
    with pytest.raises(NavGoalError) as e:
        resolve_nav_goal({"waypoint": "packing"}, wps, b, check_map=True)
    assert e.value.reason == "wrong_map" and "recorded on map" in str(e.value)
    with pytest.raises(NavGoalError):                                            # nothing loaded: cannot verify
        resolve_nav_goal({"waypoint": "packing"}, wps, None, check_map=True)
    # untagged: allowed by default (legacy), refused when require_map_id is on
    assert resolve_nav_goal({"waypoint": "old"}, wps, a, check_map=True).y == 4.0
    with pytest.raises(NavGoalError):
        resolve_nav_goal({"waypoint": "old"}, wps, a, require_map_id=True, check_map=True)
    # explicit poses and the unchecked call keep working exactly as before
    assert resolve_nav_goal({"x": 1, "y": 2}, wps, b, check_map=True).x == 1
    assert resolve_nav_goal({"waypoint": "packing"}, wps).name == "packing"


# ── retag ─────────────────────────────────────────────────────────────────────
def setup_files(tmp_path, a):
    wf, sf = tmp_path / "waypoints.yaml", tmp_path / "stations.yaml"
    upsert_waypoint(wf, NavPose("untagged", 0, 0, 0))
    upsert_waypoint(wf, NavPose("from_live", 1, 1, 0, "map", mapid.LIVE))
    upsert_waypoint(wf, NavPose("kept", 2, 2, 0, "map", a))
    upsert_station(sf, "t1", predock={"x": 1.0, "y": 2.0, "yaw_deg": 0.0, "frame_id": "map"})
    upsert_station(sf, "t2", predock={"waypoint": "p", "x": 1.0, "y": 2.0, "yaw_deg": 0.0, "map_id": mapid.LIVE})
    return wf, sf


def ids_of(wf):
    return {n: w.map_id for n, w in load_waypoints(wf).items()}


def test_retag_only_touches_what_was_asked(tmp_path):
    a = mapid.map_id(make_map(tmp_path, "a"))
    new = "saved@0123456789ab"
    wf, sf = setup_files(tmp_path, a)
    assert len(retag(wf, sf, new, None, dry_run=True)) == 2 and ids_of(wf)["untagged"] == ""      # dry run writes nothing
    retag(wf, sf, new, None)                                                                       # untagged only
    assert ids_of(wf) == {"untagged": new, "from_live": mapid.LIVE, "kept": a}
    assert load_stations(sf)["t1"].predock["map_id"] == new and load_stations(sf)["t2"].predock["map_id"] == mapid.LIVE
    retag(wf, sf, new, "live")
    assert ids_of(wf)["from_live"] == new and load_stations(sf)["t2"].predock["map_id"] == new and ids_of(wf)["kept"] == a
    retag(wf, sf, new, "any")
    assert set(ids_of(wf).values()) == {new}


# ── predock re-derivation ─────────────────────────────────────────────────────
def test_predock_from_measure_round_trips():
    target = (3.0, -1.0, math.radians(35))
    rel = (-0.579, 0.045, math.radians(1.7))                        # the real measure_only result quoted by the ROS session
    robot = compose(target, rel)
    t, pre = predock_from_measure(robot, rel, (-0.70, 0.0, 0.0))
    assert np.allclose(t, target, atol=1e-9)
    assert np.allclose(pre, compose(target, (-0.70, 0.0, 0.0)), atol=1e-9)
    # standing exactly 0.7 m back: the predock is where the robot is
    rel2 = (-0.70, 0.0, 0.0)
    assert np.allclose(predock_from_measure(compose(target, rel2), rel2)[1], compose(target, rel2), atol=1e-9)


def test_rederive_writes_the_station_and_its_waypoint(tmp_path):
    sf, wf = tmp_path / "stations.yaml", tmp_path / "waypoints.yaml"
    upsert_station(sf, "t1", predock={"waypoint": "t1_predock", "x": 9.0, "y": 9.0, "yaw_deg": 0.0}, predock_offset={"x": -0.7, "y": 0.0, "yaw_deg": 0.0})
    target = (2.0, 1.0, math.radians(90))
    rel = (-0.20, 0.02, math.radians(-1.0))
    out = rederive_predock(sf, "t1", compose(target, rel), rel, "new@abcabcabcabc", wf)
    st = load_stations(sf)["t1"]
    exp = compose(target, (-0.70, 0.0, 0.0))
    assert abs(st.predock["x"] - exp[0]) < 6e-4 and abs(st.predock["y"] - exp[1]) < 6e-4
    assert st.predock["map_id"] == "new@abcabcabcabc" and st.predock["waypoint"] == "t1_predock"
    wp = load_waypoints(wf)["t1_predock"]
    assert abs(wp.x - exp[0]) < 6e-4 and wp.map_id == "new@abcabcabcabc" and out["entry"]["frame_id"] == "map"
    before = (st.predock["x"], st.predock["y"])
    rederive_predock(sf, "t1", (0, 0, 0), (-0.1, 0, 0), "x@y", wf, dry_run=True)                  # dry run changes nothing
    assert (load_stations(sf)["t1"].predock["x"], load_stations(sf)["t1"].predock["y"]) == before


def test_a_measure_taken_far_from_the_target_is_refused(tmp_path):
    assert measure_is_usable((-0.20, 0.1, 0.0))[0] and measure_is_usable((0.0, 0.0, 0.0))[0]
    ok, why = measure_is_usable((-0.678, -0.157, 0.1))                      # the 2026-12-04 measure that put the target 16.8 cm off
    assert not ok and "SET STATION FROM HERE" in why
    sf, wf = tmp_path / "stations.yaml", tmp_path / "waypoints.yaml"
    upsert_station(sf, "t1", predock={"x": 9.0, "y": 9.0, "yaw_deg": 0.0}, predock_offset={"x": -0.7, "y": 0.0, "yaw_deg": 0.0})
    with pytest.raises(ValueError, match="unreliable"):
        rederive_predock(sf, "t1", (1, 1, 0), (-0.678, -0.157, 0.1), "m@abcabcabcabc", wf)
    assert load_stations(sf)["t1"].predock["x"] == 9.0                       # nothing was written
    rederive_predock(sf, "t1", (1, 1, 0), (-0.678, -0.157, 0.1), "m@abcabcabcabc", wf, allow_far=True)
    assert load_stations(sf)["t1"].predock["x"] != 9.0


def test_the_target_signature_must_agree_with_the_spot_the_robot_stands_on():
    from ob15_mission.landmarks import predock_consistent, signature_agrees
    assert signature_agrees((0.01, -0.02, math.radians(1.0)))[0]
    ok, why = signature_agrees((0.0, -0.157, 0.0))                     # the 2026-12-04 signature: taught 16 cm to the side
    assert not ok and "taught somewhere else" in why and "Re-teach" in why
    assert not signature_agrees((0.0, 0.0, math.radians(5.0)))[0]
    target = (2.0, 1.0, math.radians(90))
    off = (-0.7, 0.0, 0.0)
    assert predock_consistent(target, off, compose(target, off))[0]
    assert not predock_consistent(target, off, compose(target, (-0.7, 0.16, 0.0)))[0]


def test_rederive_also_records_the_target_pose_in_the_map(tmp_path):
    sf, wf = tmp_path / "stations.yaml", tmp_path / "waypoints.yaml"
    upsert_station(sf, "t1", predock={"x": 9.0, "y": 9.0, "yaw_deg": 0.0}, predock_offset={"x": -0.7, "y": 0.0, "yaw_deg": 0.0})
    rederive_predock(sf, "t1", (1.0, 2.0, math.radians(30)), (0.0, 0.0, 0.0), "wr@abcabcabcabc", wf)
    tm = load_stations(sf)["t1"].target_map
    assert tm["map_id"] == "wr@abcabcabcabc" and abs(tm["x"] - 1.0) < 1e-3 and abs(tm["y"] - 2.0) < 1e-3 and abs(tm["yaw_deg"] - 30.0) < 0.06
    rederive_predock(sf, "t1", (5, 5, 0), (0.0, 0.0, 0.0), "x@y", wf, dry_run=True)
    assert load_stations(sf)["t1"].target_map["x"] == tm["x"]               # dry run writes nothing
