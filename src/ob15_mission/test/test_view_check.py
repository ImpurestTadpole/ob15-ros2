"""Changed camera view: head angle record/compare, table-height check, per-source inlier counts (no ROS)."""
import math

import numpy as np
import pytest

from ob15_mission.shape_match import ShapeConfig, build_signature, localize
from ob15_mission.station import FixObs, StationConfig, StationPlanner, load_stations, upsert_station
from ob15_mission.view_check import (ViewWatch, compare_head, expected_table_z, head_from_js, table_view_check, taught_head)
from station_scene import Scene, observe

TILT, PAN = -0.530, -0.001
CFG = ShapeConfig()


def _sig(scene, pose=(0.0, 0.0, 0.0), seed=0):
    rng = np.random.default_rng(seed)
    fr = [observe(scene, pose, rng) for _ in range(20)]
    sig, rep = build_signature([f[0] for f in fr], [f[1] for f in fr])
    assert sig is not None, rep.problems
    return sig


# ── head angle ────────────────────────────────────────────────────────────────
def test_head_joints_are_read_only_when_fresh():
    js = {"head_pan_joint": (PAN, 10.0), "head_tilt_joint": (TILT, 10.0), "gantry_axis": (0.0, 5.0), "other": (1.0, 10.0)}
    h = head_from_js(js, now=11.0, max_age_s=2.0)
    assert h == {"head_pan_joint": PAN, "head_tilt_joint": TILT}              # the stale gantry value is dropped, others ignored


def test_the_head_at_the_taught_angle_passes_and_a_changed_tilt_fails_with_a_clear_reason():
    taught = {"head_pan_joint": PAN, "head_tilt_joint": TILT, "gantry_axis": 0.0}
    ok, msg, info = compare_head(taught, {"head_pan_joint": PAN + 0.005, "head_tilt_joint": TILT - 0.01})        # 0.3 deg / 0.6 deg
    assert ok and info["checked"]
    ok, msg, info = compare_head(taught, {"head_pan_joint": PAN, "head_tilt_joint": TILT + math.radians(3.0)})
    assert not ok and msg.startswith("head camera not at the taught angle: tilt ") and "vs" in msg and "-30.4" in msg
    assert info["diff_deg"]["head_tilt_joint"] == pytest.approx(3.0, abs=0.01)
    ok, msg, _ = compare_head(taught, {"head_pan_joint": PAN + math.radians(2.0), "head_tilt_joint": TILT})
    assert not ok and "pan" in msg and "tilt" not in msg


def test_no_feedback_cannot_confirm_the_angle_and_no_record_means_not_checked():
    taught = {"head_pan_joint": PAN, "head_tilt_joint": TILT}
    ok, msg, _ = compare_head(taught, {"head_pan_joint": PAN})
    assert not ok and "head_tilt_joint" in msg
    ok, msg, info = compare_head({}, {"head_tilt_joint": 0.3})
    assert ok and not info["checked"] and "not checked" in msg


def test_taught_head_prefers_stations_yaml_then_the_signature_meta():
    assert taught_head({"head_tilt_joint": -0.5}, {"head": {"head_tilt_joint": -0.1}}) == {"head_tilt_joint": -0.5}
    assert taught_head({}, {"head": {"head_tilt_joint": -0.1, "x": 3}}) == {"head_tilt_joint": -0.1}
    assert taught_head(None, None) == {}


def test_the_head_angle_survives_the_signature_file_and_stations_yaml(tmp_path):
    sig = _sig(Scene())
    sig.meta["head"] = {"head_pan_joint": PAN, "head_tilt_joint": TILT}
    sig.save(tmp_path / "s.npz")
    from ob15_mission.shape_match import Signature
    assert taught_head(None, Signature.load(tmp_path / "s.npz").meta) == {"head_pan_joint": PAN, "head_tilt_joint": TILT}
    f = tmp_path / "stations.yaml"
    upsert_station(f, "t1", signature="stations/t1.npz", head={"head_pan_joint": PAN, "head_tilt_joint": TILT},
                   predock_head={"head_tilt_joint": TILT})
    st = load_stations(f)["t1"]
    assert st.head["head_tilt_joint"] == TILT and st.predock_head["head_tilt_joint"] == TILT
    upsert_station(f, "old")
    assert load_stations(f)["old"].head == {}                                    # an old station without the record still loads


# ── table height in view ──────────────────────────────────────────────────────
def test_expected_table_z_interpolates_by_distance():
    class S:
        def __init__(self, z):
            self.table_z = z
    t, p = S(0.627), S(0.617)
    assert expected_table_z(t, p, 0.0, -0.7) == pytest.approx(0.627)
    assert expected_table_z(t, p, -0.35, -0.7) == pytest.approx(0.622)
    assert expected_table_z(t, p, -0.7, -0.7) == pytest.approx(0.617)
    assert expected_table_z(t, p, -2.0, -0.7) == pytest.approx(0.617)           # clamped
    assert expected_table_z(t, None, -0.35, -0.7) == 0.627


def _view(scene, rel):
    sig_t = _sig(Scene(), (0.0, 0.0, 0.0))
    pose = (rel[0], rel[1], rel[2])
    d = observe(scene, pose, np.random.default_rng(3))[1]
    return table_view_check(d, rel, sig_t, None, (-0.7, 0.0, 0.0), CFG)


def test_the_taught_camera_view_passes_and_a_pitch_offset_is_named():
    ok = _view(Scene(), (-0.50, 0.0, 0.0))
    assert ok["verdict"] == "ok" and abs(ok["diff_m"]) < 0.01
    bad = _view(Scene(cam_pitch_offset_deg=3.0), (-0.50, 0.0, 0.0))
    assert bad["verdict"] == "differs" and abs(bad["diff_m"]) > 0.015, bad


def test_view_watch_needs_consecutive_disagreement_and_ignores_unknown_and_close_up():
    w = ViewWatch(n=3, min_rem_m=0.15)
    diff = {"verdict": "differs", "z": 0.59, "expected": 0.627, "diff_m": -0.037}
    ok = {"verdict": "ok", "z": 0.626, "expected": 0.627, "diff_m": -0.001}
    assert w.update(diff, 0.5) == "" and w.update(diff, 0.5) == ""
    assert w.update({"verdict": "unknown"}, 0.5) == ""                           # no tabletop in view: neither counts nor resets
    msg = w.update(diff, 0.5)
    assert "table height in view differs by 3.7 cm" in msg and "lower" in msg
    w = ViewWatch()
    assert w.update(diff, 0.5) == "" and w.update(ok, 0.5) == "" and w.update(diff, 0.5) == "" and w.update(diff, 0.5) == ""   # reset by an ok
    assert w.update(diff, 0.10) == "" and w.update(diff, 0.10) == ""             # inside 0.15 m the arms hide the tabletop: not evaluated
    assert w.info()["max_abs_diff_m"] == pytest.approx(0.037)


def test_a_pitched_camera_trips_the_watch_while_the_taught_one_never_does():
    sig_t = _sig(Scene())
    for pitch, trips in ((0.0, False), (3.0, True)):
        w, hit = ViewWatch(), ""
        for k in range(5):
            d = observe(Scene(cam_pitch_offset_deg=pitch), (-0.55, 0.0, 0.0), np.random.default_rng(10 + k))[1]
            hit = hit or w.update(table_view_check(d, (-0.55, 0.0, 0.0), sig_t, None, (-0.7, 0.0, 0.0), CFG), 0.55)
        assert bool(hit) is trips, (pitch, hit, w.info())


# ── per-source inlier counts ──────────────────────────────────────────────────
def test_fix_splits_inliers_into_lidar_and_depth_counts():
    sig = _sig(Scene())
    lid, dep = observe(Scene(), (-0.45, 0.0, 0.0), np.random.default_rng(5))
    f = localize(lid, dep, sig, (-0.45, 0.0, 0.0), CFG)
    assert f.n_live_lidar > 0 and f.n_live_depth > 0
    assert f.n_live_lidar + f.n_live_depth == f.n_live
    assert f.n_in_lidar + f.n_in_depth == f.n_inliers
    assert f.n_in_lidar <= f.n_live_lidar and f.n_in_depth <= f.n_live_depth


def test_a_tilted_camera_loses_depth_inliers_but_not_lidar_ones():
    sig = _sig(Scene())
    pose = (-0.30, 0.0, 0.0)
    lid, dep = observe(Scene(), pose, np.random.default_rng(6))
    good = localize(lid, dep, sig, pose, CFG)
    lid2, dep2 = observe(Scene(cam_pitch_offset_deg=4.0), pose, np.random.default_rng(6))
    bad = localize(lid2, dep2, sig, pose, CFG)
    r_good = good.n_in_depth / max(1, good.n_live_depth)
    r_bad = bad.n_in_depth / max(1, bad.n_live_depth)
    assert r_bad < r_good - 0.05, (r_good, r_bad)
    assert bad.n_in_lidar / max(1, bad.n_live_lidar) > 0.8 * good.n_in_lidar / max(1, good.n_live_lidar)


def test_the_fix_log_carries_the_split_counts_and_the_table_height():
    from ob15_mission.shape_match import Fix
    p = StationPlanner(StationConfig(), 0.0)
    fx = Fix((-0.5, 0.0, 0.0), True, [], n_live=300, n_inliers=250, rms_m=0.007, n_live_lidar=100, n_live_depth=200, n_in_lidar=95, n_in_depth=155)
    p._log_fix(FixObs(fx, (0.0, 0.0, 0.0), 1.0, {"z": 0.61, "expected": 0.622, "verdict": "differs"}), "moving", True)
    e = p.fix_log[-1]
    assert e["inl_lidar"] == "95/100" and e["inl_depth"] == "155/200" and e["table_z"] == 0.61 and e["table_z_exp"] == 0.622
    p._log_fix(FixObs(fx, (0.0, 0.0, 0.0), 2.0), "moving", True)
    assert p.fix_log[-1]["table_z"] is None


def test_preflight_lists_the_head_problem():
    from ob15_mission.tasks import preflight_problems
    base = {"estop": False, "arms_ok": True, "nav2": True, "tf_map": True, "scan_age_s": 0.1, "cloud_age_s": 0.1,
            "map_current": None, "predock_map_id": None}
    assert preflight_problems(base) == []
    msg = "head camera not at the taught angle: tilt -27.0 vs -30.4 deg taught (limit 1.5 deg)"
    assert msg in preflight_problems({**base, "head_problem": msg})


def test_pose_to_quaternion_for_the_station_target_topic_and_tf():
    from ob15_mission.view_check import pose_to_xyz_quat
    x, y, z, qx, qy, qz, qw = pose_to_xyz_quat((1.5, -0.2, math.radians(90)))
    assert (x, y, z, qx, qy) == (1.5, -0.2, 0.0, 0.0, 0.0)
    assert qz == pytest.approx(math.sqrt(0.5)) and qw == pytest.approx(math.sqrt(0.5))
    assert pose_to_xyz_quat((0.0, 0.0, 0.0))[5:] == (0.0, 1.0)


def test_the_dock_node_publishes_the_target_pose_and_tf_after_an_accepted_fix():
    rclpy = pytest.importorskip("rclpy")
    from ob15_mission.mission_node import MissionNode
    calls = {"tf": [], "pose": []}

    class Clock:
        def now(self):
            class N:
                def to_msg(self_):
                    from builtin_interfaces.msg import Time
                    return Time()
            return N()

    class Fake:
        def get_clock(self):
            return Clock()
        tf_broadcaster = type("B", (), {"sendTransform": lambda s, t: calls["tf"].append(t)})()
        detected_pub = type("P", (), {"publish": lambda s, m: calls["pose"].append(m)})()
    MissionNode.publish_station_target(Fake(), None, True)
    assert not calls["tf"] and not calls["pose"]                                  # no target yet: nothing published
    MissionNode.publish_station_target(Fake(), (2.0, 1.0, math.radians(90)), False)
    assert len(calls["tf"]) == 1 and not calls["pose"]                            # TF every call, the pose only on an accepted fix
    assert calls["tf"][0].child_frame_id == "station_target" and calls["tf"][0].header.frame_id == "odom"
    MissionNode.publish_station_target(Fake(), (2.0, 1.0, math.radians(90)), True)
    assert len(calls["pose"]) == 1 and calls["pose"][0].header.frame_id == "odom" and calls["pose"][0].pose.position.x == 2.0
