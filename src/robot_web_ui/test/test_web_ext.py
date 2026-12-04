"""Tests for the DRIVE / MISSIONS / BODY / SYSTEM extension. No robot: a fake bridge stands in for ROS, and the
RosBridge limit logic is exercised on its pure helpers. Run from the package dir: python3 -m pytest test -q"""
import json
import threading
import time
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer

import numpy as np
import pytest
import yaml

from robot_web_ui import jobs
from robot_web_ui import server as srv
from robot_web_ui.api_ext import Ext
from robot_web_ui.ros_bridge import MAX_REV, MAX_V, MAX_W, RosBridge, grid_to_png, limit_drive


class FakeBridge:
    available = True
    error = ""
    _drive_active = False
    _estop = False

    def __init__(self):
        self.calls = []

    def state(self):
        return {"available": True, "pose": {"x": 1.0, "y": 2.0, "yaw": 0.5}, "map": None, "estop": False, "joints": {}}

    def drive(self, vx, vy, wz, strafe=False):
        self.calls.append(("drive", vx, vy, wz, strafe))
        return True, "ok"

    def goto(self, x, y, yaw):
        self.calls.append(("goto", x, y, yaw))
        return True, "sent"

    def cancel_goal(self):
        return True, "cancel"

    def mission_stop(self):
        self.calls.append(("mission_stop",))
        return True, "stopped"

    def body_move(self, kind, params, unlock):
        self.calls.append(("body", kind, unlock))
        return (unlock, "ok" if unlock else "body controls are locked")

    missing: list = []

    def not_ready(self, need):
        return [i for i in self.missing if need in i["needs"]]

    def readiness(self):
        return []

    def set_initial_pose(self, x, y, yaw):
        self.calls.append(("initialpose", x, y, yaw))
        return True, "published"

    def current_map_pose(self):
        return (1.0, 2.0, 0.5)

    def map_png(self):
        return None


class FakeNav:
    available = False
    error = "no ros"

    def cancel(self):
        return True, ""


@pytest.fixture
def env(tmp_path, monkeypatch):
    from pathlib import Path
    monkeypatch.setattr(srv, "STATIC_DIR", (Path(srv.__file__).parent / "static").resolve())     # source tree, not an installed copy
    monkeypatch.setattr(srv, "publish_estop", lambda state: (True, f"set_estop({state})"))      # never touch ROS from a test
    bridge = FakeBridge()
    ext = Ext(bridge, FakeNav(), token="s3cret", missions_dir=tmp_path)
    handler = srv.make_handler(srv.ProcessManager(tmp_path), tmp_path, FakeNav(), ext, bridge)
    httpd = ThreadingHTTPServer(("127.0.0.1", 0), handler)
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    yield httpd.server_address[1], bridge, ext, tmp_path
    httpd.shutdown()


def call(port, path, body=None, token=None):
    req = urllib.request.Request(f"http://127.0.0.1:{port}{path}", data=None if body is None else json.dumps(body).encode(),
                                 headers={"Content-Type": "application/json", **({"X-Token": token} if token else {})})
    try:
        with urllib.request.urlopen(req, timeout=5) as r:
            return r.status, r.read()
    except urllib.error.HTTPError as e:
        return e.code, e.read()


# ── drive limits ──────────────────────────────────────────────────────────────
def test_drive_is_capped_and_strafe_needs_the_toggle():
    assert limit_drive(5, 5, 5, False) == (MAX_V, 0.0, MAX_W)
    assert limit_drive(-5, 0, -5, False) == (-MAX_REV, 0.0, -MAX_W)
    vx, vy, _ = limit_drive(1, 1, 0, True)
    assert np.hypot(vx, vy) <= MAX_V + 1e-9 and vy > 0
    assert MAX_V == 0.15 and MAX_W == 0.4


def test_png_header_dimensions():
    png = grid_to_png([0, 100, -1, 50] * 6, 4, 6)
    assert png[:8] == b"\x89PNG\r\n\x1a\n" and int.from_bytes(png[16:20], "big") == 4 and int.from_bytes(png[20:24], "big") == 6


def test_stowed_detection():
    j = {f"left_arm_joint_{i}": v for i, v in enumerate([0.27, 1.78, 1.66, 1.25, 0.14], 1)}
    assert RosBridge.stowed(j, 0.5) == {"left": True, "right": False}
    assert RosBridge.stowed(j, 9.0) is None and RosBridge.stowed({}, 0.1) is None


# ── token ─────────────────────────────────────────────────────────────────────
def test_moving_endpoints_need_the_token(env):
    port, bridge, *_ = env
    assert call(port, "/api/drive", {"vx": .1})[0] == 401
    assert call(port, "/api/goto", {"x": 1, "y": 1})[0] == 401
    assert call(port, "/api/mission/run", {"file": "x"})[0] == 401
    assert call(port, "/api/start", {"mode": "teleop"})[0] == 401          # the existing mode launcher is covered too
    assert call(port, "/api/estop", {"state": False})[0] == 401            # clearing is deliberate: needs the token
    assert not bridge.calls
    assert call(port, "/api/drive", {"vx": .1}, token="s3cret")[0] == 200
    assert call(port, "/api/drive", {"vx": .1}, token="wrong")[0] == 401
    assert call(port, "/api/auth")[0] == 200                                # the UI can ask whether a token is needed


def test_estop_latch_is_allowed_without_token(env):
    port, *_ = env
    code, _ = call(port, "/api/estop", {"state": True})
    assert code != 401                                                      # (the ros2 call itself may fail on a PC)


def test_no_token_means_open(tmp_path):
    ext = Ext(FakeBridge(), FakeNav(), token=None, missions_dir=tmp_path)
    assert not ext.needs_token("/api/drive", {}) and ext.check_token(None)


def test_body_commands_are_locked_by_default(env):
    port, bridge, *_ = env
    code, body = call(port, "/api/body", {"kind": "lift", "params": {"delta": .01}}, token="s3cret")
    assert code == 409 and "locked" in json.loads(body)["detail"]


# ── waypoints / stations / missions ───────────────────────────────────────────
def test_waypoint_roundtrip(tmp_path):
    p = tmp_path / "waypoints.yaml"
    jobs.save_waypoint("dock1", 1.23456, -2.0, 1.5707963, p)
    jobs.save_waypoint("dock2", 0.0, 0.0, 0.0, p)
    jobs.save_waypoint("dock1", 3.0, 4.0, 0.0, p)                            # overwrite keeps the others
    wps = {w["name"]: w for w in jobs.read_waypoints(p)}
    assert set(wps) == {"dock1", "dock2"} and wps["dock1"]["x"] == 3.0
    assert yaml.safe_load(p.read_text())["waypoints"][0]["name"] == "dock2"
    assert jobs.delete_waypoint("dock2", p) and not jobs.delete_waypoint("nope", p)
    with pytest.raises(ValueError):
        jobs.save_waypoint("bad name; echo", 0, 0, 0, p)


def test_station_graph_and_teach_command_reject_bad_names():
    g = jobs.build_station_graph("table1", go_predock="table1_predock", measure_only=True, policy_profile="p")
    assert [t["id"] for t in g["subtasks"]] == ["go-predock", "dock"]           # no policy while measuring
    g = jobs.build_station_graph("table1", policy_profile="p", duration_s=30)
    assert [t["backend"] for t in g["subtasks"]] == ["station", "policy"] and g["subtasks"][1]["depends_on"] == ["dock"]
    with pytest.raises(ValueError):
        jobs.build_station_graph("a b")
    with pytest.raises(ValueError):
        jobs.teach_cmd("x;y")
    assert jobs.teach_cmd("t1", predock=True, back=0.7)[-3:] == ["--predock", "--back", "0.700"]


def test_missions_only_run_from_the_missions_dir(env, tmp_path):
    port, bridge, ext, d = env
    (d / "m1.json").write_text(json.dumps({"schema": "ob15.taskgraph/v1", "name": "m1", "subtasks": [{"id": "a", "backend": "wait"}]}))
    assert [m["name"] for m in json.loads(call(port, "/api/missions")[1])["missions"]] == ["m1"]
    outside = tmp_path.parent / "elsewhere.json"
    assert call(port, "/api/mission/run", {"file": str(outside)}, token="s3cret")[0] == 404
    started = []
    ext.mission.start = lambda cmd, cwd=None: started.append(cmd)
    code, _ = call(port, "/api/mission/run", {"file": str(d / "m1.json")}, token="s3cret")
    assert code == 200 and started[0][:4] == ["ros2", "run", "ob15_mission", "mission_runner"]


def test_mission_refused_while_estopped_or_driving(env):
    port, bridge, ext, d = env
    (d / "m1.json").write_text(json.dumps({"schema": "ob15.taskgraph/v1", "name": "m1", "subtasks": []}))
    bridge._estop = True
    assert call(port, "/api/mission/run", {"file": str(d / "m1.json")}, token="s3cret")[0] == 409
    bridge._estop, bridge._drive_active = False, True
    assert call(port, "/api/mission/run", {"file": str(d / "m1.json")}, token="s3cret")[0] == 409


def test_goto_validation(env):
    port, bridge, *_ = env
    assert call(port, "/api/goto", {"x": "nan", "y": 1, "yaw": 0}, token="s3cret")[0] == 400
    assert call(port, "/api/goto", {"x": 1}, token="s3cret")[0] == 400
    assert call(port, "/api/goto", {"waypoint": "missing"}, token="s3cret")[0] == 404
    assert call(port, "/api/goto", {"x": 1, "y": 2, "yaw": 0}, token="s3cret")[0] == 200


def test_job_process_runs_logs_and_stops():
    j = jobs.JobProcess("t")
    j.start(["bash", "-c", "echo hi; sleep 30"])
    time.sleep(0.5)
    assert j.running() and "hi" in j.status()["log"]
    with pytest.raises(RuntimeError):
        j.start(["true"])
    j.stop(timeout_s=3)
    assert not j.running()


def test_system_info_has_load_and_memory():
    s = jobs.system_info()
    assert "load" in s and "mem_used_pct" in s


def test_static_files_are_served_and_wired(env):
    port, *_ = env
    code, body = call(port, "/")
    assert code == 200 and b"ext.js" in body and b'data-tab="drive"' in body
    assert call(port, "/static/ext.js")[0] == 200 and call(port, "/static/ext.css")[0] == 200


def test_stack_commands(tmp_path):
    (tmp_path / "apartment.yaml").write_text("image: a.pgm\n")
    (tmp_path / "room.yaml").write_text("image: r.pgm\n")
    (tmp_path / "keepout_mask.yaml").write_text("image: k.pgm\n")
    maps = jobs.list_stack_maps([str(tmp_path)])
    assert [m["name"] for m in maps] == ["apartment", "room"]                       # filter masks are not maps
    assert jobs.stack_cmd("slam") == ["ros2", "launch", "ob15_description", "nav_bringup.launch.py", "imu_type:=bno055", "map_mode:=slam"]   # bno055 + EKF is the default
    assert "imu_type:=icm20948" in jobs.stack_cmd("slam", imu="icm20948")
    with pytest.raises(ValueError):
        jobs.stack_cmd("slam", imu="bogus")
    # only robot_zones maps line up with the costmap masks; an apartment.yaml anywhere else (the old RTAB-Map export
    # in ~/ros_maps) must turn them off
    c = jobs.stack_cmd("localize", str(tmp_path / "apartment.yaml"), maps)
    assert "map_mode:=localize" in c and "use_costmap_filters:=false" in c
    rz = tmp_path / "robot_zones" / "maps"
    rz.mkdir(parents=True)
    (rz / "apartment_lidar.yaml").write_text("image: l.pgm")
    zmaps = jobs.list_stack_maps([str(rz)])
    assert "use_costmap_filters:=false" not in jobs.stack_cmd("localize", str(rz / "apartment_lidar.yaml"), zmaps)
    assert "use_costmap_filters:=false" in jobs.stack_cmd("localize", str(tmp_path / "room.yaml"), maps)
    with pytest.raises(ValueError):
        jobs.stack_cmd("localize", "/not/a/saved/map.yaml", maps)
    with pytest.raises(ValueError):
        jobs.stack_cmd("bogus")


def test_stack_start_is_refused_when_one_is_already_running_elsewhere(env):
    port, bridge, ext, d = env
    ext._stack_external = lambda: ["/bt_navigator", "/slam_toolbox"]
    code, body = call(port, "/api/stack/start", {"mode": "slam"}, token="s3cret")
    assert code == 409 and "already running" in json.loads(body)["error"]
    code, _ = call(port, "/api/stack/stop", {}, token="s3cret")
    assert code == 409                                                               # never stops what it did not start


# ── readiness gate ────────────────────────────────────────────────────────────
from robot_web_ui import readiness as rd


def good(**kw):
    base = dict(imu="bno055", map_mode="localize", odom_age=0.05, ekf_age=0.05, ekf_hz=30.0, imu_age=0.05, tf_odom_age=0.05,
                tf_map_ok=True, nav_ready=True, estop_present=True, estop_latched=False)
    base.update(kw)
    return rd.Snapshot(**base)


def ids(snap, need):
    return {i["id"] for i in rd.missing(rd.evaluate(snap), need)}


def test_everything_good_is_ready_for_every_kind_of_motion():
    items = rd.evaluate(good())
    assert all(not rd.missing(items, n) for n in ("drive", "nav", "mission"))


def test_each_failure_blocks_the_right_things():
    assert ids(good(ekf_age=None, ekf_hz=0.0), "drive") == {"ekf"}
    assert ids(good(ekf_hz=4.0), "drive") == {"ekf"}                              # alive but too slow
    assert ids(good(ekf_age=0.8), "drive") == {"ekf"}                             # stale
    assert ids(good(odom_age=2.0), "drive") == {"odom"}
    assert ids(good(imu_age=None), "drive") == {"imu"}
    assert ids(good(tf_odom_age=0.5), "drive") == {"tf_odom"}                     # transform too old
    assert ids(good(tf_odom_age=None), "drive") == {"tf_odom"}
    assert ids(good(estop_present=False), "drive") == {"estop_up"}
    assert ids(good(estop_latched=True), "drive") == {"estop_clear"}
    assert ids(good(estop_latched=None), "drive") == {"estop_clear"}              # unknown is not clear
    # localization and Nav2 only matter for navigation / missions, not for manual drive or setting the initial pose
    assert ids(good(tf_map_ok=False), "drive") == set() and ids(good(tf_map_ok=False), "nav") == {"tf_map"}
    assert ids(good(nav_ready=False), "drive") == set() and ids(good(nav_ready=False), "mission") == {"nav2"}


def test_messages_tell_the_operator_what_to_do():
    msgs = {i["id"]: i["detail"] for i in rd.missing(rd.evaluate(good(ekf_age=None, ekf_hz=0, tf_map_ok=False)), "nav")}
    assert msgs["ekf"] == "EKF: no /odometry/filtered" and "initial pose" in msgs["tf_map"]
    assert "slam" in rd.evaluate(good(map_mode="slam", tf_map_ok=False))[-2]["detail"].lower()


def test_without_an_imu_there_is_no_ekf_requirement_but_odometry_still_is():
    s = good(imu="none", ekf_age=None, ekf_hz=0.0, imu_age=None)
    assert ids(s, "drive") == set()
    ekf = [i for i in rd.evaluate(s) if i["id"] == "ekf"][0]
    assert ekf["ok"] and not ekf["required"] and "wheel odometry only" in ekf["detail"]
    assert ids(good(imu="none", odom_age=None), "drive") == {"odom"}


def test_startup_state_machine():
    bad = rd.evaluate(good(ekf_age=None, ekf_hz=0))
    assert rd.startup_state(bad, 20, True)["state"] == "starting" and rd.startup_state(bad, 20, True)["waiting"]
    assert rd.startup_state(bad, 95, True)["state"] == "timeout"
    assert rd.startup_state(rd.evaluate(good()), 30, True)["state"] == "ready"
    assert rd.startup_state(bad, None, False)["state"] == "idle"


def test_profile_parsing_and_guess():
    assert rd.profile_from_cmd("ros2 launch x nav_bringup.launch.py imu_type:=none map_mode:=slam") == ("none", "slam")
    assert rd.profile_from_cmd("ros2 run foo") == (None, None)
    assert rd.profile_from_nodes({"/amcl", "/ekf_filter_node"}, False) == ("bno055", "localize")
    assert rd.profile_from_nodes({"/slam_toolbox"}, False) == ("none", "slam")


def test_rate_estimator():
    r = rd.Rate()
    for i in range(30):
        r.add(100.0 + i * 0.05)                       # 20 Hz
    assert abs(r.hz(101.5) - 20.0) < 1.0 and r.age(101.6) < 0.2
    assert r.hz(110.0) == 0.0 and rd.Rate().age(5.0) is None


def not_ready_item(id_="ekf", needs=("drive", "nav", "mission")):
    return {"id": id_, "label": id_, "ok": False, "required": True, "detail": "EKF: no /odometry/filtered", "needs": list(needs)}


def test_motion_endpoints_return_409_until_ready(env):
    port, bridge, ext, d = env
    (d / "m1.json").write_text(json.dumps({"schema": "ob15.taskgraph/v1", "name": "m1", "subtasks": []}))
    bridge.missing = [not_ready_item()]
    for path, body in (("/api/drive", {"vx": 0.1}), ("/api/goto", {"x": 1, "y": 2, "yaw": 0}),
                       ("/api/mission/run", {"file": str(d / "m1.json")}), ("/api/stations/run", {"station": "t1"}),
                       ("/api/initialpose", {"x": 1, "y": 2, "yaw": 0})):
        code, raw = call(port, path, body, token="s3cret")
        assert code == 409 and "EKF: no /odometry/filtered" in json.loads(raw)["error"], path
    assert not [c for c in bridge.calls if c[0] in ("goto",) or (c[0] == "drive" and c[1] != 0.0)]
    # a stop command is never blocked, and readiness lost mid-drive sends a zero
    assert call(port, "/api/drive", {"vx": 0.0, "vy": 0.0, "wz": 0.0}, token="s3cret")[0] == 200
    assert ("drive", 0.0, 0.0, 0.0, False) in bridge.calls
    # cancelling goals and stopping missions are never gated
    assert call(port, "/api/goto/cancel", {}, token="s3cret")[0] == 200
    assert call(port, "/api/mission/stop", {}, token="s3cret")[0] == 200
    # once ready, the same requests go through
    bridge.missing = []
    assert call(port, "/api/drive", {"vx": 0.1}, token="s3cret")[0] == 200
    assert call(port, "/api/goto", {"x": 1, "y": 2, "yaw": 0}, token="s3cret")[0] == 200


def test_only_the_needed_items_block_each_endpoint(env):
    port, bridge, *_ = env
    bridge.missing = [not_ready_item("tf_map", ("nav", "mission"))]             # AMCL has no pose yet
    assert call(port, "/api/drive", {"vx": 0.1}, token="s3cret")[0] == 200       # manual drive is fine
    assert call(port, "/api/initialpose", {"x": 1, "y": 2, "yaw": 0}, token="s3cret")[0] == 200   # setting it is how AMCL gets ready
    assert call(port, "/api/goto", {"x": 1, "y": 2, "yaw": 0}, token="s3cret")[0] == 409


def test_readiness_never_touches_the_estop(env):
    port, bridge, ext, d = env
    bridge.missing = [not_ready_item("estop_clear")]
    assert call(port, "/api/drive", {"vx": 0.1}, token="s3cret")[0] == 409
    assert not [c for c in bridge.calls if "estop" in str(c)]
