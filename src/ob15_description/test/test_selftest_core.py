"""Pass/fail rules and measurement maths of the robot self-test (no ROS graph; numpy + scipy)."""
import importlib.util
import json
import math
import pathlib

import numpy as np
import pytest

spec = importlib.util.spec_from_file_location("stc", pathlib.Path(__file__).parent.parent / "scripts" / "selftest_core.py")
stc = importlib.util.module_from_spec(spec)
import sys  # noqa: E402
sys.modules["stc"] = stc            # a dataclass module must be findable by name
spec.loader.exec_module(stc)


# ── a synthetic room, seen from a pose, for the scan maths ───────────────────
def room_points(pose, n=360, seed=0):
    """Base-frame lidar points of a 4 x 3 m room with a pillar and a notch, seen from pose (x, y, yaw)."""
    segs = [((-2, -1.5), (2, -1.5)), ((2, -1.5), (2, 1.5)), ((2, 1.5), (-0.5, 1.5)), ((-0.5, 1.5), (-0.5, 0.8)), ((-0.5, 0.8), (-2, 0.8)),
            ((-2, 0.8), (-2, -1.5)), ((0.6, -0.4), (0.9, -0.4)), ((0.9, -0.4), (0.9, -0.1)), ((0.9, -0.1), (0.6, -0.1)), ((0.6, -0.1), (0.6, -0.4))]
    x0, y0, th = pose
    pts = []
    for k in range(n):
        ang = th + 2 * math.pi * k / n
        d = np.array([math.cos(ang), math.sin(ang)])
        best = None
        for (ax, ay), (bx, by) in segs:
            e = np.array([bx - ax, by - ay])
            den = d[0] * e[1] - d[1] * e[0]
            if abs(den) < 1e-9:
                continue
            w = np.array([ax - x0, ay - y0])
            t = (w[0] * e[1] - w[1] * e[0]) / den
            u = (w[0] * d[1] - w[1] * d[0]) / den
            if t > 0.05 and 0 <= u <= 1 and (best is None or t < best):
                best = t
        if best:
            r = best + np.random.default_rng(seed + k).normal(0, 0.004)
            pts.append((r * math.cos(2 * math.pi * k / n), r * math.sin(2 * math.pi * k / n)))
    return np.array(pts)


@pytest.mark.parametrize("dyaw_deg, move", [(0.0, (0, 0)), (5.0, (0.02, 0)), (-12.0, (0, 0.03)), (90.0, (0.01, -0.01)), (-90.0, (0, 0)), (178.0, (0, 0))])
def test_robot_yaw_change_is_recovered_from_two_scans(dyaw_deg, move):
    a = room_points((0.2, 0.1, 0.3))
    b = room_points((0.2 + move[0], 0.1 + move[1], 0.3 + math.radians(dyaw_deg)), seed=999)
    r = stc.robot_yaw_change(a, b, guess_deg=dyaw_deg * 0.95)               # the gyro's guess is a few percent off
    assert abs(r["yaw_deg"] - dyaw_deg) < 0.6 and r["rms"] < 0.03


def test_a_full_revolution_returns_to_zero_and_residual_is_measured():
    a = room_points((0.0, 0.0, 0.0))
    b = room_points((0.0, 0.0, math.radians(-6.0)), seed=5)                  # the robot ended 6 deg short (CW) of the start
    assert abs(stc.robot_yaw_change(a, b, 0.0)["yaw_deg"] - (-6.0)) < 0.5


def test_front_wall_distance_and_corridor():
    pts = room_points((-1.0, 0.0, 0.0))                                      # facing the east wall 3 m ahead
    assert abs(stc.front_wall_distance(pts) - 3.0) < 0.05
    pts2 = room_points((-0.6, 0.0, 0.0))
    assert abs((stc.front_wall_distance(pts) - stc.front_wall_distance(pts2)) - 0.4) < 0.02
    assert stc.front_wall_distance(np.empty((0, 2))) is None


def test_scan_to_points_uses_the_lidar_mounting_yaw():
    p = stc.scan_to_points(np.array([1.0, 1.0]), 0.0, math.pi / 2, 0.05, 10.0, (0.1, 0.0, math.pi))
    assert np.allclose(p, [[-0.9, 0.0], [0.1, -1.0]], atol=1e-9)


# ── read-only verdicts ────────────────────────────────────────────────────────
def test_rate_checks():
    assert stc.check_rate("a", "t", 10.1, 0.05, 5.0).status == stc.PASS
    assert stc.check_rate("a", "t", 3.5, 0.05, 5.0).status == stc.WARN
    assert stc.check_rate("a", "t", 1.0, 0.05, 5.0).status == stc.FAIL
    assert stc.check_rate("a", "t", 10.0, 9.0, 5.0).status == stc.FAIL                    # it stopped
    assert stc.check_rate("a", "t", None, None, 5.0, required=False).status == stc.SKIP
    assert stc.check_rate("a", "t", None, None, 5.0).status == stc.FAIL


def test_arms_stowed_names_the_joint():
    j = {f"left_arm_joint_{i}": v for i, v in enumerate(stc.STOWED_LEFT, 1)} | {f"right_arm_joint_{i}": v for i, v in enumerate(stc.STOWED_RIGHT, 1)}
    assert stc.check_arms_stowed(j).status == stc.PASS
    j["left_arm_joint_2"] += 0.9
    r = stc.check_arms_stowed(j)
    assert r.status == stc.FAIL and "left_arm_joint_2" in r.detail and "refuse" in r.detail
    assert stc.check_arms_stowed({}).status == stc.SKIP                                  # unknown is not a pass


def test_lidar_crop_front_180():
    n = 360
    ang = np.linspace(-math.pi, math.pi, n, endpoint=False)
    rng = np.full(n, 2.0)
    rng[np.abs(ang) > math.pi / 2] = np.inf                                               # chassis blocks the rear
    st = stc.lidar_front_stats(ang, rng, 0.05, 12.0)
    assert stc.check_lidar_crop(st).status == stc.PASS and st["rear_valid"] == 0.0
    rng2 = rng.copy()
    rng2[np.abs(ang) < 0.8] = np.inf                                                      # the front is cropped away
    assert stc.check_lidar_crop(stc.lidar_front_stats(ang, rng2, 0.05, 12.0)).status in (stc.FAIL, stc.WARN)


def test_tilt_and_gyro():
    assert stc.tilt_from_quat(0, 0, 0, 1) == (0.0, 0.0)
    q = (math.sin(math.radians(5) / 2), 0, 0, math.cos(math.radians(5) / 2))             # 5 deg roll
    roll, pitch = stc.tilt_from_quat(*q)
    assert abs(roll - 5) < 1e-6 and stc.check_tilt(roll, pitch).status == stc.WARN
    assert stc.check_tilt(1, 1).status == stc.PASS and stc.check_tilt(12, 0).status == stc.FAIL
    assert stc.check_gyro_rest(0.0005, 0.001, False).status == stc.PASS and stc.check_gyro_rest(0.02, 0.001, False).status == stc.FAIL
    assert stc.check_gyro_rest(0.0, 0.0, True).status == stc.SKIP


def test_limiter_bypass_is_a_failure():
    ok = stc.check_cmd_vel_chain(["/cmd_vel_limiter"], True, {"max_linear_vel": 0.3, "max_linear_accel": 0.5})
    assert ok.status == stc.PASS
    bad = stc.check_cmd_vel_chain(["/cmd_vel_limiter", "/xbox_teleop"], True, None)
    assert bad.status == stc.FAIL and "xbox_teleop" in bad.value
    assert stc.check_cmd_vel_chain([], False, None).status == stc.FAIL


def test_estop_checks_never_pass_a_left_latch():
    assert stc.check_estop_state(True, False, True, True).status == stc.PASS
    assert stc.check_estop_state(True, True, True, True).status == stc.WARN
    assert stc.check_estop_state(False, None, True, True).status == stc.FAIL
    assert stc.check_estop_roundtrip(True, True, True, True).status == stc.PASS
    assert stc.check_estop_roundtrip(True, True, False, False).status == stc.FAIL and "LEFT LATCHED" in stc.check_estop_roundtrip(True, True, False, False).detail
    assert stc.check_estop_roundtrip(False, False, False, False).status == stc.SKIP       # was latched by someone else: not touched


def test_lifecycle_amcl_load_disk_power_time():
    assert stc.check_lifecycle({"amcl": "active", "bt_navigator": "active"}).status == stc.PASS
    r = stc.check_lifecycle({"amcl": "active", "map_server": None, "x": "inactive"})
    assert r.status == stc.FAIL and "map_server: not running" in r.detail
    assert stc.check_lifecycle_managers({"lifecycle_manager_costmap_filters": False}).status == stc.FAIL
    cov = [0.0] * 36
    cov[0] = cov[7] = 0.01
    cov[35] = math.radians(3) ** 2
    assert stc.check_amcl(cov, "localize").status == stc.PASS and stc.check_amcl(None, "localize").status == stc.FAIL and stc.check_amcl(None, "slam").status == stc.SKIP and stc.check_amcl(None, "unknown").status == stc.SKIP
    cov[0] = 1.0
    assert stc.check_amcl(cov, "localize").status == stc.WARN
    assert stc.check_load(2.0, 6, {"cloud_self_filter": 20.0}).status == stc.PASS
    assert stc.check_load(8.0, 6, {"cloud_self_filter": 205.0}).status == stc.WARN and "cloud_self_filter" in stc.check_load(8.0, 6, {"cloud_self_filter": 205.0}).detail
    assert stc.check_disk(50 * 2**30, 100 * 2**30).status == stc.PASS and stc.check_disk(2 * 2**30, 100 * 2**30).status == stc.FAIL
    assert stc.check_temperature(60).status == stc.PASS and stc.check_temperature(97).status == stc.FAIL and stc.check_temperature(None).status == stc.SKIP
    assert stc.check_dmesg(["[1] usb 1-1: disconnect", "[2] ok"]).status == stc.PASS
    assert stc.check_dmesg(["[1] soctherm: OC ALARM", "[9] throttling", "x"]).status == stc.WARN
    assert stc.check_dmesg(None).status == stc.SKIP
    assert stc.check_time(True, 0.01).status == stc.PASS and stc.check_time(True, 2.0).status == stc.FAIL and stc.check_time(False, 0.0).status == stc.WARN


# ── guided-motion verdicts ───────────────────────────────────────────────────
def test_distance_check_against_the_lidar_and_the_wheel_radius_it_implies():
    ok = stc.check_distance("fwd", "t", 0.10, {"wheel /odom": 0.101, "EKF": 0.100}, 0.100)
    assert ok.status == stc.PASS
    off = stc.check_distance("fwd", "t", 1.5, {"wheel /odom": 1.50, "EKF": 1.50}, 1.38)       # the real robot moved 8 % less than it reports
    assert off.status == stc.FAIL and "0.920" in off.detail
    assert abs(stc.wheel_radius_from_scale(0.050, 1.38 / 1.50) - 0.046) < 1e-6
    assert stc.check_distance("fwd", "t", 0.1, {"EKF": 0.1}, None).status == stc.FAIL


def test_turn_and_spin_truth():
    r = stc.check_turn("t90", "t", 90.0, {"wheel /odom": 94.0, "EKF": 92.5, "gyro": 93.0}, 90.2, 0.01)
    assert r.status in (stc.WARN, stc.FAIL) and "true/reported" in r.detail
    assert stc.check_turn("t90", "t", 90.0, {"EKF": 90.5}, 90.1, 0.01).status == stc.PASS
    assert stc.check_turn("t90", "t", 90.0, {"EKF": 90.5}, None, None).status == stc.FAIL
    assert abs(stc.spin_truth(360.0, -9.0) - 0.975) < 1e-9
    rows = [{"dir": "CCW", "speed": 0.25, "reported": 360.0, "residual": -9.0, "rms": 0.01}, {"dir": "CW", "speed": 0.25, "reported": 360.0, "residual": -10.0, "rms": 0.01},
            {"dir": "CCW", "speed": 0.5, "reported": 360.0, "residual": -8.0, "rms": 0.01}, {"dir": "CW", "speed": 0.5, "reported": 360.0, "residual": -9.5, "rms": 0.01}]
    r = stc.check_spin_truth(rows)
    assert r.status == stc.WARN and "CCW 0.25: 0.975" in r.detail                       # a consistent 2.5 % scale: not 1.000
    rows[1]["residual"] = +10.0                                                          # CW the other way: slip, not scale
    assert "direction or speed dependence" in stc.check_spin_truth(rows).detail
    assert stc.check_spin_truth([]).status == stc.FAIL


def test_ramp_and_watchdog_and_stop():
    ts = np.arange(0, 1.0, 0.033)
    good = [(float(t), min(0.10, 0.5 * float(t))) for t in ts]                           # 0.5 m/s2 up to 0.10
    assert stc.check_ramp(good, 0.10, 0.5).status == stc.PASS
    step = [(float(t), 0.0 if t < 0.2 else 0.10) for t in ts]                            # a jump: no ramp at all
    assert stc.check_ramp(step, 0.10, 0.5).status == stc.FAIL
    assert stc.check_ramp([(0, 0)] * 3, 0.1, 0.5).status == stc.FAIL
    assert stc.check_ramp([(float(t), 0.0) for t in ts], 0.1, 0.5).status != stc.PASS    # gated by the e-stop: never moved
    assert stc.check_watchdog(10.0, 10.6, 0.5).status == stc.PASS and stc.check_watchdog(10.0, None, 0.5).status == stc.FAIL
    odom = [(t / 20, 0.08 * min(t / 20, 1.0), 0.0) for t in range(0, 20)] + [(1.0 + t / 20, 0.08 + 0.005 * min(t, 4) / 4 * 1.0, 0.0) for t in range(0, 20)]
    d, t = stc.stop_distance(odom, 1.0)
    assert d is not None and d < 0.01 and stc.check_stop(d, t, 0.08).status == stc.PASS
    assert stc.check_stop(None, None, 0.08).status == stc.FAIL
    moving = [(i / 20, 0.08 * i / 20, 0.0) for i in range(40)]                           # never stops
    assert stc.stop_distance(moving, 0.5) == (None, None)


def test_table_and_json_roundtrip():
    rs = [stc.check_disk(50 * 2**30, 100 * 2**30), stc.check_rate("scan", "/scan", None, None, 5.0)]
    out = json.loads(stc.to_json(rs, {"host": "x"}))
    assert out["summary"]["ok"] is False and out["summary"]["FAIL"] == 1 and out["results"][0]["id"] == "disk"
    assert "FAIL" in stc.table(rs) and "1 pass" in stc.table(rs)
    assert stc.worst(stc.PASS, stc.WARN) == stc.WARN and stc.worst(stc.PASS, stc.FAIL) == stc.FAIL and stc.worst() == stc.SKIP
