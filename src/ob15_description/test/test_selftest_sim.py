"""The runner against a simulated robot (isolated ROS graph, localhost only): a limiter that ramps and gates on the e-stop, a safety monitor with the
latch services, a 4 x 3 m room seen by a lidar, odometry with an adjustable scale error. Takes ~40 s."""
import os

import importlib.util
import math
import pathlib
import sys
import threading
import time

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")
from geometry_msgs.msg import Twist, TransformStamped  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from sensor_msgs.msg import JointState, LaserScan  # noqa: E402
from std_msgs.msg import Bool  # noqa: E402
from std_srvs.srv import SetBool, Trigger  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402

import _ros_isolation as iso  # noqa: E402

iso.force_env(85)                      # own DDS island (before rclpy initialises), see _ros_isolation.py
NS = iso.new_namespace()               # every fake node lives here, every absolute name is remapped under it
NAMES = ["/scan", "/odom", "/odometry/filtered", "/bno055/imu", "/joint_states", "/tf", "/tf_static", "/e_stop", "/cmd_vel", "/cmd_vel_raw",
         "/cmd_vel/teleop_joy", "/amcl_pose", "/camera/camera/depth/color/points", "/camera/camera/depth/color/points_self_filtered",
         "/selftest_safety_monitor/set_estop", "/selftest_safety_monitor/reset_estop", "/selftest_cmd_vel_limiter/get_parameters"]
NODE_KW = dict(namespace=NS, cli_args=iso.remap_args(NS, NAMES))

SCRIPTS = pathlib.Path(__file__).parent.parent / "scripts"
sys.path.insert(0, str(SCRIPTS))
spec = importlib.util.spec_from_file_location("selftest", SCRIPTS / "selftest.py")
st = importlib.util.module_from_spec(spec)
sys.modules["selftest"] = st
spec.loader.exec_module(st)
sc = st.sc
st.LIMITER_NODE, st.SAFETY_NODE = "selftest_cmd_vel_limiter", "selftest_safety_monitor"      # what the tool looks for in these tests

ROOM = (-3.0, 3.0, -2.0, 2.0)          # xmin xmax ymin ymax; the robot starts at (-1, 0) facing +x: the wall is 4 m ahead


class Sim:
    def __init__(self, scale=1.0, yaw_scale=1.0, accel=0.5):
        self.scale, self.yaw_scale, self.accel = scale, yaw_scale, accel
        self.x, self.y, self.th = -1.0, 0.0, 0.0                 # true pose in the room
        self.ox = self.oy = self.oth = 0.0                         # reported odometry (scaled)
        self.v = self.w = 0.0
        self.cmd = (0.0, 0.0)
        self.cmd_t = 0.0
        self.estop = False
        self.limit_log = []
        self.node = Node("selftest_cmd_vel_limiter", **NODE_KW)         # the selftest is told this NAME (--limiter-node); it can never be mistaken for the live cmd_vel_limiter
        for n, v in (("max_linear_vel", 0.3), ("max_angular_vel", 1.0), ("max_linear_accel", accel), ("max_angular_accel", 2.0), ("watchdog_timeout_s", 0.5)):
            self.node.declare_parameter(n, v)
        self.safety = Node("selftest_safety_monitor", **NODE_KW)
        self.safety.create_service(SetBool, "/selftest_safety_monitor/set_estop", self._set)
        self.safety.create_service(Trigger, "/selftest_safety_monitor/reset_estop", self._reset)
        self.node.create_subscription(Twist, "/cmd_vel/teleop_joy", self._raw, 10)    # the selftest's input; the fake limiter stands in for mux + limiter
        self.pub_cmd = self.node.create_publisher(Twist, "/cmd_vel", 10)
        self.pub_odom = self.node.create_publisher(Odometry, "/odom", 10)
        self.pub_scan = self.node.create_publisher(LaserScan, "/scan", 10)
        self.pub_js = self.node.create_publisher(JointState, "/joint_states", 10)
        self.pub_es = self.node.create_publisher(Bool, "/e_stop", 10)
        self.pub_tf = self.node.create_publisher(TFMessage, "/tf", 10)
        self.node.create_timer(0.02, self._step)
        self.node.create_timer(0.1, self._slow)

    def _set(self, req, res):
        self.estop = bool(req.data)
        res.success = True
        return res

    def _reset(self, req, res):
        self.estop = False
        res.success = True
        return res

    def _raw(self, m):
        self.cmd, self.cmd_t = (m.linear.x, m.angular.z), time.monotonic()

    def _step(self):
        dt = 0.02
        vx, wz = self.cmd if time.monotonic() - self.cmd_t < 0.5 and not self.estop else (0.0, 0.0)
        dv = max(-self.accel * dt, min(self.accel * dt, vx - self.v))
        self.v = 0.0 if self.estop else self.v + dv
        self.w = 0.0 if self.estop else wz
        out = Twist()
        out.linear.x, out.angular.z = self.v, self.w
        self.pub_cmd.publish(out)
        self.x += self.v * math.cos(self.th) * dt
        self.y += self.v * math.sin(self.th) * dt
        self.th += self.w * dt
        self.ox += self.scale * self.v * math.cos(self.oth) * dt
        self.oy += self.scale * self.v * math.sin(self.oth) * dt
        self.oth += self.yaw_scale * self.w * dt
        o = Odometry()
        o.header.stamp = self.node.get_clock().now().to_msg()
        o.header.frame_id, o.child_frame_id = "odom", "base_link"
        o.pose.pose.position.x, o.pose.pose.position.y = self.ox, self.oy
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(self.oth / 2), math.cos(self.oth / 2)
        self.pub_odom.publish(o)

    def _slow(self):
        now = self.node.get_clock().now().to_msg()
        tfm = TFMessage()
        for p, c, x, th in (("odom", "base_link", self.ox, self.oth), ("base_link", "laser", 0.1, 0.0)):
            t = TransformStamped()
            t.header.stamp, t.header.frame_id, t.child_frame_id = now, p, c
            t.transform.translation.x = x
            t.transform.rotation.z, t.transform.rotation.w = math.sin(th / 2), math.cos(th / 2)
            if c == "base_link":
                t.transform.translation.y = self.oy
                t.transform.rotation.z, t.transform.rotation.w = math.sin(self.oth / 2), math.cos(self.oth / 2)
            tfm.transforms.append(t)
        self.pub_tf.publish(tfm)
        n = 360
        ang = -math.pi + 2 * math.pi * np.arange(n) / n
        lx, ly = self.x + 0.1 * math.cos(self.th), self.y + 0.1 * math.sin(self.th)
        d = np.stack([np.cos(ang + self.th), np.sin(ang + self.th)], 1)
        with np.errstate(divide="ignore", invalid="ignore"):
            tx = np.where(d[:, 0] > 0, (ROOM[1] - lx) / d[:, 0], (ROOM[0] - lx) / d[:, 0])
            ty = np.where(d[:, 1] > 0, (ROOM[3] - ly) / d[:, 1], (ROOM[2] - ly) / d[:, 1])
        r = np.minimum(tx, ty) + np.random.default_rng(int(time.monotonic() * 1000) % 1000).normal(0, 0.003, n)
        s = LaserScan()
        s.header.stamp, s.header.frame_id = now, "laser"
        s.angle_min, s.angle_max, s.angle_increment = -math.pi, math.pi, 2 * math.pi / n
        s.range_min, s.range_max = 0.05, 12.0
        s.ranges = [float(v) for v in r]
        self.pub_scan.publish(s)
        j = JointState()
        j.header.stamp = now
        j.name = [f"left_arm_joint_{i}" for i in range(1, 6)] + [f"right_arm_joint_{i}" for i in range(1, 6)]
        j.position = list(sc.STOWED_LEFT) + list(sc.STOWED_RIGHT)
        self.pub_js.publish(j)
        self.pub_es.publish(Bool(data=self.estop))


@pytest.fixture()
def world():
    made = []

    def make(**kw):
        rclpy.init()
        iso.refuse_if_live_graph(rclpy, NS)
        sim = Sim(**kw)
        ex = MultiThreadedExecutor(num_threads=3)
        ex.add_node(sim.node)
        ex.add_node(sim.safety)
        th = threading.Thread(target=ex.spin, daemon=True)
        th.start()
        rig = st.Rig(**NODE_KW)
        made.append((sim, ex, rig))
        rig.spin(2.0)
        return sim, rig
    yield make
    for sim, ex, rig in made:
        rig.destroy_node()
        ex.shutdown()
        sim.node.destroy_node()
        sim.safety.destroy_node()
    rclpy.try_shutdown()


def test_read_only_run_on_a_healthy_sim_and_the_roundtrip_restores_the_estop(world):
    sim, rig = world()
    res = {r.id: r for r in st.run_read_only(rig, estop_roundtrip=True)}
    assert res["estop_roundtrip"].status == sc.PASS and sim.estop is False
    assert res["estop_present"].status == sc.PASS
    assert res["limiter"].status == sc.PASS
    assert res["arms"].status == sc.PASS
    assert res["lidar_crop"].status == sc.PASS
    assert res["rate_scan"].status == sc.PASS and res["rate_odom"].status == sc.PASS
    assert res["tf_odom_base_link"].status == sc.PASS


def test_a_latched_estop_is_never_touched_by_the_roundtrip(world):
    sim, rig = world()
    sim.estop = True
    rig.spin(1.0)
    res = {r.id: r for r in st.run_read_only(rig, estop_roundtrip=True)}
    assert res["estop_roundtrip"].status == sc.SKIP and sim.estop is True
    with pytest.raises(st.Refuse):
        st.preconditions(rig)


def test_forward_test_finds_a_wheel_scale_error_against_the_lidar(world):
    sim, rig = world(scale=1.08)                      # the wheels over-report by 8 %: odometry says 8 % more than the robot moved
    r = st.test_fwd(rig, 0.30, 0.10, "linear_scale", "fwd", 0.03, 0.70)
    assert r.status == sc.FAIL, r.detail
    assert "0.9" in r.detail and "effective wheel_radius" in r.detail and "0.041" in r.detail     # 0.045 x ~0.925
    assert 0.30 / 1.08 - 0.02 < -(sim.x + 1.0) * -1 < 0.30 / 1.08 + 0.02


def test_turn_test_sees_a_gyro_free_odometry_yaw_error(world):
    sim, rig = world(yaw_scale=1.05)
    r = st.test_turn90(rig)
    assert r.value is not None and abs(r.value - 90.0 / 1.05) < 2.5, r.detail         # the scan match found the real angle
    assert r.status in (sc.WARN, sc.FAIL) and "true/reported" in r.detail


def test_estop_stop_leaves_it_latched_and_measures_the_distance(world):
    sim, rig = world()
    r = st.test_estop_stop(rig)
    assert r.status in (sc.PASS, sc.WARN) and sim.estop is True and "LATCHED" in r.detail


def test_ramp_and_watchdog_pass_on_a_correct_limiter(world):
    sim, rig = world()
    rs = st.test_ramp(rig)
    assert [r.id for r in rs] == ["ramp", "watchdog"] and all(r.status == sc.PASS for r in rs), [r.detail for r in rs]


def test_motion_refuses_when_the_wall_is_too_close(world):
    sim, rig = world()
    sim.x = 2.3                                       # 0.7 m from the east wall
    rig.spin(1.0)
    out = st.run_motion(rig, ["linear_scale"])
    assert out[0].status == sc.SKIP and "needs at least" in out[0].detail


def test_a_stray_near_return_does_not_stop_a_drive_but_a_wall_does():
    g = st.WallGuard()
    wall = np.array([[0.30, 0.0], [0.31, 0.05], [0.32, -0.05]])
    stray = np.array([[0.16, 0.0], [2.0, 0.0], [2.1, 0.1]])
    assert g.update(1, stray) is None and g.update(2, stray) is None          # a single point is never a wall
    assert g.update(3, wall) is None                                          # one scan with two points: not yet
    assert g.update(3, wall) is None                                          # the same scan again counts once
    assert abs(g.update(4, wall) - 0.30) < 1e-9                               # two consecutive scans: stop
    assert g.update(5, stray) is None                                         # and it clears when the wall is gone


def test_the_sim_and_the_runner_never_use_the_live_names(world):
    """While the sim runs on its island, none of the live topic / service names exists un-namespaced: everything is under the test namespace."""
    sim, rig = world()
    topics = {n for n, _ in rig.get_topic_names_and_types()}
    services = {n for n, _ in rig.get_service_names_and_types()}
    for name in ("/e_stop", "/cmd_vel", "/cmd_vel_raw", "/cmd_vel/teleop_joy", "/scan", "/odom"):
        assert name not in topics, f"{name} exists un-namespaced"
        assert NS + name in topics or name == "/cmd_vel_raw" or name == "/cmd_vel/teleop_joy", f"{NS + name} missing"
    for name in ("/selftest_safety_monitor/set_estop", "/selftest_safety_monitor/reset_estop"):
        assert name not in services and NS + name in services, name
    nodes = {(n, s) for n, s in rig.get_node_names_and_namespaces()}
    assert not nodes & {("safety_monitor", "/"), ("cmd_vel_limiter", "/"), ("selftest_safety_monitor", "/"), ("selftest_cmd_vel_limiter", "/")}
    assert {n for n, _s in nodes} >= {"selftest_safety_monitor", "selftest_cmd_vel_limiter"} and not {n for n, _s in nodes} & {"safety_monitor", "cmd_vel_limiter"}   # the fakes carry the selftest_ names


def test_the_tool_defaults_still_look_for_the_real_node_names_and_the_options_exist():
    src = (SCRIPTS / "selftest.py").read_text()
    assert 'LIMITER_NODE = "cmd_vel_limiter"' in src and 'SAFETY_NODE = "safety_monitor"' in src and "--limiter-node" in src and "--safety-node" in src
    for lit in ('"/safety_monitor/', '"cmd_vel_limiter"'):
        assert src.count(lit) <= (1 if lit == '"cmd_vel_limiter"' else 0), lit      # the only literal left is the default constant
