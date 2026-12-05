"""RosBridge against a real (but isolated) rclpy graph: localhost-only, private domain, so it can never reach the robot.
Skipped when rclpy / nav2_msgs are not importable."""
import os

os.environ["ROS_LOCALHOST_ONLY"] = "1"          # must be set before rclpy initialises: never talk to the real robot
os.environ["ROS_DOMAIN_ID"] = "87"

import time

import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("nav2_msgs")
pytest.importorskip("tf2_ros")

from geometry_msgs.msg import Twist                      # noqa: E402
from nav_msgs.msg import OccupancyGrid                   # noqa: E402
from rclpy.executors import SingleThreadedExecutor       # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile       # noqa: E402
from std_msgs.msg import Bool                            # noqa: E402

from robot_web_ui.nav_bridge import NavBridge            # noqa: E402
from robot_web_ui.ros_bridge import DEADMAN_S, RosBridge  # noqa: E402


@pytest.fixture(scope="module")
def world():
    nav = NavBridge()
    if not nav.available:
        pytest.skip(nav.error)
    bridge = RosBridge(nav)
    assert bridge.available, bridge.error
    probe = rclpy.create_node("web_ui_test_probe")
    got = []
    probe.create_subscription(Twist, "/cmd_vel/teleop_foxglove", lambda m: got.append((time.monotonic(), m.linear.x, m.angular.z)), 10)
    wrong = []
    probe.create_subscription(Twist, "/cmd_vel", lambda m: wrong.append(m), 10)
    ex = SingleThreadedExecutor()
    ex.add_node(probe)
    pubs = {
        "map": probe.create_publisher(OccupancyGrid, "/map", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
        "estop": probe.create_publisher(Bool, "/e_stop", 10),
    }

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            ex.spin_once(timeout_sec=0.02)

    yield bridge, got, wrong, pubs, spin, probe
    nav.shutdown()
    probe.destroy_node()


def test_drive_publishes_capped_commands_then_stops_by_itself(world):
    bridge, got, wrong, _p, spin, _n = world
    got.clear()
    ok, _ = bridge.drive(5.0, 0.0, 5.0)             # absurd request
    assert ok
    spin(0.4)
    live = [g for g in got if g[1] != 0.0 or g[2] != 0.0]
    assert live and max(abs(g[1]) for g in live) <= 0.15 + 1e-9 and max(abs(g[2]) for g in live) <= 0.4 + 1e-9
    n_live = len(live)
    spin(DEADMAN_S + 0.6)                           # the browser went quiet
    assert got[-1][1] == 0.0 and got[-1][2] == 0.0  # a zero was published
    spin(0.5)
    tail = [g for g in got if g[0] > time.monotonic() - 0.4]
    assert not tail                                  # and then silence, not a stream of zeros
    assert len(live) >= n_live and not wrong         # never touched /cmd_vel


def test_drive_refused_while_estop_is_latched(world):
    bridge, got, _w, pubs, spin, _n = world
    pubs["estop"].publish(Bool(data=True))
    spin(0.5)
    got.clear()
    ok, msg = bridge.drive(0.1, 0.0, 0.0)
    spin(0.4)
    assert not ok and "e-stop" in msg and not [g for g in got if g[1] != 0.0]
    pubs["estop"].publish(Bool(data=False))
    spin(0.5)


def test_map_is_rendered_and_body_commands_need_unlock(world):
    bridge, _g, _w, pubs, spin, probe = world
    m = OccupancyGrid()
    m.header.frame_id = "map"
    m.info.width, m.info.height, m.info.resolution = 10, 5, 0.05
    m.data = [0] * 25 + [100] * 25
    pubs["map"].publish(m)
    spin(0.6)
    png, meta = bridge.map_png()
    assert png[:4] == b"\x89PNG" and meta["width"] == 10 and abs(meta["resolution"] - 0.05) < 1e-6
    ok, msg = bridge.body_move("lift", {"delta": 0.01}, unlock=False)
    assert not ok and "locked" in msg
    ok, msg = bridge.body_move("lift", {"delta": 0.01}, unlock=True)
    assert not ok and "joint_states" in msg          # unlocked but no feedback: refuses to move blind


def test_goto_without_nav2_reports_why(world):
    bridge, *_ = world
    ok, msg = bridge.goto(1.0, 1.0, 0.0)
    assert not ok and "navigate_to_pose" in msg


def test_map_info_names_the_publisher(world):
    bridge, _g, _w, _p, spin, probe = world
    spin(0.5)
    bridge._map_info_t = 0.0
    info = bridge.map_info()
    assert info["nodes"] == ["web_ui_test_probe"] and info["source"] == "web_ui_test_probe"


def test_readiness_follows_the_real_topics(world):
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu
    bridge, _g, _w, pubs, spin, probe = world
    bridge.profile_fn = lambda: ("bno055", "localize")
    ids_ = lambda need: {i["id"] for i in bridge.not_ready(need)}                 # noqa: E731
    spin(0.3)
    assert {"odom", "ekf", "imu"} <= ids_("drive")                                  # nothing published yet
    odom = probe.create_publisher(Odometry, "/odom", qos_profile_sensor_data)
    ekf = probe.create_publisher(Odometry, "/odometry/filtered", qos_profile_sensor_data)
    imu = probe.create_publisher(Imu, "/bno055/imu", qos_profile_sensor_data)
    end = time.monotonic() + 1.5
    while time.monotonic() < end:                                                   # 25 Hz
        for p, t in ((odom, Odometry), (ekf, Odometry), (imu, Imu)):
            p.publish(t())
        spin(0.04)
    got = ids_("drive")
    assert not ({"odom", "ekf", "imu"} & got)                                       # topics are fresh and fast enough
    assert "tf_odom" in got                                                         # but nobody publishes odom->base_link
    assert "tf_map" in ids_("nav") and "nav2" in ids_("nav")
    spin(1.0)                                                                       # publishers go quiet -> stale again
    assert {"odom", "ekf", "imu"} <= ids_("drive")


def test_initial_pose_is_tracked_from_the_topic_and_forgotten_with_amcl(world):
    from geometry_msgs.msg import PoseWithCovarianceStamped
    bridge, _g, _w, pubs, spin, probe = world
    bridge._initialpose_t, bridge._amcl_seen = None, False
    spin(0.2)
    assert bridge._amcl_state()[0] is False
    pub = probe.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
    spin(0.5)
    m = PoseWithCovarianceStamped()
    m.pose.covariance[0] = m.pose.covariance[7] = 0.04
    pub.publish(m)
    spin(0.5)
    assert bridge._amcl_state()[0] is True                                           # any publisher counts
    bridge._amcl_cov = (0.04, 0.09)
    assert abs(bridge._amcl_state()[1] - 0.3) < 1e-9
    bridge._amcl_seen = True                                                         # AMCL was there, and now there is no /amcl node
    from robot_web_ui import ros_bridge as rb
    old, rb.AMCL_GONE_S = rb.AMCL_GONE_S, 0.2                                       # (the real wait is 5 s: graph lookups can flicker)
    try:
        bridge._amcl_state()
        spin(0.4)
        assert bridge._amcl_state()[0] is False and bridge._amcl_cov is None
    finally:
        rb.AMCL_GONE_S = old


def test_relocalize_reports_a_missing_node(world):
    bridge, *_ = world
    ok, out = bridge.relocalize(timeout=2.0)
    assert not ok and not out["trusted"] and "relocalize" in out["reasons"][0]


def test_save_map_retries_and_reports_each_step(world):
    pytest.importorskip("slam_toolbox")
    from slam_toolbox.srv import SaveMap, SerializePoseGraph
    bridge, _g, _w, _p, spin, probe = world
    calls = {"save": 0, "ser": 0}

    def save(req, resp):
        calls["save"] += 1
        resp.result = 1 if calls["save"] == 1 else 0            # the first attempt times out like slam_toolbox's map_saver
        return resp

    def ser(req, resp):
        calls["ser"] += 1
        resp.result = 0
        return resp
    probe.create_service(SaveMap, "/slam_toolbox/save_map", save)
    probe.create_service(SerializePoseGraph, "/slam_toolbox/serialize_map", ser)
    import threading
    stop = threading.Event()
    t = threading.Thread(target=lambda: [spin(0.05) for _ in iter(stop.is_set, True)], daemon=True)
    t.start()
    try:
        out = bridge.save_map("/tmp/web_ui_test_map", retries=3)
    finally:
        stop.set()
        t.join(2)
    assert out["pgm_yaml"] == "ok" and out["posegraph"] == "ok" and calls == {"save": 2, "ser": 1}


def test_amcl_pose_set_survives_a_missed_initialpose_and_graph_flicker(world):
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from robot_web_ui import ros_bridge as rb
    bridge, _g, _w, _p, spin, probe = world
    names = {"amcl"}
    bridge.node.get_node_names_and_namespaces = lambda: [(n, "/") for n in names]
    bridge._amcl_seen = False
    bridge._initialpose_t = bridge._amcl_cov = bridge._amcl_pose_t = bridge._amcl_first_seen = bridge._amcl_absent_since = None
    assert bridge._amcl_state()[0] is False                                      # AMCL there, nothing set yet
    pub = probe.create_publisher(PoseWithCovarianceStamped, "/amcl_pose", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    spin(0.3)
    pub.publish(PoseWithCovarianceStamped())                                      # AMCL took a pose we never saw as /initialpose
    spin(0.5)
    assert bridge._amcl_state()[0] is True
    names.clear()                                                                 # get_node_names flickers for a moment ...
    assert bridge._amcl_state()[0] is True
    spin(0.2)
    assert bridge._amcl_state()[0] is True
    rb.AMCL_GONE_S, old = 0.3, rb.AMCL_GONE_S                                     # ... but a node that stays away has restarted
    try:
        bridge._amcl_state()
        spin(0.5)
        assert bridge._amcl_state()[0] is False
    finally:
        rb.AMCL_GONE_S = old
