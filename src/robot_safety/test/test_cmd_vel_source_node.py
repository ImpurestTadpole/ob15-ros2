"""The real cmd_vel_source node on a private island, in its own namespace with every topic under a private prefix (see _ros_isolation.py)."""
import json
import os
import threading
import time
from pathlib import Path

import pytest

rclpy = pytest.importorskip("rclpy")

import _ros_isolation as iso  # noqa: E402
from geometry_msgs.msg import Twist  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from std_msgs.msg import Bool, String  # noqa: E402

CFG = Path(__file__).resolve().parents[2] / "ob15_description" / "config" / "twist_mux.yaml"
pytestmark = pytest.mark.skipif(not CFG.is_file(), reason="ob15_description is not next to robot_safety")


@pytest.fixture(scope="module", autouse=True)
def ros():
    iso.force_env(93)
    rclpy.init()
    iso.refuse_if_live_graph(rclpy, iso.new_namespace())
    yield
    rclpy.shutdown()


def test_the_node_reports_unknown_then_the_winner_then_the_estop():
    from robot_safety.cmd_vel_source import CmdVelSource
    ns = iso.new_namespace()
    P = rclpy.parameter.Parameter
    node = CmdVelSource(namespace=ns, parameter_overrides=[P("mux_config", value=str(CFG)), P("topic_prefix", value=ns), P("publish_hz", value=20.0)])
    t = rclpy.create_node("fakes", namespace=ns)
    pubs = {n: t.create_publisher(Twist, f"{ns}/cmd_vel/{n}", 10) for n in ("nav", "teleop_joy", "dock")}
    es = t.create_publisher(Bool, f"{ns}/e_stop", 10)
    got: list[dict] = []
    t.create_subscription(String, f"{ns}/ob15/cmd_vel_source", lambda m: got.append(json.loads(m.data)), QoSProfile(
        depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
    ex = rclpy.executors.MultiThreadedExecutor(4)
    ex.add_node(node)
    ex.add_node(t)
    threading.Thread(target=ex.spin, daemon=True).start()

    def run(sec, sources, estop=None):
        end = time.monotonic() + sec
        got.clear()
        while time.monotonic() < end:
            for n, vx in sources.items():
                m = Twist()
                m.linear.x = vx
                pubs[n].publish(m)
            if estop is not None:
                es.publish(Bool(data=estop))
            time.sleep(0.05)
        return got[-1] if got else None

    r = run(1.0, {"nav": 0.1})
    assert r["source"] == "unknown" and r["passes"] is False                     # /e_stop never heard: fail closed
    r = run(1.0, {"nav": 0.1}, estop=False)
    assert r["source"] == "nav" and r["moving"] and r["passes"]
    r = run(1.0, {"nav": 0.1, "dock": 0.2, "teleop_joy": 0.3}, estop=False)
    assert r["source"] == "teleop_joy" and r["fresh"][0] == "teleop_joy"
    r = run(1.0, {"nav": 0.1, "teleop_joy": 0.3}, estop=True)
    assert r["source"] == "e_stop" and r["passes"] is False
    r = run(1.0, {"nav": 0.1}, estop=False)
    assert r["source"] == "nav"
    ex.shutdown()
    node.destroy_node()
    t.destroy_node()


def test_the_footprint_flag_follows_the_footprint_publisher():
    from geometry_msgs.msg import PolygonStamped
    from robot_safety.cmd_vel_source import CmdVelSource
    ns = iso.new_namespace()
    P = rclpy.parameter.Parameter
    node = CmdVelSource(namespace=ns, parameter_overrides=[P("mux_config", value=str(CFG)), P("topic_prefix", value=ns), P("publish_hz", value=20.0), P("watch_footprint", value=True)])
    t = rclpy.create_node("fakes", namespace=ns)
    fp = t.create_publisher(PolygonStamped, f"{ns}/ob15/collision_footprint", 10)
    got: list[dict] = []
    t.create_subscription(String, f"{ns}/ob15/cmd_vel_source", lambda m: got.append(json.loads(m.data)), QoSProfile(
        depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
    ex = rclpy.executors.MultiThreadedExecutor(4)
    ex.add_node(node)
    ex.add_node(t)
    threading.Thread(target=ex.spin, daemon=True).start()
    node.fp_watch.grace_s, node.fp_watch.stale_s = 0.5, 0.6                     # shorter than the production values so the test stays quick
    end = time.monotonic() + 1.2
    while time.monotonic() < end:                                               # publisher alive
        fp.publish(PolygonStamped())
        time.sleep(0.1)
    assert got and got[-1]["footprint_ok"] is True
    time.sleep(1.2)                                                            # publisher dead
    assert got[-1]["footprint_ok"] is False
    end = time.monotonic() + 0.8
    while time.monotonic() < end:                                               # respawned
        fp.publish(PolygonStamped())
        time.sleep(0.1)
    assert got[-1]["footprint_ok"] is True
    ex.shutdown()
    node.destroy_node()
    t.destroy_node()


def test_the_footprint_flag_is_null_when_not_watched():
    from robot_safety.cmd_vel_source import CmdVelSource
    ns = iso.new_namespace()
    P = rclpy.parameter.Parameter
    node = CmdVelSource(namespace=ns, parameter_overrides=[P("mux_config", value=str(CFG)), P("topic_prefix", value=ns), P("publish_hz", value=20.0)])
    t = rclpy.create_node("fakes", namespace=ns)
    got: list[dict] = []
    t.create_subscription(String, f"{ns}/ob15/cmd_vel_source", lambda m: got.append(json.loads(m.data)), QoSProfile(
        depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
    ex = rclpy.executors.MultiThreadedExecutor(4)
    ex.add_node(node)
    ex.add_node(t)
    threading.Thread(target=ex.spin, daemon=True).start()
    time.sleep(0.6)
    assert got and got[-1]["footprint_ok"] is None
    ex.shutdown()
    node.destroy_node()
    t.destroy_node()
