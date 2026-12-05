"""footprint_pub on a private island: publishes the +1 cm ring as PolygonStamped in base_link, repeatedly (the monitor needs fresh messages)."""
import time
from pathlib import Path

import pytest

rclpy = pytest.importorskip("rclpy")

import _ros_isolation as iso  # noqa: E402
from geometry_msgs.msg import PolygonStamped  # noqa: E402

CFG = Path(__file__).resolve().parents[2] / "ob15_description" / "config" / "collision_monitor.yaml"
pytestmark = pytest.mark.skipif(not CFG.is_file(), reason="ob15_description is not next to robot_safety")


def test_it_publishes_the_ring_repeatedly_in_base_link():
    from robot_safety.footprint_pub import FootprintPub, ring_points
    import yaml
    iso.force_env(94)
    ns = iso.new_namespace()
    rclpy.init()
    try:
        iso.refuse_if_live_graph(rclpy, ns)
        P = rclpy.parameter.Parameter
        pub = FootprintPub(namespace=ns, parameter_overrides=[P("monitor_config", value=str(CFG)), P("topic", value=f"{ns}/fp"), P("hz", value=20.0)])
        t = rclpy.create_node("listen", namespace=ns)
        got = []
        t.create_subscription(PolygonStamped, f"{ns}/fp", got.append, 10)
        ex = rclpy.executors.SingleThreadedExecutor()
        ex.add_node(pub)
        ex.add_node(t)
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            ex.spin_once(timeout_sec=0.05)
        assert len(got) >= 10
        want = ring_points(yaml.safe_load(CFG.read_text()))
        assert got[-1].header.frame_id == "base_link"
        assert [(round(p.x, 4), round(p.y, 4)) for p in got[-1].polygon.points] == [(round(x, 4), round(y, 4)) for x, y in want]
        assert got[-1].header.stamp.sec >= got[0].header.stamp.sec
        ex.shutdown()
        pub.destroy_node()
        t.destroy_node()
    finally:
        rclpy.shutdown()
