"""xbox_teleop_node publishes only while driving (+ one zero on release): an idle zero stream at twist_mux priority 100 would block Nav2 and docking."""
import importlib.util
import sys
from pathlib import Path

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("geometry_msgs")

spec = importlib.util.spec_from_file_location("xbox_teleop_node_t", Path(__file__).resolve().parents[1] / "scripts" / "xbox_teleop_node.py")
xb = importlib.util.module_from_spec(spec)
sys.modules["xbox_teleop_node_t"] = xb
spec.loader.exec_module(xb)


class Pub:
    def __init__(self):
        self.sent = []

    def publish(self, m):
        self.sent.append((m.linear.x, m.linear.y, m.angular.z))


def node():
    n = object.__new__(xb.XboxTeleopNode) if hasattr(xb, "XboxTeleopNode") else None
    assert n is not None, "class name changed"
    n._cmd_pub, n._moving = Pub(), False
    return n


def tw(x=0.0, y=0.0, z=0.0):
    t = xb.Twist()
    t.linear.x, t.linear.y, t.angular.z = x, y, z
    return t


def test_idle_sticks_publish_nothing_at_all():
    n = node()
    for _ in range(50):
        n._publish_if_driving(tw())
    assert n._cmd_pub.sent == []


def test_driving_publishes_every_tick_and_exactly_one_zero_on_release():
    n = node()
    for _ in range(5):
        n._publish_if_driving(tw(x=0.1))
    n._publish_if_driving(tw())
    for _ in range(20):
        n._publish_if_driving(tw())
    assert n._cmd_pub.sent == [(0.1, 0.0, 0.0)] * 5 + [(0.0, 0.0, 0.0)]


def test_a_turn_only_command_counts_as_driving():
    n = node()
    n._publish_if_driving(tw(z=0.3))
    n._publish_if_driving(tw())
    assert n._cmd_pub.sent == [(0.0, 0.0, 0.3), (0.0, 0.0, 0.0)]
