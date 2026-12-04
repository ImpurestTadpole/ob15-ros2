"""The real safety_monitor node: a restart never releases a latched e-stop (skipped when ROS is not available)."""
import os

import pytest

rclpy = pytest.importorskip("rclpy")

import _ros_isolation as iso   # noqa: E402
from robot_safety.estop_state import read_state, write_state   # noqa: E402




@pytest.fixture(scope="module", autouse=True)
def ros():
    iso.force_env(91)                      # own DDS island, see _ros_isolation.py
    rclpy.init()
    iso.refuse_if_live_graph(rclpy, iso.new_namespace())
    yield
    rclpy.shutdown()


def _start(tmp_file, policy="persist", actions=()):
    """A fresh monitor with its parameters overridden; returns (first /e_stop, last /e_stop)."""
    import time

    import rclpy.parameter
    from std_msgs.msg import Bool

    from robot_safety.safety_monitor import SafetyMonitor
    ns = iso.new_namespace()               # unique namespace + topics: no service or topic can be the live robot's
    P = rclpy.parameter.Parameter
    node = SafetyMonitor(namespace=ns, parameter_overrides=[
        P("estop_latch_file", value=tmp_file), P("estop_startup_policy", value=policy), P("require_imu", value=False),
        P("estop_topic", value=iso.topic(ns, "e_stop")), P("cmd_vel_topic", value=iso.topic(ns, "cmd_vel")),
        P("imu_topic", value=iso.topic(ns, "imu")), P("odom_topic", value=iso.topic(ns, "odom")),
        P("self_collision_topic", value=iso.topic(ns, "self_collision"))])
    got = []
    listener = rclpy.create_node("listener", namespace=ns)
    listener.create_subscription(Bool, iso.topic(ns, "e_stop"), lambda m: got.append(m.data), 10)

    def spin(sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)
            rclpy.spin_once(listener, timeout_sec=0.02)
    spin(0.7)
    first = got[0] if got else None
    for a in actions:
        a(node)
        spin(0.5)
    last = got[-1] if got else None
    node.destroy_node()
    listener.destroy_node()
    return first, last


def test_a_restart_never_releases_a_latched_estop(tmp_path):
    from std_srvs.srv import Trigger
    f = str(tmp_path / "latch.json")
    # 1. first ever start: no file -> LATCHED from the very first message, and the file now says so
    assert _start(f)[0] is True and read_state(f)["latched"] is True
    # 2. a deliberate reset clears it and is saved
    first, last = _start(f, actions=[lambda n: n._on_reset_estop(Trigger.Request(), Trigger.Response())])
    assert first is True and last is False and read_state(f)["latched"] is False
    # 3. restart while clear: starts clear (nothing was latched)
    assert _start(f)[0] is False
    # 4. latch it, stop the node, start again: STILL latched (this was the bug), with the original reason kept
    assert _start(f, actions=[lambda n: n._on_trigger_estop(Trigger.Request(), Trigger.Response())])[1] is True
    assert read_state(f) == {**read_state(f), "latched": True, "reason": "trigger_estop service"}
    assert _start(f)[0] is True
    assert read_state(f)["reason"] == "trigger_estop service"                          # not "latched because it was latched because ..."


def test_policies_latched_and_clear_and_a_typo(tmp_path):
    f = str(tmp_path / "latch.json")
    write_state(f, False, "cleared")
    assert _start(f, "latched")[0] is True
    write_state(f, True, "x")
    assert _start(f, "clear")[0] is False
    write_state(f, False, "cleared")
    assert _start(f, "persits")[0] is True


def test_an_unwritable_state_file_does_not_crash_and_a_clear_start_still_works(tmp_path):
    f = str(tmp_path / "file")
    (tmp_path / "file").write_text("x")
    bad = str(tmp_path / "file" / "latch.json")                                       # its parent is a regular file
    first, last = _start(bad)                                                         # no valid state: latched, cannot save, keeps publishing
    assert first is True and last is True
