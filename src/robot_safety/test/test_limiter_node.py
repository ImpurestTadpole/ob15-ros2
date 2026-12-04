"""The real cmd_vel_limiter node: stopped while the e-stop is unknown or silent, moving only on a fresh /e_stop = false (skipped when ROS is not available)."""
import os
import threading
import time

import pytest

rclpy = pytest.importorskip("rclpy")

from geometry_msgs.msg import Twist  # noqa: E402
from std_msgs.msg import Bool  # noqa: E402

import _ros_isolation as iso  # noqa: E402


@pytest.fixture(scope="module", autouse=True)
def ros():
    iso.force_env(92)                      # own DDS island, see _ros_isolation.py
    rclpy.init()
    iso.refuse_if_live_graph(rclpy, iso.new_namespace())
    yield
    rclpy.shutdown()


def test_unknown_then_clear_then_silent_then_latched():
    import rclpy.executors
    import rclpy.parameter

    from robot_safety.cmd_vel_limiter import CmdVelLimiter
    ns = iso.new_namespace()               # unique namespace + topics: nothing here can be the live limiter, /e_stop or /cmd_vel
    P = rclpy.parameter.Parameter
    lim = CmdVelLimiter(namespace=ns, parameter_overrides=[
        P("estop_timeout_s", value=0.6), P("max_linear_accel", value=100.0), P("watchdog_timeout_s", value=5.0),
        P("input_topic", value=iso.topic(ns, "cmd_vel_raw")), P("output_topic", value=iso.topic(ns, "cmd_vel")),
        P("estop_topic", value=iso.topic(ns, "e_stop"))])
    t = rclpy.create_node("fakes", namespace=ns)
    cmd = t.create_publisher(Twist, iso.topic(ns, "cmd_vel_raw"), 10)
    es = t.create_publisher(Bool, iso.topic(ns, "e_stop"), 10)
    out: list[float] = []
    t.create_subscription(Twist, iso.topic(ns, "cmd_vel"), lambda m: out.append(m.linear.x), 10)
    ex = rclpy.executors.MultiThreadedExecutor(4)
    ex.add_node(lim)
    ex.add_node(t)
    threading.Thread(target=ex.spin, daemon=True).start()

    def run(sec, estop=None):
        """Stream commands (and /e_stop when given) for `sec`, and return the outputs seen in the last 0.4 s (earlier ones may be backlog / ramp)."""
        end = time.monotonic() + sec
        mark = False
        while time.monotonic() < end:
            if not mark and end - time.monotonic() < 0.4:
                out.clear()
                mark = True
            m = Twist()
            m.linear.x = 0.2
            cmd.publish(m)
            if estop is not None:
                es.publish(Bool(data=estop))
            time.sleep(0.02)
        return list(out)

    held = run(1.0)
    assert held and max(held) == 0.0                                    # commands stream, /e_stop never heard: the base is held
    moving = run(1.2, estop=False)
    assert moving and min(moving) == pytest.approx(0.2, abs=0.02)       # fresh /e_stop = false: commands pass
    silent = run(1.6)
    assert silent and max(silent) == 0.0                                # /e_stop falls silent (0.6 s timeout): held again
    moving = run(1.2, estop=False)
    assert moving and min(moving) == pytest.approx(0.2, abs=0.02)       # released by a fresh clear one
    latched = run(1.2, estop=True)
    assert latched and max(latched) == 0.0                              # a latched e-stop holds
    ex.shutdown()
    lim.destroy_node()
    t.destroy_node()
