"""The real cmd_vel_gate node on a private island (own namespace, every topic under a private prefix) with fake mux / monitor / sources."""
import threading
import time
from pathlib import Path

import pytest

rclpy = pytest.importorskip("rclpy")

import _ros_isolation as iso  # noqa: E402
from geometry_msgs.msg import Twist  # noqa: E402
from std_msgs.msg import Bool  # noqa: E402

CFG = Path(__file__).resolve().parents[2] / "ob15_description" / "config" / "twist_mux.yaml"
pytestmark = pytest.mark.skipif(not CFG.is_file(), reason="ob15_description is not next to robot_safety")


@pytest.fixture(scope="module", autouse=True)
def ros():
    iso.force_env(94)
    rclpy.init()
    iso.refuse_if_live_graph(rclpy, iso.new_namespace())
    yield
    rclpy.shutdown()


def test_bypass_for_the_dock_the_monitor_for_the_rest_and_nothing_when_unknown_or_locked():
    from robot_safety.cmd_vel_gate import CmdVelGate
    ns = iso.new_namespace()
    P = rclpy.parameter.Parameter
    gate = CmdVelGate(namespace=ns, parameter_overrides=[P("mux_config", value=str(CFG)), P("topic_prefix", value=ns)])
    t = rclpy.create_node("fakes", namespace=ns)
    pub = {n: t.create_publisher(Twist, f"{ns}{n}", 10) for n in ("/cmd_vel/dock", "/cmd_vel/nav", "/cmd_vel_mux", "/cmd_vel_safe")}
    es = t.create_publisher(Bool, f"{ns}/e_stop", 10)
    out: list[tuple[float, float]] = []                       # (time, vx)
    t.create_subscription(Twist, f"{ns}/cmd_vel_raw", lambda m: out.append((time.monotonic(), m.linear.x)), 10)
    ex = rclpy.executors.MultiThreadedExecutor(4)
    ex.add_node(gate)
    ex.add_node(t)
    threading.Thread(target=ex.spin, daemon=True).start()

    def send(topic, vx):
        m = Twist()
        m.linear.x = vx
        pub[topic].publish(m)

    def run(sec, sources=(), mux=None, safe=None, estop=None):
        out.clear()
        end = time.monotonic() + sec
        while time.monotonic() < end:
            for topic, vx in sources:
                send(topic, vx)
            if mux is not None:
                send("/cmd_vel_mux", mux)
            if safe is not None:
                send("/cmd_vel_safe", safe)
            if estop is not None:
                es.publish(Bool(data=estop))
            time.sleep(0.05)
        return [v for _t, v in out]

    # 1. /e_stop never heard: fail closed, whatever the monitor says
    assert run(1.0, [("/cmd_vel/nav", 0.1)], mux=0.1, safe=0.1) == []
    # 2. nav winner: the MONITOR's (possibly slowed) value passes, not the mux's
    got = run(1.0, [("/cmd_vel/nav", 0.1)], mux=0.1, safe=0.05, estop=False)
    assert got and set(got) == {0.05}
    # 3. dock winner and the mux equals the dock command: BYPASS, the monitor's twin is dropped
    got = run(1.0, [("/cmd_vel/dock", 0.07)], mux=0.07, safe=0.0, estop=False)
    assert got and set(got) == {0.07}
    # 4. dock winner but the mux value matches no dock command: monitor path
    got = run(1.0, [("/cmd_vel/dock", 0.07)], mux=0.2, safe=0.03, estop=False)
    assert got and set(got) == {0.03}
    # 5. e-stop true: no velocity at all (at most one zero)
    got = run(1.0, [("/cmd_vel/dock", 0.07)], mux=0.07, safe=0.07, estop=True)
    assert all(v == 0.0 for v in got) and len(got) <= 2
    ex.shutdown()
    gate.destroy_node()
    t.destroy_node()
