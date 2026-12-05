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
    gate = CmdVelGate(namespace=ns, parameter_overrides=[P("mux_config", value=str(CFG)), P("topic_prefix", value=ns), P("require_footprint", value=False), P("require_scan", value=False)])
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
    got = run(1.0, [("/cmd_vel/dock", 0.05)], mux=0.05, safe=0.0, estop=False)
    assert got and set(got) == {0.05}
    # 4. dock winner but the mux value matches no dock command: monitor path
    got = run(1.0, [("/cmd_vel/dock", 0.05)], mux=0.2, safe=0.03, estop=False)
    assert got and set(got) == {0.03}
    # 5. e-stop true: no velocity at all (at most one zero)
    got = run(1.0, [("/cmd_vel/dock", 0.05)], mux=0.05, safe=0.05, estop=True)
    assert all(v == 0.0 for v in got) and len(got) <= 2
    ex.shutdown()
    gate.destroy_node()
    t.destroy_node()


def test_the_gate_node_closes_the_monitor_path_within_a_second_of_the_footprint_going_silent():
    from geometry_msgs.msg import PolygonStamped
    from robot_safety.cmd_vel_gate import CmdVelGate
    ns = iso.new_namespace()
    P = rclpy.parameter.Parameter
    gate = CmdVelGate(namespace=ns, parameter_overrides=[P("mux_config", value=str(CFG)), P("topic_prefix", value=ns), P("require_scan", value=False)])    # require_footprint defaults to true
    t = rclpy.create_node("fakes", namespace=ns)
    nav = t.create_publisher(Twist, f"{ns}/cmd_vel/nav", 10)
    safe = t.create_publisher(Twist, f"{ns}/cmd_vel_safe", 10)
    fpub = t.create_publisher(PolygonStamped, f"{ns}/ob15/collision_footprint", 10)
    es = t.create_publisher(Bool, f"{ns}/e_stop", 10)
    out: list[tuple[float, float]] = []
    t.create_subscription(Twist, f"{ns}/cmd_vel_raw", lambda m: out.append((time.monotonic(), m.linear.x)), 10)
    ex = rclpy.executors.MultiThreadedExecutor(4)
    ex.add_node(gate)
    ex.add_node(t)
    threading.Thread(target=ex.spin, daemon=True).start()

    def flow(sec, footprint):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            m = Twist()
            m.linear.x = 0.1
            nav.publish(m)
            safe.publish(m)
            es.publish(Bool(data=False))
            if footprint:
                fpub.publish(PolygonStamped())
            time.sleep(0.05)

    flow(1.0, footprint=True)
    assert out and out[-1][1] == 0.1                                            # flowing
    killed = time.monotonic()
    out.clear()
    flow(2.0, footprint=False)                                                  # footprint_pub dies; the command keeps flowing
    first_zero = next((ts for ts, v in out if v == 0.0), None)
    assert first_zero is not None and first_zero - killed <= 1.0 + 0.3, (first_zero and first_zero - killed)
    assert all(v == 0.0 for ts, v in out if ts > first_zero)                    # and it stays closed
    ex.shutdown()
    gate.destroy_node()
    t.destroy_node()


def test_the_gate_node_publishes_events_and_latches_the_estop_after_four_closures():
    import json
    from geometry_msgs.msg import PolygonStamped
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from robot_safety.cmd_vel_gate import CmdVelGate
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    ns = iso.new_namespace()
    P = rclpy.parameter.Parameter
    gate = CmdVelGate(namespace=ns, parameter_overrides=[P("mux_config", value=str(CFG)), P("topic_prefix", value=ns), P("footprint_timeout_s", value=0.3), P("require_scan", value=False)])
    t = rclpy.create_node("fakes", namespace=ns)
    fpub = t.create_publisher(PolygonStamped, f"{ns}/ob15/collision_footprint", 10)
    es = t.create_publisher(Bool, f"{ns}/e_stop", 10)
    events, latched = [], []
    t.create_subscription(String, f"{ns}/ob15/gate_event", lambda m: events.append(json.loads(m.data)),
                          QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))

    def trigger(_req, res):                                                    # the fake safety_monitor: asserts only
        latched.append(time.monotonic())
        res.success = True
        return res

    t.create_service(Trigger, f"{ns}/safety_monitor/trigger_estop", trigger)
    ex = rclpy.executors.MultiThreadedExecutor(4)
    ex.add_node(gate)
    ex.add_node(t)
    threading.Thread(target=ex.spin, daemon=True).start()

    def alive(sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            fpub.publish(PolygonStamped())
            es.publish(Bool(data=False))
            time.sleep(0.05)

    for i in range(3):
        alive(0.5)
        time.sleep(0.6)                                                        # silent: closes
    alive(0.5)
    kinds = [e["kind"] for e in events]
    assert kinds.count("closed") == 3 and kinds.count("reopened") >= 2 and not latched
    time.sleep(0.6)                                                            # the 4th closure
    time.sleep(0.5)
    kinds = [e["kind"] for e in events]
    assert kinds.count("closed") == 4 and "estop_latch" in kinds
    assert len(latched) == 1, latched                                          # asked exactly once, assert-only (no clear anywhere)
    ex.shutdown()
    gate.destroy_node()
    t.destroy_node()
