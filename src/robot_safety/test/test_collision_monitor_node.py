"""The REAL nav2_collision_monitor with config/collision_monitor.yaml, on a private island (domain 97, own namespace, every topic and the tf topics inside it), fed a fake
scan with a table leg 1.7 cm ahead of the front-left corner. Skipped where nav2_collision_monitor is not installed; runs on the Jetson and on the PC.
Checks: the config configures and activates; the output for reverse / turn away / forward / turn into it matches robot_safety.monitor_model (the model of the source);
a dead footprint publisher leaves the last footprint in place (Humble keeps it forever), so the approach rule stays on.
Harness notes: `ros2 node list` leaves a ros2cli daemon on the domain and the isolation guard then (rightly) refuses: run `ros2 daemon stop` first.
A failure prints the last outputs and the monitor's own log; the test warms up until the approach rule is observed active (the footprint arrives asynchronously)."""
import contextlib
import math
import os
import signal
import subprocess
import tempfile
import time
from pathlib import Path

import pytest
import yaml

rclpy = pytest.importorskip("rclpy")

import _ros_isolation as iso  # noqa: E402
from robot_safety.monitor_model import Vel, decide, zones_from_params  # noqa: E402

CFG = Path(__file__).resolve().parents[2] / "ob15_description" / "config" / "collision_monitor.yaml"
try:
    from ament_index_python.packages import get_package_prefix
    EXE = Path(get_package_prefix("nav2_collision_monitor")) / "lib" / "nav2_collision_monitor" / "collision_monitor"
except Exception:  # noqa: BLE001
    EXE = None
pytestmark = pytest.mark.skipif(EXE is None or not EXE.is_file() or not CFG.is_file(), reason="nav2_collision_monitor (or the config) is not installed here")


def _leg_ranges():
    """A scan whose 5 hits are on the leg: r = 0.4637 around the bearing of (0.357, 0.297)."""
    inc = math.radians(0.5)
    n = 720
    ranges = [float("inf")] * n
    centre = math.atan2(0.297, 0.357)
    pts = []
    for k in (-2, -1, 0, 1, 2):
        a = centre + k * inc
        i = round((a + math.pi) / inc)
        a = -math.pi + i * inc
        ranges[i] = 0.4637
        pts.append((0.4637 * math.cos(a), 0.4637 * math.sin(a)))
    return n, inc, ranges, pts


class Island:
    """The monitor process, an in-process footprint_pub and the fake scan / cmd sources, all inside one namespace."""

    def __init__(self):
        self.series: list = []
        self.log = Path(tempfile.mkdtemp()) / "monitor.log"

    def run(self, vx, wz, secs=1.5):
        self.out.clear()
        stop = time.monotonic() + secs
        while time.monotonic() < stop:
            self.scan_pub.publish(self.scan())
            c = self.Twist()
            c.linear.x, c.angular.z = vx, wz
            self.cmd_pub.publish(c)
            self.ex.spin_once(timeout_sec=0.05)
        assert self.out, "the monitor published nothing"
        last = [(round(m.linear.x, 4), round(m.angular.z, 4)) for m in self.out[-10:]]
        self.series.append(((vx, wz), last))
        return self.out[-1].linear.x, self.out[-1].angular.z

    def wait_until_approach_is_active(self, timeout=20.0):
        """Forward at 0.10 is cut to ~0 only once the footprint has reached the monitor: poll for it instead of assuming a time."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if abs(self.run(0.10, 0.0, secs=0.6)[0]) < 0.03:
                return True
        return False

    def diagnostics(self) -> str:
        tail = self.log.read_text(errors="replace")[-1500:] if self.log.exists() else "(no monitor log)"
        return f"\n--- last outputs per command: {self.series[-6:]}\n--- monitor log tail:\n{tail}"


MUX_CFG = CFG.parent / "twist_mux.yaml"


@contextlib.contextmanager
def island(with_gate=False, clear_scan=False):
    from geometry_msgs.msg import Twist, TransformStamped
    from lifecycle_msgs.msg import Transition
    from lifecycle_msgs.srv import ChangeState
    from sensor_msgs.msg import LaserScan
    from tf2_ros import StaticTransformBroadcaster
    from robot_safety.footprint_pub import FootprintPub

    iso.force_env(97)
    ns = iso.new_namespace()
    cfg = yaml.safe_load(CFG.read_text())["collision_monitor"]["ros__parameters"]
    zones = zones_from_params(cfg)
    cfg = dict(cfg, cmd_vel_in_topic=f"{ns}/cmd_vel_mux", cmd_vel_out_topic=f"{ns}/cmd_vel_safe", observation_sources=["scan"], use_sim_time=False)
    cfg["scan"] = dict(cfg["scan"], topic=f"{ns}/scan")
    cfg["FootprintApproach"] = dict(cfg["FootprintApproach"], footprint_topic=f"{ns}/ob15/collision_footprint")
    isl = Island()
    with tempfile.TemporaryDirectory() as d:
        params = Path(d) / "p.yaml"
        params.write_text(yaml.safe_dump({"/**": {"ros__parameters": cfg}}))
        rclpy.init()
        proc = None
        try:
            iso.refuse_if_live_graph(rclpy, ns)
            logf = open(isl.log, "w")
            proc = subprocess.Popen([str(EXE), "--ros-args", "-r", f"__ns:={ns}", "-r", f"/tf:={ns}/tf", "-r", f"/tf_static:={ns}/tf_static", "--params-file", str(params)],
                                    stdout=logf, stderr=subprocess.STDOUT, start_new_session=True)
            node = rclpy.create_node("fakes", namespace=ns, cli_args=["--ros-args", "-r", f"/tf:={ns}/tf", "-r", f"/tf_static:={ns}/tf_static"])
            P = rclpy.parameter.Parameter
            fp = FootprintPub(namespace=ns, parameter_overrides=[P("monitor_config", value=str(CFG)), P("topic", value=f"{ns}/ob15/collision_footprint")])
            ex = rclpy.executors.SingleThreadedExecutor()
            ex.add_node(node)
            ex.add_node(fp)
            if with_gate:                                              # the real gate too: monitor -> /cmd_vel_safe -> gate -> /cmd_vel_raw
                from robot_safety.cmd_vel_gate import CmdVelGate
                isl.gate = CmdVelGate(namespace=ns, parameter_overrides=[P("mux_config", value=str(MUX_CFG)), P("topic_prefix", value=ns), P("scan_topic", value="/scan")])
                ex.add_node(isl.gate)
            tf = StaticTransformBroadcaster(node)
            t = TransformStamped()
            t.header.frame_id, t.child_frame_id, t.transform.rotation.w = "odom", "base_link", 1.0
            t.header.stamp = node.get_clock().now().to_msg()
            tf.sendTransform(t)
            isl.Twist, isl.ex, isl.node, isl.fp, isl.zones = Twist, ex, node, fp, zones
            isl.cmd_pub = node.create_publisher(Twist, f"{ns}/cmd_vel_mux", 10)
            isl.scan_pub = node.create_publisher(LaserScan, f"{ns}/scan", 10)
            isl.out = []
            isl.raw, isl.ns = [], ns
            if with_gate:
                from std_msgs.msg import Bool
                node.create_subscription(Twist, f"{ns}/cmd_vel_raw", lambda m: isl.raw.append((time.monotonic(), m.linear.x)), 10)
                isl.nav_pub = node.create_publisher(Twist, f"{ns}/cmd_vel/nav", 10)
                isl.estop_pub = node.create_publisher(Bool, f"{ns}/e_stop", 10)
                isl.Bool = Bool
            node.create_subscription(Twist, f"{ns}/cmd_vel_safe", isl.out.append, 10)
            cli = node.create_client(ChangeState, f"{ns}/collision_monitor/change_state")
            end = time.monotonic() + 30
            while not cli.service_is_ready() and time.monotonic() < end:
                ex.spin_once(timeout_sec=0.1)
            assert cli.service_is_ready(), "collision_monitor did not start (bad parameters?)" + isl.diagnostics()
            for tid in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
                req = ChangeState.Request()
                req.transition.id = tid
                fut = cli.call_async(req)
                end = time.monotonic() + 30
                while not fut.done() and time.monotonic() < end:
                    ex.spin_once(timeout_sec=0.05)
                assert fut.done() and fut.result().success, f"transition {tid} failed (the config does not configure/activate)" + isl.diagnostics()
            n, inc, ranges, isl.pts = _leg_ranges()
            if clear_scan:
                ranges = [float("inf")] * n

            def scan():
                m = LaserScan()
                m.header.frame_id, m.header.stamp = "base_link", node.get_clock().now().to_msg()
                m.angle_min, m.angle_max, m.angle_increment = -math.pi, -math.pi + (n - 1) * inc, inc
                m.range_min, m.range_max, m.ranges = 0.05, 12.0, ranges
                return m

            isl.scan = scan
            yield isl
            ex.shutdown()
            fp.destroy_node()
            node.destroy_node()
        finally:
            if proc is not None and proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(5)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait(5)
            rclpy.shutdown()


def test_the_real_monitor_does_what_the_model_says_for_the_leg_incident():
    with island() as m:
        assert m.wait_until_approach_is_active(), "the approach rule never became active (no footprint reached the monitor?)" + m.diagnostics()
        for vx, wz in ((-0.10, 0.0), (0.0, 0.12), (0.10, 0.0), (0.0, -0.12)):
            got = m.run(vx, wz)
            want, who = decide(m.zones, m.pts, Vel(vx, 0.0, wz))
            assert got == (pytest.approx(want.x, abs=0.02), pytest.approx(want.tw, abs=0.02)), f"{(vx, wz, got, want, who)}" + m.diagnostics()
        # the property the incident needs, independent of the model: the way out is open, the way in is closed
        assert m.run(-0.10, 0.0)[0] < -0.04 and m.run(0.0, 0.12)[1] > 0.04
        assert abs(m.run(0.10, 0.0)[0]) < 0.03 and abs(m.run(0.0, -0.12)[1]) < 0.04


def test_a_dead_footprint_publisher_leaves_the_last_footprint_in_place_and_the_approach_rule_on():
    """Humble's FootprintSubscriber caches the last PolygonStamped forever (no timeout): killing footprint_pub does NOT switch the rule off."""
    with island() as m:
        assert m.wait_until_approach_is_active(), "the approach rule never became active" + m.diagnostics()
        m.ex.remove_node(m.fp)
        m.fp.destroy_node()
        end = time.monotonic() + 3.0
        while time.monotonic() < end:                                  # let any in-flight footprint be consumed, then stay silent
            m.ex.spin_once(timeout_sec=0.05)
        assert abs(m.run(0.10, 0.0)[0]) < 0.03 and abs(m.run(0.0, -0.12)[1]) < 0.04, m.diagnostics()


def test_killing_footprint_pub_while_a_command_flows_zeroes_the_base_within_the_watchdog_time():
    """The whole chain, real monitor + real footprint_pub + real gate, clear floor, Nav2-style command at 0.1 m/s: when footprint_pub dies the base output
    (/cmd_vel_raw, the limiter's input) must be zero within the gate's 1 s footprint watchdog (+ one tick + margin), even though the monitor keeps its last shape."""
    with island(with_gate=True, clear_scan=True) as m:
        def flow(secs, scan=True):
            end = time.monotonic() + secs
            while time.monotonic() < end:
                c = m.Twist()
                c.linear.x = 0.10
                m.cmd_pub.publish(c)                                   # the mux output the monitor reads
                m.nav_pub.publish(c)                                   # the same command as a mux input (the gate's own tracker needs it)
                m.estop_pub.publish(m.Bool(data=False))
                if scan:
                    m.scan_pub.publish(m.scan())
                m.ex.spin_once(timeout_sec=0.05)

        flow(4.0)                                                      # footprint arrives, the chain settles
        assert m.raw and abs(m.raw[-1][1] - 0.10) < 0.02, ("not flowing before the kill", m.raw[-5:]) + (m.diagnostics(),)
        m.ex.remove_node(m.fp)
        m.fp.destroy_node()
        killed = time.monotonic()
        m.raw.clear()
        flow(2.5)
        first_zero = next((t for t, v in m.raw if abs(v) < 1e-6), None)
        assert first_zero is not None and first_zero - killed <= 1.0 + 0.4, (first_zero and first_zero - killed, m.raw[:3])
        assert all(abs(v) < 1e-6 for t, v in m.raw if t > first_zero + 0.1)


def test_a_silent_scan_is_ignored_by_the_real_monitor_so_the_gate_closes_the_path_within_a_second():
    """MEASURED fact (Humble 1.1.20): a scan source silent for longer than source_timeout is IGNORED by the monitor (its log says so) and the command passes unchanged. The gate's scan
    watchdog is what makes that fail closed: real monitor + real footprint_pub + real gate, the scan stops while 0.1 m/s flows -> /cmd_vel_raw is zero within ~1.4 s."""
    with island(with_gate=True, clear_scan=True) as m:
        def flow(secs, scan):
            end = time.monotonic() + secs
            while time.monotonic() < end:
                c = m.Twist()
                c.linear.x = 0.10
                m.cmd_pub.publish(c)
                m.nav_pub.publish(c)
                m.estop_pub.publish(m.Bool(data=False))
                if scan:
                    m.scan_pub.publish(m.scan())
                m.ex.spin_once(timeout_sec=0.05)

        flow(4.0, True)
        assert m.raw and abs(m.raw[-1][1] - 0.10) < 0.02, ("not flowing before the scan stops", m.raw[-5:]) + (m.diagnostics(),)
        killed = time.monotonic()
        m.raw.clear()
        m.out.clear()
        flow(3.0, False)
        assert any(abs(v.linear.x - 0.10) < 0.02 for v in m.out[:20]), "premise: the monitor alone lets the command through while its scan is silent (if this fails Humble changed)"
        first_zero = next((t for t, v in m.raw if abs(v) < 1e-6), None)
        assert first_zero is not None and first_zero - killed <= 1.0 + 0.4, (first_zero and first_zero - killed, m.raw[:3])
        assert all(abs(v) < 1e-6 for t, v in m.raw if t > first_zero + 0.1)
