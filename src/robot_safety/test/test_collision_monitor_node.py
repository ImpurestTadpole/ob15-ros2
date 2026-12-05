"""The REAL nav2_collision_monitor with config/collision_monitor.yaml, on a private island (domain 97, own namespace, every topic and the tf topics inside it), fed a fake
scan with a table leg 1.7 cm ahead of the front-left corner. Skipped where nav2_collision_monitor is not installed (the PC); runs on the Jetson.
Checks: the config configures and activates, and the output for reverse / turn away / forward / turn into it matches robot_safety.monitor_model (the model of the source)."""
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


def test_the_real_monitor_does_what_the_model_says_for_the_leg_incident():
    from geometry_msgs.msg import Twist, TransformStamped
    from lifecycle_msgs.msg import Transition
    from lifecycle_msgs.srv import ChangeState
    from sensor_msgs.msg import LaserScan
    from tf2_ros import StaticTransformBroadcaster

    iso.force_env(97)
    ns = iso.new_namespace()
    cfg = yaml.safe_load(CFG.read_text())["collision_monitor"]["ros__parameters"]
    zones = zones_from_params(cfg)
    cfg = dict(cfg, cmd_vel_in_topic=f"{ns}/cmd_vel_mux", cmd_vel_out_topic=f"{ns}/cmd_vel_safe", observation_sources=["scan"], use_sim_time=False)
    cfg["scan"] = dict(cfg["scan"], topic=f"{ns}/scan")
    cfg["FootprintApproach"] = dict(cfg["FootprintApproach"], footprint_topic=f"{ns}/collision_footprint")
    with tempfile.TemporaryDirectory() as d:
        params = Path(d) / "p.yaml"
        params.write_text(yaml.safe_dump({"/**": {"ros__parameters": cfg}}))
        rclpy.init()
        proc = None
        try:
            iso.refuse_if_live_graph(rclpy, ns)
            proc = subprocess.Popen([str(EXE), "--ros-args", "-r", f"__ns:={ns}", "-r", f"/tf:={ns}/tf", "-r", f"/tf_static:={ns}/tf_static", "--params-file", str(params)],
                                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
            node = rclpy.create_node("fakes", namespace=ns, cli_args=["--ros-args", "-r", f"/tf:={ns}/tf", "-r", f"/tf_static:={ns}/tf_static"])
            from robot_safety.footprint_pub import FootprintPub     # the real publisher of the approach shape, in-process, inside the island
            P = rclpy.parameter.Parameter
            fp = FootprintPub(namespace=ns, parameter_overrides=[P("monitor_config", value=str(CFG)), P("topic", value=f"{ns}/collision_footprint")])
            ex = rclpy.executors.SingleThreadedExecutor()
            ex.add_node(node)
            ex.add_node(fp)
            tf = StaticTransformBroadcaster(node)
            t = TransformStamped()
            t.header.frame_id, t.child_frame_id, t.transform.rotation.w = "odom", "base_link", 1.0
            t.header.stamp = node.get_clock().now().to_msg()
            tf.sendTransform(t)
            cmd_pub = node.create_publisher(Twist, f"{ns}/cmd_vel_mux", 10)
            scan_pub = node.create_publisher(LaserScan, f"{ns}/scan", 10)
            out: list = []
            node.create_subscription(Twist, f"{ns}/cmd_vel_safe", out.append, 10)
            cli = node.create_client(ChangeState, f"{ns}/collision_monitor/change_state")
            end = time.monotonic() + 15
            while not cli.service_is_ready() and time.monotonic() < end:
                ex.spin_once(timeout_sec=0.1)
            assert cli.service_is_ready(), "collision_monitor did not start (bad parameters?)"
            for tid in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
                req = ChangeState.Request()
                req.transition.id = tid
                fut = cli.call_async(req)
                while not fut.done() and time.monotonic() < end + 15:
                    ex.spin_once(timeout_sec=0.05)
                assert fut.done() and fut.result().success, f"transition {tid} failed (the config does not configure/activate)"

            n, inc, ranges, pts = _leg_ranges()

            def scan():
                m = LaserScan()
                m.header.frame_id, m.header.stamp = "base_link", node.get_clock().now().to_msg()
                m.angle_min, m.angle_max, m.angle_increment = -math.pi, -math.pi + (n - 1) * inc, inc
                m.range_min, m.range_max, m.ranges = 0.05, 12.0, ranges
                return m

            def run(vx, wz):
                out.clear()
                stop = time.monotonic() + 1.5
                while time.monotonic() < stop:
                    scan_pub.publish(scan())
                    c = Twist()
                    c.linear.x, c.angular.z = vx, wz
                    cmd_pub.publish(c)
                    ex.spin_once(timeout_sec=0.05)
                assert out, "the monitor published nothing"
                return out[-1].linear.x, out[-1].angular.z

            for vx, wz in ((-0.10, 0.0), (0.0, 0.12), (0.10, 0.0), (0.0, -0.12)):
                got = run(vx, wz)
                want, who = decide(zones, pts, Vel(vx, 0.0, wz))
                assert got == (pytest.approx(want.x, abs=0.02), pytest.approx(want.tw, abs=0.02)), (vx, wz, got, want, who)
            # the property the incident needs, independent of the model: the way out is open, the way in is closed
            assert run(-0.10, 0.0)[0] < -0.04 and run(0.0, 0.12)[1] > 0.04
            assert abs(run(0.10, 0.0)[0]) < 0.03 and abs(run(0.0, -0.12)[1]) < 0.04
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
