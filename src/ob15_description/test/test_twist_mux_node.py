"""The REAL twist_mux node with config/twist_mux.yaml, on a private DDS island: priority, timeout fall-through and the e-stop lock.
Skipped when twist_mux or rclpy is not installed. ISOLATED: own ROS_DOMAIN_ID + LOCALHOST_ONLY (forced), refuses to run if the graph on that domain
is not empty. The mux's topics are absolute (/cmd_vel/*, /e_stop) so isolation is by domain: never run this with the live robot's domain."""
import os
import subprocess
import time
from pathlib import Path

import pytest

try:
    import rclpy
    from geometry_msgs.msg import Twist
    from std_msgs.msg import Bool
    HAVE = subprocess.run(["bash", "-c", "ros2 pkg prefix twist_mux"], capture_output=True).returncode == 0
except ImportError:
    HAVE = False

pytestmark = pytest.mark.skipif(not HAVE, reason="rclpy or twist_mux is not installed")

CFG = Path(__file__).resolve().parents[1] / "config" / "twist_mux.yaml"
DOMAIN = "96"


@pytest.fixture(scope="module")
def rig():
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    os.environ["ROS_DOMAIN_ID"] = DOMAIN
    rclpy.init()
    probe = rclpy.create_node("ostest_probe")
    end = time.monotonic() + 1.0
    while time.monotonic() < end:
        rclpy.spin_once(probe, timeout_sec=0.05)
    others = [n for n, _ in probe.get_node_names_and_namespaces() if n != "ostest_probe"]
    if others:
        probe.destroy_node()
        rclpy.shutdown()
        pytest.fail(f"REFUSING: domain {DOMAIN} is not empty ({others}); a test must never share a graph with the live robot")
    proc = subprocess.Popen(["ros2", "run", "twist_mux", "twist_mux", "--ros-args", "--params-file", str(CFG), "-r", "cmd_vel_out:=/ostest_out"],
                            env=os.environ.copy(), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    pubs = {n: probe.create_publisher(Twist, f"/cmd_vel/{n}", 10) for n in ("teleop_joy", "teleop_foxglove", "dock", "policy", "nav")}
    estop = probe.create_publisher(Bool, "/e_stop", 10)
    out = []
    probe.create_subscription(Twist, "/ostest_out", lambda m: out.append(m.linear.x), 10)
    time.sleep(2.0)
    yield probe, pubs, estop, out
    proc.terminate()
    proc.wait(5)
    probe.destroy_node()
    rclpy.shutdown()


def _drive(rig, sources, sec=0.8, estop=None):
    """Publish {name: vx} at 20 Hz for `sec`; return the outputs seen in the last 0.3 s."""
    probe, pubs, es, out = rig
    out.clear()
    end = time.monotonic() + sec
    mark = False
    while time.monotonic() < end:
        if not mark and end - time.monotonic() < 0.3:
            out.clear()
            mark = True
        for n, vx in sources.items():
            m = Twist()
            m.linear.x = vx
            pubs[n].publish(m)
        if estop is not None:
            es.publish(Bool(data=estop))
        rclpy.spin_once(probe, timeout_sec=0.05)
    return list(out)


def test_highest_priority_live_source_wins(rig):
    _drive(rig, {}, 0.3, estop=False)
    assert set(_drive(rig, {"nav": 0.1}, estop=False)) == {0.1}
    assert set(_drive(rig, {"nav": 0.1, "dock": 0.2}, estop=False)) == {0.2}
    assert set(_drive(rig, {"nav": 0.1, "dock": 0.2, "teleop_foxglove": 0.3}, estop=False)) == {0.3}
    assert set(_drive(rig, {"nav": 0.1, "dock": 0.2, "teleop_foxglove": 0.3, "teleop_joy": 0.4}, estop=False)) == {0.4}


def test_a_silent_source_gives_control_back(rig):
    _drive(rig, {"teleop_joy": 0.4, "nav": 0.1}, 0.6, estop=False)
    assert set(_drive(rig, {"nav": 0.1}, 1.0, estop=False)) == {0.1}           # the joystick fell silent (timeout 0.3 s): nav drives again


def test_the_estop_lock_blocks_every_source_and_releases(rig):
    _drive(rig, {"nav": 0.1}, 0.5, estop=False)
    locked = _drive(rig, {"nav": 0.1, "teleop_joy": 0.4}, 0.8, estop=True)
    assert all(v == 0.0 for v in locked)                                       # nothing, or zeros: never a velocity
    assert set(_drive(rig, {"nav": 0.1}, 0.8, estop=False)) == {0.1}
