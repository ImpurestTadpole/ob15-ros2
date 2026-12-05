"""The REAL twist_mux node with config/twist_mux.yaml, on a private DDS island: priority, timeout fall-through and the e-stop lock.
Skipped when twist_mux or rclpy is not installed. ISOLATED: own ROS_DOMAIN_ID + LOCALHOST_ONLY (forced), refuses to run if the graph on that domain
is not empty. The mux's topics are absolute (/cmd_vel/*, /e_stop) so isolation is by domain: never run this with the live robot's domain."""
import os
import signal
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
    # the executable itself (not `ros2 run`, whose wrapper left the real node running after a terminate), in its OWN process group so teardown can kill all of it
    prefix = subprocess.run(["bash", "-c", "ros2 pkg prefix twist_mux"], capture_output=True, text=True).stdout.strip()
    proc = subprocess.Popen([f"{prefix}/lib/twist_mux/twist_mux", "--ros-args", "--params-file", str(CFG), "-r", "cmd_vel_out:=/ostest_out"],
                            env=os.environ.copy(), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    pubs = {n: probe.create_publisher(Twist, f"/cmd_vel/{n}", 10) for n in ("teleop_joy", "teleop_foxglove", "dock", "policy", "nav")}
    estop = probe.create_publisher(Bool, "/e_stop", 10)
    out = []
    probe.create_subscription(Twist, "/ostest_out", lambda m: out.append(m.linear.x), 10)
    time.sleep(2.0)
    try:
        yield probe, pubs, estop, out
    finally:
        _kill_group(proc)
        probe.destroy_node()
        rclpy.shutdown()
    _assert_gone(proc)


def _kill_group(proc, int_wait_s=5.0):
    """SIGINT the whole process group, wait, then SIGKILL what is left, and wait again."""
    for sig, wait in ((signal.SIGINT, int_wait_s), (signal.SIGKILL, 5.0)):
        try:
            os.killpg(proc.pid, sig)
        except ProcessLookupError:
            break
        try:
            proc.wait(timeout=wait)
            break
        except subprocess.TimeoutExpired:
            continue
    try:
        proc.wait(timeout=5.0)
    except subprocess.TimeoutExpired:
        pass


def _assert_gone(proc):
    """Nothing of the mux may survive the run (a leaked node fails the next run's empty-graph guard)."""
    assert proc.poll() is not None, "twist_mux is still running after teardown"
    try:
        os.killpg(proc.pid, 0)
    except ProcessLookupError:
        return
    raise AssertionError("a process of the twist_mux group is still alive after teardown")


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


def test_the_source_tracker_agrees_with_the_real_mux(rig):
    """The pure tracker (robot_safety.velocity_source) fed the same messages names the source whose velocity the REAL mux passes."""
    vs = pytest.importorskip("robot_safety.velocity_source")
    import itertools

    import yaml
    inputs, locks = vs.load_table(yaml.safe_load(CFG.read_text()))
    vx = {"teleop_joy": 0.40, "teleop_foxglove": 0.35, "dock": 0.30, "policy": 0.25, "nav": 0.10}
    probe, pubs, es, out = rig
    names = list(vx)
    scenarios = [c for r in range(0, 6) for c in itertools.combinations(names, r)]
    for combo in scenarios:
        for estop in (False, True):
            tr = vs.SourceTracker(inputs, locks)
            out.clear()
            end = time.monotonic() + 0.7
            mark = False
            while time.monotonic() < end:
                if not mark and end - time.monotonic() < 0.3:
                    out.clear()
                    mark = True
                now = time.monotonic()
                for n in combo:
                    m = Twist()
                    m.linear.x = vx[n]
                    pubs[n].publish(m)
                    tr.on_cmd(n, now, (vx[n], 0.0, 0.0))
                es.publish(Bool(data=estop))
                tr.on_lock("e_stop", now, estop)
                rclpy.spin_once(probe, timeout_sec=0.05)
            d = tr.decide(time.monotonic())
            seen = {v for v in out if v != 0.0}
            if d.passes:
                assert seen == {vx[d.source]}, (combo, estop, d.source, seen)
            else:
                assert seen == set(), (combo, estop, d.source, seen)
