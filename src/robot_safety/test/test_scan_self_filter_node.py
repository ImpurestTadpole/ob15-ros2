"""The real scan_self_filter node on an isolated island (private domain, own namespace, remapped tf)."""
import math
import threading
import time

import pytest

rclpy = pytest.importorskip("rclpy")
import _ros_isolation as iso  # noqa: E402
from robot_safety.scan_self_filter import ScanSelfFilter  # noqa: E402


def make_scan(node, n=360):
    from sensor_msgs.msg import LaserScan
    inc = math.radians(1.0)
    m = LaserScan()
    m.header.frame_id, m.header.stamp = "laser", node.get_clock().now().to_msg()
    m.angle_min, m.angle_max, m.angle_increment, m.range_min, m.range_max = -math.pi, math.pi - inc, inc, 0.05, 12.0
    r = [math.inf] * n
    for (px, py) in ((0.13, 0.29), (0.20, 0.33)):                      # the self-return and a real obstacle 2 cm outside the body
        a = math.atan2(py, px)
        r[round((a + math.pi) / inc) % n] = math.hypot(px, py)
    m.ranges = r
    return m


def rig(with_tf):
    from geometry_msgs.msg import TransformStamped
    from sensor_msgs.msg import LaserScan
    from rclpy.qos import qos_profile_sensor_data
    from tf2_ros import StaticTransformBroadcaster
    iso.force_env(94)
    ns = iso.new_namespace()
    cli = ["--ros-args", "-r", f"/tf:={ns}/tf", "-r", f"/tf_static:={ns}/tf_static"]
    rclpy.init()
    iso.refuse_if_live_graph(rclpy, ns)
    f = ScanSelfFilter(namespace=ns, cli_args=cli, parameter_overrides=[rclpy.parameter.Parameter("topic_prefix", value=ns)])
    t = rclpy.create_node("fakes", namespace=ns, cli_args=cli)
    out = []
    t.create_subscription(LaserScan, f"{ns}/scan_filtered", out.append, qos_profile_sensor_data)
    pub = t.create_publisher(LaserScan, f"{ns}/scan", qos_profile_sensor_data)
    if with_tf:
        b = StaticTransformBroadcaster(t)
        tf = TransformStamped()
        tf.header.frame_id, tf.child_frame_id, tf.transform.rotation.w = "base_link", "laser", 1.0
        tf.header.stamp = t.get_clock().now().to_msg()
        b.sendTransform(tf)
    ex = rclpy.executors.MultiThreadedExecutor(4)
    ex.add_node(f)
    ex.add_node(t)
    threading.Thread(target=ex.spin, daemon=True).start()
    return f, t, pub, out, ex


def test_self_return_removed_real_obstacle_kept_and_header_preserved():
    f, t, pub, out, ex = rig(True)
    try:
        end = time.monotonic() + 8
        while not out and time.monotonic() < end:
            pub.publish(make_scan(t))
            time.sleep(0.1)
        assert out
        m = out[-1]
        fin = [r for r in m.ranges if math.isfinite(r)]
        assert len(fin) == 1 and fin[0] == pytest.approx(math.hypot(0.20, 0.33), abs=1e-6)
        assert m.header.frame_id == "laser" and len(m.ranges) == 360
    finally:
        ex.shutdown()
        f.destroy_node()
        t.destroy_node()
        rclpy.shutdown()


def test_no_transform_means_nothing_is_published_never_the_raw_scan():
    f, t, pub, out, ex = rig(False)
    try:
        end = time.monotonic() + 2.5
        while time.monotonic() < end:
            pub.publish(make_scan(t))
            time.sleep(0.1)
        assert out == []
    finally:
        ex.shutdown()
        f.destroy_node()
        t.destroy_node()
        rclpy.shutdown()


def test_a_dangerous_mask_makes_the_node_refuse_to_start():
    iso.force_env(94)
    rclpy.init()
    try:
        with pytest.raises(ValueError):
            ScanSelfFilter(namespace=iso.new_namespace(), parameter_overrides=[rclpy.parameter.Parameter("mask_boxes", value=[0.1, 0.2, 0.4, 0.5])])
    finally:
        rclpy.shutdown()
