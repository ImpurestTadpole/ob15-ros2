"""relocalize node on an isolated ROS graph (localhost only, private domain): a fake robot publishes TF + /scan from a
synthetic map; the service must publish /initialpose only for an unambiguous match."""
import os

os.environ["ROS_LOCALHOST_ONLY"] = "1"
os.environ["ROS_DOMAIN_ID"] = "89"

import json
import math
import threading
import time

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped      # noqa: E402
from rclpy.executors import MultiThreadedExecutor                               # noqa: E402
from sensor_msgs.msg import LaserScan                                           # noqa: E402
from std_srvs.srv import Trigger                                                # noqa: E402
from tf2_ros import TransformBroadcaster                                        # noqa: E402

from ob15_mission.relocalize_node import RelocalizeNode                         # noqa: E402
from test_relocalize import box, distinctive_room, scan, write_map  # noqa: E402


def ranges_for(grid, pose, n=181):
    """LaserScan ranges (1 deg, -90..90) of the synthetic map seen from pose."""
    pts = scan(grid, pose)
    r = np.full(n, np.inf)
    for x, y in pts:
        k = int(round(math.degrees(math.atan2(y, x)))) + 90
        if 0 <= k < n:
            r[k] = math.hypot(x, y)
    return r.tolist()


class Rig:
    def __init__(self, tmp_path, grid, pose, params):
        self.yaml = write_map(tmp_path, grid, "rig")
        self.node = RelocalizeNode()
        for k, v in params.items():
            self.node.set_parameters([rclpy.parameter.Parameter(k, value=v)])
        self.node.set_parameters([rclpy.parameter.Parameter("map_yaml", value=self.yaml), rclpy.parameter.Parameter("collect_s", value=0.8)])
        self.robot = rclpy.create_node("fake_robot")
        self.tfb = TransformBroadcaster(self.robot)
        self.scan_pub = self.robot.create_publisher(LaserScan, "/scan", 10)
        self.got = []
        self.robot.create_subscription(PoseWithCovarianceStamped, "/initialpose", lambda m: self.got.append(m), 10)
        self.cli = self.robot.create_client(Trigger, "/ob15/relocalize")
        self.pose, self.grid, self.stop = pose, grid, False
        self.ex = MultiThreadedExecutor(num_threads=4)
        self.ex.add_node(self.node)
        self.ex.add_node(self.robot)
        self.t = threading.Thread(target=self.ex.spin, daemon=True)
        self.t.start()
        self.pt = threading.Thread(target=self._pump, daemon=True)
        self.pt.start()

    def _pump(self):
        rg = ranges_for(self.grid, self.pose)
        while not self.stop:
            now = self.robot.get_clock().now().to_msg()
            for parent, child, x, y, yaw in (("map", "odom", 0.0, 0.0, 0.0), ("odom", "base_link", 2.0, 2.0, 0.0), ("base_link", "laser", 0.0, 0.0, 0.0)):
                t = TransformStamped()
                t.header.stamp, t.header.frame_id, t.child_frame_id = now, parent, child
                t.transform.translation.x, t.transform.translation.y = x, y
                t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
                self.tfb.sendTransform(t)
            m = LaserScan()
            m.header.stamp, m.header.frame_id = now, "laser"
            m.angle_min, m.angle_max, m.angle_increment = -math.pi / 2, math.pi / 2, math.radians(1.0)
            m.range_min, m.range_max, m.ranges = 0.05, 12.0, rg
            self.scan_pub.publish(m)
            time.sleep(0.1)

    def call(self):
        assert self.cli.wait_for_service(timeout_sec=5.0)
        fut = self.cli.call_async(Trigger.Request())
        end = time.monotonic() + 30
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.05)
        return fut.result(), json.loads(fut.result().message)

    def close(self):
        self.stop = True
        self.ex.shutdown()
        self.node.destroy_node()
        self.robot.destroy_node()


@pytest.fixture(scope="module", autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def test_publishes_initialpose_for_an_unambiguous_match(tmp_path):
    g = distinctive_room()
    rig = Rig(tmp_path, g, (3.2, 2.5, 0.4), {})
    try:
        resp, out = rig.call()
        time.sleep(0.3)
        assert resp.success and out["trusted"] and out["published"], out
        assert len(rig.got) == 1
        p = rig.got[0].pose.pose
        yaw = 2 * math.atan2(p.orientation.z, p.orientation.w)
        assert rig.got[0].header.frame_id == "map"
        assert math.hypot(p.position.x - 3.2, p.position.y - 2.5) < 0.1 and abs(math.degrees(yaw - 0.4)) < 4
    finally:
        rig.close()


def test_refuses_and_publishes_nothing_in_a_corridor(tmp_path):
    g = box(12.0, 1.4)
    rig = Rig(tmp_path, g, (6.0, 0.7, 0.0), {})
    try:
        resp, out = rig.call()
        time.sleep(0.3)
        assert not resp.success and not out["trusted"] and not out["published"] and out["reasons"] and len(out["candidates"]) >= 2
        assert not rig.got
    finally:
        rig.close()


def test_publish_false_only_reports(tmp_path):
    g = distinctive_room()
    rig = Rig(tmp_path, g, (3.2, 2.5, 0.4), {"publish": False})
    try:
        resp, out = rig.call()
        time.sleep(0.3)
        assert out["trusted"] and not out["published"] and resp.success and not rig.got
    finally:
        rig.close()
