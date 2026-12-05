"""fetch_current_map_id against a fake /map_server on an isolated graph: a command-line node nobody spins must still get the answer."""
import os

os.environ["ROS_LOCALHOST_ONLY"] = "1"
os.environ["ROS_DOMAIN_ID"] = "89"          # FORCED, never setdefault: sourcing setup.bash leaves 0 = the live robot

import threading
import time

import pytest
import yaml

rclpy = pytest.importorskip("rclpy")
from rclpy.executors import SingleThreadedExecutor   # noqa: E402

from ob15_mission.mapid import LIVE, fetch_current_map_id, map_id   # noqa: E402


@pytest.fixture(scope="module")
def ros():
    rclpy.init()
    yield
    rclpy.try_shutdown()


def make_map(d):
    import numpy as np
    from PIL import Image
    Image.fromarray(np.full((10, 10), 254, np.uint8)).save(d / "wr.pgm")
    (d / "wr.yaml").write_text(yaml.safe_dump({"image": "wr.pgm", "resolution": 0.05, "origin": [0.0, 0.0, 0.0]}))
    return str(d / "wr.yaml")


class FakeServer:
    def __init__(self, name, yaml_path, delay=0.0):
        self.node = rclpy.create_node(name)
        if yaml_path is not None:
            self.node.declare_parameter("yaml_filename", yaml_path)   # a real map_server's parameter, served by the node itself
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(self.node)
        self.yaml_path, self.stop, self.delay = yaml_path, threading.Event(), delay
        threading.Thread(target=self.run, daemon=True).start()

    def run(self):
        time.sleep(self.delay)                      # the node appears late: discovery takes a while on the robot
        while not self.stop.is_set():
            self.ex.spin_once(timeout_sec=0.05)

    def close(self):
        self.stop.set()
        time.sleep(0.2)
        self.node.destroy_node()


def test_unspun_cli_node_gets_the_map_id_even_when_the_service_is_slow(ros, tmp_path):
    y = make_map(tmp_path)
    server = FakeServer("map_server", y, delay=1.5)
    cli = rclpy.create_node("ob15_test_cli")                  # nobody spins this node, like rederive_predock
    try:
        assert fetch_current_map_id(cli, spin=True) == map_id(y)
    finally:
        cli.destroy_node()
        server.close()


def test_live_only_when_slam_toolbox_is_there_and_map_server_is_not(ros):
    slam = rclpy.create_node("slam_toolbox")
    cli = rclpy.create_node("ob15_test_cli2")
    try:
        time.sleep(1.0)
        assert fetch_current_map_id(cli, spin=True, wait_s=0.5) == LIVE
    finally:
        cli.destroy_node()
        slam.destroy_node()


def test_nothing_running_is_unknown_not_live(ros):
    cli = rclpy.create_node("ob15_test_cli3")
    try:
        assert fetch_current_map_id(cli, spin=True, wait_s=0.5) is None
    finally:
        cli.destroy_node()
