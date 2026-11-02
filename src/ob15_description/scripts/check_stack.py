#!/usr/bin/env python3
"""check_stack.py -- is every part of the running OB15 nav stack alive and publishing?

Run on the Jetson (or any machine on the same ROS_DOMAIN_ID) after
nav_bringup.launch.py has been up for ~40 s (RealSense + safety grace periods):

    ros2 run ob15_description check_stack.py            # ~8-13 s: discovery + 5 s sample
    ros2 run ob15_description check_stack.py --seconds 10

Prints one line per check: PASS / WARN / FAIL. Exit code 1 if anything FAILs.
Topics are only sampled -- nothing is commanded, the robot does not move.
"""

import argparse
import sys
import time

import rclpy
from lifecycle_msgs.srv import GetState
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.time import Time
from rosidl_runtime_py.utilities import get_message
from tf2_ros import Buffer, TransformListener

# (topic, min_hz, what, required) -- min_hz 0 = "at least one message" (latched/slow topics)
TOPICS = [
    ("/scan", 5.0, "LD06 lidar", True),
    ("/odom", 10.0, "kiwi drive wheel odometry", True),
    ("/joint_states", 5.0, "wheel/arm/head joint states", True),
    ("/camera/camera/color/image_raw", 5.0, "RealSense colour", False),
    ("/camera/camera/depth/color/points", 2.0, "RealSense point cloud (STVL input)", False),
    ("/camera/camera/imu", 50.0, "RealSense IMU (safety IMU when imu_type:=none)", False),
    ("/bno055/imu", 20.0, "BNO055 IMU (absent is expected with imu_type:=none)", False),
    ("/odometry/filtered", 10.0, "EKF output (absent is expected with imu_type:=none)", False),
    ("/map", 0.0, "AMCL map (map_server)", True),
    ("/map_static", 0.0, "full-height planning map (static_map)", False),
    ("/keepout_filter_mask", 0.0, "keepout mask", False),
    ("/speed_filter_mask", 0.0, "speed mask", False),
    ("/amcl_pose", 0.0, "AMCL pose (only after 2D Pose Estimate or the robot moves)", False),
    ("/global_costmap/costmap", 0.0, "global costmap", True),
    ("/local_costmap/costmap", 0.5, "local costmap", True),
    ("/e_stop", 0.5, "safety_monitor E-stop state", True),
]

LIFECYCLE_NODES = [
    "map_server", "amcl", "planner_server", "controller_server", "behavior_server",
    "bt_navigator", "velocity_smoother",
]

TF_CHAIN = [("map", "odom"), ("odom", "base_link"), ("base_link", "lidar")]


class Checker(Node):
    def __init__(self) -> None:
        super().__init__("ob15_check_stack")
        self.counts: dict[str, int] = {}
        self.last: dict[str, object] = {}
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def subscribe(self, topic: str, type_name: str) -> None:
        self.counts[topic] = 0
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)

        def cb(msg, t=topic):
            self.counts[t] += 1
            self.last[t] = msg

        msg_type = get_message(type_name)
        self.create_subscription(msg_type, topic, cb, qos_profile_sensor_data)
        if topic in ("/map", "/map_static", "/keepout_filter_mask", "/speed_filter_mask",
                     "/global_costmap/costmap"):
            self.create_subscription(msg_type, topic, cb, latched)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=5.0)
    args = ap.parse_args()

    rclpy.init()
    node = Checker()
    # DDS discovery of a ~40-node graph can take several seconds: keep re-reading the
    # graph and subscribe to each topic as it appears; rates are measured per topic from
    # the moment it was subscribed.
    discovery_s = 8.0
    sub_time: dict[str, float] = {}
    wanted = {t[0] for t in TOPICS}
    start = time.time()
    next_scan = 0.0
    while True:
        now = time.time()
        if now >= next_scan and now - start < discovery_s:
            for topic, type_names in node.get_topic_names_and_types():
                if topic in wanted and topic not in sub_time:
                    node.subscribe(topic, type_names[0])
                    sub_time[topic] = now
            next_scan = now + 0.5
        done = now - start >= discovery_s and all(
            now - t >= args.seconds for t in sub_time.values())
        if done:
            break
        rclpy.spin_once(node, timeout_sec=0.05)
    end = time.time()

    results: list[tuple[str, str, str]] = []
    for topic, min_hz, what, required in TOPICS:
        bad = "FAIL" if required else "WARN"
        if topic not in sub_time:
            results.append((bad, topic, f"{what}: topic does not exist"))
            continue
        elapsed = end - sub_time[topic]
        n = node.counts.get(topic, 0)
        hz = n / elapsed
        if n == 0:
            results.append((bad, topic, f"{what}: no messages in {elapsed:.0f} s"))
        elif hz < min_hz:
            results.append(("WARN", topic, f"{what}: {hz:.1f} Hz (expected >= {min_hz})"))
        else:
            results.append(("PASS", topic, f"{what}: {hz:.1f} Hz" if min_hz else f"{what}: received"))

    # The global costmap must take its size/origin from the static map. If the static
    # layer never got a map it stays at the 100x100-cell default from (0, 0) -- it still
    # publishes, so the rate check above can't catch that.
    gmap = node.last.get("/global_costmap/costmap")
    ref = node.last.get("/map_static") or node.last.get("/map")
    if gmap is not None and ref is not None:
        g, r = gmap.info, ref.info
        same = (g.width, g.height) == (r.width, r.height) and \
            abs(g.origin.position.x - r.origin.position.x) < 1e-3 and \
            abs(g.origin.position.y - r.origin.position.y) < 1e-3
        detail = (f"{g.width}x{g.height} cells, origin ({g.origin.position.x:.2f}, "
                  f"{g.origin.position.y:.2f})")
        results.append(("PASS", "global costmap size", f"{detail} matches the static map") if same else
                       ("FAIL", "global costmap size",
                        f"{detail}, map is {r.width}x{r.height} at ({r.origin.position.x:.2f}, "
                        f"{r.origin.position.y:.2f}) -- static_layer got no map (check its map_topic)"))

    estop = node.last.get("/e_stop")
    if estop is not None:
        results.append(("FAIL" if estop.data else "PASS", "/e_stop",
                        "E-STOP LATCHED -- wheels will not move "
                        "(ros2 service call /safety_monitor/reset_estop std_srvs/srv/Trigger)"
                        if estop.data else "E-stop clear"))

    for parent, child in TF_CHAIN:
        try:
            node.tf_buffer.lookup_transform(parent, child, Time(), timeout=Duration(seconds=1.0))
            results.append(("PASS", f"tf {parent}->{child}", "available"))
        except Exception as exc:  # noqa: BLE001 -- report any tf failure
            hint = " (AMCL publishes this only after an initial pose)" if parent == "map" else ""
            results.append(("FAIL", f"tf {parent}->{child}", f"{type(exc).__name__}{hint}"))

    for name in LIFECYCLE_NODES:
        cli = node.create_client(GetState, f"/{name}/get_state")
        if not cli.wait_for_service(timeout_sec=3.0):
            results.append(("FAIL", f"node {name}", "not running"))
            continue
        # Under full nav load the Jetson can take several seconds to answer; a node
        # that is truly gone fails wait_for_service above instead.
        state = "no reply"
        for _ in range(2):
            fut = cli.call_async(GetState.Request())
            rclpy.spin_until_future_complete(node, fut, timeout_sec=5.0)
            if fut.result():
                state = fut.result().current_state.label
                break
        results.append(("PASS" if state == "active" else "FAIL", f"node {name}", state))

    width = max(len(r[1]) for r in results)
    for status, name, detail in results:
        print(f"{status:4s}  {name:{width}s}  {detail}")
    fails = sum(r[0] == "FAIL" for r in results)
    warns = sum(r[0] == "WARN" for r in results)
    print(f"\n{len(results)} checks: {fails} FAIL, {warns} WARN")
    node.destroy_node()
    rclpy.shutdown()
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
