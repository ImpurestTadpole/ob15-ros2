"""ROS node: Foxglove click-to-navigate. /ob15/nav_goal (PoseStamped, frame map) -> checked -> Nav2 NavigateToPose. Status on /ob15/nav_goal/status
(latched JSON), cancel with the Trigger service /ob15/nav_goal/cancel. Started by the launch file in the interact / drive profiles. It publishes no velocity."""

import json
import math
import time

import rclpy
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from ob15_foxglove.nav_logic import MapInfo, check_goal, quaternion_yaw


class NavRelay(Node):
    def __init__(self) -> None:
        super().__init__("foxglove_nav_relay")
        self.declare_parameter("min_interval_s", 0.3)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.info: MapInfo | None = None
        self.estop: bool | None = None
        self.gh = None
        self.goal_desc: dict = {}
        self.last_accept = -1e9
        self.last_fb = 0.0
        self.client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.status_pub = self.create_publisher(String, "/ob15/nav_goal/status", latched)
        self.create_subscription(OccupancyGrid, "/map", self._on_map, latched)
        self.create_subscription(Bool, "/e_stop", lambda m: setattr(self, "estop", bool(m.data)), 10)
        self.create_subscription(PoseStamped, "/ob15/nav_goal", self._on_goal, 10)
        self.create_service(Trigger, "/ob15/nav_goal/cancel", self._on_cancel)
        self._status("idle")
        self.get_logger().info("nav relay: /ob15/nav_goal -> navigate_to_pose (map frame, inside the loaded map, not while e-stopped)")

    # -- status ---------------------------------------------------------------
    def _status(self, state: str, **kw) -> None:
        d = {"state": state, **self.goal_desc, **kw}
        self.status_pub.publish(String(data=json.dumps(d)))
        self.get_logger().info(f"nav: {d}")

    def _on_map(self, m: OccupancyGrid) -> None:
        o = m.info.origin
        self.info = MapInfo(o.position.x, o.position.y, float(m.info.resolution), int(m.info.width), int(m.info.height), m.data,
                            quaternion_yaw(o.orientation.x, o.orientation.y, o.orientation.z, o.orientation.w) or 0.0)

    # -- goals ----------------------------------------------------------------
    def _on_goal(self, m: PoseStamped) -> None:
        p, q = m.pose.position, m.pose.orientation
        ok, why, yaw = check_goal(m.header.frame_id, float(p.x), float(p.y), (q.x, q.y, q.z, q.w), self.info, self.estop)
        self.goal_desc = {"x": round(float(p.x), 3), "y": round(float(p.y), 3), "yaw_deg": round(math.degrees(yaw), 1)}
        now = time.monotonic()
        if ok and now - self.last_accept < float(self.get_parameter("min_interval_s").value):
            ok, why = False, "goal ignored: another one arrived less than a moment ago"
        if ok and not self.client.wait_for_server(timeout_sec=0.5):
            ok, why = False, "navigate_to_pose is not available: is navigation running?"
        if not ok:
            return self._status("refused", reason=why)
        self.last_accept = now
        if self.gh is not None:                                    # a new click replaces the old goal
            self.gh.cancel_goal_async()
            self.gh = None
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose = m.pose
        self._status("sending")
        self.client.send_goal_async(goal, feedback_callback=self._on_fb).add_done_callback(self._on_response)

    def _on_response(self, fut) -> None:
        gh = fut.result()
        if not gh.accepted:
            return self._status("refused", reason="Nav2 rejected the goal")
        self.gh = gh
        self._status("navigating")
        gh.get_result_async().add_done_callback(lambda f, g=gh: self._on_result(f, g))

    def _on_fb(self, fb) -> None:
        now = time.monotonic()
        if now - self.last_fb >= 1.0:
            self.last_fb = now
            self._status("navigating", remaining_m=round(float(fb.feedback.distance_remaining), 2))

    def _on_result(self, fut, gh) -> None:
        if gh is not self.gh:                                      # replaced or cancelled already: its status was reported
            return
        self.gh = None
        code = fut.result().status                                 # action_msgs GoalStatus: 4 succeeded, 5 canceled, 6 aborted
        self._status({4: "succeeded", 5: "canceled", 6: "aborted"}.get(code, f"finished({code})"))

    def _on_cancel(self, _req, res):
        if self.gh is None:
            res.success, res.message = False, "no navigation goal from Foxglove is active"
            return res
        self.gh.cancel_goal_async()
        self.gh = None
        self._status("canceled")
        res.success, res.message = True, "navigation goal canceled"
        return res


def main() -> None:
    rclpy.init()
    node = NavRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
