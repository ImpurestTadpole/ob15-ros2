#!/usr/bin/env python3
"""go_home_node — send the OB15 to a known home pose via Nav2.

Services:
    ~/go_home   (std_srvs/Trigger) — start navigating to the configured home
                pose. Returns immediately once Nav2 accepts the goal (does
                not block until arrival); success=false if Nav2 rejects it
                or the action server isn't up.
    ~/cancel    (std_srvs/Trigger) — cancel an in-progress go_home navigation.

Publishes:
    ~/status (std_msgs/String) — "idle" | "navigating" | "succeeded" | "failed"

Home pose comes from config/home_pose.yaml (param home_pose_file), same
x/y/yaw + frame_id shape as robot_zones' parking_pose entries. Uses the same
NavigateToPose action client pattern as skill_executor_node.py's
_navigate_to_zone (async goal send/result await, not spin_until_future_complete,
to avoid deadlocking the single-threaded executor from within a callback).
"""

from __future__ import annotations

import math
import os

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Quaternion
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger


def _default_home_pose_file() -> str:
    return os.path.join(
        get_package_share_directory("ob15_description"), "config", "home_pose.yaml"
    )


class GoHomeNode(Node):
    def __init__(self) -> None:
        super().__init__("go_home_node")

        self.declare_parameter("home_pose_file", _default_home_pose_file())
        self.declare_parameter("nav_timeout_s", 120.0)

        self._home_pose = self._load_home_pose()
        self._status_pub = self.create_publisher(String, "~/status", 10)
        self._set_status("idle")

        cb = ReentrantCallbackGroup()
        self._nav_client = ActionClient(self, NavigateToPose, "/navigate_to_pose", callback_group=cb)
        self._goal_handle = None

        self.create_service(Trigger, "~/go_home", self._go_home_cb, callback_group=cb)
        self.create_service(Trigger, "~/cancel", self._cancel_cb, callback_group=cb)

        self.get_logger().info(
            f"go_home_node ready — home=({self._home_pose['x']:.2f}, "
            f"{self._home_pose['y']:.2f}, yaw={math.degrees(self._home_pose['yaw']):.1f}°) "
            f"frame={self._home_pose['frame_id']}"
        )

    def _load_home_pose(self) -> dict:
        path = self.get_parameter("home_pose_file").value
        try:
            with open(path) as f:
                data = yaml.safe_load(f) or {}
        except OSError as exc:
            self.get_logger().error(f"Could not read home_pose_file {path}: {exc}; defaulting to map origin")
            data = {}
        pose = data.get("home_pose", {})
        return {
            "frame_id": pose.get("frame_id", "map"),
            "x": float(pose.get("x", 0.0)),
            "y": float(pose.get("y", 0.0)),
            "yaw": float(pose.get("yaw", 0.0)),
        }

    def _set_status(self, status: str) -> None:
        self._status_pub.publish(String(data=status))

    # ── services ─────────────────────────────────────────────────────────────

    def _go_home_cb(self, _request, response):
        if self._goal_handle is not None:
            response.success = False
            response.message = "Already navigating home"
            return response

        if not self._nav_client.wait_for_server(timeout_sec=5.0):
            response.success = False
            response.message = "NavigateToPose action server unavailable"
            return response

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = self._home_pose["frame_id"]
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = self._home_pose["x"]
        goal.pose.pose.position.y = self._home_pose["y"]
        half = self._home_pose["yaw"] * 0.5
        goal.pose.pose.orientation = Quaternion(x=0.0, y=0.0, z=math.sin(half), w=math.cos(half))

        self._set_status("navigating")
        send_fut = self._nav_client.send_goal_async(goal)
        send_fut.add_done_callback(self._on_goal_response)

        response.success = True
        response.message = "Navigation to home started"
        return response

    def _cancel_cb(self, _request, response):
        if self._goal_handle is None:
            response.success = False
            response.message = "Not currently navigating home"
            return response
        self._goal_handle.cancel_goal_async()
        response.success = True
        response.message = "Cancel requested"
        return response

    # ── NavigateToPose callbacks ────────────────────────────────────────────

    def _on_goal_response(self, future):
        goal_handle = future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("Nav2 rejected go_home goal")
            self._set_status("failed")
            self._goal_handle = None
            return
        self._goal_handle = goal_handle
        result_fut = goal_handle.get_result_async()
        result_fut.add_done_callback(self._on_result)

    def _on_result(self, future):
        result = future.result()
        self._goal_handle = None
        if result is not None and result.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info("go_home: arrived")
            self._set_status("succeeded")
        else:
            status = result.status if result is not None else "unknown"
            self.get_logger().warn(f"go_home: did not succeed (status={status})")
            self._set_status("failed")


def main():
    rclpy.init()
    node = GoHomeNode()
    from rclpy.executors import MultiThreadedExecutor

    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
