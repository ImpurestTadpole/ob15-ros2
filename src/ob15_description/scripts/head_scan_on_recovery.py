#!/usr/bin/env python3
"""Sweep the head camera when Nav2 falls back to a recovery behavior.

Nav2's default recovery behaviors (Spin, BackUp, Wait) fire when the planner/
controller is stuck or the local costmap looks blocked -- i.e. Nav2 itself is
signalling "uncertain". The head-mounted RealSense normally holds a fixed nav
tilt (see head_tilt startup gap noted in mapping_stack_decision.md-adjacent
discussion: nothing commands head_tilt_joint during nav_bringup, it just sits
at ros2_control's initial_value), so low obstacles like table legs outside
that fixed FOV can be invisible until the robot is already close. This node
watches the three behavior action servers' status topics and, when one starts
executing, drives head_tilt (and optionally head_pan) through a short sweep
toward the floor and back so the depth_cloud observation source in nav2's
VoxelLayer gets a fresh look at ground-level obstacles before Nav2 retries.

This does not modify Nav2's behavior tree -- it is a plain side-effect node
triggered off the same action status topics rclpy/rqt would show you, so it
works with the stock nav2_bringup BT XML (no custom BT plugin needed).

Requires head_controller (joint_trajectory_controller) to be active, i.e.
this is meant to run alongside bringup.launch.py's arm/head ros2_control,
not with nav_bringup.launch.py alone.
"""

import math
from threading import Lock

import rclpy
from action_msgs.msg import GoalStatusArray
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from trajectory_msgs.msg import JointTrajectoryPoint

RECOVERY_STATUS_TOPICS = (
    "/spin/_action/status",
    "/backup/_action/status",
    "/wait/_action/status",
)


def _status_qos():
    return QoSProfile(
        depth=10,
        reliability=ReliabilityPolicy.RELIABLE,
        history=HistoryPolicy.KEEP_LAST,
    )


class HeadScanOnRecovery(Node):
    def __init__(self):
        super().__init__("head_scan_on_recovery")

        self.declare_parameter("nav_pan", 0.0)
        self.declare_parameter("nav_tilt", 0.0)
        # NOTE: sign of "toward floor" for head_tilt_joint (axis xyz="0 -1 0" in
        # ob15.xacro) has not been confirmed against real hardware. Verify on the
        # robot and flip scan_tilt_down's sign if this pitches the camera up
        # instead of down before relying on this in a cluttered room.
        self.declare_parameter("scan_tilt_down", -0.5)
        self.declare_parameter("scan_pan_offsets", [0.0, -0.3, 0.3])
        self.declare_parameter("dwell_seconds", 0.8)
        self.declare_parameter("segment_seconds", 0.6)
        self.declare_parameter(
            "head_controller_action", "/head_controller/follow_joint_trajectory"
        )

        self._nav_pan = float(self.get_parameter("nav_pan").value)
        self._nav_tilt = float(self.get_parameter("nav_tilt").value)
        self._scan_tilt = float(self.get_parameter("scan_tilt_down").value)
        self._pan_offsets = [float(v) for v in self.get_parameter("scan_pan_offsets").value]
        self._dwell = float(self.get_parameter("dwell_seconds").value)
        self._segment = float(self.get_parameter("segment_seconds").value)

        action_name = self.get_parameter("head_controller_action").value
        self._client = ActionClient(self, FollowJointTrajectory, action_name)

        self._lock = Lock()
        self._busy = False
        self._prev_executing = {topic: False for topic in RECOVERY_STATUS_TOPICS}

        for topic in RECOVERY_STATUS_TOPICS:
            self.create_subscription(
                GoalStatusArray, topic, self._make_status_cb(topic), _status_qos()
            )

        self.get_logger().info(
            f"head_scan_on_recovery: watching {RECOVERY_STATUS_TOPICS} for recovery starts, "
            f"will sweep head_tilt to {self._scan_tilt:.2f} rad via {action_name}"
        )

    def _make_status_cb(self, topic):
        def _cb(msg: GoalStatusArray):
            executing = any(
                s.status == GoalStatus.STATUS_EXECUTING for s in msg.status_list
            )
            rising_edge = executing and not self._prev_executing[topic]
            self._prev_executing[topic] = executing
            if rising_edge:
                self.get_logger().info(f"recovery behavior active on {topic}: triggering head scan")
                self._start_scan()

        return _cb

    def _start_scan(self):
        with self._lock:
            if self._busy:
                self.get_logger().debug("scan already in progress, skipping trigger")
                return
            self._busy = True

        if not self._client.wait_for_server(timeout_sec=1.0):
            self.get_logger().warn(
                "head_controller action server not available, skipping scan"
            )
            with self._lock:
                self._busy = False
            return

        waypoints = [(self._nav_pan + off, self._scan_tilt) for off in self._pan_offsets]
        waypoints.append((self._nav_pan, self._nav_tilt))
        self._send_sequence(waypoints, idx=0)

    def _send_sequence(self, waypoints, idx):
        if idx >= len(waypoints):
            with self._lock:
                self._busy = False
            self.get_logger().info("head scan sequence complete, back at nav pose")
            return

        pan, tilt = waypoints[idx]
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ["head_pan_joint", "head_tilt_joint"]
        point = JointTrajectoryPoint()
        point.positions = [pan, tilt]
        point.time_from_start.sec = int(self._segment)
        point.time_from_start.nanosec = int((self._segment % 1.0) * 1e9)
        goal.trajectory.points = [point]

        future = self._client.send_goal_async(goal)
        future.add_done_callback(
            lambda f: self._on_goal_response(f, waypoints, idx)
        )

    def _on_goal_response(self, future, waypoints, idx):
        goal_handle = future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().warn(f"head scan waypoint {idx} rejected, aborting sequence")
            with self._lock:
                self._busy = False
            return

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda f: self._on_waypoint_done(waypoints, idx)
        )

    def _on_waypoint_done(self, waypoints, idx):
        # Dwell so depth_cloud/VoxelLayer marks new voxels at this tilt before moving on.
        self._one_shot(self._dwell, lambda: self._send_sequence(waypoints, idx + 1))

    def _one_shot(self, delay, callback):
        timer_holder = {}

        def _fire():
            callback()
            timer_holder["t"].cancel()

        timer_holder["t"] = self.create_timer(delay, _fire)


def main():
    rclpy.init()
    node = HeadScanOnRecovery()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
