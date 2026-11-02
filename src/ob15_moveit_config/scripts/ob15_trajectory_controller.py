#!/usr/bin/env python3
"""
ob15_trajectory_controller — executes MoveIt trajectories on the REAL OB15.

Serves the FollowJointTrajectory actions moveit_controllers.yaml points MoveIt at
(/left_arm_controller, /right_arm_controller, /head_controller) and streams
interpolated joint targets to the sts3215_node instances that already own each
Feetech bus in nav mode. No second process opens a serial port, and commanded and
reported angles share one calibration (the driver's offsets/directions), so what
MoveIt plans in /joint_states radians is what the servo gets.

  left_arm   -> /sts3215_node/readonly_position_cmd        (ttyACM0, IDs 1-5)
  right_arm  -> /head_feedback_node/readonly_position_cmd  (ttyACM1, IDs 1-5)
  head       -> /head_feedback_node/position_cmd           (ttyACM1, IDs 7-8)

Safety:
  - Rejects a trajectory whose first point isn't where the joints actually are
    (start_tolerance) -- the servos would otherwise jump.
  - Arm torque is enabled through <driver>/readonly_torque, which first writes
    Goal_Position := Present_Position, so powering up never snaps the arm.
  - Cancel/abort holds the joints at their current measured position.
  - The driver caps servo speed (readonly_max_speed), independent of this node.
  - Succeeds only when the measured joints reach the final point (goal_tolerance).
  - Only works while nav holds the buses; after bridge ~/lerobot_mode true the
    driver ignores commands and this node aborts on stale joint states.

Arms are left torqued (holding) after a trajectory; call
<driver>/readonly_torque false to let them go limp.
"""

import threading
import time

import numpy as np
import rclpy
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32MultiArray
from std_srvs.srv import SetBool

GROUPS = {
    "left_arm_controller": {
        "joints": [f"left_arm_joint_{i}" for i in range(1, 6)],
        "cmd_topic": "/sts3215_node/readonly_position_cmd",
        "torque_srv": "/sts3215_node/readonly_torque",
    },
    "right_arm_controller": {
        "joints": [f"right_arm_joint_{i}" for i in range(1, 6)],
        "cmd_topic": "/head_feedback_node/readonly_position_cmd",
        "torque_srv": "/head_feedback_node/readonly_torque",
    },
    "head_controller": {
        "joints": ["head_pan_joint", "head_tilt_joint"],
        "cmd_topic": "/head_feedback_node/position_cmd",
        "torque_srv": None,  # head is torqued by head_feedback_node at startup
    },
}


class Ob15TrajectoryController(Node):
    def __init__(self):
        super().__init__("ob15_trajectory_controller")
        self.declare_parameter("rate_hz", 50.0)
        self.declare_parameter("start_tolerance", 0.08)   # rad; readback noise + gravity sag
        self.declare_parameter("goal_tolerance", 0.05)    # rad
        self.declare_parameter("goal_time_tolerance", 3.0)  # s to settle after the last point
        self.declare_parameter("state_timeout", 0.5)      # s; older joint states = abort

        self._lock = threading.Lock()
        self._pos: dict[str, float] = {}
        self._stamp: dict[str, float] = {}
        self._active: set[str] = set()
        cb = ReentrantCallbackGroup()
        self.create_subscription(JointState, "/joint_states", self._on_js, 50, callback_group=cb)

        self._groups = {}
        for name, g in GROUPS.items():
            self._groups[name] = {
                **g,
                "pub": self.create_publisher(Float32MultiArray, g["cmd_topic"], 10),
                "torque": self.create_client(SetBool, g["torque_srv"], callback_group=cb)
                if g["torque_srv"] else None,
                "server": ActionServer(
                    self, FollowJointTrajectory, f"/{name}/follow_joint_trajectory",
                    execute_callback=lambda gh, n=name: self._execute(n, gh),
                    goal_callback=lambda req, n=name: self._on_goal(n, req),
                    cancel_callback=lambda gh: CancelResponse.ACCEPT,
                    callback_group=cb,
                ),
            }
        self.get_logger().info("ob15_trajectory_controller ready: " + ", ".join(GROUPS))

    # ── state ────────────────────────────────────────────────────────────────
    def _on_js(self, msg: JointState):
        now = time.monotonic()
        with self._lock:
            for n, p in zip(msg.name, msg.position):
                self._pos[n] = p
                self._stamp[n] = now

    def _current(self, joints):
        """Latest positions for joints, or None if any is missing/stale."""
        timeout = self.get_parameter("state_timeout").value
        now = time.monotonic()
        with self._lock:
            if any(j not in self._pos or now - self._stamp[j] > timeout for j in joints):
                return None
            return np.array([self._pos[j] for j in joints])

    # ── action plumbing ──────────────────────────────────────────────────────
    def _on_goal(self, name, req):
        if set(req.trajectory.joint_names) != set(GROUPS[name]["joints"]):
            self.get_logger().error(f"{name}: joints {req.trajectory.joint_names} != {GROUPS[name]['joints']}")
            return GoalResponse.REJECT
        with self._lock:
            if name in self._active:
                self.get_logger().error(f"{name}: already executing a trajectory")
                return GoalResponse.REJECT
            self._active.add(name)
        return GoalResponse.ACCEPT

    def _fail(self, gh, name, code, why):
        self.get_logger().error(f"{name}: {why}")
        res = FollowJointTrajectory.Result(error_code=code, error_string=why)
        gh.abort()
        return res

    def _hold(self, g):
        cur = self._current(g["joints"])
        if cur is not None:
            g["pub"].publish(Float32MultiArray(data=cur.astype(float).tolist()))

    def _execute(self, name, gh):
        try:
            return self._run(name, gh)
        finally:
            with self._lock:
                self._active.discard(name)

    def _run(self, name, gh):
        R = FollowJointTrajectory.Result
        g = self._groups[name]
        joints = g["joints"]
        traj = gh.request.trajectory
        order = [traj.joint_names.index(j) for j in joints]
        if not traj.points:
            return self._fail(gh, name, R.INVALID_GOAL, "empty trajectory")
        t = np.array([p.time_from_start.sec + p.time_from_start.nanosec * 1e-9 for p in traj.points])
        q = np.array([[p.positions[k] for k in order] for p in traj.points])  # (N, J)

        cur = self._current(joints)
        if cur is None:
            return self._fail(gh, name, R.INVALID_GOAL, "no fresh /joint_states for these joints")
        err = np.abs(cur - q[0])
        if err.max() > self.get_parameter("start_tolerance").value:
            return self._fail(gh, name, R.INVALID_GOAL,
                              f"start is {err.max():.3f} rad from the real state (joint {joints[int(err.argmax())]})")

        if g["torque"] is not None:
            if not g["torque"].wait_for_service(timeout_sec=2.0):
                return self._fail(gh, name, R.INVALID_GOAL, f"{GROUPS[name]['torque_srv']} unavailable")
            fut = g["torque"].call_async(SetBool.Request(data=True))
            deadline = time.monotonic() + 3.0
            while not fut.done() and time.monotonic() < deadline:
                time.sleep(0.01)
            if not fut.done() or not fut.result().success:
                msg = fut.result().message if fut.done() else "timeout"
                return self._fail(gh, name, R.INVALID_GOAL, f"torque enable failed: {msg}")

        period = 1.0 / self.get_parameter("rate_hz").value
        fb = FollowJointTrajectory.Feedback(joint_names=joints)
        t0 = time.monotonic()
        while True:
            if gh.is_cancel_requested:
                self._hold(g)
                gh.canceled()
                self.get_logger().info(f"{name}: canceled, holding current position")
                return R(error_code=R.SUCCESSFUL, error_string="canceled")
            el = time.monotonic() - t0
            des = np.array([np.interp(el, t, q[:, k]) for k in range(len(joints))])
            g["pub"].publish(Float32MultiArray(data=des.astype(float).tolist()))
            act = self._current(joints)
            if act is None:
                self._hold(g)
                return self._fail(gh, name, R.PATH_TOLERANCE_VIOLATED, "joint states went stale mid-trajectory")
            fb.desired.positions = des.tolist()
            fb.actual.positions = act.tolist()
            fb.error.positions = (des - act).tolist()
            gh.publish_feedback(fb)
            if el >= t[-1]:
                break
            time.sleep(period)

        final = q[-1]
        tol = self.get_parameter("goal_tolerance").value
        deadline = time.monotonic() + self.get_parameter("goal_time_tolerance").value
        while time.monotonic() < deadline:
            g["pub"].publish(Float32MultiArray(data=final.astype(float).tolist()))
            act = self._current(joints)
            if act is not None and np.abs(act - final).max() <= tol:
                gh.succeed()
                return R(error_code=R.SUCCESSFUL)
            time.sleep(period)
        act = self._current(joints)
        worst = "unknown" if act is None else f"{np.abs(act - final).max():.3f} rad"
        return self._fail(gh, name, R.GOAL_TOLERANCE_VIOLATED, f"did not reach goal (off by {worst})")


def main():
    rclpy.init()
    node = Ob15TrajectoryController()
    ex = MultiThreadedExecutor(num_threads=6)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
