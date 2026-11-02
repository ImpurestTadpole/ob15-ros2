"""
skill_executor — orchestrates nav → lift-preset → policy for one skill episode.

This node does NOT use BehaviorTree.CPP; it implements the same three-step
sequence in plain Python using rclpy actions.  The BT.CPP upgrade is deferred
until there are 3+ skills that need different tree structures.

Sequence for each skill invocation:
  1. NavigateToPose (Nav2) → drive to zone parking_pose
  2. SetLiftHeight          → pre-position lift for the zone (via ob15 CLI)
  3. RunPolicy (bridge)     → execute the policy; Nav2 is dormant

Topic / service interface:
  Action server: ~/execute_skill (ExecuteSkill — see action definition below)
  Uses:
    /navigate_to_pose        (nav2_msgs/NavigateToPose)
    ~/run_policy             (skill_msgs/RunPolicy)     via bridge node
    /zone_server/list_zones  (std_srvs/Trigger)
    /zone_server/get_zone    (std_srvs/Trigger)
"""

from __future__ import annotations

import json
import math
import os
import subprocess
from typing import Optional

import yaml
import rclpy
from rclpy.action import ActionClient, ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped, Quaternion
from nav2_msgs.action import NavigateToPose
from std_srvs.srv import SetBool, Trigger
from robot_zones_msgs.srv import GetZone
from skill_msgs.action import RunPolicy

# ---------------------------------------------------------------------------
# inline action definition (avoids a separate skill_executor_msgs package)
# We define ExecuteSkill inline here; callers send a raw action goal dict.
# ---------------------------------------------------------------------------
# ExecuteSkill.action (inline):
#   Goal:   string zone_name, string policy_key
#   Result: bool success, string failure_reason
#   Feedback: string status, float32 elapsed_s
#
# Since we can't define a new action type without a msgs package, we re-use
# RunPolicy.action as the external interface for now — the zone_name is
# passed as task_description, and policy_path is looked up from the zone file.
#
# This is intentionally pragmatic.  When skill_executor_msgs is added,
# replace the action type here.


class SkillExecutorNode(Node):
    def __init__(self) -> None:
        super().__init__("skill_executor")

        self.declare_parameter("zones_file", "")     # empty = use zone_server
        self.declare_parameter("ready_pose_timeout_s", 45.0)  # closed-loop pre-position budget
        self.declare_parameter("nav_timeout_s", 60.0)
        self.declare_parameter("policy_timeout_s", 60.0)
        self.declare_parameter("lerobot_python",
                               "/home/jetson/miniforge3/envs/lerobot/bin/python")

        self._zones: dict[str, dict] = {}
        self._load_zones_local()

        cb = ReentrantCallbackGroup()

        # Nav2 action client
        self._nav_client = ActionClient(
            self, NavigateToPose, "/navigate_to_pose", callback_group=cb
        )

        # Bridge action client
        self._bridge_client = ActionClient(
            self, RunPolicy, "/lerobot_bridge_node/run_policy", callback_group=cb
        )

        # Bus handoff: true = nav nodes release ttyACM0/ttyACM1 so LeRobot can open them
        self._lerobot_mode_cli = self.create_client(
            SetBool, "/lerobot_bridge_node/lerobot_mode", callback_group=cb
        )

        # Zone server clients
        self._zone_list_cli = self.create_client(
            Trigger, "/zone_server/list_zones", callback_group=cb
        )
        self._zone_get_cli = self.create_client(
            GetZone, "/zone_server/get_zone", callback_group=cb
        )

        # Our own action server (re-uses RunPolicy action type for now)
        self._server = ActionServer(
            self,
            RunPolicy,
            "~/execute_skill",
            goal_callback=self._goal_cb,
            cancel_callback=self._cancel_cb,
            execute_callback=self._execute_cb,
            callback_group=cb,
        )

        self.get_logger().info("skill_executor ready")

    # ── zone data ─────────────────────────────────────────────────────────────

    def _load_zones_local(self) -> None:
        """Load zones from local file if configured (bypasses zone_server)."""
        path = self.get_parameter("zones_file").value
        if not path:
            return
        import os
        if not os.path.isfile(path):
            self.get_logger().warn(f"zones_file not found: {path}")
            return
        with open(path) as fh:
            data = yaml.safe_load(fh) or {}
        for zone in data.get("zones", []):
            name = zone.get("name")
            if name:
                self._zones[name] = zone
        self.get_logger().info(
            f"Loaded {len(self._zones)} zones from {path}"
        )

    async def _get_zone(self, name: str) -> Optional[dict]:
        """Return zone dict by name (local cache first, then zone_server)."""
        if name in self._zones:
            return self._zones[name]
        # Try zone_server
        if self._zone_get_cli.wait_for_service(timeout_sec=3.0):
            req = GetZone.Request()
            req.name = name
            fut = self._zone_get_cli.call_async(req)
            result = await self._await_with_timeout(fut, 5.0)
            if result is not None and result.success:
                zone = yaml.safe_load(result.zone_yaml)
                self._zones[name] = zone
                return zone
        self.get_logger().error(f"Zone '{name}' not found")
        return None

    async def _await_with_timeout(self, fut, timeout_s: float):
        """Await an rclpy Future from within an async callback, bounded by a timeout.

        Must not use rclpy.spin_until_future_complete here: that re-enters the
        executor that is already spinning this coroutine and deadlocks under
        the default single-threaded executor. Awaiting the future directly
        lets the executor keep servicing it while we wait; the timer (driven
        by the same executor) cancels the future if it's taking too long.
        """
        timer = self.create_timer(timeout_s, lambda: fut.cancel() if not fut.done() else None)
        try:
            return await fut
        except Exception:
            return None
        finally:
            timer.cancel()
            self.destroy_timer(timer)

    # ── action server callbacks ───────────────────────────────────────────────

    def _goal_cb(self, _goal) -> GoalResponse:
        return GoalResponse.ACCEPT

    def _cancel_cb(self, _goal_handle) -> CancelResponse:
        return CancelResponse.ACCEPT

    async def _execute_cb(self, goal_handle):
        """
        Main skill execution sequence.
        Uses RunPolicy goal fields:
          policy_path        = zone_name (we look up the policy from zone data)
          task_description   = free-text (forwarded to policy)
          timeout_s          = per-episode timeout
        """
        result = RunPolicy.Result()
        feedback = RunPolicy.Feedback()

        zone_name = goal_handle.request.policy_path   # overloaded field
        task_desc = goal_handle.request.task_description
        timeout_s = goal_handle.request.timeout_s

        self.get_logger().info(f"ExecuteSkill: zone={zone_name!r}  task={task_desc!r}")

        # ── 1. Look up zone ──────────────────────────────────────────────────
        zone = await self._get_zone(zone_name)
        if zone is None:
            result.success = False
            result.failure_reason = f"Zone '{zone_name}' not found"
            goal_handle.abort()
            return result

        # ── 2. Navigate to parking_pose ──────────────────────────────────────
        feedback.status = "navigating"
        goal_handle.publish_feedback(feedback)

        nav_ok = await self._navigate_to_zone(zone)
        if not nav_ok:
            result.success = False
            result.failure_reason = "Navigation to zone failed"
            goal_handle.abort()
            return result

        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
            return result

        # ── 3. Pre-position lift + head + arms ────────────────────────────────
        # Buses go to LeRobot first: the runner opens ttyACM0/ttyACM1, which the nav
        # nodes hold. RunPolicy's own release is then a no-op, and the bridge hands
        # the buses back to nav when the policy finishes.
        lift_mm = zone.get("lift_height_mm", 0)
        ready_pose = zone.get("ready_pose") or {}
        if lift_mm or ready_pose:
            feedback.status = "pre_positioning"
            goal_handle.publish_feedback(feedback)
            if not await self._set_lerobot_mode(True):
                result.success = False
                result.failure_reason = "could not release nav servo buses"
                goal_handle.abort()
                return result
            ok, why = self._set_ready_pose(lift_mm, ready_pose)
            if not ok:
                await self._set_lerobot_mode(False)
                result.success = False
                result.failure_reason = f"ready pose failed: {why}"
                goal_handle.abort()
                return result

        # ── 4. Invoke policy via bridge ──────────────────────────────────────
        policies = zone.get("policies") or {}
        policy_key = task_desc.split()[0] if task_desc else "pick"
        policy_path = policies.get(policy_key, "")
        if not policy_path:
            # Fall back to first policy in zone if key not matched
            policy_path = next(iter(policies.values()), "")
        if not policy_path:
            result.success = False
            result.failure_reason = f"No policy found for zone '{zone_name}'"
            goal_handle.abort()
            return result

        feedback.status = "running_policy"
        goal_handle.publish_feedback(feedback)
        success, reason = await self._run_policy(policy_path, task_desc, timeout_s)

        result.success = success
        result.failure_reason = reason if not success else ""
        if success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return result

    # ── step implementations ──────────────────────────────────────────────────

    async def _navigate_to_zone(self, zone: dict) -> bool:
        pose_data = zone.get("parking_pose", {})
        x = float(pose_data.get("x", 0.0))
        y = float(pose_data.get("y", 0.0))
        yaw = float(pose_data.get("yaw", 0.0))

        if not self._nav_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error("NavigateToPose action server unavailable")
            return False

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        # Yaw to quaternion (z-axis rotation)
        half = yaw * 0.5
        goal.pose.pose.orientation = Quaternion(
            x=0.0, y=0.0, z=math.sin(half), w=math.cos(half)
        )

        timeout_s = self.get_parameter("nav_timeout_s").value
        self.get_logger().info(f"Navigating to ({x:.2f}, {y:.2f}, yaw={math.degrees(yaw):.1f}°)")
        send_fut = self._nav_client.send_goal_async(goal)
        gh = await self._await_with_timeout(send_fut, 10.0)

        if gh is None:
            return False
        if not gh.accepted:
            self.get_logger().error("Nav2 rejected navigation goal")
            return False

        result_fut = gh.get_result_async()
        result = await self._await_with_timeout(result_fut, timeout_s)

        if result is None:
            self.get_logger().error("Navigation timed out")
            return False

        # GoalStatus.STATUS_SUCCEEDED = 4
        return result.status == 4

    async def _set_lerobot_mode(self, enable: bool) -> bool:
        """Ask the bridge to hand the servo buses to LeRobot (True) or back to nav (False)."""
        if not self._lerobot_mode_cli.wait_for_service(timeout_sec=5.0):
            self.get_logger().error("/lerobot_bridge_node/lerobot_mode unavailable")
            return False
        res = await self._await_with_timeout(
            self._lerobot_mode_cli.call_async(SetBool.Request(data=enable)), 20.0
        )
        if res is None or not res.success:
            self.get_logger().error(f"lerobot_mode({enable}) failed: {getattr(res, 'message', 'timeout')}")
            return False
        return True

    def _set_ready_pose(self, lift_mm: float, ready_pose: dict) -> tuple[bool, str]:
        """Drive lift + head + arms to the zone's ready pose (closed loop, see
        ready_pose_runner.py). Caller must have released the nav buses first.

        ready_pose keys: "<joint>_deg" for body joints (degrees, matching the ROS
        joint_states radians via the calibration mid-point offsets), "<gripper>_pct"
        for grippers (0-100, LeRobot's fixed RANGE_0_100 gripper convention).
        """
        action: dict[str, float] = {}
        for key, val in ready_pose.items():
            if key.endswith("_deg") and "gripper" not in key:
                action[f"{key[:-4]}.pos"] = float(val)
            elif key.endswith("_pct") and "gripper" in key:
                action[f"{key[:-4]}.pos"] = float(val)
            else:
                return False, (f"bad ready_pose key {key!r}: use <joint>_deg for body "
                               "joints, <gripper>_pct for grippers")

        python = self.get_parameter("lerobot_python").value
        timeout_s = float(self.get_parameter("ready_pose_timeout_s").value)
        runner = os.path.join(os.path.dirname(os.path.abspath(__file__)), "ready_pose_runner.py")
        self.get_logger().info(f"Pre-positioning: lift={lift_mm}mm ready_pose={ready_pose}")
        try:
            proc = subprocess.run(
                [python, runner, json.dumps(action), str(float(lift_mm or 0)), str(timeout_s)],
                stdin=subprocess.DEVNULL,  # LeRobot's connect() prompts if stdin is a tty
                capture_output=True, text=True,
                timeout=timeout_s + 60.0,   # + connect and lift homing
            )
        except subprocess.TimeoutExpired:
            return False, "runner timed out"
        tail = (proc.stdout.strip().splitlines() or [""])[-1]
        if proc.returncode != 0:
            self.get_logger().error(f"ready_pose_runner rc={proc.returncode}: {tail}\n{proc.stderr[-800:]}")
            return False, tail or f"rc={proc.returncode}"
        self.get_logger().info(tail)
        return True, tail

    async def _run_policy(
        self, policy_path: str, task_desc: str, timeout_s: float
    ) -> tuple[bool, str]:
        if not self._bridge_client.wait_for_server(timeout_sec=10.0):
            return False, "bridge action server unavailable"

        goal = RunPolicy.Goal()
        goal.policy_path = policy_path
        goal.task_description = task_desc
        goal.timeout_s = timeout_s

        send_fut = self._bridge_client.send_goal_async(goal)
        gh = await self._await_with_timeout(send_fut, 10.0)

        if gh is None:
            return False, "bridge goal send timed out"
        if not gh.accepted:
            return False, "bridge rejected RunPolicy goal"

        result_fut = gh.get_result_async()
        wrapped_result = await self._await_with_timeout(result_fut, timeout_s + 30.0)

        if wrapped_result is None:
            return False, "bridge result timed out"

        res = wrapped_result.result
        return res.success, res.failure_reason


# ---------------------------------------------------------------------------
# entry point
# ---------------------------------------------------------------------------

def main(args=None) -> None:
    rclpy.init(args=args)
    node = SkillExecutorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
