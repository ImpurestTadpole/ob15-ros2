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

import math
import subprocess
from typing import Optional

import yaml
import rclpy
from rclpy.action import ActionClient, ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped, Quaternion
from nav2_msgs.action import NavigateToPose
from std_srvs.srv import Trigger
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
        self.declare_parameter("lift_settle_s", 3.0)  # seconds to wait after SetLiftHeight
        self.declare_parameter("nav_timeout_s", 60.0)
        self.declare_parameter("policy_timeout_s", 60.0)
        self.declare_parameter("lerobot_python",
                               "/home/jetson/miniconda3/envs/lerobot/bin/python")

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

        # ── 3. Pre-position lift ─────────────────────────────────────────────
        lift_mm = zone.get("lift_height_mm", 0)
        if lift_mm:
            feedback.status = f"setting_lift_{lift_mm}mm"
            goal_handle.publish_feedback(feedback)
            self._set_lift_height(lift_mm)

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

    def _set_lift_height(self, target_mm: float) -> None:
        """Pre-position lift via a one-shot ob15 CLI call before policy runs."""
        python = self.get_parameter("lerobot_python").value
        settle_s = self.get_parameter("lift_settle_s").value
        script = (
            f"from lerobot.robots.utils import make_robot_from_config; "
            f"from lerobot.robots.ob15.config_ob15 import OB15Config; "
            f"import time; "
            f"cfg = OB15Config(); "
            f"cfg.lift_axis.home_on_connect = True; "
            f"r = make_robot_from_config(cfg); "
            f"r.connect(); "
            f"r.lift_axis.apply_action({{\"gantry.height_mm\": {target_mm}}}); "
            f"time.sleep({settle_s}); "
            f"r.disconnect()"
        )
        self.get_logger().info(f"Pre-positioning lift to {target_mm} mm ...")
        try:
            subprocess.run(
                [python, "-c", script],
                timeout=30.0,
                check=False,
            )
        except subprocess.TimeoutExpired:
            self.get_logger().warn("Lift pre-position timed out — continuing")
        except Exception as exc:
            self.get_logger().warn(f"Lift pre-position error: {exc} — continuing")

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
