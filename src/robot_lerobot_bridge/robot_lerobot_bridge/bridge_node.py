"""
robot_lerobot_bridge — ZMQ shim bridge node.

Accepts RunPolicy action goals from skill_executor and mediates the mode
switch between ROS2 navigation and LeRobot policy execution:

  NavMode: sts3215_node owns bus1 (wheels) — Nav2 commands base
  PolicyMode: ob15_host owns bus1+bus2 (arms + wheels) — policy commands all

Mode switch sequence on RunPolicy goal:
  1. Cancel Nav2 goals
  2. Shutdown sts3215 lifecycle node (releases bus1)
  3. Start ob15_host subprocess (acquires bus1 + bus2)
  4. Run inference client subprocess with requested policy
  5. Wait for inference to finish or timeout
  6. Kill ob15_host
  7. Re-activate sts3215 (returns bus1 to Nav2)
  8. Report success/failure

The 15D action space (12 arm joints + 3 base velocity) is handled entirely
within ob15_host and the inference client — this node only manages process
lifecycle and reports outcomes to ROS2.
"""

from __future__ import annotations

import os
import shlex
import socket
import subprocess
import threading
import time
from pathlib import Path
from typing import Optional

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.lifecycle import LifecycleNode
from rclpy.node import Node
from lifecycle_msgs.srv import ChangeState, GetState
from lifecycle_msgs.msg import Transition
from action_msgs.srv import CancelGoal

from skill_msgs.action import RunPolicy


# ---------------------------------------------------------------------------
# constants
# ---------------------------------------------------------------------------

_DEFAULT_LEROBOT_PYTHON = str(
    Path.home() / "miniconda3" / "envs" / "lerobot" / "bin" / "python"
)
_DEFAULT_HOST_MODULE = "lerobot.robots.ob15.ob15_host"
_HOST_STARTUP_TIMEOUT_S = 15.0
_HOST_POLL_INTERVAL_S = 0.25
_HOST_PORT_PROBE_TIMEOUT_S = 0.3
_NAV2_CANCEL_TIMEOUT_S = 5.0
_STS_TRANSITION_TIMEOUT_S = 10.0


def _tcp_port_open(host: str, port: int, timeout_s: float = _HOST_PORT_PROBE_TIMEOUT_S) -> bool:
    """True if something is actively listening on host:port right now.

    Used to detect that ob15_host has reached the point of binding its ZMQ
    cmd/observations sockets, rather than just "the process hasn't crashed
    yet" (which is all the previous fixed-sleep check actually verified).
    A bare TCP connect doesn't speak ZMTP, so it proves nothing about
    whether ob15_host has *finished homing the arms* -- only that its ZMQ
    bind() has happened. That's still a real signal (bind typically happens
    after hardware init in host-style scripts, not before), and a strictly
    stronger one than a timer, but it isn't a full application-level
    readiness probe -- see the TODO in _start_ob15_host about upgrading to
    a real ZMQ ping once ob15_host exposes a status RPC.
    """
    try:
        with socket.create_connection((host, port), timeout=timeout_s):
            return True
    except OSError:
        return False


# ---------------------------------------------------------------------------
# bridge node
# ---------------------------------------------------------------------------

class BridgeNode(Node):
    """
    ZMQ shim: RunPolicy action server that automates nav ↔ policy mode switch.
    """

    def __init__(self) -> None:
        super().__init__("lerobot_bridge_node")

        # Parameters
        self.declare_parameter("lerobot_python", _DEFAULT_LEROBOT_PYTHON)
        self.declare_parameter("ob15_host_module", _DEFAULT_HOST_MODULE)
        self.declare_parameter("zmq_cmd_port", 5555)
        self.declare_parameter("zmq_obs_port", 5556)
        self.declare_parameter("sts3215_node_name", "/sts3215_node")
        # Inference must run as a ZMQ *client* to ob15_host (which owns the
        # physical buses at this point in the handoff) -- never "ob15" direct
        # hardware, which would contend for the same serial ports ob15_host
        # already holds.
        self.declare_parameter("robot_type", "ob15_client")
        self.declare_parameter("robot_remote_ip", "127.0.0.1")
        self.declare_parameter("strategy_type", "base")
        self.declare_parameter("robot_config_path", "")  # empty = use ob15_client defaults

        self._lock = threading.Lock()
        self._policy_active = False
        self._host_proc: Optional[subprocess.Popen] = None
        self._infer_proc: Optional[subprocess.Popen] = None

        cb = ReentrantCallbackGroup()

        # Nav2 cancel client
        self._nav2_cancel = self.create_client(
            CancelGoal,
            "/navigate_to_pose/_action/cancel_goal",
            callback_group=cb,
        )

        # sts3215 lifecycle clients
        sts_name = self.get_parameter("sts3215_node_name").value
        self._sts_change = self.create_client(
            ChangeState, f"{sts_name}/change_state", callback_group=cb
        )
        self._sts_get = self.create_client(
            GetState, f"{sts_name}/get_state", callback_group=cb
        )

        # Action server
        self._action_server = ActionServer(
            self,
            RunPolicy,
            "run_policy",
            goal_callback=self._goal_cb,
            cancel_callback=self._cancel_cb,
            execute_callback=self._execute_cb,
            callback_group=cb,
        )

        self.get_logger().info("lerobot_bridge_node ready — accepting RunPolicy goals")

    # ── action server callbacks ────────────────────────────────────────────

    def _goal_cb(self, goal_request) -> GoalResponse:
        with self._lock:
            if self._policy_active:
                self.get_logger().warn("Rejecting RunPolicy — a policy is already running")
                return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _cancel_cb(self, goal_handle) -> CancelResponse:
        self.get_logger().info("RunPolicy cancel requested")
        return CancelResponse.ACCEPT

    async def _execute_cb(self, goal_handle):
        request = goal_handle.request
        result = RunPolicy.Result()
        feedback = RunPolicy.Feedback()

        self.get_logger().info(
            f"RunPolicy: policy={request.policy_path!r}  "
            f"task={request.task_description!r}  timeout={request.timeout_s}s"
        )

        with self._lock:
            self._policy_active = True

        try:
            # 1. Cancel Nav2
            feedback.status = "cancelling_nav2"
            goal_handle.publish_feedback(feedback)
            await self._cancel_nav2()

            # 2. Shutdown sts3215 to release bus1
            feedback.status = "releasing_bus"
            goal_handle.publish_feedback(feedback)
            ok = await self._sts_transition(Transition.TRANSITION_DEACTIVATE)
            if not ok:
                self.get_logger().error(
                    "sts3215 deactivate failed or timed out — aborting RunPolicy. "
                    "Starting ob15_host now would contend for the same serial bus. "
                    "Ensure bringup.launch.py is running with a lifecycle sts3215_node."
                )
                result.success = False
                result.failure_reason = "sts3215 bus release failed"
                goal_handle.abort()
                return result

            # 3. Start ob15_host
            feedback.status = "starting_host"
            goal_handle.publish_feedback(feedback)
            if not self._start_ob15_host():
                result.success = False
                result.failure_reason = "ob15_host failed to start"
                goal_handle.abort()
                return result

            # 4. Run inference
            feedback.status = "running"
            goal_handle.publish_feedback(feedback)
            success, reason = self._run_inference(
                request.policy_path,
                request.task_description,
                request.timeout_s,
                request.max_steps,
                goal_handle,
                feedback,
            )

        except Exception as exc:
            self.get_logger().error(f"RunPolicy exception: {exc}")
            success, reason = False, str(exc)

        finally:
            # 5-6. Always clean up
            feedback.status = "stopping"
            goal_handle.publish_feedback(feedback)
            self._stop_inference()
            self._stop_ob15_host()

            # 7. Re-activate sts3215
            feedback.status = "restoring_nav"
            goal_handle.publish_feedback(feedback)
            ok = await self._sts_transition(Transition.TRANSITION_ACTIVATE)
            if not ok:
                self.get_logger().warn(
                    "sts3215 re-activate failed — restart bringup.launch.py manually"
                )

            with self._lock:
                self._policy_active = False

        result.success = success
        result.failure_reason = reason if not success else ""

        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
        elif success:
            goal_handle.succeed()
        else:
            goal_handle.abort()

        return result

    # ── Nav2 cancel ─────────────────────────────────────────────────────────

    async def _cancel_nav2(self) -> None:
        if not self._nav2_cancel.wait_for_service(timeout_sec=_NAV2_CANCEL_TIMEOUT_S):
            self.get_logger().warn("Nav2 cancel service unavailable — skipping")
            return
        fut = self._nav2_cancel.call_async(CancelGoal.Request())
        # Fire and forget — best effort; don't block policy start
        self.get_logger().info("Nav2 goals cancellation requested")

    # ── sts3215 lifecycle ────────────────────────────────────────────────────

    async def _sts_transition(self, transition_id: int) -> bool:
        # Note: must await the future directly rather than call
        # rclpy.spin_until_future_complete() here -- this coroutine is already
        # running inside the executor's spin loop, and re-entering spin from
        # within a callback it's driving deadlocks under the default
        # single-threaded executor.
        if not self._sts_change.wait_for_service(timeout_sec=_STS_TRANSITION_TIMEOUT_S):
            return False
        req = ChangeState.Request()
        req.transition.id = transition_id
        fut = self._sts_change.call_async(req)
        timer = self.create_timer(
            _STS_TRANSITION_TIMEOUT_S, lambda: fut.cancel() if not fut.done() else None
        )
        try:
            result = await fut
            return result.success
        except Exception:
            return False
        finally:
            timer.cancel()
            self.destroy_timer(timer)

    # ── ob15_host process ───────────────────────────────────────────────────

    def _start_ob15_host(self) -> bool:
        python = self.get_parameter("lerobot_python").value
        module = self.get_parameter("ob15_host_module").value
        cmd_port = self.get_parameter("zmq_cmd_port").value
        obs_port = self.get_parameter("zmq_obs_port").value
        cfg_path = self.get_parameter("robot_config_path").value

        cmd = [
            python, "-m", module,
            "--port-cmd", str(cmd_port),
            "--port-observations", str(obs_port),
        ]
        if cfg_path:
            cmd += ["--robot-config", cfg_path]

        self.get_logger().info(f"Starting ob15_host: {' '.join(cmd)}")
        try:
            self._host_proc = subprocess.Popen(
                cmd,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
            )
        except Exception as exc:
            self.get_logger().error(f"ob15_host launch failed: {exc}")
            return False

        # Wait for both ZMQ ports to actually accept a TCP connection, i.e.
        # ob15_host has reached the point of binding its sockets -- not just
        # "hasn't crashed yet in N seconds", which is all the old fixed
        # sleep-and-hope loop here used to check (it then unconditionally
        # returned True regardless of whether the ports ever came up).
        # This still isn't a full application-level readiness probe -- see
        # _tcp_port_open's docstring -- that needs ob15_host to expose a
        # real status RPC over ZMQ, which doesn't exist yet.
        deadline = time.monotonic() + _HOST_STARTUP_TIMEOUT_S
        cmd_up = obs_up = False
        while time.monotonic() < deadline:
            if self._host_proc.poll() is not None:
                self.get_logger().error(
                    f"ob15_host exited during startup (code={self._host_proc.poll()})"
                )
                return False
            cmd_up = cmd_up or _tcp_port_open("127.0.0.1", cmd_port)
            obs_up = obs_up or _tcp_port_open("127.0.0.1", obs_port)
            if cmd_up and obs_up:
                elapsed = _HOST_STARTUP_TIMEOUT_S - (deadline - time.monotonic())
                self.get_logger().info(
                    f"ob15_host ZMQ ports bound (cmd={cmd_port}, obs={obs_port}) "
                    f"after {elapsed:.1f}s"
                )
                return True
            time.sleep(_HOST_POLL_INTERVAL_S)

        # Timed out with at least one port never coming up -- fail closed
        # instead of the old behavior of proceeding to inference anyway.
        # Starting the inference client against a host that never finished
        # binding just turns this into a confusing ZMQ connection-refused
        # error several layers down instead of a clear message here.
        self.get_logger().error(
            f"ob15_host did not bind its ZMQ ports within {_HOST_STARTUP_TIMEOUT_S}s "
            f"(cmd_port_open={cmd_up}, obs_port_open={obs_up}) — aborting, not starting inference"
        )
        self._stop_ob15_host()
        return False

    def _stop_ob15_host(self) -> None:
        if self._host_proc is None:
            return
        self.get_logger().info("Stopping ob15_host ...")
        try:
            self._host_proc.terminate()
            self._host_proc.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            self._host_proc.kill()
        except Exception:
            pass
        self._host_proc = None

    # ── inference subprocess ─────────────────────────────────────────────────

    def _run_inference(
        self,
        policy_path: str,
        task_description: str,
        timeout_s: float,
        max_steps: int,
        goal_handle,
        feedback: RunPolicy.Feedback,
    ) -> tuple[bool, str]:
        python = self.get_parameter("lerobot_python").value
        robot_type = self.get_parameter("robot_type").value
        remote_ip = self.get_parameter("robot_remote_ip").value
        strategy_type = self.get_parameter("strategy_type").value
        cmd_port = self.get_parameter("zmq_cmd_port").value
        obs_port = self.get_parameter("zmq_obs_port").value
        cfg_path = self.get_parameter("robot_config_path").value

        # lerobot-rollout (lerobot.scripts.lerobot_rollout) is the real-hardware
        # CLI -- draccus nested flags, not the argparse-style ones this used to
        # pass. See robot_lerobot_bridge/BRIDGE_RUNDOWN.md for why.
        cmd = [
            python, "-m", "lerobot.scripts.lerobot_rollout",
            "--policy.path", policy_path,
            "--strategy.type", strategy_type,
            "--robot.type", robot_type,
        ]
        if robot_type == "ob15_client":
            cmd += [
                "--robot.remote_ip", str(remote_ip),
                "--robot.port_zmq_cmd", str(cmd_port),
                "--robot.port_zmq_observations", str(obs_port),
            ]
        if task_description:
            cmd += ["--task", task_description]
        # lerobot-rollout has no step-count flag -- only --duration (seconds,
        # 0 = infinite) and the policy's own episode-end signal. max_steps
        # from the RunPolicy goal has no direct equivalent here; the bridge's
        # own timeout_s-based subprocess kill (see the polling loop below)
        # is what actually bounds run length today.
        if cfg_path:
            cmd += ["--config_path", cfg_path]

        self.get_logger().info(f"Starting inference: {' '.join(cmd)}")
        try:
            self._infer_proc = subprocess.Popen(
                cmd,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
            )
        except Exception as exc:
            return False, f"inference launch failed: {exc}"

        start = time.monotonic()
        steps = 0

        while True:
            # Check cancellation
            if goal_handle.is_cancel_requested:
                return False, "cancelled"

            # Check timeout
            elapsed = time.monotonic() - start
            if timeout_s > 0 and elapsed >= timeout_s:
                return False, f"timeout after {elapsed:.1f}s"

            # Check if subprocess finished
            rc = self._infer_proc.poll()
            if rc is not None:
                return (rc == 0), ("" if rc == 0 else f"inference exited with code {rc}")

            steps += 1
            feedback.steps_run = steps
            feedback.elapsed_s = elapsed
            goal_handle.publish_feedback(feedback)
            time.sleep(0.1)

    def _stop_inference(self) -> None:
        if self._infer_proc is None:
            return
        try:
            self._infer_proc.terminate()
            self._infer_proc.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            self._infer_proc.kill()
        except Exception:
            pass
        self._infer_proc = None

    def destroy_node(self) -> None:
        self._stop_inference()
        self._stop_ob15_host()
        super().destroy_node()


# ---------------------------------------------------------------------------
# entry point
# ---------------------------------------------------------------------------

def main(args=None) -> None:
    rclpy.init(args=args)
    node = BridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
