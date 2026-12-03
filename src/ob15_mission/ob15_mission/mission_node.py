"""OB15 mission runner: drive to a known pose, run a LeRobot policy there, drive to the next.

    ros2 run ob15_mission mission_runner --ros-args -p mission:=<graph.json>

Needs nav_bringup.launch.py running (Nav2 + the two sts3215 drivers + RealSense). For each
``policy`` subtask it hands the hardware to LeRobot and takes it back:

  handoff : zero /cmd_vel_raw -> RealSense streams off (params on /camera/camera) ->
            /sts3215_node and /head_feedback_node ~/enable_bus false (both Feetech buses free)
  run     : lerobot-rollout (policies.yaml profile), non-interactive, bounded by --duration
  handback: ~/enable_bus true on both drivers -> RealSense streams on -> wait until the camera
            and the arm joint feedback are live again -> arms must be back at the stowed pose
            before the next nav2 subtask is allowed to move the base

The same handback (plus cancelling Nav2 and stopping the rollout) runs on every exit: success,
failure, /ob15/mission/stop, Ctrl-C. Events: /ob15/mission/events (JSON in std_msgs/String),
one /ob15/mission/replan on the first failure; logs in ~/ob15_missions/<name>_<time>/.
"""

from __future__ import annotations

import json
import math
import os
import signal
import subprocess
import threading
import time
from pathlib import Path
from typing import Any, Callable, Mapping

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from rcl_interfaces.msg import Parameter as ParamMsg, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Empty, String
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformListener

from ob15_mission.profiles import ProfileError, build_run, load_profiles
from ob15_mission.runner import Outcome, StopRequested, run_and_restore
from ob15_mission.waypoints import NavGoalError, load_waypoints, resolve_nav_goal

ARM_JOINTS = {
    "left": [f"left_arm_joint_{i}" for i in range(1, 6)],
    "right": [f"right_arm_joint_{i}" for i in range(1, 6)],
}


def _share(rel: str) -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory("ob15_mission"), rel)
    except Exception:
        return ""


class MissionNode(Node):
    def __init__(self) -> None:
        super().__init__("ob15_mission_runner")
        p = self.declare_parameter
        p("mission", "")
        p("waypoints_file", os.path.expanduser("~/ob15_missions/waypoints.yaml"))
        p("policies_file", _share("config/policies.yaml"))
        p("log_dir", os.path.expanduser("~/ob15_missions"))
        p("nav_timeout_s", 180.0)
        p("nav_retry_min_move_m", 0.05)
        # Arrival check: Humble MPPI has no decel model, so Nav2 can report success while the base
        # is still coasting through the tip-safe smoother ramp (seen: 9.4 cm off). After the base
        # settles, resend the goal once if it is further off than this. 0 disables the refine.
        p("nav_settle_s", 1.0)
        p("nav_refine_xy_m", 0.08)
        p("nav_refine_yaw_deg", 6.0)
        p("drivers",["/sts3215_node", "/head_feedback_node"])
        p("camera_node", "/camera/camera")
        p("camera_stream_params", ["enable_color", "enable_depth", "enable_gyro", "enable_accel"])
        p("camera_check_topic", "/camera/camera/depth/image_rect_raw")
        p("cmd_vel_topic", "/cmd_vel_raw")
        p("handback_timeout_s", 25.0)
        p("require_stowed_arms", True)
        # Folded rest pose (LeRobot calibration == /joint_states radians), measured 2026-12-02.
        p("stowed_left", [0.27, 1.78, 1.66, 1.25, 0.14])
        p("stowed_right", [-0.38, -1.77, 1.65, 1.18, -0.02])
        p("stowed_tolerance_rad", 0.35)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.cfg = {n: g(n) for n in (
            "mission", "waypoints_file", "policies_file", "log_dir", "nav_timeout_s",
            "nav_retry_min_move_m", "nav_settle_s", "nav_refine_xy_m", "nav_refine_yaw_deg", "drivers", "camera_node", "camera_stream_params",
            "camera_check_topic", "cmd_vel_topic", "handback_timeout_s", "require_stowed_arms",
            "stowed_left", "stowed_right", "stowed_tolerance_rad")}

        self.stop_event = threading.Event()
        self._proc: subprocess.Popen | None = None
        self._nav_goal = None
        self._js: dict[str, tuple[float, float]] = {}   # joint -> (position, receive time)
        self._camera_last = 0.0
        self._lock = threading.Lock()

        latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.events_pub = self.create_publisher(String, "/ob15/mission/events", latched)
        self.replan_pub = self.create_publisher(String, "/ob15/mission/replan", latched)
        self.cmd_pub = self.create_publisher(Twist, self.cfg["cmd_vel_topic"], 10)
        self.create_subscription(Empty, "/ob15/mission/stop", lambda _m: self.request_stop("stop topic"), 10)
        self.create_subscription(JointState, "/joint_states", self._on_js, 50)
        self.create_subscription(Image, self.cfg["camera_check_topic"], self._on_cam, qos_profile_sensor_data)
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.bus_clis = {d: self.create_client(SetBool, f"{d}/enable_bus") for d in self.cfg["drivers"]}
        self.cam_cli = self.create_client(SetParameters, f"{self.cfg['camera_node']}/set_parameters")
        self.tf = Buffer()
        self._tfl = TransformListener(self.tf, self)
        self.run_dir: Path | None = None
        self._events_fh = None

    # ── callbacks ────────────────────────────────────────────────────────────
    def _on_js(self, msg: JointState) -> None:
        now = time.monotonic()
        with self._lock:
            for n, pos in zip(msg.name, msg.position):
                self._js[n] = (pos, now)

    def _on_cam(self, _msg: Image) -> None:
        self._camera_last = time.monotonic()

    def request_stop(self, why: str) -> None:
        if not self.stop_event.is_set():
            self.get_logger().warn(f"Mission stop requested ({why})")
        self.stop_event.set()

    def _check_stop(self) -> None:
        if self.stop_event.is_set():
            raise StopRequested("operator stop")

    # ── small helpers ───────────────────────────────────────────────────────
    def _wait(self, fut, timeout: float):
        end = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.02)
        return fut.result() if fut.done() else None

    def emit(self, ev: dict[str, Any]) -> None:
        self.events_pub.publish(String(data=json.dumps(ev)))
        if self._events_fh:
            self._events_fh.write(json.dumps(ev) + "\n")
            self._events_fh.flush()
        if "progress" not in ev:
            self.get_logger().info(f"[{ev['subtask']}] {ev['status']} {ev.get('reason','')} {ev.get('message','')}".rstrip())

    def replan(self, ev: dict[str, Any]) -> None:
        self.replan_pub.publish(String(data=json.dumps(ev)))
        self.emit({"mission": ev["mission"], "subtask": ev["failed_subtask"], "backend": "-",
                   "status": "replan_request", "reason": ev["reason"], "message": ev["message"], "t": ev["t"]})

    def robot_pose(self) -> tuple[float, float, float] | None:
        try:
            t = self.tf.lookup_transform("map", "base_link", Time(), Duration(seconds=0.5)).transform
        except Exception:
            return None
        q = t.rotation
        return t.translation.x, t.translation.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def zero_base(self, seconds: float = 0.5) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.cmd_pub.publish(Twist())
            time.sleep(0.05)

    def arms_stowed(self, max_age_s: float = 2.0) -> tuple[bool, str]:
        tol = float(self.cfg["stowed_tolerance_rad"])
        now = time.monotonic()
        worst = []
        with self._lock:
            for side, ref in (("left", self.cfg["stowed_left"]), ("right", self.cfg["stowed_right"])):
                for j, r in zip(ARM_JOINTS[side], ref):
                    if j not in self._js or now - self._js[j][1] > max_age_s:
                        return False, f"no fresh feedback for {j}"
                    err = abs(self._js[j][0] - float(r))
                    if err > tol:
                        worst.append(f"{j} off by {err:.2f} rad")
        return (not worst), ("stowed" if not worst else "arms not stowed: " + ", ".join(worst))

    # ── hardware handoff ─────────────────────────────────────────────────────
    def _set_bus(self, enable: bool, attempts: int = 5) -> tuple[bool, str]:
        msgs = []
        for drv, cli in self.bus_clis.items():
            ok = False
            for _ in range(attempts):
                if not cli.wait_for_service(timeout_sec=2.0):
                    m = "service not available"
                    continue
                res = self._wait(cli.call_async(SetBool.Request(data=enable)), 5.0)
                m = res.message if res else "no response"
                if res and res.success:
                    ok = True
                    break
                time.sleep(1.0)
            msgs.append(f"{drv}: {m}")
            if not ok:
                return False, "; ".join(msgs)
        return True, "; ".join(msgs)

    def _set_camera(self, on: bool) -> tuple[bool, str]:
        if not self.cam_cli.wait_for_service(timeout_sec=5.0):
            return False, f"{self.cfg['camera_node']}/set_parameters not available"
        req = SetParameters.Request()
        req.parameters = [ParamMsg(name=n, value=ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=on))
                          for n in self.cfg["camera_stream_params"]]
        res = self._wait(self.cam_cli.call_async(req), 10.0)
        if res is None:
            return False, "camera set_parameters timed out"
        bad = [f"{p.name}: {r.reason}" for p, r in zip(req.parameters, res.results) if not r.successful]
        return (not bad), ("camera streams " + ("on" if on else "off")) if not bad else "; ".join(bad)

    def handoff(self) -> tuple[bool, str]:
        self.zero_base()
        ok, m1 = self._set_camera(False)
        if not ok:
            return False, f"camera: {m1}"
        ok, m2 = self._set_bus(False)
        if not ok:
            return False, f"buses: {m2}"
        return True, f"{m1}; {m2}"

    def handback(self) -> tuple[bool, str]:
        ok_b, mb = self._set_bus(True)
        ok_c, mc = self._set_camera(True)
        if not (ok_b and ok_c):
            return False, f"buses: {mb} | camera: {mc}"
        t0 = time.monotonic()
        end = t0 + float(self.cfg["handback_timeout_s"])
        while time.monotonic() < end:
            cam = self._camera_last > t0
            with self._lock:
                arms = all(j in self._js and self._js[j][1] > t0 for side in ARM_JOINTS.values() for j in side)
            if cam and arms:
                return True, f"buses held, camera live, arm feedback live ({time.monotonic() - t0:.1f}s)"
            time.sleep(0.2)
        return False, (f"after {self.cfg['handback_timeout_s']}s: camera {'live' if self._camera_last > t0 else 'SILENT'}, "
                       f"arm feedback {'live' if arms else 'SILENT'}")

    def _kill_proc(self) -> None:
        proc = self._proc
        if proc is None or proc.poll() is not None:
            return
        for sig, wait in ((signal.SIGINT, 20.0), (signal.SIGTERM, 5.0), (signal.SIGKILL, 5.0)):
            try:
                os.killpg(proc.pid, sig)
            except ProcessLookupError:
                return
            try:
                proc.wait(timeout=wait)
                return
            except subprocess.TimeoutExpired:
                continue

    def restore(self) -> tuple[bool, str]:
        """Mission-exit safety: cancel Nav2, stop any rollout, give the hardware back to ROS."""
        gh = self._nav_goal
        if gh is not None:
            self._wait(gh.cancel_goal_async(), 5.0)
            self._nav_goal = None
        self._kill_proc()
        ok, msg = self.handback()
        self.zero_base(0.3)
        return ok, msg

    # ── executors ────────────────────────────────────────────────────────────
    def run_nav(self, task: Mapping[str, Any], progress: Callable[[float], None]) -> Outcome:
        try:
            pose = resolve_nav_goal(task.get("params") or {}, load_waypoints(self.cfg["waypoints_file"]))
        except (NavGoalError, ValueError) as exc:
            return Outcome(False, getattr(exc, "reason", "rejected"), str(exc))
        if self.cfg["require_stowed_arms"]:
            ok, why = self.arms_stowed()
            if not ok:
                return Outcome(False, "arms_not_stowed", f"refusing to drive: {why}")
        if not self.nav.wait_for_server(timeout_sec=10.0):
            return Outcome(False, "rejected", "navigate_to_pose action server not available (Nav2 not active?)")
        timeout = float((task.get("params") or {}).get("timeout_s", self.cfg["nav_timeout_s"]))
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = pose.frame_id
        goal.pose.pose.position.x, goal.pose.pose.position.y = pose.x, pose.y
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(pose.yaw / 2), math.cos(pose.yaw / 2)
        data = {"goal": {"name": pose.name, "x": pose.x, "y": pose.y, "yaw_deg": round(math.degrees(pose.yaw), 1)}}
        retried = refined = False
        attempt = 0
        while True:
            attempt += 1
            self._check_stop()
            start = self.robot_pose()
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            first_dist: list[float] = []

            def fb(msg, _first=first_dist):
                d = msg.feedback.distance_remaining
                if d > 0:
                    _first.append(d) if not _first else None
                    progress(max(0.0, min(1.0, 1.0 - d / max(_first[0], 1e-3))))

            gh = self._wait(self.nav.send_goal_async(goal, feedback_callback=fb), 10.0)
            if gh is None or not gh.accepted:
                return Outcome(False, "rejected", "Nav2 rejected the goal", data)
            self._nav_goal = gh
            rf = gh.get_result_async()
            t0 = time.monotonic()
            while not rf.done():
                if self.stop_event.is_set() or time.monotonic() - t0 > timeout:
                    self._wait(gh.cancel_goal_async(), 5.0)
                    self._nav_goal = None
                    self.zero_base(0.3)
                    if self.stop_event.is_set():
                        raise StopRequested("operator stop during nav")
                    # Nav2 can keep dithering next to an obstacle after the base is already on the
                    # station (seen 2026-12-02: 3 cm / 0.6 deg off, no success for 60 s). Judge by
                    # where the robot actually is.
                    time.sleep(max(0.0, float(self.cfg["nav_settle_s"])))
                    end = self.robot_pose()
                    data["seconds"] = round(data.get("seconds", 0.0) + time.monotonic() - t0, 1)
                    if end:
                        xy_err = math.hypot(end[0] - pose.x, end[1] - pose.y)
                        yaw_err = abs(math.degrees(math.atan2(math.sin(end[2] - pose.yaw), math.cos(end[2] - pose.yaw))))
                        data["end"] = {"x": round(end[0], 3), "y": round(end[1], 3), "yaw_deg": round(math.degrees(end[2]), 1)}
                        data["error_m"], data["yaw_error_deg"] = round(xy_err, 3), round(yaw_err, 1)
                        if xy_err <= float(self.cfg["nav_refine_xy_m"]) and yaw_err <= float(self.cfg["nav_refine_yaw_deg"]):
                            self.get_logger().warn(
                                f"Nav2 gave no result in {timeout:.0f}s but the base is on {pose.name} "
                                f"({xy_err * 100:.1f} cm / {yaw_err:.1f} deg): treating as arrived")
                            return Outcome(True, "arrived_unconfirmed",
                                           f"on {pose.name} after Nav2 timeout ({xy_err * 100:.1f} cm off)", data)
                    return Outcome(False, "timeout", f"no result after {timeout:.0f}s", data)
                time.sleep(0.05)
            self._nav_goal = None
            status = rf.result().status
            data.update({"status": status, "attempt": attempt,
                         "seconds": round(data.get("seconds", 0.0) + time.monotonic() - t0, 1)})
            if status == GoalStatus.STATUS_SUCCEEDED:
                time.sleep(max(0.0, float(self.cfg["nav_settle_s"])))  # let the smoother ramp finish
            end = self.robot_pose()
            xy_err = yaw_err = None
            if end:
                xy_err = math.hypot(end[0] - pose.x, end[1] - pose.y)
                yaw_err = abs(math.degrees(math.atan2(math.sin(end[2] - pose.yaw), math.cos(end[2] - pose.yaw))))
                data["end"] = {"x": round(end[0], 3), "y": round(end[1], 3), "yaw_deg": round(math.degrees(end[2]), 1)}
                data["error_m"] = round(xy_err, 3)
                data["yaw_error_deg"] = round(yaw_err, 1)
            if status == GoalStatus.STATUS_SUCCEEDED:
                tol_xy, tol_yaw = float(self.cfg["nav_refine_xy_m"]), float(self.cfg["nav_refine_yaw_deg"])
                off = xy_err is not None and ((tol_xy > 0 and xy_err > tol_xy) or (tol_yaw > 0 and yaw_err > tol_yaw))
                if off and not refined:
                    refined = True
                    data["refined_from"] = {"error_m": round(xy_err, 3), "yaw_error_deg": round(yaw_err, 1)}
                    self.get_logger().info(
                        f"settled {xy_err * 100:.1f} cm / {yaw_err:.1f} deg off {pose.name}; resending the goal once")
                    continue
                return Outcome(True, "succeeded", f"reached {pose.name}", data)
            moved = math.hypot(end[0] - start[0], end[1] - start[1]) if (start and end) else 1.0
            if status == GoalStatus.STATUS_ABORTED and not retried and moved < float(self.cfg["nav_retry_min_move_m"]):
                retried = True
                self.get_logger().warn("Nav2 aborted before the base moved; retrying once")
                time.sleep(2.0)
                continue
            reason = {GoalStatus.STATUS_ABORTED: "aborted", GoalStatus.STATUS_CANCELED: "canceled"}.get(status, f"status_{status}")
            return Outcome(False, reason, f"NavigateToPose ended with status {status}", data)

    def run_policy(self, task: Mapping[str, Any], progress: Callable[[float], None]) -> Outcome:
        params = task.get("params") or {}
        try:
            run = build_run(load_profiles(self.cfg["policies_file"]), params)
        except (ProfileError, OSError) as exc:
            return Outcome(False, "rejected", str(exc))
        data: dict[str, Any] = {"profile": run.profile, "task": run.task, "duration_s": run.duration_s}
        log_path = (self.run_dir or Path("/tmp")) / f"policy_{task['id']}.log"
        data["log"] = str(log_path)
        self._check_stop()
        ok, msg = self.handoff()
        data["handoff"] = msg
        if not ok:
            hb_ok, hb = self.handback()
            return Outcome(False, "handoff", f"{msg} (handback: {hb})", data)
        outcome: Outcome
        try:
            with open(log_path, "w") as log:
                log.write("$ " + " ".join(run.argv) + "\n")
                log.flush()
                self._proc = subprocess.Popen(run.argv, stdout=log, stderr=subprocess.STDOUT,
                                              stdin=subprocess.DEVNULL, start_new_session=True)
                t0 = time.monotonic()
                while self._proc.poll() is None:
                    el = time.monotonic() - t0
                    progress(min(1.0, el / max(run.duration_s, 1e-3)))
                    if self.stop_event.is_set():
                        self._kill_proc()
                        raise StopRequested("operator stop during policy")
                    if el > run.timeout_s:
                        self._kill_proc()
                        outcome = Outcome(False, "timeout", f"policy still running after {run.timeout_s:.0f}s; stopped", data)
                        break
                    time.sleep(0.2)
                else:
                    rc = self._proc.returncode
                    data["exit_code"] = rc
                    data["seconds"] = round(time.monotonic() - t0, 1)
                    outcome = (Outcome(True, "completed", f"{run.profile} exited 0 after {data['seconds']}s", data)
                               if rc == 0 else Outcome(False, "exit_code", f"{run.profile} exited {rc} (see {log_path})", data))
        finally:
            self._kill_proc()
            self._proc = None
            hb_ok, hb = self.handback()
            data["handback"] = hb
        if not hb_ok:
            return Outcome(False, "handback", f"hardware not back under ROS: {hb}", data)
        if outcome.ok and self.cfg["require_stowed_arms"]:
            st_ok, st = self.arms_stowed()
            if not st_ok:
                return Outcome(False, "arms_not_stowed", f"policy finished but {st}; not driving on", data)
        return outcome

    def run_wait(self, task: Mapping[str, Any], progress: Callable[[float], None]) -> Outcome:
        secs = float((task.get("params") or {}).get("seconds", 1.0))
        t0 = time.monotonic()
        while time.monotonic() - t0 < secs:
            self._check_stop()
            progress((time.monotonic() - t0) / secs)
            time.sleep(0.1)
        return Outcome(True, "succeeded", f"waited {secs:g}s")

    # ── mission ──────────────────────────────────────────────────────────────
    def run_mission(self, graph_source: str) -> int:
        from ob15_mission.graph import MissionGraphError, load_graph
        try:
            graph = load_graph(graph_source)
        except MissionGraphError as exc:
            self.get_logger().error(f"Mission rejected: {exc}")
            return 2
        name = str(graph.get("name") or Path(graph_source).stem or "mission")
        graph["name"] = name
        self.run_dir = Path(self.cfg["log_dir"]).expanduser() / f"{name}_{time.strftime('%Y%m%d_%H%M%S')}"
        self.run_dir.mkdir(parents=True, exist_ok=True)
        (self.run_dir / "graph.json").write_text(json.dumps(graph, indent=2))
        self._events_fh = open(self.run_dir / "events.jsonl", "w")
        # Let TF / joint states / camera arrive before the first precondition check.
        t0 = time.monotonic()
        while time.monotonic() - t0 < 3.0:
            time.sleep(0.1)
        self.get_logger().info(f"Mission {name}: {len(graph['subtasks'])} subtasks, log {self.run_dir}")
        record = run_and_restore(
            graph,
            {"nav2": self.run_nav, "policy": self.run_policy, "wait": self.run_wait},
            self.restore,
            on_event=self.emit,
            on_replan=self.replan,
            should_stop=self.stop_event.is_set,
        )
        (self.run_dir / "mission.json").write_text(json.dumps(record.to_dict(), indent=2))
        self._events_fh.close()
        self._events_fh = None
        summary = ", ".join(f"{s.id}={s.status}" for s in record.subtasks)
        log = self.get_logger().info if record.ok else self.get_logger().error
        log(f"Mission {name}: {'SUCCEEDED' if record.ok else 'FAILED'} ({summary}); "
            f"restore {'confirmed' if record.restore_confirmed else 'NOT CONFIRMED'}: {record.restore_message}")
        return 0 if record.ok else 1


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MissionNode()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    spin = threading.Thread(target=ex.spin, daemon=True)
    spin.start()
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, lambda *_: node.request_stop("signal"))
    mission = node.cfg["mission"]
    if not mission:
        node.get_logger().error("Set -p mission:=<graph.json>")
        rc = 2
    else:
        rc = node.run_mission(os.path.expanduser(mission))
    ex.shutdown()
    node.destroy_node()
    rclpy.try_shutdown()
    raise SystemExit(rc)
