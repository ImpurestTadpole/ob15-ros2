"""OB15 mission runner: drive to a known pose, run a LeRobot policy there, drive to the next.

    ros2 run ob15_mission mission_runner --ros-args -p mission:=<graph.json>

Needs nav_bringup.launch.py running (Nav2 + the two sts3215 drivers + RealSense). For each
``policy`` subtask it hands the hardware to LeRobot and takes it back:

  handoff : zero /cmd_vel/dock -> RealSense streams off (params on /camera/camera) ->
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
import numpy as np
from sensor_msgs.msg import Image, JointState, LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformBroadcaster, TransformListener

from ob15_mission.dock import (DockConfig, approach_speed, arms_clear_of, check_station, edge_angle, edge_distance,
                               edge_height, lidar_corridor_min, remaining, straight_trail)
from ob15_mission.frontier import OB15_FOOTPRINT, backoff_distance
from ob15_mission.policy_estop import EstopWatch, run_abort, start_check
from ob15_mission.profiles import ProfileError, build_run, load_profiles
from ob15_mission.shape_match import compose, quat_to_rot, scan_to_xy
from ob15_mission.station import (DEFAULT_FILE as STATIONS_FILE, FixObs, Obs, StationConfig, StationError,
                                  LidarDebounce, StationLocalizer, StationPlanner, check_stops, make_fix_job, predock_older_than_target, resolve_station,
                                  seed_rel)
from ob15_mission.runner import Outcome, StopRequested, run_and_restore
from ob15_mission.view_check import ViewWatch, pose_to_xyz_quat, table_view_check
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


class _FixWorker:
    """Runs the (slow, CPU) localisation off the control loop: submit the latest job, take a finished result."""

    def __init__(self, fn) -> None:
        self.fn = fn
        self._cv = threading.Condition()
        self._job = None
        self._busy = False
        self._res = None
        self._stop = False
        self._th = threading.Thread(target=self._run, daemon=True)
        self._th.start()

    def submit(self, job) -> bool:
        with self._cv:
            if self._busy or self._job is not None:
                return False          # one fix in flight; this cloud is dropped
            self._job = job
            self._cv.notify()
            return True

    def take(self):
        with self._cv:
            r, self._res = self._res, None
            return r

    def close(self) -> None:
        with self._cv:
            self._stop = True
            self._cv.notify()

    def _run(self) -> None:
        while True:
            with self._cv:
                while self._job is None and not self._stop:
                    self._cv.wait()
                if self._stop:
                    return
                job, self._job = self._job, None
                self._busy = True
            try:
                res = (job, self.fn(job))
            except Exception as exc:    # a bad frame must not kill the worker: report it as an unreliable fix
                from ob15_mission.shape_match import Fix
                res = (job, Fix(job[2], False, [f"localisation raised {type(exc).__name__}: {exc}"]))
            with self._cv:
                self._res, self._busy = res, False


def dataclasses_replace_yaw(pose, yaw):
    """The goal as taught (before a travel-direction heading was substituted)."""
    if yaw is None:
        return pose
    import dataclasses
    return dataclasses.replace(pose, yaw=yaw)


class MissionNode(Node):
    def __init__(self) -> None:
        super().__init__("ob15_mission_runner")
        p = self.declare_parameter
        p("mission", "")
        p("waypoints_file", os.path.expanduser("~/ob15_missions/waypoints.yaml"))
        p("require_map_id", False)      # True: refuse named waypoints that carry no map id (default: warn, refuse only a different map)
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
        p("hold_topic", "/cmd_vel/hold")        # twist_mux input, priority 55: zeros at 10 Hz for the whole policy run (see run_policy)
        p("cmd_vel_topic", "/cmd_vel/dock")     # twist_mux input, priority 60: dock, undock, arrival refine
        # dock / undock: straight approach to a table using the head depth camera (see dock.py)
        p("dock_cloud_topic", "/camera/camera/depth/color/points_self_filtered")
        p("dock_max_cloud_age_s", 0.8)       # self-filtered cloud runs ~2-4 Hz; final approach is 2 cm/s
        p("dock_max_travel_m", 1.2)
        p("dock_timeout_s", 60.0)
        p("dock_max_yaw_drift_deg", 4.0)
        # station (tagless shape-matching dock, see station.py)
        p("stations_file", STATIONS_FILE)
        p("station_estop_reasons", ["travel_cap", "overshoot"])   # failures that latch the software e-stop
        p("handback_timeout_s", 25.0)
        p("head_tol_deg", 1.5)                # the dock refuses to start when the head pan/tilt differs from the taught one by more
        p("table_view_tol_m", 0.015)          # ... or when the live tabletop height differs from the taught one (at this distance) by more
        p("head_action", "/head_controller/follow_joint_trajectory")   # only used by params.restore_head
        p("require_stowed_arms", True)
        # Folded rest pose (LeRobot calibration == /joint_states radians), measured 2026-12-02.
        p("stowed_left", [0.27, 1.78, 1.66, 1.25, 0.14])
        p("stowed_right", [-0.38, -1.77, 1.65, -1.18, -0.02])  # j4 sign flipped with the 2026-12-04 direction fix (ee224ab)
        p("stowed_tolerance_rad", 0.35)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.cfg = {n: g(n) for n in (
            "mission", "waypoints_file", "require_map_id", "policies_file", "log_dir", "nav_timeout_s",
            "nav_retry_min_move_m", "nav_settle_s", "nav_refine_xy_m", "nav_refine_yaw_deg", "drivers", "camera_node", "camera_stream_params",
            "camera_check_topic", "cmd_vel_topic", "dock_cloud_topic", "dock_max_cloud_age_s", "dock_max_travel_m",
            "dock_timeout_s", "dock_max_yaw_drift_deg", "stations_file", "station_estop_reasons", "handback_timeout_s", "require_stowed_arms",
            "stowed_left", "stowed_right", "stowed_tolerance_rad", "head_tol_deg", "table_view_tol_m", "head_action")}

        self.stop_event = threading.Event()
        self._proc: subprocess.Popen | None = None
        self._nav_goal = None
        self._js: dict[str, tuple[float, float]] = {}   # joint -> (position, receive time)
        self._camera_last = 0.0
        self._cloud: PointCloud2 | None = None
        self._cloud_t = 0.0
        self._scan: LaserScan | None = None
        self._last_dock: tuple[tuple[float, float, float], tuple[float, float, float]] | None = None
        self._dock_trail: list[tuple[float, float, float]] = []
        self._dock_points = None   # odom poses driven by the last dock
        self._lock = threading.Lock()

        latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.events_pub = self.create_publisher(String, "/ob15/mission/events", latched)
        self.replan_pub = self.create_publisher(String, "/ob15/mission/replan", latched)
        self.cmd_pub = self.create_publisher(Twist, self.cfg["cmd_vel_topic"], 10)
        self.hold_pub = self.create_publisher(Twist, self.cfg["hold_topic"], 10)
        self._hold_active = False
        self.create_timer(0.1, self._hold_tick)
        # the dock's current estimate of the table target in odom: look at it in RViz (PoseStamped + TF odom -> station_target) before the robot moves
        self.detected_pub = self.create_publisher(PoseStamped, "/ob15/station/detected_pose", 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.create_subscription(Empty, "/ob15/mission/stop", lambda _m: self.request_stop("stop topic"), 10)
        self.create_subscription(JointState, "/joint_states", self._on_js, 50)
        self.create_subscription(Image, self.cfg["camera_check_topic"], self._on_cam, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, self.cfg["dock_cloud_topic"], self._on_cloud, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)
        self._estop: bool | None = None
        self._amcl_cov: list[float] | None = None
        self._start_pose: tuple[float, float, float] | None = None      # map pose when the mission began (nav2 {"mission_start": true})
        self._estop_t: float | None = None                              # monotonic time of the last /e_stop message (the policy watch needs its age)
        self.create_subscription(Bool, "/e_stop", self._on_estop, 10)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", lambda m: setattr(self, "_amcl_cov", list(m.pose.covariance)), latched)
        self.reloc_cli = self.create_client(Trigger, "/ob15/relocalize")
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.bus_clis = {d: self.create_client(SetBool, f"{d}/enable_bus") for d in self.cfg["drivers"]}
        # Goal_Position := Present_Position, then torque on, for the arm motors each driver reports (the policy e-stop "hold position")
        self.hold_clis = {d: self.create_client(SetBool, f"{d}/readonly_torque") for d in self.cfg["drivers"]}
        self.cam_cli = self.create_client(SetParameters, f"{self.cfg['camera_node']}/set_parameters")
        # the real latch: publishing /e_stop alone is overwritten by safety_monitor within 0.1 s
        self.estop_cli = self.create_client(SetBool, "/safety_monitor/set_estop")
        self.tf = Buffer()
        self._tfl = TransformListener(self.tf, self)
        self.run_dir: Path | None = None
        self._events_fh = None

    # ── callbacks ────────────────────────────────────────────────────────────
    def _on_estop(self, msg: Bool) -> None:
        self._estop, self._estop_t = bool(msg.data), time.monotonic()

    def _on_scan(self, msg: LaserScan) -> None:
        self._scan, self._scan_t = msg, time.monotonic()

    def _on_js(self, msg: JointState) -> None:
        now = time.monotonic()
        with self._lock:
            for n, pos in zip(msg.name, msg.position):
                self._js[n] = (pos, now)

    def _on_cam(self, _msg: Image) -> None:
        self._camera_last = time.monotonic()

    def _on_cloud(self, msg: PointCloud2) -> None:
        self._cloud, self._cloud_t = msg, time.monotonic()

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

    def robot_pose(self, frame: str = "map") -> tuple[float, float, float] | None:
        """Pose of base_link in `frame`. dock/undock use "odom": smooth over a short straight drive,
        while SLAM's map->odom correction can jump several degrees mid-approach."""
        try:
            t = self.tf.lookup_transform(frame, "base_link", Time(), Duration(seconds=0.5)).transform
        except Exception:
            return None
        q = t.rotation
        return t.translation.x, t.translation.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def _hold_tick(self) -> None:
        """10 Hz zero on /cmd_vel/hold while a policy run owns the hardware: Nav2, explore and anything below priority 55 cannot move the base; silent otherwise
        (a source that streams idle zeros would block every lower one)."""
        if self._hold_active:
            self.hold_pub.publish(Twist())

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

    def publish_station_target(self, target_in_odom, accepted_now: bool) -> None:
        """The dock's target pose in odom: TF odom -> station_target every call (so RViz keeps it alive), the PoseStamped on each accepted fix."""
        if target_in_odom is None:
            return
        from geometry_msgs.msg import TransformStamped
        x, y, z, qx, qy, qz, qw = pose_to_xyz_quat(target_in_odom)
        stamp = self.get_clock().now().to_msg()
        tf = TransformStamped()
        tf.header.stamp, tf.header.frame_id, tf.child_frame_id = stamp, "odom", "station_target"
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = x, y, z
        tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z, tf.transform.rotation.w = qx, qy, qz, qw
        self.tf_broadcaster.sendTransform(tf)
        if accepted_now:
            m = PoseStamped()
            m.header.stamp, m.header.frame_id = stamp, "odom"
            m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
            m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = qx, qy, qz, qw
            self.detected_pub.publish(m)

    # ── head camera angle (see view_check.py) ─────────────────────────────────
    def head_now(self) -> dict[str, float]:
        from ob15_mission.view_check import head_from_js
        with self._lock:
            return head_from_js(self._js, time.monotonic())

    def head_problem(self, st, sig_t) -> tuple[str, dict[str, Any]]:
        """('' or why the dock must not start, data): the live head angles against the ones recorded with the target signature."""
        from ob15_mission.view_check import compare_head, taught_head
        ok, msg, info = compare_head(taught_head(st.head, sig_t.meta), self.head_now(), float(self.cfg["head_tol_deg"]))
        info["ok"], info["message"] = ok, msg
        return ("" if ok else msg), info

    def restore_head(self, taught: Mapping[str, float], timeout_s: float = 10.0) -> tuple[bool, str]:
        """OPT-IN (params.restore_head): move the head back to the taught pan/tilt through the head controller's trajectory action."""
        from control_msgs.action import FollowJointTrajectory
        from trajectory_msgs.msg import JointTrajectoryPoint
        from ob15_mission.view_check import HEAD_JOINTS
        names = [j for j in HEAD_JOINTS if j in taught]
        if not names:
            return False, "no taught head angle to go back to"
        cli = ActionClient(self, FollowJointTrajectory, str(self.cfg["head_action"]))
        try:
            if not cli.wait_for_server(timeout_sec=3.0):
                return False, f"head controller action {self.cfg['head_action']} is not available"
            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = names
            pt = JointTrajectoryPoint()
            pt.positions = [float(taught[j]) for j in names]
            pt.time_from_start.sec = 4
            goal.trajectory.points = [pt]
            gh = self._wait(cli.send_goal_async(goal), 5.0)
            if gh is None or not gh.accepted:
                return False, "the head controller rejected the goal"
            res = self._wait(gh.get_result_async(), timeout_s)
            time.sleep(1.0)                                   # let /joint_states settle
            return res is not None, "head moved back to the taught angle" if res is not None else "head move timed out"
        finally:
            cli.destroy()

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
        return self._wait_feedback()

    def _hold_arms(self) -> tuple[bool, str]:
        """Rewrite goal = present position on every arm motor and keep the torque on (never off). Needs the buses back under ROS."""
        msgs, ok_all = [], True
        for drv, cli in self.hold_clis.items():
            if not cli.wait_for_service(timeout_sec=2.0):
                msgs.append(f"{drv}: readonly_torque not available")
                ok_all = False
                continue
            res = self._wait(cli.call_async(SetBool.Request(data=True)), 5.0)
            ok = bool(res and res.success)
            ok_all &= ok
            msgs.append(f"{drv}: {res.message if res else 'no response'}")
        return ok_all, "; ".join(msgs)

    def _estop_after_handback(self, data: dict[str, Any], hb_ok: bool) -> Outcome | None:
        """The hardware is back under ROS (or the attempt failed). If the e-stop is latched or unknown NOW (it may have come during the handback, when nothing watched it),
        the arms must hold where they are: goal = present, torque on, no stow, no arm-pose check. None = no e-stop, carry on as before."""
        v = start_check(self._estop, self._estop_t, time.monotonic())
        if not v.stop:
            return None
        hold: tuple[bool, str] = (False, "skipped: the buses did not come back under ROS")
        if hb_ok:
            try:
                hold = self._hold_arms()
            except Exception as exc:  # noqa: BLE001  never let the report fail
                hold = (False, f"{type(exc).__name__}: {exc}")
        data["estop_after_run"] = {"reason": v.reason, "message": v.message, "hold_ok": bool(hold[0]), "hold": hold[1]}
        self.get_logger().error(f"E-STOP at the hand-back ({v.reason}): arms held={hold[0]} ({hold[1]}); no stow")
        return Outcome(False, v.reason, f"{v.message} while the hardware was handed back; arms {'held in place' if hold[0] else 'NOT confirmed held: ' + hold[1]}, no stow", data)

    def estop_abort(self, why: str) -> dict[str, Any]:
        """The e-stop during a policy: kill the rollout at once (SIGKILL), take the buses back, hold the arms where they are, camera on, wait for feedback.
        Kill, not a graceful stop: that would run return_to_initial_position (a motion) and the robot disconnect, which releases the arm torque."""
        self.get_logger().error(f"E-STOP during the policy run ({why}): killing the rollout, holding the arms")

        def kill() -> tuple[bool, str]:
            proc = self._proc
            if proc is None or proc.poll() is not None:
                return True, "rollout already gone"
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                return True, "rollout already gone"
            proc.wait(timeout=5.0)
            return True, "SIGKILL sent, rollout gone"

        rep = run_abort(kill, lambda: self._set_bus(True), self._hold_arms, lambda: self._set_camera(True), self._wait_feedback)
        self.get_logger().error("estop abort: " + json.dumps(rep.as_dict()))
        return rep.as_dict()

    def _wait_feedback(self) -> tuple[bool, str]:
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

    def _current_map_id(self) -> str | None:
        """Id of the map the stack runs on (cached 10 s)."""
        now = time.monotonic()
        c = getattr(self, "_map_id_cache", None)
        if c is None or now - c[0] > 10.0:
            from ob15_mission.mapid import fetch_current_map_id
            c = (now, fetch_current_map_id(self))
            self._map_id_cache = c
        return c[1]

    # ── executors ────────────────────────────────────────────────────────────
    def run_nav(self, task: Mapping[str, Any], progress: Callable[[float], None]) -> Outcome:
        try:
            prm0 = task.get("params") or {}
            orig_yaw = None
            if prm0.get("mission_start"):
                if self._start_pose is None:
                    return Outcome(False, "rejected", "mission_start: no map pose was available when the mission began")
                x0, y0, th0 = self._start_pose
                task = {**task, "params": {"x": x0, "y": y0, "yaw": th0, "label": "mission_start"}}
            wps = load_waypoints(self.cfg["waypoints_file"])
            named = isinstance((task.get("params") or {}).get("waypoint"), str)
            cur = self._current_map_id() if named else None
            pose = resolve_nav_goal(task.get("params") or {}, wps, cur, bool(self.cfg.get("require_map_id")), check_map=named)
            if prm0.get("yaw_mode") == "travel":
                here = self.robot_pose("map")
                orig_yaw = pose.yaw
                if here is not None:
                    import dataclasses
                    from ob15_mission.waypoints import travel_yaw
                    ty = travel_yaw((here[0], here[1]), pose, float(prm0.get("max_dev_deg", 25.0)))
                    if ty != pose.yaw:
                        self.get_logger().info(f"nav2 goal heading {math.degrees(pose.yaw):.0f} -> {math.degrees(ty):.0f} deg (travel direction: "
                                               "no final turn in place; the station planner corrects the rest)")
                        pose = dataclasses.replace(pose, yaw=ty)
            if named and not pose.map_id:
                self.get_logger().warning(f"waypoint {pose.name!r} has no map id (untagged): cannot verify it belongs to the loaded map; "
                                          "run `ros2 run ob15_mission tag_map` once you have checked it")
        except (NavGoalError, ValueError) as exc:
            return Outcome(False, getattr(exc, "reason", "rejected"), str(exc))
        if self.cfg["require_stowed_arms"]:
            ok, why = self.arms_stowed()
            if not ok:
                return Outcome(False, "arms_not_stowed", f"refusing to drive: {why}")
        if prm0.get("skip_if_within_m") is not None:
            # already at the goal with a trustworthy pose: no Nav2 leg (its final turn is what oscillated)
            from ob15_mission.tasks import amcl_is_poor
            from ob15_mission.waypoints import already_there
            here = self.robot_pose("map")
            poor, why_poor = amcl_is_poor(self._amcl_cov)
            if here is not None and not poor:
                want = dataclasses_replace_yaw(pose, orig_yaw)
                lat = prm0.get("skip_if_lateral_m")
                near, how = already_there(here, want, float(prm0["skip_if_within_m"]), float(prm0.get("skip_if_within_deg", 15.0)),
                                          None if lat is None else float(lat))
                if near:
                    return Outcome(True, "already_there", f"skipped the Nav2 leg: {how}; {why_poor}", {"skipped": True})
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
        """The policy subtask. /cmd_vel/hold publishes zeros from here until the hardware is back under ROS (every exit path, exceptions included)."""
        self._hold_active = True
        try:
            return self._run_policy(task, progress)
        finally:
            self._hold_active = False

    def _run_policy(self, task: Mapping[str, Any], progress: Callable[[float], None]) -> Outcome:
        params = task.get("params") or {}
        try:
            run = build_run(load_profiles(self.cfg["policies_file"]), params)
        except (ProfileError, OSError) as exc:
            return Outcome(False, "rejected", str(exc))
        data: dict[str, Any] = {"profile": run.profile, "task": run.task, "duration_s": run.duration_s}
        log_path = (self.run_dir or Path("/tmp")) / f"policy_{task['id']}.log"
        data["log"] = str(log_path)
        self._check_stop()
        v0 = start_check(self._estop, self._estop_t, time.monotonic())
        if v0.stop:                                          # never start a rollout (it would own the arms with nothing watching ROS's e-stop yet)
            return Outcome(False, v0.reason, f"{v0.message}: no policy was started, nothing moved", data)
        ok, msg = self.handoff()
        data["handoff"] = msg
        if not ok:
            hb_ok, hb = self.handback()
            late = self._estop_after_handback(data, hb_ok)
            if late is not None:
                return late
            return Outcome(False, "handoff", f"{msg} (handback: {hb})", data)
        outcome: Outcome
        try:
            with open(log_path, "w") as log:
                log.write("$ " + " ".join(run.argv) + "\n")
                log.flush()
                self._proc = subprocess.Popen(run.argv, stdout=log, stderr=subprocess.STDOUT,
                                              stdin=subprocess.DEVNULL, start_new_session=True)
                t0 = time.monotonic()
                watch = EstopWatch(started=t0)
                while self._proc.poll() is None:
                    el = time.monotonic() - t0
                    progress(min(1.0, el / max(run.duration_s, 1e-3)))
                    verdict = watch.update(time.monotonic(), self._estop, self._estop_t)
                    if verdict.stop:
                        aborted = self.estop_abort(verdict.message)
                        data["estop_abort"] = aborted
                        data["seconds"] = round(time.monotonic() - t0, 1)
                        outcome = Outcome(False, verdict.reason, f"{verdict.message}; rollout killed, arms held in place, no stow"
                                          + ("" if aborted["ok"] else " (HAND-BACK INCOMPLETE: see estop_abort)"), data)
                        break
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
            if "estop_abort" in data:                        # the abort already took the hardware back; a second SIGINT path or a stow would undo the hold
                hb_ok, hb = data["estop_abort"]["ok"], "e-stop abort: " + json.dumps(data["estop_abort"]["steps"])
            else:
                hb_ok, hb = self.handback()
            data["handback"] = hb
        if "estop_abort" in data:
            return outcome
        late = self._estop_after_handback(data, hb_ok)
        if late is not None:
            return late
        if not hb_ok:
            return Outcome(False, "handback", f"hardware not back under ROS: {hb}", data)
        if outcome.ok and self.cfg["require_stowed_arms"]:
            st_ok, st = self.arms_stowed()
            if not st_ok:
                return Outcome(False, "arms_not_stowed", f"policy finished but {st}; not driving on", data)
        return outcome

    # ── dock / undock ────────────────────────────────────────────────────────
    def _tf2d(self, target: str, source: str):
        t = self.tf.lookup_transform(target, source, Time(), Duration(seconds=0.3)).transform
        q = t.rotation
        return t, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def _dock_measure(self, cfg: DockConfig) -> tuple[float | None, float | None, int, str]:
        """(camera edge x, lidar x, camera support, problem) in base_link; problem != "" means unsafe to move."""
        cloud, age = self._cloud, time.monotonic() - self._cloud_t
        if cloud is None:
            return None, None, 0, f"no depth cloud received on {self.cfg['dock_cloud_topic']}"
        if age > float(self.cfg["dock_max_cloud_age_s"]):
            return None, None, 0, f"depth cloud on {self.cfg['dock_cloud_topic']} is {age:.1f}s old"
        try:
            t, _ = self._tf2d("base_link", cloud.header.frame_id)
        except Exception as exc:
            return None, None, 0, f"no TF base_link<-{cloud.header.frame_id}: {type(exc).__name__}"
        q = t.rotation
        x, y, z, w = q.x, q.y, q.z, q.w
        rot = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        pts = point_cloud2.read_points_numpy(cloud, field_names=("x", "y", "z"), skip_nans=True)
        pb = pts @ rot.T + np.array([t.translation.x, t.translation.y, t.translation.z])
        edge, support = edge_distance(pb, cfg)
        self._dock_points = pb
        # lidar (13 cm up) only meets the low, narrow base when docking under a table; otherwise the
        # whole footprint width/front
        hw, fx = ((cfg.base_half_width_m, cfg.base_front_x_m) if cfg.edge_x_m is not None
                  else (cfg.half_width_m, cfg.front_x_m))
        lid = None
        scan = self._scan
        if scan is not None:
            try:
                ts, tyaw = self._tf2d("base_link", scan.header.frame_id)
                lid = lidar_corridor_min(scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min,
                                         scan.range_max, ts.translation.x, ts.translation.y, tyaw,
                                         hw, fx)
            except Exception:
                lid = None
        return edge, lid, support, ""

    def _nearest_lidar_any(self) -> float | None:
        """Nearest valid lidar return to base_link in any direction it can see (m)."""
        scan = self._scan
        if scan is None:
            return None
        try:
            ts, tyaw = self._tf2d("base_link", scan.header.frame_id)
        except Exception:
            return None
        r = np.asarray(scan.ranges, dtype=np.float64)
        a = scan.angle_min + np.arange(len(r)) * scan.angle_increment + tyaw
        ok = np.isfinite(r) & (r > scan.range_min) & (r < scan.range_max)
        if not ok.any():
            return None
        return float(np.min(np.hypot(ts.translation.x + r[ok] * np.cos(a[ok]), ts.translation.y + r[ok] * np.sin(a[ok]))))

    def _turn_by(self, dyaw: float, timeout: float = 20.0) -> tuple[bool, str]:
        """Turn in place by dyaw (rad) using odom yaw; 0.15 rad/s, stop within 1 deg."""
        p0 = self.robot_pose("odom")
        if p0 is None:
            return False, "no pose"
        target = p0[2] + dyaw
        t_end = time.monotonic() + timeout
        try:
            while True:
                self._check_stop()
                p = self.robot_pose("odom")
                if p is None:
                    return False, "no pose"
                err = math.atan2(math.sin(target - p[2]), math.cos(target - p[2]))
                if abs(err) < math.radians(1.0):
                    return True, f"turned {math.degrees(dyaw):+.1f} deg"
                if time.monotonic() > t_end:
                    return False, f"turn timeout, {math.degrees(err):+.1f} deg left"
                cmd = Twist()
                cmd.angular.z = math.copysign(max(0.06, min(0.15, abs(err) * 1.5)), err)
                self.cmd_pub.publish(cmd)
                time.sleep(0.05)
        finally:
            self.zero_base(0.8)

    def run_dock(self, task: Mapping[str, Any], progress: Callable[[float], None]) -> Outcome:
        """Drive straight ahead until the table edge (head depth camera, lidar as backup) is gap_m
        in front of the robot. params: gap_m, speed, max_travel_m, timeout_s, measure_only."""
        prm = task.get("params") or {}
        ex = prm.get("edge_x_m")
        cfg = DockConfig(gap_m=float(prm.get("gap_m", DockConfig.gap_m)), speed=min(0.08, float(prm.get("speed", DockConfig.speed))),
                         edge_x_m=None if ex is None else float(ex),
                         arm_z_min_m=float(prm.get("arm_z_min_m", DockConfig.arm_z_min_m)))
        under = cfg.edge_x_m is not None
        # 2026-12-04: an "arms over the tabletop" dock drove the arms into a 0.6 m table: the TF arm
        # heights it trusted were wrong. Until the arms' real height is measured, no target may put
        # any part of the footprint (front edge front_x_m, the folded arms) past the table edge.
        if under and cfg.edge_x_m < cfg.front_x_m + 0.03:
            return Outcome(False, "unsafe_target", f"edge_x_m {cfg.edge_x_m} would put the arms (front at "
                           f"{cfg.front_x_m} m) over/into the table; minimum is {cfg.front_x_m + 0.03:.2f}")
        max_travel = float(prm.get("max_travel_m", self.cfg["dock_max_travel_m"]))
        timeout = float(prm.get("timeout_s", self.cfg["dock_timeout_s"]))
        if self.cfg["require_stowed_arms"]:
            ok, msg = self.arms_stowed()
            if not ok:
                return Outcome(False, "arms_not_stowed", msg)
        t_wait = time.monotonic() + 15.0  # a fresh node can take several seconds to discover the cloud
        while (self._cloud is None or self._scan is None) and time.monotonic() < t_wait:
            time.sleep(0.1)
        edge, lid, support, problem = self._dock_measure(cfg)
        data = {"start_edge_m": edge, "start_lidar_m": lid, "support": support, "gap_m": cfg.gap_m, "edge_x_m": cfg.edge_x_m}
        if problem:
            return Outcome(False, "no_sensor", problem, data)
        table_z = edge_height(self._dock_points, edge, cfg) if edge is not None else None
        data["table_z_m"] = None if table_z is None else round(table_z, 3)
        angle = edge_angle(self._dock_points, edge, cfg) if edge is not None else None
        data["edge_angle_deg"] = None if angle is None else round(math.degrees(angle), 1)
        station = prm.get("station")
        station_problem = ""
        if station:
            station_problem = check_station(edge, table_z, angle, **{k: float(v) for k, v in station.items()})
            data["station_check"] = station_problem or "ok"
        if under:
            rem0 = None if edge is None else edge - cfg.edge_x_m
            if lid is not None:
                rem0 = lid - cfg.base_front_x_m - cfg.base_gap_m if rem0 is None else min(rem0, lid - cfg.base_front_x_m - cfg.base_gap_m)
        else:
            rem0 = remaining(edge, lid, cfg)
        if prm.get("measure_only"):
            return Outcome(True, "measured", f"station check: {data.get('station_check', 'none given')}; "
                           f"edge angle {data['edge_angle_deg']} deg, table z {data['table_z_m']} m; "
                           f"camera edge {edge if edge is None else round(edge, 3)} m "
                           f"({support} pts), lidar {lid if lid is None else round(lid, 3)} m, "
                           f"would drive {None if rem0 is None else round(rem0, 3)} m", data)
        if edge is None:
            return Outcome(False, "no_table", f"depth camera sees no table ahead ({support} pts); lidar {lid}", data)
        if under and not station:
            return Outcome(False, "no_station", "docking under a table needs a 'station' profile (edge distance, height, angle)", data)
        # square up to the table if only the angle is off (placed by hand, or nav2 arrived a little skewed)
        if (station_problem and "squarely" in station_problem and prm.get("align", True)
                and angle is not None and abs(math.degrees(angle)) <= 20.0):
            near = self._nearest_lidar_any()
            if edge < 0.50:
                return Outcome(False, "too_close_to_turn", f"edge at {edge:.2f} m is inside the arms' turning radius (0.46 m)", data)
            if near is None or near < 0.30:
                return Outcome(False, "too_close_to_turn", f"lidar return {near} m from the base: not turning", data)
            ok, msg = self._turn_by(-angle)
            data["align"] = msg
            if not ok:
                return Outcome(False, "align_failed", msg, data)
            time.sleep(1.0)  # fresh cloud after the turn
            edge, lid, support, problem = self._dock_measure(cfg)
            if problem:
                return Outcome(False, "no_sensor", problem, data)
            table_z = edge_height(self._dock_points, edge, cfg) if edge is not None else None
            angle = edge_angle(self._dock_points, edge, cfg) if edge is not None else None
            data.update({"start_edge_m": edge, "start_lidar_m": lid, "table_z_m": table_z,
                         "edge_angle_deg": None if angle is None else round(math.degrees(angle), 1)})
            station_problem = check_station(edge, table_z, angle, **{k: float(v) for k, v in station.items()})
            if not station_problem and angle is not None and abs(math.degrees(angle)) > 3.0:
                station_problem = f"still {math.degrees(angle):+.1f} deg off square after aligning"
            data["station_check"] = station_problem or "ok after align"
            if under:
                rem0 = None if edge is None else edge - cfg.edge_x_m
                if lid is not None and rem0 is not None:
                    rem0 = min(rem0, lid - cfg.base_front_x_m - cfg.base_gap_m)
            else:
                rem0 = remaining(edge, lid, cfg)
        if station_problem:
            return Outcome(False, "wrong_table", f"not the expected table: {station_problem}", data)
        if under and edge < cfg.camera_trust_x_m:
            return Outcome(False, "too_close", f"table edge {edge:.2f} m is already inside camera_trust_x_m; undock first", data)
        if under and cfg.edge_x_m < cfg.front_x_m and not arms_clear_of(table_z, cfg):
            return Outcome(False, "arms_would_hit", f"tabletop at z={table_z} m is in the folded arms' band "
                           f"({cfg.arm_z_min_m}-{cfg.arm_z_max_m} m): not driving under it", data)
        if rem0 > max_travel:
            return Outcome(False, "too_far", f"table edge {edge:.2f} m: would drive {rem0:.2f} m > max_travel_m {max_travel}", data)
        p0 = self.robot_pose("odom")
        if p0 is None:
            return Outcome(False, "no_pose", "no map->base_link TF", data)
        x0, y0, yaw0 = p0
        trail = [p0]
        t_end = time.monotonic() + timeout
        reason, travelled, rem = "docked", 0.0, rem0
        stale_since, pauses = None, 0
        target_travel = rem0  # edge mode: odometry distance to drive, refined while the camera sees the edge
        target_cap = (rem0 or 0.0) + 0.05   # never drive further than first measured (+5 cm)
        max_travel = min(max_travel, target_cap) if under else max_travel
        last_edge, last_edge_travel = data.get("start_edge_m"), 0.0
        rejected_edges = 0
        try:
            while True:
                self._check_stop()
                edge, lid, support, problem = self._dock_measure(cfg)
                if problem:
                    # depth cloud late (it runs ~2-4 Hz on a loaded Jetson): hold still and wait for a
                    # fresh one rather than drive on old data; give up after 3 s
                    self.cmd_pub.publish(Twist())
                    now = time.monotonic()
                    if stale_since is None:
                        stale_since, pauses = now, pauses + 1
                    if now - stale_since > 3.0:
                        reason = "no_sensor"
                        data["sensor_problem"] = problem
                        break
                    time.sleep(0.05)
                    continue
                stale_since = None
                p = self.robot_pose("odom")
                if p is None:
                    reason = "no_pose"
                    break
                if math.hypot(p[0] - trail[-1][0], p[1] - trail[-1][1]) >= 0.01:
                    trail.append(p)
                travelled = (p[0] - x0) * math.cos(yaw0) + (p[1] - y0) * math.sin(yaw0)
                if under:
                    # the camera edge is trusted only while it's beyond camera_trust_x_m; after that the
                    # last good measurement + odometry finish the approach. The lidar (base corridor)
                    # stops it for anything low in front of the base at any time.
                    if edge is not None and edge >= cfg.camera_trust_x_m:
                        # accept only readings consistent with the last one minus the distance driven:
                        # a far surface appearing once the near edge leaves the view is not the edge
                        pred = None if last_edge is None else last_edge - (travelled - last_edge_travel)
                        if pred is None or abs(edge - pred) <= 0.04:
                            target_travel = min(target_cap, travelled + (edge - cfg.edge_x_m))
                            last_edge, last_edge_travel = edge, travelled
                        else:
                            rejected_edges += 1
                    rem = target_travel - travelled
                    if lid is not None:
                        rem = min(rem, lid - cfg.base_front_x_m - cfg.base_gap_m)
                else:
                    rem = remaining(edge, lid, cfg)
                    if edge is None and (rem is None or rem > 0.0):
                        reason = "lost_table"  # camera lost the edge: don't drive blind on lidar alone
                        break
                drift = math.degrees(abs(math.atan2(math.sin(p[2] - yaw0), math.cos(p[2] - yaw0))))
                if rem <= 0.0:
                    break
                if travelled > max_travel:
                    reason = "max_travel"
                    break
                if drift > float(self.cfg["dock_max_yaw_drift_deg"]):
                    reason = "yaw_drift"
                    break
                if time.monotonic() > t_end:
                    reason = "timeout"
                    break
                cmd = Twist()
                cmd.linear.x = approach_speed(rem, cfg)
                cmd.angular.z = max(-0.15, min(0.15, 1.5 * math.atan2(math.sin(yaw0 - p[2]), math.cos(yaw0 - p[2]))))
                self.cmd_pub.publish(cmd)
                progress(min(1.0, travelled / max(rem0, 1e-3)))
                time.sleep(0.05)
        finally:
            self.zero_base(1.0)
        time.sleep(0.3)
        p1 = self.robot_pose("odom") or p0
        travelled = (p1[0] - x0) * math.cos(yaw0) + (p1[1] - y0) * math.sin(yaw0)
        edge, lid, support, _ = self._dock_measure(cfg)
        final_gap = None if edge is None and lid is None else round(min(v for v in (edge, lid) if v is not None) - cfg.front_x_m, 3)
        if under:
            data["target_travel_m"] = round(target_travel, 3)
            data["rejected_edge_readings"] = rejected_edges
            data["final_edge_x_est_m"] = round(data["start_edge_m"] - travelled, 3) if data["start_edge_m"] else None
        self._last_dock = (p0, p1)
        self._dock_trail = trail + [p1]
        try:  # lets a later mission undock (odom frame: valid while the same bringup is running)
            Path(self.cfg["log_dir"]).expanduser().mkdir(parents=True, exist_ok=True)
            (Path(self.cfg["log_dir"]).expanduser() / "last_dock.json").write_text(json.dumps(
                {"t": time.time(), "frame": "odom", "start": p0, "end": p1, "trail": self._dock_trail}))
        except OSError:
            pass
        data.update({"pauses_for_stale_cloud": pauses, "travelled_m": round(travelled, 3), "final_edge_m": edge, "final_lidar_m": lid,
                     "final_gap_m": final_gap, "start_pose": p0, "end_pose": p1})
        ok = reason == "docked"
        if under:
            return Outcome(ok, reason, f"drove {travelled:.3f} m of {target_travel:.3f}; table edge now ~{data['final_edge_x_est_m']} m "
                           f"in front of base_link (target {cfg.edge_x_m}); lidar base corridor {lid}", data)
        return Outcome(ok, reason, f"drove {travelled:.3f} m; gap to table {final_gap} m (target {cfg.gap_m})", data)

    def run_undock(self, task: Mapping[str, Any], progress: Callable[[float], None]) -> Outcome:
        """Reverse straight back along the last dock's path (space the robot just occupied; the lidar
        can't see behind). params: distance_m (default: the whole docked distance), speed."""
        prm = task.get("params") or {}
        if self._last_dock is None:
            # a dock from an earlier mission: only if recent and the robot hasn't moved since
            f = Path(self.cfg["log_dir"]).expanduser() / "last_dock.json"
            try:
                d = json.loads(f.read_text())
            except (OSError, ValueError):
                return Outcome(False, "no_dock", "undock needs a dock step earlier in this mission (or a recent last_dock.json)")
            here = self.robot_pose("odom")
            end = tuple(d["end"])
            if here is None or time.time() - float(d["t"]) > 1800:
                return Outcome(False, "no_dock", "last_dock.json is older than 30 min or no pose")
            off = math.hypot(here[0] - end[0], here[1] - end[1])
            dyaw = math.degrees(abs(math.atan2(math.sin(here[2] - end[2]), math.cos(here[2] - end[2]))))
            if off > 0.03 or dyaw > 3.0:
                return Outcome(False, "no_dock", f"robot moved {off:.3f} m / {dyaw:.1f} deg since the last dock")
            self._last_dock = (tuple(d["start"]), end)
            self._dock_trail = [tuple(q) for q in d["trail"]]
        p0, p1 = self._last_dock
        docked = (p1[0] - p0[0]) * math.cos(p0[2]) + (p1[1] - p0[1]) * math.sin(p0[2])
        want = float(prm.get("distance_m", docked))
        speed = min(0.06, float(prm.get("speed", 0.05)))
        p = self.robot_pose("odom")
        if p is None:
            return Outcome(False, "no_pose", "no map->base_link TF")
        trail = self._dock_trail or straight_trail(p0, p1)
        allowed = backoff_distance(trail, p, OB15_FOOTPRINT, max_dist=max(0.0, want), margin=0.03,
                                   side_tolerance=0.015)
        data = {"docked_m": round(docked, 3), "wanted_m": round(want, 3), "allowed_m": allowed}
        if allowed < 0.02:
            return Outcome(False, "no_space", f"pose has moved off the docking lane; reverse allowed {allowed} m", data)
        xs, ys, yaw0 = p
        ux, uy = -math.cos(yaw0), -math.sin(yaw0)
        t_end = time.monotonic() + allowed / speed * 3.0 + 5.0
        reason, moved = "undocked", 0.0
        try:
            while True:
                self._check_stop()
                q = self.robot_pose("odom")
                if q is None:
                    reason = "no_pose"
                    break
                moved = (q[0] - xs) * ux + (q[1] - ys) * uy
                lateral = abs(-(q[0] - xs) * uy + (q[1] - ys) * ux)
                if moved >= allowed - 0.01:
                    break
                if lateral > 0.03:
                    reason = "lateral_drift"
                    break
                if time.monotonic() > t_end:
                    reason = "timeout"
                    break
                cmd = Twist()
                cmd.linear.x = -speed
                cmd.angular.z = max(-0.15, min(0.15, 1.5 * math.atan2(math.sin(yaw0 - q[2]), math.cos(yaw0 - q[2]))))
                self.cmd_pub.publish(cmd)
                progress(min(1.0, moved / max(allowed, 1e-3)))
                time.sleep(0.05)
        finally:
            self.zero_base(1.0)
        data["moved_m"] = round(moved, 3)
        return Outcome(reason == "undocked", reason, f"reversed {moved:.3f} m of {allowed:.3f} m allowed", data)

    # ── station (tagless, shape-matching) ────────────────────────────────────
    def latch_estop(self, why: str) -> bool:
        """Latch safety_monitor's e-stop through its service (publishing /e_stop does not latch)."""
        if not self.estop_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().error(f"e-stop requested ({why}) but /safety_monitor/set_estop is not available")
            return False
        req = SetBool.Request()
        req.data = True
        r = self._wait(self.estop_cli.call_async(req), 2.0)
        ok = bool(r is not None and r.success)
        self.get_logger().error(f"e-stop latched ({why}): {ok}")
        return ok

    def _odom_at(self, stamp) -> tuple[float, float, float] | None:
        """base_link in odom at a message stamp (the pose the sensor data belongs to); latest if the buffer lacks it."""
        try:
            t = self.tf.lookup_transform("odom", "base_link", Time.from_msg(stamp), Duration(seconds=0.05)).transform
            q = t.rotation
            return t.translation.x, t.translation.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        except Exception:
            return self.robot_pose("odom")

    def _station_lidar(self) -> np.ndarray | None:
        scan = self._scan
        if scan is None:
            return None
        try:
            ts, tyaw = self._tf2d("base_link", scan.header.frame_id)
        except Exception:
            return None
        return scan_to_xy(scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max,
                          ts.translation.x, ts.translation.y, tyaw)

    def _station_depth(self, cloud) -> np.ndarray | None:
        """The self-filtered cloud in base_link, cropped to what matters and thinned (CPU only)."""
        try:
            t, _ = self._tf2d("base_link", cloud.header.frame_id)
        except Exception:
            return None
        q = t.rotation
        rot = quat_to_rot(q.x, q.y, q.z, q.w)
        pts = point_cloud2.read_points_numpy(cloud, field_names=("x", "y", "z"), skip_nans=True)
        if len(pts) > 30000:        # thin BEFORE the transform / crop: the Orin is ~4x slower than a PC
            pts = pts[:: int(math.ceil(len(pts) / 30000))]
        pb = pts @ rot.T + np.array([t.translation.x, t.translation.y, t.translation.z])
        keep = (pb[:, 2] >= 0.05) & (pb[:, 2] <= 1.6) & (pb[:, 0] >= -0.3) & (np.hypot(pb[:, 0], pb[:, 1]) <= 2.6)
        pb = pb[keep]
        if len(pb) > 20000:
            pb = pb[:: int(math.ceil(len(pb) / 20000))]
        return pb

    def run_station(self, task: Mapping[str, Any], progress: Callable[[float], None]) -> Outcome:
        """The dock, tried up to 1 + params.retries times (default 0): after a failure whose retreat confirmed (see station.should_retry)
        the robot is back near the predock pose and the whole dock starts again with fresh fixes. Never after an e-stop reason."""
        from ob15_mission.station import should_retry
        retries = int((task.get("params") or {}).get("retries", 0))
        attempt, history = 0, []
        while True:
            attempt += 1
            out = self._run_station_once(task, progress)
            if out.ok:
                break
            again, why = should_retry(out.reason, out.data, attempt, retries, self.cfg["station_estop_reasons"])
            history.append({"attempt": attempt, "reason": out.reason, "message": out.message})
            if not again:
                break
            self.get_logger().warning(f"station dock attempt {attempt} failed ({out.reason}: {out.message}); retrying once from the predock pose")
            self.zero_base(0.5)
            time.sleep(1.0)
        if history:
            out.data["attempts"] = history                 # the failed attempts that came before the final outcome
        return out

    def _run_station_once(self, task: Mapping[str, Any], progress: Callable[[float], None]) -> Outcome:
        """Tagless dock at a taught station: from its predock pose, localise by matching the table's own shape
        (legs, edge, tabletop height) to the signature taught at the policy's pose, then drive straight in (see
        station.py for the rules). params: station (name in stations.yaml), measure_only (localise, never move),
        undock_on_fail (reverse along the trail after a failure; default true)."""
        prm = task.get("params") or {}
        name = str(prm.get("station", ""))
        try:
            st = resolve_station(name, self.cfg["stations_file"])
            sig_t = st.load_signature(False)
            try:
                sig_p = st.load_signature(True)
            except StationError:
                sig_p = None
        except (StationError, OSError, ValueError) as exc:
            return Outcome(False, getattr(exc, "reason", "no_station"), str(exc))
        # acq_window_s: stationary phases need acq_n fixes within this window. A fix takes ~1.8 s on the
        # Orin Nano (vs ~0.4 s on PC1), so the planner's 4 s default can never be met on the robot.
        scfg = StationConfig(tol_xy_m=st.tol_xy_m, tol_yaw_deg=st.tol_yaw_deg,
                             acq_window_s=float(prm.get("acq_window_s", 12.0)),
                             far_m=float(prm.get("far_m", 0.40)),
                             handover_max_xy_m=float(prm.get("handover_max_xy_m", 0.06)),
                             handover_max_yaw_deg=float(prm.get("handover_max_yaw_deg", 4.0)))
        loc = StationLocalizer(sig_t, sig_p, st.predock_offset, scfg.shape, far_m=scfg.far_m)
        data: dict[str, Any] = {"station": name, "predock_signature": sig_p is not None}
        stale, stale_why = predock_older_than_target(st)
        if stale:
            data["predock_stale"] = stale_why                  # the handover check below is the hard gate; this says why it may trip
            self.get_logger().warn(f"station {name}: {stale_why}")
        if self.cfg["require_stowed_arms"]:
            ok, msg = self.arms_stowed()
            if not ok:
                return Outcome(False, "arms_not_stowed", msg, data)
        t_wait = time.monotonic() + 15.0
        while (self._cloud is None or self._scan is None) and time.monotonic() < t_wait:
            time.sleep(0.1)
        if self._cloud is None or self._scan is None:
            return Outcome(False, "no_sensor", "no depth cloud / lidar scan received", data)
        # the signature only matches the view it was taught from: refuse when the head is not at the taught angle (measure_only reports it)
        hp, hinfo = self.head_problem(st, sig_t)
        if hp and prm.get("restore_head") and not prm.get("measure_only") and not prm.get("from_here"):
            from ob15_mission.view_check import taught_head
            ok_r, why_r = self.restore_head(taught_head(st.head, sig_t.meta))
            hinfo["restore"] = {"ok": ok_r, "message": why_r}
            hp, hinfo2 = self.head_problem(st, sig_t)
            hinfo["after_restore"] = hinfo2
        data["head_check"] = hinfo
        if hp and not prm.get("skip_head_check") and not prm.get("measure_only"):
            return Outcome(False, "head_view_changed", hp, data)

        if prm.get("from_here"):
            return self._station_from_here(st, data, prm, loc, scfg)
        if prm.get("measure_only"):
            return self._station_measure(loc, st, scfg, data, prm)

        # the very first fix (robot just stopped by Nav2, maybe 0.35 m short / 25 deg off its predock pose) uses the wide capture
        # with a trusted map pose the first fix searches only a tight window around it; without one, the wide capture
        def _fix_job(job):
            fj = job[2]
            f = loc.fix(job[0], job[1], fj.guess, search=fj.search, wide=fj.wide, gate=fj.gate, force_target=fj.force_target)
            f.seeded = fj.seeded
            return f
        work = _FixWorker(_fix_job)
        from ob15_mission.mapid import LIVE, check as map_check
        from ob15_mission.tasks import amcl_is_poor
        seed = seed_why = None
        poor, why_poor = amcl_is_poor(self._amcl_cov)
        if poor and self._relocalized_recently():
            poor, why_poor = False, f"{why_poor}; but relocalized from a trusted scan match and not moved since"
        mid = self._current_map_id()
        if not prm.get("no_seed"):
            verdict = map_check((st.predock or {}).get("map_id"), mid)[0]
            seed, seed_why = seed_rel(st.predock or {}, st.predock_offset, self.robot_pose("map"), verdict, poor and mid != LIVE, why_poor)
        data["seed"] = list(seed) if seed else None
        data["seed_why"] = seed_why
        data["seed_source"] = self._seed_source(st, mid, seed)
        if seed:
            self.get_logger().info(f"[{task.get('id','station')}] first fix seeded from the map pose: robot is ({seed[0]:+.3f}, {seed[1]:+.3f}, "
                                   f"{math.degrees(seed[2]):+.1f} deg) from the target; searching +-{scfg.seed_gate_along_m*100:.0f} cm / +-{scfg.seed_gate_yaw_deg:.0f} deg")
        else:
            self.get_logger().info(f"[{task.get('id','station')}] first fix NOT seeded ({seed_why}): wide search")
        last_good = None            # last reliable fix pose: the guess for the next fix while no consensus exists yet
        n_fix = 0
        planner = StationPlanner(scfg, time.monotonic())
        planner.seed_rel = seed
        p0 = self.robot_pose("odom")
        if p0 is None:
            work.close()
            return Outcome(False, "no_pose", "no odom->base_link TF", data)
        trail = [p0]
        lidar_deb = LidarDebounce()
        last_cloud, depth = None, None
        action = None
        view_watch = ViewWatch()
        n_published = 0
        t_end = time.monotonic() + scfg.timeout_s + 10.0
        try:
            while True:
                self._check_stop()
                now = time.monotonic()
                if now > t_end:
                    action = planner.step(Obs(now, trail[-1], None, 99.0))
                    break
                cloud = self._cloud
                if cloud is not None and cloud is not last_cloud:       # new depth data: thin it and queue a fix
                    last_cloud = cloud
                    t_d = time.perf_counter()
                    depth = self._station_depth(cloud)
                    t_depth = time.perf_counter() - t_d
                    odom_stamp = self._odom_at(cloud.header.stamp)
                    lid = self._station_lidar()
                    if depth is not None and lid is not None and odom_stamp is not None:
                        # the multi-start search is only for the very first fix (or after a refused one); the
                        # guess is then the last reliable fix, not the predock offset
                        fj = make_fix_job(planner, scfg, seed, last_good, st.predock_offset)
                        guess = fj.guess
                        view = table_view_check(depth, guess, sig_t, sig_p, st.predock_offset, scfg.shape, float(self.cfg["table_view_tol_m"]))
                        if not prm.get("skip_head_check"):
                            vmsg = view_watch.update(view, -guess[0])
                            if vmsg:
                                action = planner._fail("view_changed", vmsg)
                                break
                        work.submit((lid, depth, fj, odom_stamp, self._cloud_t, t_depth, view))
                res = work.take()
                fixobs = None
                if res is not None:
                    (_l, _d, _fj, odom_stamp, t_cloud, t_depth_, fview), fx = res
                    fixobs = FixObs(fx, odom_stamp, t_cloud, fview)
                    n_fix += 1
                    last_good = fx.pose if fx.reliable else None
                    if not fx.reliable:
                        self.get_logger().info(f"[{task.get('id','station')}] fix refused: {fx.summary()}")
                    if not fx.reliable or n_fix % 5 == 1:
                        tm = fx.timing
                        self.get_logger().info(
                            f"[{task.get('id','station')}] fix timing: depth conversion {t_depth_*1000:.0f} ms, live "
                            f"{tm.get('live', 0)*1000:.0f}, icp {tm.get('icp', 0)*1000:.0f} ({tm.get('starts', 1)} start(s)), "
                            f"eval {tm.get('eval', 0)*1000:.0f}, height {tm.get('height', 0)*1000:.0f} ms")
                odom = self.robot_pose("odom")
                if odom is None:
                    action = planner._fail("no_pose", "no odom->base_link TF")
                    break
                if math.hypot(odom[0] - trail[-1][0], odom[1] - trail[-1][1]) >= 0.01 or abs(odom[2] - trail[-1][2]) > 0.05:
                    trail.append(odom)
                lid_now = self._station_lidar()
                rel = planner.rel or st.predock_offset
                sc = check_stops(lid_now if lid_now is not None else np.zeros((0, 2)),
                                 depth if depth is not None else np.zeros((0, 3)), rel, sig_t, scfg.shape,
                                 strafe_side=planner.strafe_side, strafe_widen_m=scfg.strafe_widen_m)
                age = time.monotonic() - self._cloud_t
                if lid_now is None or depth is None:
                    age = max(age, 99.0)
                # the lidar stop needs >= 2 unexpected returns in >= 2 consecutive scans (LD06 ghosts); the camera stop is unchanged
                scan_msg = self._scan
                scan_id = (scan_msg.header.stamp.sec, scan_msg.header.stamp.nanosec) if scan_msg is not None else None
                lid_stop = lidar_deb.update(scan_id, sc.lidar_pts) if scan_id is not None else ""
                action = planner.step(Obs(now, odom, fixobs, age, lid_stop, sc.camera, sc.turn_strict, sc.turn_expected,
                                                sc.sweep_ccw_deg, sc.sweep_cw_deg))
                self.publish_station_target(planner.target_in_odom, planner.fixes_used != n_published)
                n_published = planner.fixes_used
                if action.done:
                    break
                cmd = Twist()
                # hard clamp, whatever the planner or mission params say: forward only (undock is a
                # separate step), <= 0.05 m/s, |yaw rate| <= 0.15 rad/s, |sideways| <= 0.02 m/s (and only while moving forward)
                cmd.linear.x = min(0.05, max(0.0, float(action.v)))
                cmd.angular.z = min(0.15, max(-0.15, float(action.w)))
                # a gentle diagonal only: sideways speed <= 2 cm/s and never without forward motion
                cmd.linear.y = min(0.02, max(-0.02, float(action.vy))) if cmd.linear.x > 0.0 else 0.0
                self.cmd_pub.publish(cmd)
                if planner.d0:
                    progress(max(0.0, min(1.0, planner.path / planner.d0)))
                time.sleep(0.05)
        finally:
            work.close()
            self.zero_base(1.0)
        time.sleep(0.3)
        p1 = self.robot_pose("odom") or trail[-1]
        trail.append(p1)
        self._last_dock, self._dock_trail = (p0, p1), trail
        try:
            Path(self.cfg["log_dir"]).expanduser().mkdir(parents=True, exist_ok=True)
            (Path(self.cfg["log_dir"]).expanduser() / "last_dock.json").write_text(json.dumps(
                {"t": time.time(), "frame": "odom", "start": p0, "end": p1, "trail": trail}))
        except OSError:
            pass
        data["fix_log"] = list(planner.fix_log)
        data["view_check"] = view_watch.info()
        if lidar_deb.info is not None:
            data["lidar_stop"] = lidar_deb.info              # the points (x, y in base_link) and scan stamps that stopped it
        if lidar_deb.ignored:
            data["lidar_ignored"] = lidar_deb.ignored        # returns the debounce did NOT act on (ghost candidates)
        data.update(action.data)
        data.update({"start_pose": p0, "end_pose": p1, "reason": action.reason})
        if action.ok:
            return Outcome(True, "docked", action.message, data)
        if action.reason in self.cfg["station_estop_reasons"]:
            data["estop_latched"] = self.latch_estop(f"station {name}: {action.reason}")
        elif prm.get("undock_on_fail", True) and planner.path > 0.02:
            try:
                r = self.run_undock({"params": {}}, lambda _p: None)
                data["retreat"] = {"ok": r.ok, "reason": r.reason, "message": r.message}
            except StopRequested:
                raise
            except Exception as exc:    # never let the retreat hide the original failure
                data["retreat"] = {"ok": False, "reason": "exception", "message": repr(exc)}
        return Outcome(False, action.reason, action.message.replace("NAME", name), data)

    def _measure_seed(self, st):
        """Where the map pose says the robot is, in the station's target frame (same rules as the dock's seed), or (None, why)."""
        from ob15_mission.mapid import LIVE, check as map_check
        from ob15_mission.tasks import amcl_is_poor
        poor, why_poor = amcl_is_poor(self._amcl_cov)
        if poor and self._relocalized_recently():
            poor, why_poor = False, f"{why_poor}; but relocalized from a trusted scan match and not moved since"
        mid = self._current_map_id()
        verdict = map_check((st.predock or {}).get("map_id"), mid)[0]
        return seed_rel(st.predock or {}, st.predock_offset, self.robot_pose("map"), verdict, poor and mid != LIVE, why_poor)

    def _station_measure(self, loc: StationLocalizer, st, scfg: StationConfig, data: dict, prm: Mapping[str, Any] | None = None) -> Outcome:
        """measure_only: localise a few times without moving and report the pose error to the taught target.
        With params.set_predock the measurement is also used to re-derive the station's predock pose on the loaded map
        (target = AMCL pose o inverse(measure); predock = target o predock_offset), tagged with the map id."""
        fixes = []
        t_end = time.monotonic() + 8.0
        last = None
        # plain measure_only (checking a taught predock) searches around where the map pose says the robot is, like the dock does.
        # set_predock must not: it is writing that very pose, so a seed from the old (maybe wrong) one would only confirm it.
        seed, seed_why = (None, "set_predock: measured without a map seed") if (prm or {}).get("set_predock") else self._measure_seed(st)
        data["seed"] = list(seed) if seed else None
        data["seed_why"] = seed_why
        while time.monotonic() < t_end and len(fixes) < 5:
            self._check_stop()
            cloud = self._cloud
            if cloud is None or cloud is last:
                time.sleep(0.05)
                continue
            last = cloud
            t_d = time.perf_counter()
            depth, lid = self._station_depth(cloud), self._station_lidar()
            t_depth = time.perf_counter() - t_d
            if depth is None or lid is None:
                continue
            first = not (fixes and fixes[-1].reliable)
            guess = fixes[-1].pose if not first else (seed or st.predock_offset)
            t_f = time.perf_counter()
            fx = loc.fix(lid, depth, guess, search=first, wide=first and not seed,
                         gate=(scfg.seed_gate_along_m, scfg.seed_gate_across_m, scfg.seed_gate_yaw_deg) if (first and seed) else None)      # search: first fix only
            tm = fx.timing
            self.get_logger().info(f"[station measure] fix {len(fixes) + 1}: {time.perf_counter() - t_f:.2f} s (depth "
                                   f"conversion {t_depth*1000:.0f} ms, icp {tm.get('icp', 0)*1000:.0f} ms, "
                                   f"{tm.get('starts', 1)} start(s))")
            fixes.append(fx)
        if not fixes:
            return Outcome(False, "no_sensor", "no usable cloud/scan", data)
        good = [f for f in fixes if f.reliable]
        data["fixes"] = [f.summary() for f in fixes]
        if len(good) < 3:
            return Outcome(False, "localization", "; ".join(sorted({r for f in fixes for r in f.reasons}))[:400] or "unreliable", data)
        xs = [f.pose[0] for f in good]
        ys = [f.pose[1] for f in good]
        th = [f.pose[2] for f in good]
        pose = (float(np.median(xs)), float(np.median(ys)), float(np.median(th)))
        data["pose_in_target_frame"] = pose
        if (prm or {}).get("set_predock"):
            return self._set_predock(st, pose, len(good), len(fixes), data)
        return Outcome(True, "measured", f"robot is ({pose[0]*1000:+.0f}, {pose[1]*1000:+.0f}) mm, "
                       f"{math.degrees(pose[2]):+.1f} deg from the taught pose ({len(good)}/{len(fixes)} fixes reliable)", data)

    def _signature_reading(self, loc, scfg, n: int = 4, timeout_s: float = 8.0):
        """Median pose of the robot in the TARGET signature's frame from a few stationary fixes seeded at the origin, or None."""
        fixes, last, t_end = [], None, time.monotonic() + timeout_s
        while time.monotonic() < t_end and len(fixes) < n:
            self._check_stop()
            cloud = self._cloud
            if cloud is None or cloud is last:
                time.sleep(0.05)
                continue
            last = cloud
            depth, lid = self._station_depth(cloud), self._station_lidar()
            if depth is None or lid is None:
                continue
            first = not fixes
            fixes.append(loc.fix(lid, depth, (0.0, 0.0, 0.0), search=first, wide=False,
                                 gate=(scfg.seed_gate_along_m, scfg.seed_gate_across_m, scfg.seed_gate_yaw_deg) if first else None))
        good = [f for f in fixes if f.reliable]
        if len(good) < 3:
            return None
        return (float(np.median([f.pose[0] for f in good])), float(np.median([f.pose[1] for f in good])),
                float(np.median([f.pose[2] for f in good])))

    def _station_from_here(self, st, data: dict, prm: Mapping[str, Any], loc=None, scfg=None) -> Outcome:
        """SET STATION FROM HERE: the robot stands ON the working spot (arms as in the recording). The target is where AMCL says it is, so
        rel = (0, 0, 0) and predock = target o predock_offset. Needs a trusted relocalize within the last 60 s with no movement since:
        the graph runs one right before (set_predock --from-here); a lone AMCL pose is not accepted."""
        if not self._relocalized_recently(max_age_s=60.0):
            return Outcome(False, "relocalize_first", "SET STATION FROM HERE needs a trusted relocalize within the last 60 s and no movement "
                           "since (use AUTO-LOCALIZE, then try again)", data)
        data["from_here"] = True
        if loc is not None and not prm.get("allow_mismatch"):
            from ob15_mission.landmarks import signature_agrees
            rel = self._signature_reading(loc, scfg)
            data["signature_reading"] = None if rel is None else [round(rel[0], 4), round(rel[1], 4), round(math.degrees(rel[2]), 2)]
            if rel is not None:
                ok, why = signature_agrees(rel)
                if not ok:
                    return Outcome(False, "signature_mismatch", why, data)
            else:
                data["signature_reading_note"] = "the target signature could not localise from here: not cross-checked"
        return self._set_predock(st, (0.0, 0.0, 0.0), 1, 1, data, from_here=True)

    def _set_predock(self, st, rel, n_good: int, n_fix: int, data: dict, allow_far: bool = False, from_here: bool = False) -> Outcome:
        """Write the predock pose derived from this measurement (see _station_measure). Refuses unless the map pose is trustworthy and
        the measurement was taken within 0.30 m of the target (or from_here: the robot is on the spot, rel = 0)."""
        from ob15_mission.landmarks import rederive_predock
        from ob15_mission.mapid import LIVE
        from ob15_mission.tasks import amcl_is_poor
        from ob15_mission.landmarks import measure_is_usable
        usable, why_far = measure_is_usable(rel)
        if not usable and not allow_far:
            return Outcome(False, "measure_far", f"not written: {why_far}", data)
        poor, why = amcl_is_poor(self._amcl_cov)
        if poor and getattr(self, "_relocalized_recently", lambda **k: False)(max_age_s=120.0):
            poor = False                                   # a trusted scan match just fixed the pose; AMCL's sigma lags behind it
        if poor and self._current_map_id() != LIVE:
            return Outcome(False, "localization_poor", f"cannot set the predock from the map pose: {why} (AUTO-LOCALIZE first)", data)
        here = self.robot_pose("map")
        mid = self._current_map_id()
        if here is None or not mid:
            return Outcome(False, "no_map", "need a map->base_link pose and an identifiable map to tag the predock with", data)
        old = dict(st.predock)
        try:
            out = rederive_predock(self.cfg["stations_file"], st.name, here, rel, mid, self.cfg["waypoints_file"])
        except (OSError, ValueError) as exc:
            return Outcome(False, "write_failed", f"could not write the station file: {exc}", data)
        p = out["predock"]
        data.update({"predock": {"x": round(p[0], 3), "y": round(p[1], 3), "yaw_deg": round(math.degrees(p[2]), 1), "map_id": mid},
                     "previous_predock": {k: old.get(k) for k in ("x", "y", "yaw_deg", "map_id")}})
        return Outcome(True, "predock_set", f"{st.name}: predock ({p[0]:+.3f}, {p[1]:+.3f}, {math.degrees(p[2]):+.1f} deg) on {mid} "
                       f"from {n_good}/{n_fix} reliable fixes (the robot is {rel[0]*1000:+.0f}, {rel[1]*1000:+.0f} mm, {math.degrees(rel[2]):+.1f} deg from the target)", data)

    def run_preflight(self, task: Mapping[str, Any], progress: Callable[[float], None]) -> Outcome:
        """Refuse before any motion. See tasks.preflight_problems for the rules; every problem found is listed."""
        from ob15_mission.tasks import preflight_problems
        prm = task.get("params") or {}
        t_end = time.monotonic() + 4.0                  # let /e_stop, /scan and the cloud arrive
        while time.monotonic() < t_end and (self._estop is None or self._scan is None or self._cloud is None):
            self._check_stop()
            time.sleep(0.1)
        arms_ok, arms_why = self.arms_stowed() if self.cfg["require_stowed_arms"] else (True, "not checked")
        now = time.monotonic()
        facts = {
            "estop": self._estop, "arms_ok": arms_ok, "arms_why": arms_why,
            "nav2": self.nav.wait_for_server(timeout_sec=3.0),
            "relocalize_needed": bool(prm.get("relocalize_needed")),
            "relocalize_ok": self.reloc_cli.wait_for_service(timeout_sec=2.0) if prm.get("relocalize_needed") else None,
            "tf_map": self.robot_pose("map") is not None,
            "scan_age_s": None if self._scan is None else now - getattr(self, "_scan_t", now),
            "cloud_age_s": None if self._cloud is None else now - self._cloud_t,
            "map_current": self._current_map_id(), "predock_map_id": str(prm.get("predock_map_id") or ""),
            "require_map_id": bool(self.cfg.get("require_map_id")),
        }
        if prm.get("station") and not prm.get("skip_head_check"):
            try:
                st_ = resolve_station(str(prm["station"]), self.cfg["stations_file"])
                hp, hinfo = self.head_problem(st_, st_.load_signature(False))
                facts["head_problem"], facts["head_check"] = hp, hinfo
            except (StationError, OSError, ValueError):
                pass                                          # a missing station is the dock's / the planner's problem
        problems = preflight_problems(facts)
        self._start_pose = self.robot_pose("map")
        if problems:
            return Outcome(False, "preflight", "; ".join(problems), {"facts": facts, "problems": problems})
        return Outcome(True, "ready", "all preflight checks passed", {"facts": facts})

    def run_align(self, task: Mapping[str, Any], progress: Callable[[float], None]) -> Outcome:
        """Slide onto the predock pose (a short holonomic move, see align.py). Never fails the task for being too far or behind: it
        reports 'skipped' and the dock proceeds from where Nav2 left the robot. A blocked path or a timeout fails it."""
        from ob15_mission import align as al
        from ob15_mission.tasks import amcl_is_poor
        prm = task.get("params") or {}
        try:
            goal = (float(prm["x"]), float(prm["y"]), math.radians(float(prm["yaw_deg"])))
        except (KeyError, TypeError, ValueError):
            return Outcome(False, "bad_params", "align needs x, y, yaw_deg (the predock pose in the map)")
        cfg = al.AlignConfig(**{k: float(prm[k]) for k in al.AlignConfig.__dataclass_fields__ if k in prm})
        if self.cfg["require_stowed_arms"]:
            ok, msg = self.arms_stowed()
            if not ok:
                return Outcome(False, "arms_not_stowed", msg)
        poor, why = amcl_is_poor(self._amcl_cov)
        if poor and not self._relocalized_recently():
            return Outcome(True, "skipped", f"not aligning: the map pose is not trusted ({why})")
        here_map, here_odom = self.robot_pose("map"), self.robot_pose("odom")
        if here_map is None or here_odom is None:
            return Outcome(False, "no_pose", "no map->base_link / odom->base_link transform")
        err0 = al.align_error(here_map, goal)
        verdict, vwhy = al.plan(err0, cfg)
        data: dict[str, Any] = {"start_error": [round(err0[0], 4), round(err0[1], 4), round(math.degrees(err0[2]), 2)]}
        if verdict == "skip":
            return Outcome(True, "skipped", vwhy, data)
        if verdict == "done":
            return Outcome(True, "aligned", f"already on the predock ({err0[0]*1000:+.0f}, {err0[1]*1000:+.0f}) mm", data)
        had_trust = self._relocalized_recently()
        target_odom = compose(here_odom, err0)              # fixed once: the move runs on odometry, not on the jumpy map pose
        deb = al.BlockDebounce(cfg.blocked_scans)
        t0 = time.monotonic()
        err = err0
        reason, message = "", ""
        try:
            while True:
                self._check_stop()
                if self._estop:
                    reason, message = "estop", "the e-stop is latched"
                    break
                odom = self.robot_pose("odom")
                if odom is None:
                    reason, message = "no_pose", "lost odom->base_link"
                    break
                err = al.align_error(odom, target_odom)
                if al.finished(err, cfg):
                    break
                if time.monotonic() - t0 > cfg.timeout_s:
                    reason, message = "align_timeout", f"not on the predock after {cfg.timeout_s:.0f} s: still ({err[0]*1000:+.0f}, {err[1]*1000:+.0f}) mm"
                    break
                lid = self._station_lidar()
                scan = self._scan
                if lid is None or scan is None or time.monotonic() - getattr(self, "_scan_t", time.monotonic()) > 1.0:
                    reason, message = "no_sensor", "no fresh lidar scan: not moving blind"
                    break
                cmd_t = al.command(err, cfg)
                blocked, hit = al.motion_blocked(lid, al.lookahead_motion(err, cmd_t, cfg), cfg)
                if deb.update((scan.header.stamp.sec, scan.header.stamp.nanosec), blocked):
                    reason, message = "align_blocked", hit
                    break
                cmd = Twist()
                cmd.linear.x = min(cfg.vx_max, max(0.0, cmd_t[0]))              # never reverses
                cmd.linear.y = min(cfg.vy_max, max(-cfg.vy_max, cmd_t[1]))
                cmd.angular.z = min(cfg.w_max, max(-cfg.w_max, cmd_t[2]))
                self.cmd_pub.publish(cmd)
                progress(min(1.0, 1.0 - math.hypot(err[0], err[1]) / max(1e-3, math.hypot(err0[0], err0[1]))))
                time.sleep(0.05)
        finally:
            self.zero_base(0.6)
        data["end_error"] = [round(err[0], 4), round(err[1], 4), round(math.degrees(err[2]), 2)]
        data["duration_s"] = round(time.monotonic() - t0, 1)
        if reason:
            return Outcome(False, reason, message, data)
        if had_trust and self.robot_pose("map") is not None:         # the move was odometry-tracked from a trusted pose
            self._reloc_done = (time.monotonic(), self.robot_pose("map"))
        return Outcome(True, "aligned", f"moved ({err0[0]*1000:+.0f}, {err0[1]*1000:+.0f}) mm / {math.degrees(err0[2]):+.1f} deg onto the predock "
                       f"in {data['duration_s']} s, {math.hypot(err[0], err[1])*1000:.0f} mm / {abs(math.degrees(err[2])):.1f} deg left", data)

    def _seed_source(self, st, map_id, seed) -> dict[str, Any]:
        """Where the first-fix seed came from, for the post-mortem: the map pose, AMCL's sigma, the predock it was taken against and the last
        relocalize result (score / margin), with how old it is."""
        cov = self._amcl_cov
        sxy = syaw = None
        if cov and len(cov) == 36:
            sxy = round(math.sqrt(max(cov[0], cov[7], 0.0)), 3)
            syaw = round(math.degrees(math.sqrt(max(cov[35], 0.0))), 2)
        mp = self.robot_pose("map")
        info = getattr(self, "_reloc_info", None)
        out: dict[str, Any] = {
            "used": bool(seed), "map_id": map_id,
            "map_pose": None if mp is None else [round(mp[0], 3), round(mp[1], 3), round(math.degrees(mp[2]), 2)],
            "amcl_sigma_xy_m": sxy, "amcl_sigma_yaw_deg": syaw,
            "predock": {k: (st.predock or {}).get(k) for k in ("x", "y", "yaw_deg", "map_id")},
            "relocalize": None}
        if info:
            out["relocalize"] = {**info["summary"], "age_s": round(time.monotonic() - info["t"], 1)}
        return out

    def _relocalized_recently(self, max_age_s: float = 180.0) -> bool:
        """A trusted scan-match relocalize ran lately and the robot has not moved since (see tasks.reloc_still_valid)."""
        from ob15_mission.tasks import reloc_still_valid
        return reloc_still_valid(getattr(self, "_reloc_done", None), self.robot_pose("map"), time.monotonic(), max_age_s=max_age_s)

    def run_relocalize(self, task: Mapping[str, Any], progress: Callable[[float], None]) -> Outcome:
        """If AMCL's pose is uncertain, ask /ob15/relocalize (lidar scan vs the loaded map) to fix it. An untrusted result fails
        the mission: nothing drives on a guess."""
        from ob15_mission.tasks import amcl_is_poor
        prm = task.get("params") or {}
        poor, why = amcl_is_poor(self._amcl_cov)
        if prm.get("only_if_poor", True) and not poor:
            return Outcome(True, "skipped", f"localisation fine: {why}")
        if not self.reloc_cli.wait_for_service(timeout_sec=3.0):
            return Outcome(False, "no_relocalize", f"{why}, and /ob15/relocalize is not running (ros2 run ob15_mission relocalize)")
        self.zero_base(0.3)
        fut = self.reloc_cli.call_async(Trigger.Request())
        end = time.monotonic() + 90.0
        while not fut.done() and time.monotonic() < end:
            self._check_stop()
            time.sleep(0.1)
        if not fut.done():
            return Outcome(False, "timeout", "relocalize did not answer in 90 s")
        resp = fut.result()
        try:
            res = json.loads(resp.message)
        except ValueError:
            res = {"raw": resp.message}
        if not resp.success or not res.get("trusted"):
            return Outcome(False, "localization_poor", f"{why}; relocalize found no trusted match: {'; '.join(res.get('reasons') or []) or resp.message}", {"relocalize": res})
        self._reloc_info = {"t": time.monotonic(), "summary": {
            "score": (res.get("pose") or {}).get("score") if isinstance(res.get("pose"), dict) else None,
            "margin": res.get("margin"), "pose": res.get("pose"), "searched": res.get("searched")}}
        time.sleep(2.0)                                  # let AMCL take the new initial pose
        self._start_pose = self.robot_pose("map")
        if self._start_pose is not None:
            self._reloc_done = (time.monotonic(), self._start_pose)
        return Outcome(True, "relocalized", f"{why}; pose set from the scan match", {"relocalize": res})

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
        self._start_pose = self.robot_pose("map")
        self.get_logger().info(f"Mission {name}: {len(graph['subtasks'])} subtasks, log {self.run_dir}")
        record = run_and_restore(
            graph,
            {"nav2": self.run_nav, "policy": self.run_policy, "wait": self.run_wait,
             "dock": self.run_dock, "undock": self.run_undock, "station": self.run_station, "align": self.run_align,
             "preflight": self.run_preflight, "relocalize": self.run_relocalize},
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
