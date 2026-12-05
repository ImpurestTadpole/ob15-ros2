"""ROS 2 side of the web UI's DRIVE / MAP / BODY / SYSTEM tabs.

Attaches to the node and executor that nav_bridge.NavBridge already spins (one rclpy context per process), so the
panel stays one process and the HTTP server stays stdlib-only. Everything is optional: if rclpy or a message package
is missing, `available` is False and every method reports why instead of raising.

Safety rules baked in here (the UI repeats them, but the server is what enforces them):
  * manual driving publishes ONLY to /cmd_vel/teleop_foxglove (twist_mux priority 90, then the limiter: accel limits and the e-stop), capped at
    0.15 m/s and 0.4 rad/s, and stops 0.3 s after the last command from the browser (dead-man). Sideways motion is
    refused unless the request says strafe is enabled; reversing is limited to 0.08 m/s.
  * the base is never commanded while the e-stop is latched; a manual command first cancels a Nav2 goal.
  * map clicks go to Nav2's NavigateToPose action; missions are the ob15_mission runner (jobs.py). No motion code of
    its own beyond the capped dead-man teleop above.
  * arm / head / lift commands are only sent when the caller passes unlock=True (the server asks for the token and
    the UI for a confirmation), are small relative moves from the current /joint_states, and go through the
    ros2_control trajectory controllers (which exist only in the arm modes).
"""

from __future__ import annotations

import math
import struct
import threading
import time
import zlib
from collections import deque
from typing import Any

try:
    import numpy as np
except ImportError:      # the panel can still start without numpy; map/camera just report it
    np = None

from . import readiness as rd

MAX_V, MAX_REV, MAX_W = 0.15, 0.08, 0.4
AMCL_GONE_S = 5.0     # AMCL must be absent from the graph this long before its pose is considered lost
DEADMAN_S = 0.3
BASE_FRAME = "base_link"
ARM_JOINTS = {side: [f"{side}_arm_joint_{i}" for i in range(1, 6)] for side in ("left", "right")}
# Folded rest pose (same numbers as ob15_mission mission_node: LeRobot calibration == /joint_states radians)
STOWED = {"left": [0.27, 1.78, 1.66, 1.25, 0.14], "right": [-0.38, -1.77, 1.65, 1.18, -0.02]}
STOWED_TOL = 0.35
HEAD_JOINTS = ["head_pan_joint", "head_tilt_joint"]
GANTRY_JOINT = "gantry_axis"
MAX_JOG_RAD = 0.15           # largest single arm / head move
MAX_LIFT_M = 0.05            # largest single lift move
HEAD_LIMIT = 1.0             # |rad| clamp on head targets


def _req(srv, **fields):
    r = srv.Request()
    for k, v in fields.items():
        setattr(r, k, v)
    return r


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def limit_drive(vx: float, vy: float, wz: float, strafe: bool) -> tuple[float, float, float]:
    """Cap a manual drive request to the panel's limits (pure; tested)."""
    vx = clamp(vx, -MAX_REV, MAX_V)
    vy = clamp(vy, -MAX_V, MAX_V) if strafe else 0.0
    wz = clamp(wz, -MAX_W, MAX_W)
    v = math.hypot(vx, vy)
    if v > MAX_V:                       # diagonal moves share the speed cap
        vx, vy = vx * MAX_V / v, vy * MAX_V / v
    return vx, vy, wz


def png_gray(img: "np.ndarray") -> bytes:
    """8-bit grayscale PNG from a (h, w) uint8 array (no PIL needed)."""
    h, w = img.shape
    raw = b"".join(b"\x00" + img[r].tobytes() for r in range(h))

    def chunk(tag: bytes, data: bytes) -> bytes:
        c = struct.pack(">I", len(data)) + tag + data
        return c + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)

    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 0, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(raw, 3)) + chunk(b"IEND", b""))


def grid_to_png(data, width: int, height: int) -> bytes:
    """OccupancyGrid data (row-major, -1 unknown, 0..100) -> PNG with north up: free light, unknown mid grey, occupied dark."""
    g = np.asarray(data, dtype=np.int16).reshape(height, width)
    img = np.full((height, width), 205, np.uint8)
    img[g == 0] = 254
    occ = g > 0
    img[occ] = (255 - (g[occ].astype(np.float32) * 2.55)).clip(0, 255).astype(np.uint8)
    return png_gray(np.ascontiguousarray(img[::-1]))


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class RosBridge:
    def __init__(self, nav) -> None:
        self.available = False
        self.error = ""
        self._lock = threading.Lock()
        if not getattr(nav, "available", False):
            self.error = getattr(nav, "error", "ROS 2 not available")
            return
        try:
            from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
            from nav2_msgs.action import NavigateToPose
            from nav_msgs.msg import OccupancyGrid, Odometry, Path
            from rclpy.action import ActionClient
            from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
            from sensor_msgs.msg import Image, Imu, JointState, LaserScan
            from std_msgs.msg import Bool, Empty, String
            from tf2_ros import Buffer, TransformListener
        except ImportError as exc:
            self.error = f"missing ROS package for the drive/map tabs: {exc}"
            return
        self._Twist, self._PoseStamped, self._NavigateToPose = Twist, PoseStamped, NavigateToPose
        self._PoseCov = PoseWithCovarianceStamped
        self._Image = Image
        self._qos_sensor = qos_profile_sensor_data
        self.node = node = nav._node
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        events_qos = QoSProfile(depth=50, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)

        # ── state ────────────────────────────────────────────────────────
        self._map = None            # (png bytes, meta dict)
        self._map_info: dict = {"source": None}      # who publishes /map and which file it came from
        self._map_info_t = 0.0
        self._scan = None
        self._plan = []
        self._estop = None          # last /e_stop Bool
        self._self_collision = None
        self._joints: dict[str, float] = {}
        self._joints_t = 0.0
        self.events: deque = deque(maxlen=200)
        self._goal = None           # dict describing the active/last goto
        self._goal_handle = None
        self._drive = (0.0, 0.0, 0.0, 0.0)      # vx, vy, wz, monotonic time of last command
        self._drive_active = False
        self._camera_t = 0.0        # last time a browser asked for a frame
        self._camera_jpeg: bytes | None = None
        self._camera_sub = None
        self._camera_at = 0.0
        self.profile_fn = None      # set by Ext: () -> (imu, map_mode) the stack is expected to run with
        self._reloc_cli = None
        self._initialpose_t = None   # monotonic arrival of the latest /initialpose (any publisher: this panel, RViz, a script)
        self._amcl_cov = None        # (cov_xx, cov_yy) of the latest /amcl_pose
        self._amcl_seen = False
        self._amcl_first_seen = None   # monotonic: when the current AMCL instance was first seen in the graph
        self._amcl_absent_since = None
        self._amcl_pose_t = None       # monotonic arrival of the latest /amcl_pose
        self._arr = {k: rd.Rate() for k in ("odom", "ekf", "imu_bno", "imu_icm")}
        self._cv2 = None

        # ── ROS entities ─────────────────────────────────────────────────
        self.tf = Buffer()
        self._tfl = TransformListener(self.tf, node, spin_thread=False)
        node.create_subscription(OccupancyGrid, "/map", self._on_map, latched)
        node.create_subscription(LaserScan, "/scan", lambda m: setattr(self, "_scan", m), qos_profile_sensor_data)
        node.create_subscription(Path, "/plan", self._on_plan, 5)
        node.create_subscription(Bool, "/e_stop", lambda m: setattr(self, "_estop", bool(m.data)), 10)
        node.create_subscription(Bool, "/self_collision", lambda m: setattr(self, "_self_collision", bool(m.data)), 10)
        self._JointState = JointState
        self._joint_sub = None      # /joint_states is ~70 Hz: subscribed only while the BODY tab / a body command wants it
        self._joint_want_t = 0.0
        node.create_subscription(String, "/ob15/mission/events", self._on_event, events_qos)
        for key, topic, typ in (("odom", "/odom", Odometry), ("ekf", "/odometry/filtered", Odometry),
                                ("imu_bno", "/bno055/imu", Imu), ("imu_icm", "/imu", Imu)):
            # raw=True: the bytes are not deserialised. Only arrival times matter here, and at 50 Hz x 4 topics the
            # Python deserialisation alone cost ~1/3 of a core on the Orin.
            node.create_subscription(typ, topic, lambda m, k=key: self._arr[k].add(time.monotonic()), qos_profile_sensor_data, raw=True)
        self._cmd_pub = node.create_publisher(Twist, "/cmd_vel/teleop_foxglove", 10)
        self._mission_stop = node.create_publisher(Empty, "/ob15/mission/stop", 10)
        self._initialpose = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        node.create_subscription(PoseWithCovarianceStamped, "/initialpose", self._on_initialpose, 10)
        node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self._on_amcl_pose,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self._Empty = Empty
        self._nav_client = ActionClient(node, NavigateToPose, "navigate_to_pose")
        self._traj_pubs: dict[str, Any] = {}
        node.create_timer(0.05, self._drive_tick)
        self.available = True

    # ── subscriptions ────────────────────────────────────────────────────
    def _on_map(self, m) -> None:
        if np is None:
            return
        png = grid_to_png(m.data, m.info.width, m.info.height)
        meta = {"width": m.info.width, "height": m.info.height, "resolution": m.info.resolution,
                "origin_x": m.info.origin.position.x, "origin_y": m.info.origin.position.y,
                "origin_yaw": yaw_of(m.info.origin.orientation), "stamp": time.time()}
        with self._lock:
            self._map = (png, meta)

    def _on_plan(self, m) -> None:
        pts = [(p.pose.position.x, p.pose.position.y) for p in m.poses]
        step = max(1, len(pts) // 80)
        self._plan = pts[::step]

    def _want_joints(self, wait: float = 0.0) -> None:
        """Make sure /joint_states is subscribed (it is dropped again 10 s after the last request)."""
        self._joint_want_t = time.monotonic()
        if self._joint_sub is None:
            self._joint_sub = self.node.create_subscription(self._JointState, "/joint_states", self._on_joints, 20)
            threading.Thread(target=self._joint_reaper, daemon=True).start()
        end = time.monotonic() + wait
        while wait and time.monotonic() < end and (time.monotonic() - self._joints_t > 1.0 or not self._joints_t):
            time.sleep(0.03)

    def _joint_reaper(self) -> None:
        while self._joint_sub is not None:
            time.sleep(1.0)
            if time.monotonic() - self._joint_want_t > 10.0:
                sub, self._joint_sub = self._joint_sub, None
                try:
                    self.node.destroy_subscription(sub)
                finally:
                    with self._lock:
                        self._joints, self._joints_t = {}, 0.0

    def _on_joints(self, m) -> None:
        with self._lock:
            for n, p in zip(m.name, m.position):
                self._joints[n] = float(p)
            self._joints_t = time.monotonic()

    def _on_event(self, m) -> None:
        try:
            import json
            self.events.append(json.loads(m.data))
        except Exception:
            pass

    # ── pose / state ─────────────────────────────────────────────────────
    def _pose(self, frame: str):
        try:
            from rclpy.duration import Duration
            from rclpy.time import Time
            t = self.tf.lookup_transform(frame, BASE_FRAME, Time(), Duration(seconds=0.05)).transform
            return t.translation.x, t.translation.y, yaw_of(t.rotation)
        except Exception:
            return None

    def _scan_points(self, pose):
        """Latest scan as map-frame points (<= 200), or None."""
        scan = self._scan
        if scan is None or pose is None or np is None:
            return None
        try:
            from rclpy.duration import Duration
            from rclpy.time import Time
            ts = self.tf.lookup_transform(BASE_FRAME, scan.header.frame_id, Time(), Duration(seconds=0.05)).transform
        except Exception:
            return None
        r = np.asarray(scan.ranges, dtype=np.float64)
        a = scan.angle_min + np.arange(len(r)) * scan.angle_increment + yaw_of(ts.rotation)
        ok = np.isfinite(r) & (r > scan.range_min) & (r < scan.range_max)
        bx = ts.translation.x + r[ok] * np.cos(a[ok])
        by = ts.translation.y + r[ok] * np.sin(a[ok])
        c, s = math.cos(pose[2]), math.sin(pose[2])
        mx, my = pose[0] + c * bx - s * by, pose[1] + s * bx + c * by
        step = max(1, len(mx) // 200)
        return [[round(float(x), 3), round(float(y), 3)] for x, y in zip(mx[::step], my[::step])]

    def _on_initialpose(self, m) -> None:
        self._initialpose_t = time.monotonic()

    def _on_amcl_pose(self, m) -> None:
        self._amcl_cov = (float(m.pose.covariance[0]), float(m.pose.covariance[7]))
        self._amcl_pose_t = time.monotonic()

    def _amcl_state(self):
        """(initialpose_seen, sigma_m). A restarted AMCL forgets the pose, so the flag resets when the node disappears."""
        now = time.monotonic()
        try:
            present = any(n == "amcl" for n, _ in self.node.get_node_names_and_namespaces())
        except Exception:
            present = True
        if present:
            self._amcl_absent_since = None
            if not self._amcl_seen:
                self._amcl_seen, self._amcl_first_seen = True, now
        elif self._amcl_seen:
            # get_node_names can flicker under load (load 8-14 on the Orin): only a node that stays away > 5 s has restarted
            if self._amcl_absent_since is None:
                self._amcl_absent_since = now
            elif now - self._amcl_absent_since > AMCL_GONE_S:       # AMCL really went away: whatever pose we saw died with it
                self._amcl_seen, self._initialpose_t, self._amcl_cov = False, None, None
                self._amcl_first_seen = self._amcl_pose_t = self._amcl_absent_since = None
        sig = None if self._amcl_cov is None else max(self._amcl_cov) ** 0.5
        # AMCL has a pose when it was given one (/initialpose, from anyone) OR when it published an /amcl_pose after we first saw it:
        # an /initialpose can be missed (a publisher whose DDS match with this subscription is not yet established) though AMCL took it
        by_pose = self._amcl_pose_t is not None and self._amcl_first_seen is not None and self._amcl_pose_t > self._amcl_first_seen
        return self._initialpose_t is not None or by_pose, sig

    # ── readiness (odometry / EKF / localization) ─────────────────────────
    def _tf_age(self, target: str, source: str):
        """Age (s, ROS time) of the newest target<-source transform, or None if it cannot be resolved."""
        try:
            from rclpy.duration import Duration
            from rclpy.time import Time
            t = self.tf.lookup_transform(target, source, Time(), Duration(seconds=0.05))
            stamp = Time.from_msg(t.header.stamp)
            if stamp.nanoseconds == 0:           # static transform
                return 0.0
            return max(0.0, (self.node.get_clock().now() - stamp).nanoseconds / 1e9)
        except Exception:
            return None

    def _tf_ok(self, target: str, source: str) -> bool:
        try:
            from rclpy.time import Time
            return bool(self.tf.can_transform(target, source, Time()))
        except Exception:
            return False

    def readiness(self) -> list[dict]:
        """Per-item readiness (see readiness.py). Uses the stack's expected profile (imu, map_mode)."""
        if not self.available:
            return []
        now = time.monotonic()
        imu, mode = self.profile_fn() if self.profile_fn else ("bno055", "unknown")
        a = self._arr
        imu_age = a["imu_bno"].age(now) if imu == "bno055" else a["imu_icm"].age(now)
        pose_seen, sigma = self._amcl_state()
        snap = rd.Snapshot(
            imu=imu, map_mode=mode, odom_age=a["odom"].age(now), ekf_age=a["ekf"].age(now), ekf_hz=a["ekf"].hz(now),
            imu_age=imu_age, tf_odom_age=self._tf_age("odom", BASE_FRAME), tf_map_ok=self._tf_ok("map", "odom"),
            initialpose_seen=pose_seen, amcl_sigma_m=sigma,
            nav_ready=bool(self._nav_client.server_is_ready()),
            estop_present=self.node.count_publishers("/e_stop") > 0, estop_latched=self._estop)
        return rd.evaluate(snap)

    def not_ready(self, need: str) -> list[dict]:
        return rd.missing(self.readiness(), need)

    def state(self, joints: bool = False) -> dict:
        if not self.available:
            return {"available": False, "error": self.error}
        if joints:
            self._want_joints()
        pose = self._pose("map")
        odom = self._pose("odom")
        scan = self._scan_points(pose)
        with self._lock:
            joints_d = dict(self._joints)
            jt = self._joints_t
            meta = self._map[1] if self._map else None
        age = time.monotonic() - jt if jt else None
        return {
            "available": True,
            "pose": None if pose is None else {"x": pose[0], "y": pose[1], "yaw": pose[2]},
            "odom": None if odom is None else {"x": odom[0], "y": odom[1], "yaw": odom[2]},
            "scan": scan, "plan": self._plan, "map": meta, "map_info": self.map_info(),
            "goal": self._goal_status(),
            "estop": self._estop, "self_collision": self._self_collision,
            "drive_active": self._drive_active,
            "joints": joints_d, "joints_age_s": age, "stowed": self.stowed(joints_d, age),
            "events": list(self.events)[-30:],
            "nav_server": self._nav_client.server_is_ready(),
            "ready": self._ready_state(),
        }

    def _ready_state(self) -> dict:
        items = self.readiness()
        return {"items": items, **rd.summary(items)}

    def map_info(self) -> dict:
        """Who is publishing /map: slam_toolbox (a map being built) or map_server (a saved map, with its yaml). Cached 5 s."""
        if not self.available:
            return {"source": None}
        now = time.monotonic()
        if now - self._map_info_t < 5.0:
            return self._map_info
        self._map_info_t = now
        try:
            nodes = sorted({i.node_name for i in self.node.get_publishers_info_by_topic("/map")})
        except Exception:
            nodes = []
        info: dict = {"nodes": nodes, "source": None, "yaml": None, "name": None}
        if any("slam" in n for n in nodes):
            info["source"] = "slam"          # mapping live (or SLAM localization mode: see slam_mode)
            info["name"] = "live SLAM map (not saved yet)"
        elif any("map_server" in n for n in nodes):
            info["source"] = "saved"
        elif nodes:
            info["source"] = nodes[0]
        if info["source"] == "saved":
            threading.Thread(target=self._fetch_yaml, args=(nodes[0] if nodes else "map_server",), daemon=True).start()
        if info["source"] == "saved" and self._map_info.get("yaml"):
            info["yaml"] = self._map_info["yaml"]
            info["name"] = self._map_info.get("name")
        self._map_info = info
        return info

    def _fetch_yaml(self, node_name: str) -> None:
        try:
            from rcl_interfaces.srv import GetParameters
            ns_node = node_name if node_name.startswith("/") else "/" + node_name
            cli = self.node.create_client(GetParameters, f"{ns_node}/get_parameters")
            if not cli.wait_for_service(timeout_sec=1.0):
                return
            req = GetParameters.Request()
            req.names = ["yaml_filename"]
            fut = cli.call_async(req)
            end = time.monotonic() + 2.0
            while not fut.done() and time.monotonic() < end:
                time.sleep(0.05)
            if fut.done() and fut.result().values:
                y = fut.result().values[0].string_value
                if y:
                    self._map_info = {**self._map_info, "yaml": y, "name": y.rsplit("/", 1)[-1].rsplit(".", 1)[0]}
            self.node.destroy_client(cli)
        except Exception:
            pass

    def map_png(self):
        with self._lock:
            return self._map

    @staticmethod
    def stowed(joints: dict, age: float | None) -> dict | None:
        if not joints or age is None or age > 3.0:
            return None
        out = {}
        for side, ref in STOWED.items():
            errs = [abs(joints[j] - r) for j, r in zip(ARM_JOINTS[side], ref) if j in joints]
            out[side] = bool(len(errs) == 5 and max(errs) <= STOWED_TOL)
        return out

    # ── drive (dead-man, /cmd_vel/teleop_foxglove only) ──────────────────────────────
    def drive(self, vx: float, vy: float, wz: float, strafe: bool = False) -> tuple[bool, str]:
        if not self.available:
            return False, self.error
        vx, vy, wz = limit_drive(float(vx), float(vy), float(wz), strafe)
        if self._estop:
            self._drive = (0.0, 0.0, 0.0, 0.0)
            return False, "e-stop is latched: clear it first"
        if (vx or vy or wz) and not self._drive_active and self._goal and self._goal.get("state") in ("sending", "navigating"):
            self.cancel_goal()                      # a manual drive overrides Nav2 instead of fighting it
        self._drive = (vx, vy, wz, time.monotonic())
        return True, "ok"

    def _drive_tick(self) -> None:
        vx, vy, wz, t = self._drive
        live = (vx or vy or wz) and time.monotonic() - t <= DEADMAN_S and not self._estop
        if live:
            m = self._Twist()
            m.linear.x, m.linear.y, m.angular.z = vx, vy, wz
            self._cmd_pub.publish(m)
            self._drive_active = True
        elif self._drive_active:                    # one zero when the browser lets go / stops sending, then silence
            self._cmd_pub.publish(self._Twist())
            self._drive_active = False
            self._drive = (0.0, 0.0, 0.0, 0.0)

    # ── navigation (Nav2 action) ─────────────────────────────────────────
    def goto(self, x: float, y: float, yaw: float, frame: str = "map") -> tuple[bool, str]:
        if not self.available:
            return False, self.error
        if self._estop:
            return False, "e-stop is latched: clear it first"
        if not self._nav_client.wait_for_server(timeout_sec=0.5):
            return False, "navigate_to_pose is not available -- is nav_bringup running?"
        goal = self._NavigateToPose.Goal()
        goal.pose = self._PoseStamped()
        goal.pose.header.frame_id = frame
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self._goal = {"state": "sending", "x": x, "y": y, "yaw": yaw, "distance_remaining": None, "t": time.time()}
        fut = self._nav_client.send_goal_async(goal, feedback_callback=self._on_feedback)
        fut.add_done_callback(self._on_goal_response)
        return True, "goal sent"

    def _on_goal_response(self, fut) -> None:
        h = fut.result()
        if not h.accepted:
            self._goal = {**(self._goal or {}), "state": "rejected"}
            return
        self._goal_handle = h
        self._goal = {**(self._goal or {}), "state": "navigating"}
        h.get_result_async().add_done_callback(self._on_goal_result)

    def _on_goal_result(self, fut) -> None:
        status = fut.result().status
        state = {4: "succeeded", 5: "canceled", 6: "failed"}.get(status, f"status {status}")
        self._goal = {**(self._goal or {}), "state": state}
        self._goal_handle = None

    def _on_feedback(self, fb) -> None:
        if self._goal:
            self._goal["distance_remaining"] = float(fb.feedback.distance_remaining)

    def _goal_status(self):
        return None if self._goal is None else dict(self._goal)

    def cancel_goal(self) -> tuple[bool, str]:
        if not self.available:
            return False, self.error
        h = self._goal_handle
        if h is None:
            return True, "no goal active"
        h.cancel_goal_async()
        return True, "cancel sent"

    def set_initial_pose(self, x: float, y: float, yaw: float) -> tuple[bool, str]:
        if not self.available:
            return False, self.error
        m = self._PoseCov()
        m.header.frame_id = "map"
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y)
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        m.pose.covariance[0] = m.pose.covariance[7] = 0.25
        m.pose.covariance[35] = 0.07
        self._initialpose.publish(m)
        return True, "initial pose published"

    def relocalize(self, timeout: float = 25.0) -> tuple[bool, dict]:
        """Ask the ob15_mission `relocalize` node to match the live scan against the loaded map. It publishes /initialpose
        itself, and only when the match is unambiguous. Returns (service_ok, summary dict)."""
        import json as _json
        if not self.available:
            return False, {"trusted": False, "reasons": [self.error]}
        from std_srvs.srv import Trigger
        if self._reloc_cli is None:
            self._reloc_cli = self.node.create_client(Trigger, "/ob15/relocalize")
        if not self._reloc_cli.wait_for_service(timeout_sec=1.0):
            return False, {"trusted": False, "reasons": ["the relocalize node is not running: `ros2 run ob15_mission relocalize`"]}
        fut = self._reloc_cli.call_async(Trigger.Request())
        end = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.05)
        if not fut.done():
            return False, {"trusted": False, "reasons": ["relocalize timed out"]}
        try:
            out = _json.loads(fut.result().message)
        except ValueError:
            out = {"trusted": False, "reasons": [fut.result().message]}
        return True, out

    def save_map(self, base: str, retries: int = 3) -> dict:
        """slam_toolbox save_map (pgm + yaml) and serialize_map (pose graph) to `base` (no extension), each retried:
        its map_saver sometimes times out waiting for /map. Returns {"pgm_yaml": "ok"|reason, "posegraph": "ok"|reason}."""
        out = {"base": base, "pgm_yaml": "not attempted", "posegraph": "not attempted"}
        if not self.available:
            out["pgm_yaml"] = self.error
            return out
        try:
            from slam_toolbox.srv import SaveMap, SerializePoseGraph
            from std_msgs.msg import String
        except ImportError as exc:
            out["pgm_yaml"] = f"slam_toolbox services not importable: {exc}"
            return out

        def call(srv, name, req, secs):
            cli = self.node.create_client(srv, name)
            try:
                if not cli.wait_for_service(timeout_sec=5.0):
                    return None
                fut = cli.call_async(req)
                end = time.monotonic() + secs
                while not fut.done() and time.monotonic() < end:
                    time.sleep(0.05)
                return fut.result() if fut.done() else None
            finally:
                self.node.destroy_client(cli)

        for key, srv, name, make in (("pgm_yaml", SaveMap, "/slam_toolbox/save_map", lambda: _req(SaveMap, name=String(data=base))),
                                     ("posegraph", SerializePoseGraph, "/slam_toolbox/serialize_map", lambda: _req(SerializePoseGraph, filename=base))):
            for attempt in range(retries):
                r = call(srv, name, make(), 30.0)
                if r is None:
                    out[key] = "no reply (is slam_toolbox running? map_mode:=slam)"
                elif r.result == 0:
                    out[key] = "ok"
                    break
                else:
                    out[key] = f"failed (result {r.result})"
                time.sleep(2.0)
        return out

    def current_map_pose(self):
        return self._pose("map")

    def mission_stop(self) -> tuple[bool, str]:
        if not self.available:
            return False, self.error
        self._mission_stop.publish(self._Empty())
        return True, "stop sent to the mission runner"

    # ── camera (MJPEG, subscribed only while a browser is watching) ──────
    def camera_frame(self, timeout: float = 1.5):
        """Latest JPEG of the colour camera, subscribing on demand. None if unavailable."""
        if not self.available:
            return None
        if self._cv2 is None:
            try:
                import cv2
                self._cv2 = cv2
            except ImportError:
                self.error = "cv2 not available: no camera view"
                return None
        self._camera_t = time.monotonic()
        if self._camera_sub is None:
            self._camera_sub = self.node.create_subscription(
                self._Image, "/camera/camera/color/image_raw", self._on_image, self._qos_sensor)
            threading.Thread(target=self._camera_reaper, daemon=True).start()
        t_end = time.monotonic() + timeout
        last = self._camera_at
        while time.monotonic() < t_end:
            if self._camera_jpeg is not None and self._camera_at > last:
                return self._camera_jpeg
            time.sleep(0.03)
        return self._camera_jpeg if time.monotonic() - self._camera_at < 3.0 else None

    def _on_image(self, m) -> None:
        now = time.monotonic()
        if now - self._camera_at < 0.2:              # <= 5 fps keeps the Orin's CPU free
            return
        try:
            chans = {"rgb8": 3, "bgr8": 3, "mono8": 1}.get(m.encoding)
            if chans is None:
                return
            img = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.step)[:, :m.width * chans].reshape(m.height, m.width, chans)
            if m.encoding == "rgb8":
                img = img[:, :, ::-1]
            if m.width > 480:
                k = int(math.ceil(m.width / 480))
                img = img[::k, ::k]
            ok, buf = self._cv2.imencode(".jpg", np.ascontiguousarray(img), [self._cv2.IMWRITE_JPEG_QUALITY, 55])
            if ok:
                self._camera_jpeg, self._camera_at = buf.tobytes(), now
        except Exception:
            pass

    def _camera_reaper(self) -> None:
        while self._camera_sub is not None:
            time.sleep(1.0)
            if time.monotonic() - self._camera_t > 10.0:
                try:
                    self.node.destroy_subscription(self._camera_sub)
                finally:
                    self._camera_sub, self._camera_jpeg = None, None

    # ── arms / head / lift (guarded) ─────────────────────────────────────
    def _traj_pub(self, controller: str):
        if controller not in self._traj_pubs:
            from trajectory_msgs.msg import JointTrajectory
            self._JointTrajectory = JointTrajectory
            self._traj_pubs[controller] = self.node.create_publisher(JointTrajectory, f"/{controller}/joint_trajectory", 10)
        return self._traj_pubs[controller]

    def _send_traj(self, controller: str, names: list[str], target: list[float], seconds: float) -> tuple[bool, str]:
        from builtin_interfaces.msg import Duration
        from trajectory_msgs.msg import JointTrajectoryPoint
        pub = self._traj_pub(controller)
        if pub.get_subscription_count() == 0:
            return False, f"{controller} is not running (arm modes only)"
        msg = self._JointTrajectory()
        msg.joint_names = names
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in target]
        pt.time_from_start = Duration(sec=int(seconds), nanosec=int((seconds % 1) * 1e9))
        msg.points = [pt]
        pub.publish(msg)
        return True, f"sent to {controller} over {seconds:.1f} s"

    def body_move(self, kind: str, params: dict, unlock: bool) -> tuple[bool, str]:
        """kind: arm_jog {side, joint(1-5), delta} | head {pan, tilt} (absolute, clamped) | lift {delta} | stow {side}"""
        if not self.available:
            return False, self.error
        if not unlock:
            return False, "body controls are locked"
        if self._estop:
            return False, "e-stop is latched"
        self._want_joints(wait=1.5)
        with self._lock:
            joints = dict(self._joints)
        age = time.monotonic() - self._joints_t if self._joints_t else None
        if age is None or age > 2.0:
            return False, "no fresh /joint_states: not moving anything blind"
        if kind == "arm_jog":
            side, j = str(params.get("side")), int(params.get("joint", 0))
            if side not in ARM_JOINTS or not 1 <= j <= 5:
                return False, "side must be left/right and joint 1-5"
            names = ARM_JOINTS[side]
            if any(n not in joints for n in names):
                return False, f"no joint feedback for the {side} arm"
            delta = clamp(float(params.get("delta", 0.0)), -MAX_JOG_RAD, MAX_JOG_RAD)
            target = [joints[n] for n in names]
            target[j - 1] += delta
            return self._send_traj(f"{side}_arm_controller", names, target, max(2.0, abs(delta) / 0.05))
        if kind == "stow":
            side = str(params.get("side"))
            if side not in STOWED:
                return False, "side must be left/right"
            names = ARM_JOINTS[side]
            if any(n not in joints for n in names):
                return False, f"no joint feedback for the {side} arm"
            far = max(abs(joints[n] - r) for n, r in zip(names, STOWED[side]))
            return self._send_traj(f"{side}_arm_controller", names, STOWED[side], max(4.0, far / 0.2))
        if kind == "head":
            if any(n not in joints for n in HEAD_JOINTS):
                return False, "no head joint feedback"
            target = [clamp(float(params.get("pan", joints[HEAD_JOINTS[0]])), -HEAD_LIMIT, HEAD_LIMIT),
                      clamp(float(params.get("tilt", joints[HEAD_JOINTS[1]])), -HEAD_LIMIT, HEAD_LIMIT)]
            far = max(abs(t - joints[n]) for t, n in zip(target, HEAD_JOINTS))
            return self._send_traj("head_controller", HEAD_JOINTS, target, max(1.5, far / 0.3))
        if kind == "lift":
            if GANTRY_JOINT not in joints:
                return False, "no lift (gantry_axis) feedback"
            delta = clamp(float(params.get("delta", 0.0)), -MAX_LIFT_M, MAX_LIFT_M)
            from std_msgs.msg import Float64MultiArray
            if "gantry" not in self._traj_pubs:
                self._traj_pubs["gantry"] = self.node.create_publisher(Float64MultiArray, "/gantry_controller/commands", 10)
            pub = self._traj_pubs["gantry"]
            if pub.get_subscription_count() == 0:
                return False, "gantry_controller is not running (arm modes only)"
            pub.publish(Float64MultiArray(data=[joints[GANTRY_JOINT] + delta]))
            return True, f"lift {delta:+.3f} m"
        return False, f"unknown body command {kind!r}"
