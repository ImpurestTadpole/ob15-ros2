"""ob15 frontier explorer: map the surroundings autonomously with Nav2, then save the map.

Run on top of `nav_bringup.launch.py map_mode:=slam`:

    ros2 run ob15_mission explore --ros-args -p name:=flat -p fence_radius_m:=2.5

Loop: read the live SLAM /map -> pick the best reachable frontier (ob15_mission.frontier) inside the
geofence -> NavigateToPose to a standing spot that keeps clearance from walls, facing the unknown
(so the head camera sees it) -> repeat. Goals that fail are blacklisted. Ends when no frontier is
left, at max_duration_s, or on stop; then drives back to the start and saves the map
(~/maps/<name>.pgm/.yaml for map_mode:=localize, and the slam_toolbox pose graph <name>.posegraph).

`-p dry_run:=true` prints the frontiers and the goal it would pick and moves nothing.

Safety, on top of Nav2 (MPPI + lidar + self-filtered camera voxels, tip-safe accel limits):
  * refuses to start unless both arms are stowed (same check as the mission runner);
  * geofence: goals must lie within fence_radius_m of the start; if the base gets more than
    fence_radius_m + fence_margin_m away it cancels the goal and latches the software E-stop;
  * Ctrl-C / SIGTERM / `ros2 topic pub --once /ob15/mission/stop std_msgs/msg/Empty` cancel the
    goal and zero the base (no return trip, no save -- call it again with -p explore:=false to
    just return/save).
"""
from __future__ import annotations

import json
import math
import os
import signal
import threading
import time
from pathlib import Path

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformListener

from ob15_mission.frontier import (OB15_FOOTPRINT, GridInfo, backoff_distance, costmap_clear, find_frontiers,
                                   parse_footprint, rank)

ARM_JOINTS = {side: [f"{side}_arm_joint_{i}" for i in range(1, 6)] for side in ("left", "right")}


class Stop(Exception):
    pass


class Explorer(Node):
    def __init__(self) -> None:
        super().__init__("ob15_explorer")
        p = self.declare_parameter
        p("name", "")                       # map name; default explore_<timestamp>
        p("maps_dir", os.path.expanduser("~/maps"))
        p("log_dir", os.path.expanduser("~/ob15_missions"))
        p("explore", True)                  # false: only return to start + save
        p("dry_run", False)                 # true: print the frontiers/goal it would pick, move nothing
        p("fence_radius_m", 2.5)
        p("fence_margin_m", 0.4)
        p("max_duration_s", 900.0)
        p("goal_timeout_s", 60.0)
        p("clearance_m", 0.45)              # standing spots keep this from walls
        p("standoff_m", 0.30)               # ... and this from unknown space
        p("min_frontier_m", 0.30)
        p("distance_weight", 1.0)
        p("return_home", True)
        p("initial_spin", True)             # turn 360 deg in place first so SLAM gets a full ring of scans
        p("spin_speed", 0.3)                # rad/s
        p("spin_min_clear_m", 0.55)         # stop the spin if any lidar return is closer (base_link)
        p("save_map", True)
        # Back away after a failed goal: reverse only into space the robot's own footprint occupied
        # earlier this run (the lidar can't see behind: the chassis blocks its rear ~170 deg), and only
        # where the local costmap (lidar + camera) has no obstacle.
        p("backoff", True)
        p("backoff_max_m", 0.30)
        p("backoff_speed", 0.06)            # m/s
        p("backoff_margin_m", 0.03)         # checked this much further back than it goes
        p("backoff_max_lateral_m", 0.02)    # stop if it drifts sideways off its line
        p("footprint", "")                  # Nav2 footprint string; default = OB15_FOOTPRINT
        p("require_stowed_arms", True)
        p("stowed_left", [0.27, 1.78, 1.66, 1.25, 0.14])
        p("stowed_right", [-0.38, -1.77, 1.65, -1.18, -0.02])  # j4 sign flipped with the 2026-12-04 direction fix (ee224ab)
        p("stowed_tolerance_rad", 0.35)
        p("cmd_vel_topic", "/cmd_vel/nav")      # twist_mux input, priority 10
        self.cfg = {k: self.get_parameter(k).value for k in (
            "name", "maps_dir", "log_dir", "explore", "dry_run", "fence_radius_m", "fence_margin_m", "max_duration_s",
            "goal_timeout_s", "clearance_m", "standoff_m", "min_frontier_m", "distance_weight", "return_home",
            "save_map", "backoff", "backoff_max_m", "backoff_speed", "backoff_margin_m",
            "backoff_max_lateral_m", "footprint", "initial_spin", "spin_speed", "spin_min_clear_m", "require_stowed_arms", "stowed_left", "stowed_right", "stowed_tolerance_rad",
            "cmd_vel_topic")}
        self.footprint = parse_footprint(self.cfg["footprint"]) if self.cfg["footprint"] else OB15_FOOTPRINT
        if not self.cfg["name"]:
            self.cfg["name"] = time.strftime("explore_%Y%m%d_%H%M%S")

        self.stop_event = threading.Event()
        self._lock = threading.Lock()
        self._map: OccupancyGrid | None = None
        self._js: dict[str, tuple[float, float]] = {}
        self._goal = None
        self.tf = Buffer()
        TransformListener(self.tf, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, "/map", self._on_map, latched)
        # The SLAM map is lidar-only (13 cm high). Camera-seen obstacles (table edges, shelves) exist
        # only in the costmaps, so every standing spot is also checked against them.
        self._costmaps: dict[str, OccupancyGrid] = {}
        for topic in ("/local_costmap/costmap", "/global_costmap/costmap"):
            self.create_subscription(OccupancyGrid, topic, lambda m, t=topic: self._costmaps.__setitem__(t, m), latched)
        self.create_subscription(JointState, "/joint_states", self._on_js, 20)
        self._scan: LaserScan | None = None
        self.create_subscription(LaserScan, "/scan", lambda m: setattr(self, "_scan", m), qos_profile_sensor_data)
        self.create_subscription(Empty, "/ob15/mission/stop", lambda _m: self.request_stop("/ob15/mission/stop"), 10)
        self.cmd_pub = self.create_publisher(Twist, self.cfg["cmd_vel_topic"], 10)
        self.estop_pub = self.create_publisher(Bool, "/e_stop", 10)
        # The real latch: publishing /e_stop alone is overwritten by safety_monitor within 0.1 s.
        self.estop_cli = self.create_client(SetBool, "/safety_monitor/set_estop")
        # Poses the robot has occupied this run (map frame); recorded while self._recording is set.
        self._trail: list[tuple[float, float, float]] = []
        self._recording = False
        self.create_timer(0.1, self._record_trail)
        self.events_pub = self.create_publisher(String, "/ob15/explore/events", 10)
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        from slam_toolbox.srv import SaveMap, SerializePoseGraph  # noqa: PLC0415 (only needed at the end)
        self._SaveMap, self._Serialize = SaveMap, SerializePoseGraph
        self.save_cli = self.create_client(SaveMap, "/slam_toolbox/save_map")
        self.ser_cli = self.create_client(SerializePoseGraph, "/slam_toolbox/serialize_map")
        self.run_dir = Path(self.cfg["log_dir"]) / self.cfg["name"]
        self.run_dir.mkdir(parents=True, exist_ok=True)
        self._log = open(self.run_dir / "explore.jsonl", "a")

    # ── callbacks / helpers ─────────────────────────────────────────────────
    def _on_map(self, m: OccupancyGrid) -> None:
        with self._lock:
            self._map = m

    def _on_js(self, msg: JointState) -> None:
        now = time.monotonic()
        with self._lock:
            for n, pos in zip(msg.name, msg.position):
                self._js[n] = (pos, now)

    def request_stop(self, why: str) -> None:
        if not self.stop_event.is_set():
            self.get_logger().warn(f"explore stop requested ({why})")
        self.stop_event.set()

    def event(self, kind: str, **kw) -> None:
        ev = {"t": round(time.time(), 2), "event": kind, **kw}
        self.events_pub.publish(String(data=json.dumps(ev)))
        self._log.write(json.dumps(ev) + "\n")
        self._log.flush()
        self.get_logger().info(f"{kind} " + " ".join(f"{k}={v}" for k, v in kw.items()))

    def pose(self) -> tuple[float, float, float] | None:
        try:
            t = self.tf.lookup_transform("map", "base_link", Time(), Duration(seconds=0.5)).transform
        except Exception:
            return None
        q = t.rotation
        return t.translation.x, t.translation.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def wait_fut(self, fut, timeout: float):
        end = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.02)
        return fut.result() if fut.done() else None

    def latch_estop(self, why: str) -> bool:
        """Latch safety_monitor's E-stop; fall back to publishing /e_stop if it isn't running."""
        ok = False
        if self.estop_cli.wait_for_service(timeout_sec=1.0):
            req = SetBool.Request()
            req.data = True
            r = self.wait_fut(self.estop_cli.call_async(req), 2.0)
            ok = bool(r and r.success)
        if not ok:
            self.estop_pub.publish(Bool(data=True))
        self.event("estop", why=why, latched=ok)
        return ok

    def zero_base(self, seconds: float = 0.5) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.cmd_pub.publish(Twist())
            time.sleep(0.05)

    def arms_stowed(self) -> tuple[bool, str]:
        tol, now, bad = float(self.cfg["stowed_tolerance_rad"]), time.monotonic(), []
        with self._lock:
            for side in ("left", "right"):
                for j, ref in zip(ARM_JOINTS[side], self.cfg[f"stowed_{side}"]):
                    if j not in self._js or now - self._js[j][1] > 2.0:
                        return False, f"no fresh feedback for {j}"
                    if abs(self._js[j][0] - float(ref)) > tol:
                        bad.append(f"{j} off by {abs(self._js[j][0] - float(ref)):.2f} rad")
        return (not bad), ("stowed" if not bad else "arms not stowed: " + ", ".join(bad))

    # ── navigation ──────────────────────────────────────────────────────────
    def go(self, x: float, y: float, yaw: float, start: tuple[float, float], fence: float | None) -> tuple[str, float]:
        """Drive to (x, y, yaw). Returns (result, seconds); result in succeeded/aborted/timeout/fence."""
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        gh = self.wait_fut(self.nav.send_goal_async(goal), 10.0)
        if gh is None or not gh.accepted:
            return "rejected", 0.0
        self._goal = gh
        rf = gh.get_result_async()
        t0 = time.monotonic()
        result = None
        while not rf.done():
            el = time.monotonic() - t0
            p = self.pose()
            if fence is not None and p and math.hypot(p[0] - start[0], p[1] - start[1]) > fence:
                self.latch_estop("geofence")
                result = "fence"
            elif self.stop_event.is_set():
                result = "stopped"
            elif el > float(self.cfg["goal_timeout_s"]):
                result = "timeout"
            if result:
                self.wait_fut(gh.cancel_goal_async(), 5.0)
                self._goal = None
                self.zero_base(0.3)
                return result, el
            time.sleep(0.05)
        self._goal = None
        st = rf.result().status
        return ("succeeded" if st == GoalStatus.STATUS_SUCCEEDED else "aborted"), time.monotonic() - t0

    def spot_clear(self, x: float, y: float) -> tuple[bool, str]:
        """Check a map-frame standing spot against the local (camera + lidar) and global costmaps."""
        radius = float(self.cfg["clearance_m"])
        if "/local_costmap/costmap" not in self._costmaps:
            return False, "no local costmap (camera obstacles) received yet"
        judged = []
        for topic, m in list(self._costmaps.items()):
            i = m.info
            px, py = x, y
            if m.header.frame_id != "map":
                try:
                    t = self.tf.lookup_transform(m.header.frame_id, "map", Time(), Duration(seconds=0.2)).transform
                except Exception:
                    continue
                q = t.rotation
                th = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                px = t.translation.x + x * math.cos(th) - y * math.sin(th)
                py = t.translation.y + x * math.sin(th) + y * math.cos(th)
            data = np.asarray(m.data, dtype=np.int16).reshape(i.height, i.width)
            # lethal (100) only: the inscribed band (99) is inflation drawn ~0.15 m around each obstacle,
            # so counting it would demand ~0.6 m instead of clearance_m from the real obstacle.
            ok = costmap_clear(data, GridInfo(i.resolution, i.origin.position.x, i.origin.position.y), px, py,
                               radius, lethal=100)
            if ok is False:
                return False, f"obstacle within {radius} m in {topic}"
            if ok is True:
                judged.append(topic)
        return True, ("clear in " + ", ".join(judged)) if judged else "no costmap covers it"

    def _record_trail(self) -> None:
        if not self._recording:
            return
        p = self.pose()
        if p is None:
            return
        with self._lock:
            if self._trail:
                x, y, yaw = self._trail[-1]
                if math.hypot(p[0] - x, p[1] - y) < 0.02 and abs(math.atan2(math.sin(p[2] - yaw), math.cos(p[2] - yaw))) < 0.08:
                    return
            self._trail.append(p)
            if len(self._trail) > 3000:
                del self._trail[:500]

    def local_costmap_free(self, pts_map: np.ndarray) -> bool:
        """True if no map-frame point lies on a lethal cell of the local costmap (lidar + camera).
        False if there is no local costmap or a point falls outside it."""
        m = self._costmaps.get("/local_costmap/costmap")
        if m is None:
            return False
        i = m.info
        pts = pts_map
        if m.header.frame_id != "map":
            try:
                t = self.tf.lookup_transform(m.header.frame_id, "map", Time(), Duration(seconds=0.2)).transform
            except Exception:
                return False
            q = t.rotation
            th = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            c, sn = math.cos(th), math.sin(th)
            pts = np.column_stack((t.translation.x + c * pts_map[:, 0] - sn * pts_map[:, 1],
                                   t.translation.y + sn * pts_map[:, 0] + c * pts_map[:, 1]))
        data = np.asarray(m.data, dtype=np.int16).reshape(i.height, i.width)
        cols = np.floor((pts[:, 0] - i.origin.position.x) / i.resolution).astype(int)
        rows = np.floor((pts[:, 1] - i.origin.position.y) / i.resolution).astype(int)
        if (cols < 0).any() or (rows < 0).any() or (cols >= i.width).any() or (rows >= i.height).any():
            return False
        return not bool((data[rows, cols] >= 100).any())

    def back_away(self, why: str) -> float:
        """Reverse straight back (heading held) as far as backoff_distance() allows. Returns metres moved."""
        c = self.cfg
        if not c["backoff"]:
            return 0.0
        p0 = self.pose()
        if p0 is None:
            self.event("back_away", result="no pose", why=why)
            return 0.0
        with self._lock:
            trail = list(self._trail)
        margin = float(c["backoff_margin_m"])
        d = backoff_distance(trail, p0, self.footprint, max_dist=float(c["backoff_max_m"]), margin=margin,
                             extra_ok=self.local_costmap_free)
        front = self.nearest_return()
        if d < 0.04:
            self.event("back_away", result="no known-free space behind", why=why, nearest_lidar_m=round(front, 2))
            return 0.0
        self.event("back_away", result="start", why=why, planned_m=d, nearest_lidar_m=round(front, 2))
        speed = float(c["backoff_speed"])
        x0, y0, yaw0 = p0
        ux, uy = -math.cos(yaw0), -math.sin(yaw0)  # reverse direction
        t_end = time.monotonic() + d / speed * 3.0 + 3.0
        moved, reason = 0.0, "done"
        while True:
            if self.stop_event.is_set():
                self.zero_base(0.5)
                raise Stop()
            p = self.pose()
            if p is None:
                reason = "lost pose"
                break
            moved = (p[0] - x0) * ux + (p[1] - y0) * uy
            lateral = abs(-(p[0] - x0) * uy + (p[1] - y0) * ux)
            if moved >= d - 0.01:
                break
            if lateral > float(c["backoff_max_lateral_m"]):
                reason = f"drifted {lateral:.3f} m sideways"
                break
            if time.monotonic() > t_end:
                reason = "timeout"
                break
            # re-check the next stretch against the newest costmap (lidar memory + camera)
            if backoff_distance(trail, p, self.footprint, max_dist=0.04, margin=margin,
                                extra_ok=self.local_costmap_free) < 0.02:
                reason = "next step no longer clear"
                break
            dyaw = math.atan2(math.sin(yaw0 - p[2]), math.cos(yaw0 - p[2]))
            cmd = Twist()
            cmd.linear.x = -speed
            cmd.angular.z = max(-0.2, min(0.2, 1.5 * dyaw))
            self.cmd_pub.publish(cmd)
            time.sleep(0.05)
        self.zero_base(0.8)
        self.event("back_away", result=reason, moved_m=round(moved, 3), nearest_lidar_m=round(self.nearest_return(), 2))
        return moved

    def nearest_return(self) -> float:
        """Closest valid lidar return to base_link (m); 0 if no fresh scan (treated as blocked)."""
        m = self._scan
        if m is None:
            return 0.0
        try:
            t = self.tf.lookup_transform("base_link", m.header.frame_id, Time(), Duration(seconds=0.2)).transform
        except Exception:
            return 0.0
        q = t.rotation
        th = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        r = np.asarray(m.ranges, dtype=np.float64)
        a = m.angle_min + np.arange(len(r)) * m.angle_increment + th
        ok = np.isfinite(r) & (r > m.range_min) & (r < m.range_max)
        if not ok.any():
            return 0.0
        x = t.translation.x + r[ok] * np.cos(a[ok])
        y = t.translation.y + r[ok] * np.sin(a[ok])
        return float(np.min(np.hypot(x, y)))

    def look_around(self) -> str:
        """Turn 360 deg in place (via /cmd_vel/nav -> twist_mux -> limiter, so the limiter/E-stop still apply), stopping at once
        if any lidar return comes within spin_min_clear_m."""
        speed, limit = float(self.cfg["spin_speed"]), float(self.cfg["spin_min_clear_m"])
        p0 = self.pose()
        if p0 is None:
            return "no pose"
        turned, last_yaw = 0.0, p0[2]
        t_end = time.monotonic() + 2.5 * (2 * math.pi / speed)
        cmd = Twist()
        cmd.angular.z = speed
        while turned < 2 * math.pi:
            if self.stop_event.is_set():
                self.zero_base(0.5)
                raise Stop()
            near = self.nearest_return()
            if near < limit:
                self.zero_base(0.5)
                return f"stopped after {math.degrees(turned):.0f} deg: obstacle {near:.2f} m away"
            if time.monotonic() > t_end:
                self.zero_base(0.5)
                return f"timeout after {math.degrees(turned):.0f} deg"
            self.cmd_pub.publish(cmd)
            time.sleep(0.05)
            p = self.pose()
            if p:
                turned += abs(math.atan2(math.sin(p[2] - last_yaw), math.cos(p[2] - last_yaw)))
                last_yaw = p[2]
        self.zero_base(0.8)
        return "full turn"

    def snapshot(self):
        with self._lock:
            m = self._map
        if m is None:
            return None, None
        i = m.info
        grid = np.asarray(m.data, dtype=np.int16).reshape(i.height, i.width)
        if abs(i.origin.orientation.z) > 1e-3:  # slam_toolbox maps are axis-aligned; refuse anything else
            raise RuntimeError("rotated map origin not supported")
        return grid, GridInfo(i.resolution, i.origin.position.x, i.origin.position.y)

    # ── main loop ───────────────────────────────────────────────────────────
    def run(self) -> dict:
        c = self.cfg
        summary: dict = {"name": c["name"], "goals": 0, "reached": 0, "failed": 0}
        t_wait = time.monotonic() + 15.0
        while (self._map is None or self.pose() is None) and time.monotonic() < t_wait:
            time.sleep(0.2)
        t_wait = time.monotonic() + 15.0
        while len(self._costmaps) < 2 and time.monotonic() < t_wait:
            time.sleep(0.2)
        start = self.pose()
        if start is None or self._map is None:
            raise RuntimeError("no /map or map->base_link TF: is nav_bringup running with map_mode:=slam?")
        if c["dry_run"]:
            grid, info = self.snapshot()
            frs = find_frontiers(grid, info, start[:2], clearance_m=float(c["clearance_m"]),
                                 standoff_m=float(c["standoff_m"]), min_size_m=float(c["min_frontier_m"]))
            f = None
            for cand in rank(frs, start[:2], start[:2], fence_radius_m=float(c["fence_radius_m"]),
                             distance_weight=float(c["distance_weight"])):
                ok, why = self.spot_clear(cand.gx, cand.gy)
                self.event("candidate", goal=[round(cand.gx, 2), round(cand.gy, 2)], ok=ok, why=why)
                if ok:
                    f = cand
                    break
            known = int((grid >= 0).sum())
            self.event("dry_run", robot=[round(v, 2) for v in start[:2]], map_cells_known=known,
                       map_m2=round(known * info.resolution ** 2, 1), frontiers=len(frs))
            for fr in sorted(frs, key=lambda q: -q.size_m)[:8]:
                self.event("frontier", size_m=round(fr.size_m, 2), centroid=[round(fr.cx, 2), round(fr.cy, 2)],
                           goal=[round(fr.gx, 2), round(fr.gy, 2)], yaw_deg=round(math.degrees(fr.yaw)),
                           dist_m=round(math.hypot(fr.gx - start[0], fr.gy - start[1]), 2))
            self.event("would_go", goal=None if f is None else [round(f.gx, 2), round(f.gy, 2), round(math.degrees(f.yaw))])
            return {"name": c["name"], "dry_run": True}
        if c["require_stowed_arms"]:
            t_wait = time.monotonic() + 5.0
            ok, why = self.arms_stowed()
            while not ok and time.monotonic() < t_wait:
                time.sleep(0.2)
                ok, why = self.arms_stowed()
            if not ok:
                raise RuntimeError(f"refusing to drive: {why}")
        if not self.nav.wait_for_server(timeout_sec=10.0):
            raise RuntimeError("navigate_to_pose not available (Nav2 not active?)")
        sx, sy, syaw = start
        fence_hard = float(c["fence_radius_m"]) + float(c["fence_margin_m"])
        self.event("start", x=round(sx, 3), y=round(sy, 3), fence_m=c["fence_radius_m"], log=str(self.run_dir))
        with self._lock:
            self._trail = [start]
        self._recording = True
        if c["explore"] and c["initial_spin"]:
            near = self.nearest_return()
            if near < float(c["spin_min_clear_m"]):
                self.event("look_around", result=f"skipped: obstacle {near:.2f} m away")
            else:
                self.event("look_around", result=self.look_around())
                time.sleep(2.0)  # let SLAM publish the new map
        avoid: list[tuple[float, float]] = []
        t_start = time.monotonic()
        empty_checks = 0
        while c["explore"]:
            if self.stop_event.is_set():
                raise Stop()
            if time.monotonic() - t_start > float(c["max_duration_s"]):
                self.event("time_limit", seconds=round(time.monotonic() - t_start))
                break
            grid, info = self.snapshot()
            rp = self.pose()
            if rp is None:
                time.sleep(0.5)
                continue
            frs = find_frontiers(grid, info, rp[:2], clearance_m=float(c["clearance_m"]),
                                 standoff_m=float(c["standoff_m"]), min_size_m=float(c["min_frontier_m"]))
            f = None
            for cand in rank(frs, rp[:2], (sx, sy), fence_radius_m=float(c["fence_radius_m"]), avoid=avoid,
                             distance_weight=float(c["distance_weight"])):
                ok, why = self.spot_clear(cand.gx, cand.gy)
                if ok:
                    f = cand
                    break
                avoid.append((cand.gx, cand.gy))
                self.event("rejected_spot", x=round(cand.gx, 2), y=round(cand.gy, 2), why=why)
            if f is None:
                empty_checks += 1
                if empty_checks >= 3:  # the map updates every ~1 s; make sure it is really finished
                    self.event("done", reason="no reachable frontier left", frontiers_seen=len(frs))
                    break
                time.sleep(1.5)
                continue
            empty_checks = 0
            summary["goals"] += 1
            self.event("goal", n=summary["goals"], x=round(f.gx, 2), y=round(f.gy, 2),
                       yaw_deg=round(math.degrees(f.yaw)), frontier_m=round(f.size_m, 2), candidates=len(frs))
            res, secs = self.go(f.gx, f.gy, f.yaw, (sx, sy), fence_hard)
            self.event("result", n=summary["goals"], result=res, seconds=round(secs, 1))
            avoid.append((f.gx, f.gy))  # reached or failed, don't pick the same spot again
            if res == "succeeded":
                summary["reached"] += 1
            elif res in ("stopped",):
                raise Stop()
            elif res == "fence":
                summary["fence_trip"] = True
                raise RuntimeError("geofence tripped: E-stop latched")
            else:
                summary["failed"] += 1
                self.back_away(f"goal {summary['goals']} {res}")
                if summary["failed"] >= 3 and summary["failed"] > 2 * summary["reached"] + 2:
                    self.event("giving_up", reason="too many failed goals")
                    break
            time.sleep(1.0)  # let SLAM integrate the new view
        summary["explore_s"] = round(time.monotonic() - t_start)
        if c["return_home"]:
            res, secs = self.go(sx, sy, syaw, (sx, sy), fence_hard)
            self.event("return_home", result=res, seconds=round(secs, 1))
            if res in ("aborted", "timeout") and self.back_away("return_home " + res) > 0.04:
                res, secs = self.go(sx, sy, syaw, (sx, sy), fence_hard)
                self.event("return_home", result=res, seconds=round(secs, 1), attempt=2)
            summary["returned_home"] = res
        if c["save_map"]:
            summary["map"] = self.save()
        return summary

    def save(self) -> dict:
        base = str(Path(self.cfg["maps_dir"]).expanduser() / self.cfg["name"])
        Path(base).parent.mkdir(parents=True, exist_ok=True)
        out = {"base": base}
        if self.save_cli.wait_for_service(timeout_sec=5.0):
            req = self._SaveMap.Request()
            req.name = String(data=base)
            for attempt in range(3):  # slam_toolbox's map_saver sometimes times out waiting for /map
                r = self.wait_fut(self.save_cli.call_async(req), 30.0)
                out["pgm_yaml"] = "ok" if (r is not None and r.result == 0) else f"failed ({getattr(r, 'result', 'no reply')})"
                if out["pgm_yaml"] == "ok":
                    break
                time.sleep(2.0)
        if self.ser_cli.wait_for_service(timeout_sec=5.0):
            req = self._Serialize.Request()
            req.filename = base
            r = self.wait_fut(self.ser_cli.call_async(req), 30.0)
            out["posegraph"] = "ok" if (r is not None and r.result == 0) else f"failed ({getattr(r, 'result', 'no reply')})"
        self.event("saved", **out)
        return out

    def abort(self) -> None:
        if self._goal is not None:
            self.wait_fut(self._goal.cancel_goal_async(), 5.0)
            self._goal = None
        self.zero_base(0.5)


def main() -> None:
    rclpy.init()
    node = Explorer()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    spin_thread = threading.Thread(target=ex.spin, daemon=True)
    spin_thread.start()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: node.request_stop("signal"))
    code = 0
    try:
        summary = node.run()
        node.event("finished", **summary)
    except Stop:
        node.abort()
        node.event("stopped")
        code = 130
    except Exception as exc:  # noqa: BLE001
        node.abort()
        node.event("error", message=str(exc))
        code = 1
    finally:
        node.zero_base(0.3)
        node._log.close()
        ex.shutdown()
        spin_thread.join(timeout=3.0)  # destroy only after the executor thread has left spin()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(code)


if __name__ == "__main__":
    main()
