#!/usr/bin/env python3
"""Robot self-test: what works, with numbers.

    ros2 run ob15_description selftest                      # read-only checks: nothing moves, run any time (~12 s)
    ros2 run ob15_description selftest --estop-roundtrip     # ... plus latch/clear the e-stop once (only if it is clear now)
    ros2 run ob15_description selftest --motion fwd10 turn90 ramp estop_stop linear_scale spin_truth --i-am-at-the-estop
    ros2 run ob15_description selftest --json out.json      # also write the table as JSON (the web panel reads this)

Guided motion tests move the robot a little (10 cm, 90 deg, up to 2 m, a full turn). They need `--i-am-at-the-estop`, the e-stop clear, the
arms stowed, a wall straight ahead at the right distance (the lidar is the ground truth) and room to turn, and they stop by themselves on any
latched e-stop, a wall closer than 0.40 m, a lost sensor or their own time limit. Whatever happens the last thing sent is zero. This tool never
clears the e-stop: estop_stop leaves it latched on purpose (clear it yourself); --estop-roundtrip restores the clear state it found.
All commands go to /cmd_vel/teleop_joy (twist_mux, priority 100), through the mux and the limiter, like every other source.
"""

from __future__ import annotations

import argparse
import math
import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import selftest_core as sc  # noqa: E402

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from geometry_msgs.msg import Twist  # noqa: E402
from lifecycle_msgs.srv import GetState  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rcl_interfaces.srv import GetParameters  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data  # noqa: E402
from rclpy.time import Time  # noqa: E402
from sensor_msgs.msg import Imu, JointState, LaserScan, PointCloud2  # noqa: E402
from std_msgs.msg import Bool  # noqa: E402
from std_srvs.srv import SetBool, Trigger  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402
from tf2_ros import Buffer, TransformListener  # noqa: E402
from geometry_msgs.msg import PoseWithCovarianceStamped  # noqa: E402

RATE_TOPICS = [      # (id, topic, type, min_hz, required)
    ("scan", "/scan", LaserScan, 5.0, True),
    ("cloud", "/camera/camera/depth/color/points", PointCloud2, 2.0, False),
    ("cloud_filtered", "/camera/camera/depth/color/points_self_filtered", PointCloud2, 1.5, False),
    ("odom", "/odom", Odometry, 10.0, True),
    ("ekf", "/odometry/filtered", Odometry, 10.0, False),
    ("imu", "/bno055/imu", Imu, 20.0, False),
    ("joints", "/joint_states", JointState, 5.0, True),
    ("tf", "/tf", TFMessage, 20.0, True),
]
KEY_NODES = {"cloud_self_filter": "cloud_self_filter", "slam_toolbox": "slam_toolbox", "controller_server": "controller_server", "web panel": "robot_web_ui",
             "amcl": "nav2_amcl/amcl", "mission": "mission_runner"}
LIFECYCLE_NODES = ["map_server", "amcl", "planner_server", "controller_server", "behavior_server", "bt_navigator", "velocity_smoother"]
FRONT_STOP_M = 0.40
WHEEL_RADIUS_M = 0.045          # the effective radius now set in ob15_kinematics.yaml (physical 0.050; --wheel-radius overrides)


def yaw_of(q) -> float:
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def unwrap(prev: float, new: float) -> float:
    d = new - prev
    return prev + math.atan2(math.sin(d), math.cos(d))


# the node names this tool looks for on the live graph; overridable (--limiter-node / --safety-node) so the simulated tests can run fakes named selftest_* that can never be
# mistaken for (or collide with) the real nodes
LIMITER_NODE = "cmd_vel_limiter"
SAFETY_NODE = "safety_monitor"

class Rig(Node):
    """One node that listens to everything the checks need and can publish drive commands."""

    def __init__(self, **node_kwargs) -> None:       # node_kwargs: namespace / cli_args (tests move every name off the live graph)
        super().__init__("ob15_selftest", **node_kwargs)
        self.t0 = time.monotonic()
        self.stats: dict[str, dict] = {}
        self.last: dict[str, object] = {}
        self.buf = Buffer()
        self.tfl = TransformListener(self.buf, self)
        for id_, topic, typ, _hz, _req in RATE_TOPICS:
            self._track(id_, topic, typ)
        self._track("e_stop", "/e_stop", Bool)
        self._track("cmd_vel", "/cmd_vel", Twist)
        self._track("cmd_vel_raw_in", "/cmd_vel_raw", Twist)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", lambda m: self.last.__setitem__("amcl_pose", m),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.pub = self.create_publisher(Twist, "/cmd_vel/teleop_joy", 10)   # beats everything else running: the test needs the base to itself
        # time series for the motion tests
        self.rec = {"odom": [], "ekf": [], "cmd_vel": [], "gyro": [], "estop": []}
        self.gyro_int = 0.0
        self._gyro_t: float | None = None

    def _track(self, id_: str, topic: str, typ) -> None:
        st = {"n": 0, "first": None, "last": None, "topic": topic}
        self.stats[id_] = st

        def cb(msg, _id=id_, _st=st):
            now = time.monotonic()
            _st["n"] += 1
            _st["first"] = _st["first"] or now
            _st["last"] = now
            self.last[_id] = msg
            self._record(_id, msg, now)
        self.create_subscription(typ, topic, cb, qos_profile_sensor_data)

    def _record(self, id_: str, msg, now: float) -> None:
        if id_ == "odom":
            p = msg.pose.pose
            self.rec["odom"].append((now, p.position.x, p.position.y, yaw_of(p.orientation)))
        elif id_ == "ekf":
            p = msg.pose.pose
            self.rec["ekf"].append((now, p.position.x, p.position.y, yaw_of(p.orientation)))
        elif id_ == "cmd_vel":
            self.rec["cmd_vel"].append((now, msg.linear.x, msg.angular.z))
        elif id_ == "e_stop":
            self.rec["estop"].append((now, bool(msg.data)))
        elif id_ == "imu":
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if self._gyro_t is not None and 0 < t - self._gyro_t < 0.2:
                self.gyro_int += msg.angular_velocity.z * (t - self._gyro_t)
            self._gyro_t = t

    # ── helpers ───────────────────────────────────────────────────────────
    def spin(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def rate(self, id_: str, window: float | None = None) -> tuple[float | None, float | None]:
        st = self.stats[id_]
        if not st["n"]:
            return None, None
        now = time.monotonic()
        span = max((st["last"] - st["first"]), 1e-3) if st["n"] > 1 else None
        hz = (st["n"] - 1) / span if span else 0.0
        return hz, now - st["last"]

    def estop(self) -> bool | None:
        m = self.last.get("e_stop")
        return None if m is None or time.monotonic() - self.stats["e_stop"]["last"] > 2.0 else bool(m.data)

    def lookup(self, target: str, source: str):
        try:
            t = self.buf.lookup_transform(target, source, Time(), timeout=rclpy.duration.Duration(seconds=0.3))
        except Exception:
            return None
        stamp = t.header.stamp.sec + t.header.stamp.nanosec * 1e-9
        age = None if stamp == 0 else self.get_clock().now().nanoseconds * 1e-9 - stamp
        return t.transform, age

    def scan_points(self):
        """Latest /scan as base_link points (None if no scan or no base->lidar TF)."""
        m = self.last.get("scan")
        if m is None:
            return None
        lk = self.lookup("base_link", m.header.frame_id)
        if lk is None:
            return None
        tr = lk[0]
        pts = sc.scan_to_points(np.array(m.ranges, float), m.angle_min, m.angle_increment, m.range_min, m.range_max,
                                (tr.translation.x, tr.translation.y, yaw_of(tr.rotation)))
        return pts

    def mean_scan_points(self, seconds: float = 1.0):
        """Concatenated points of every scan received over `seconds` (the robot must be still): a denser, less noisy picture."""
        clouds, last = [], None
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.spin(0.05)
            m = self.last.get("scan")
            if m is not None and m is not last:
                last = m
                p = self.scan_points()
                if p is not None:
                    clouds.append(p)
        return np.vstack(clouds) if clouds else None

    def call(self, client, req, timeout: float = 5.0):
        fut = client.call_async(req)
        end = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)
        return fut.result() if fut.done() else None

    def params(self, node_name: str, names: list[str]) -> dict:
        cli = self.create_client(GetParameters, f"/{node_name}/get_parameters")
        try:
            if not cli.wait_for_service(timeout_sec=1.5):
                return {}
            req = GetParameters.Request()
            req.names = names
            res = self.call(cli, req, 3.0)
            if res is None:
                return {}
            out = {}
            for n, v in zip(names, res.values):
                if v.type == 3:
                    out[n] = v.double_value
                elif v.type == 2:
                    out[n] = float(v.integer_value)
            return out
        finally:
            self.destroy_client(cli)

    def drive(self, vx: float, wz: float) -> None:
        m = Twist()
        m.linear.x, m.angular.z = float(vx), float(wz)
        self.pub.publish(m)

    def stop(self, seconds: float = 0.6) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.drive(0.0, 0.0)
            rclpy.spin_once(self, timeout_sec=0.02)


# ── read-only ────────────────────────────────────────────────────────────────
def proc_cpu(window: float = 2.0) -> dict[str, float]:
    """CPU % (100 = one core) of the key nodes over `window` seconds, from /proc."""
    def snap():
        out = {}
        hz = os.sysconf("SC_CLK_TCK")
        for pid in (p for p in os.listdir("/proc") if p.isdigit()):
            try:
                cmd = Path(f"/proc/{pid}/cmdline").read_bytes().replace(b"\0", b" ").decode(errors="replace")
                for label, pat in KEY_NODES.items():
                    if pat in cmd and "selftest" not in cmd:
                        f = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()
                        out[(label, pid)] = (int(f[11]) + int(f[12])) / hz
            except (OSError, IndexError, ValueError):
                continue
        return out
    a = snap()
    t0 = time.monotonic()
    time.sleep(window)
    b = snap()
    dt = time.monotonic() - t0
    cpu: dict[str, float] = {}
    for (label, pid), t1 in b.items():
        if (label, pid) in a:
            cpu[label] = cpu.get(label, 0.0) + 100.0 * (t1 - a[(label, pid)]) / dt
    return cpu


def sh(cmd: list[str], timeout: float = 3.0) -> str | None:
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
        return r.stdout if r.returncode == 0 else None
    except (OSError, subprocess.TimeoutExpired):
        return None


def run_read_only(rig: Rig, estop_roundtrip: bool = False) -> list[sc.Result]:
    out: list[sc.Result] = []
    rig.spin(5.0)                                         # discovery + a sampling window
    nodes = {n for n in rig.get_node_names()}
    mode = "localize" if "amcl" in nodes else "slam" if "slam_toolbox" in nodes else "unknown"
    # 1 topics and rates
    for id_, topic, _typ, min_hz, required in RATE_TOPICS:
        hz, age = rig.rate(id_)
        note = ""
        if id_ in ("ekf", "imu") and hz is None:
            required, note = False, "absent: expected when the stack runs with imu_type:=none"
        out.append(sc.check_rate(f"rate_{id_}", f"Topic {topic}", hz, age, min_hz, required, note))
    # 2 TF completeness
    frames = set()
    try:
        import yaml
        frames = set((yaml.safe_load(rig.buf.all_frames_as_yaml()) or {}).keys())
    except Exception:
        pass
    scan = rig.last.get("scan")
    cloud_frame = getattr(getattr(rig.last.get("cloud"), "header", None), "frame_id", None)
    wanted = [("base_link", "odom", "TF odom -> base_link", True)]
    if mode == "localize":
        wanted.insert(0, ("odom", "map", "TF map -> odom", True))
    elif mode == "slam":
        wanted.insert(0, ("odom", "map", "TF map -> odom (SLAM)", True))
    if scan is not None:
        wanted.append((scan.header.frame_id, "base_link", f"TF base_link -> {scan.header.frame_id} (lidar)", True))
    if cloud_frame:
        wanted.append((cloud_frame, "base_link", f"TF base_link -> {cloud_frame} (camera)", True))
    for pat, label in (("left_arm", "left arm"), ("right_arm", "right arm")):
        fr = sorted(f for f in frames if pat in f)
        if fr:
            wanted.append((fr[-1], "base_link", f"TF base_link -> {fr[-1]} ({label})", False))
        else:
            out.append(sc.check_tf(f"tf_{pat}", f"TF base_link -> {label} links", False, None, f"no frame containing '{pat}' in /tf", required=False))
    for tgt, src, title, req in wanted:
        # lookup_transform(target, source): "TF a -> b" means b expressed in a
        a, b = (title.split("TF ")[1].split(" (")[0].split(" -> "))[:2]
        lk = rig.lookup(a, b)
        out.append(sc.check_tf(f"tf_{a}_{b}", title, lk is not None, lk[1] if lk else None, f"cannot resolve {a} <- {b}", req))
    # 3 safety
    estop = rig.estop()
    set_cli = rig.create_client(SetBool, f"/{SAFETY_NODE}/set_estop")
    rst_cli = rig.create_client(Trigger, f"/{SAFETY_NODE}/reset_estop")
    set_ok, rst_ok = set_cli.wait_for_service(timeout_sec=1.5), rst_cli.wait_for_service(timeout_sec=1.5)
    out.append(sc.check_estop_state(estop is not None, estop, set_ok, rst_ok))
    if estop_roundtrip:
        out.append(roundtrip_estop(rig, set_cli, rst_cli, estop))
    # 4 limiter
    pubs = [i.node_name for i in rig.get_publishers_info_by_topic("/cmd_vel")]
    limits = rig.params(LIMITER_NODE, ["max_linear_vel", "max_angular_vel", "max_linear_accel", "max_angular_accel", "watchdog_timeout_s"])
    out.append(sc.check_cmd_vel_chain(pubs, LIMITER_NODE in nodes, limits))
    # 5 arms
    js = rig.last.get("joints")
    if js is None:
        out.append(sc.check_arms_stowed({}))
    else:
        out.append(sc.check_arms_stowed(dict(zip(js.name, js.position))))
    # 6 lidar crop
    if scan is not None:
        lk = rig.lookup("base_link", scan.header.frame_id)
        off = yaw_of(lk[0].rotation) if lk else 0.0
        ang = scan.angle_min + scan.angle_increment * np.arange(len(scan.ranges)) + off
        out.append(sc.check_lidar_crop(sc.lidar_front_stats(ang, np.array(scan.ranges, float), scan.range_min, scan.range_max)))
    else:
        out.append(sc.Result("lidar_crop", "read", "Lidar: front 180 deg valid", sc.FAIL, None, "", "no /scan"))
    # 7 BNO055 level + gyro
    imu = rig.last.get("imu")
    if imu is None:
        out.append(sc.Result("imu_level", "read", "BNO055: base level", sc.SKIP, None, "", "no /bno055/imu (imu_type:=none?)"))
    else:
        roll, pitch = sc.tilt_from_quat(imu.orientation.x, imu.orientation.y, imu.orientation.z, imu.orientation.w)
        out.append(sc.check_tilt(roll, pitch))
        gz = []
        end = time.monotonic() + 2.0
        last = None
        while time.monotonic() < end:
            rig.spin(0.02)
            m = rig.last.get("imu")
            if m is not None and m is not last:
                last = m
                gz.append(m.angular_velocity.z)
        od = rig.rec["odom"][-20:]
        moving = len(od) > 5 and math.hypot(od[-1][1] - od[0][1], od[-1][2] - od[0][2]) > 0.01
        out.append(sc.check_gyro_rest(float(np.mean(gz)) if gz else 0.0, float(np.std(gz)) if gz else 0.0, moving))
    # 8 Nav2 lifecycle
    states: dict[str, str | None] = {}
    for n in LIFECYCLE_NODES:
        if n == "amcl" and mode != "localize":
            continue
        if n == "map_server" and mode != "localize":
            continue
        cli = rig.create_client(GetState, f"/{n}/get_state")
        if cli.wait_for_service(timeout_sec=2.0):
            res = rig.call(cli, GetState.Request(), 5.0)
            states[n] = res.current_state.label if res else "no reply"
        else:
            states[n] = None
        rig.destroy_client(cli)
    out.append(sc.check_lifecycle(states))
    mgrs: dict[str, bool | None] = {}
    for n in sorted(x for x in nodes if "lifecycle_manager" in x):
        cli = rig.create_client(Trigger, f"/{n}/is_active")
        res = rig.call(cli, Trigger.Request(), 3.0) if cli.wait_for_service(timeout_sec=1.0) else None
        mgrs[n] = bool(res and res.success)
        rig.destroy_client(cli)
    out.append(sc.check_lifecycle_managers(mgrs))
    # 9 AMCL
    ap = rig.last.get("amcl_pose")
    out.append(sc.check_amcl(list(ap.pose.covariance) if ap is not None else None, mode))
    # 10 CPU
    try:
        load1 = os.getloadavg()[0]
    except OSError:
        load1 = 0.0
    out.append(sc.check_load(load1, os.cpu_count() or 1, proc_cpu(2.0)))
    # 11 disk, temperature, power, time
    du = shutil.disk_usage(str(Path.home()))
    out.append(sc.check_disk(du.free, du.total))
    temps = []
    for z in Path("/sys/class/thermal").glob("thermal_zone*/temp"):
        try:
            temps.append(int(z.read_text().strip()) / 1000.0)
        except (OSError, ValueError, TypeError):
            pass
    out.append(sc.check_temperature(max(temps) if temps else None))
    dm = sh(["dmesg"])
    out.append(sc.check_dmesg(dm.splitlines()[-400:] if dm is not None else None))
    ntp = sh(["timedatectl", "show", "-p", "NTPSynchronized", "--value"])
    skew = None
    if scan is not None:
        skew = rig.get_clock().now().nanoseconds * 1e-9 - (scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9)
        hz, age = rig.rate("scan")
        skew -= age or 0.0                                    # the scan's own age is not clock skew
    out.append(sc.check_time(None if ntp is None else ntp.strip() == "yes", skew))
    return out


def roundtrip_estop(rig: Rig, set_cli, rst_cli, was: bool | None) -> sc.Result:
    """Latch then clear once; only from a clear state, only when nobody is commanding motion; always restores what it found."""
    quiet = rig.stats["cmd_vel_raw_in"]["last"] is None or time.monotonic() - rig.stats["cmd_vel_raw_in"]["last"] > 2.0
    if was is not False or not quiet or not (set_cli.service_is_ready() and rst_cli.service_is_ready()):
        return sc.check_estop_roundtrip(False, False, False, False)
    latched = cleared = False
    restored = False
    try:
        rig.call(set_cli, SetBool.Request(data=True), 3.0)
        t_end = time.monotonic() + 1.5
        while time.monotonic() < t_end and not latched:
            rig.spin(0.05)
            latched = rig.estop() is True
        rig.call(rst_cli, Trigger.Request(), 3.0)
        t_end = time.monotonic() + 1.5
        while time.monotonic() < t_end and not cleared:
            rig.spin(0.05)
            cleared = rig.estop() is False
    finally:
        if rig.estop() is not False:                       # one more try to give the operator the state we found
            rig.call(rst_cli, Trigger.Request(), 3.0)
            rig.spin(0.6)
        restored = rig.estop() is False
    return sc.check_estop_roundtrip(True, latched, cleared, restored)


# ── guided motion ────────────────────────────────────────────────────────────
class Refuse(Exception):
    pass


def preconditions(rig: Rig, front_min: float | None = None, front_max: float | None = None, clear_radius: float | None = None) -> float | None:
    """Raise Refuse unless the robot may be moved by a test. Returns the front wall distance (if asked for)."""
    if rig.estop() is not False:
        raise Refuse("the e-stop is latched or unknown: clear it yourself first (this tool never does)")
    js = rig.last.get("joints")
    if js is None:
        raise Refuse("no /joint_states: cannot confirm the arms are stowed")
    arms = sc.check_arms_stowed(dict(zip(js.name, js.position)))
    if arms.status != sc.PASS:
        raise Refuse("arms not stowed: " + arms.detail)
    if LIMITER_NODE not in set(rig.get_node_names()):
        raise Refuse(f"{LIMITER_NODE} is not running: nothing would limit or gate the command")
    pts = rig.mean_scan_points(1.0)
    if pts is None:
        raise Refuse("no /scan or no base_link->lidar TF")
    d = None
    if front_min is not None:
        d = sc.front_wall_distance(pts)
        if d is None:
            raise Refuse("no wall straight ahead (nothing within the 40 cm wide corridor in front)")
        if d < front_min:
            raise Refuse(f"the wall ahead is {d:.2f} m away; this test needs at least {front_min:.2f} m of room")
        if front_max is not None and d > front_max:
            raise Refuse(f"the wall ahead is {d:.2f} m away (> {front_max:.1f} m): the lidar reference gets noisy; move closer")
    if clear_radius is not None:
        m = sc.min_range_all_around(pts)
        if m is not None and m < clear_radius:
            raise Refuse(f"something is {m:.2f} m from the robot; turning needs {clear_radius:.2f} m clear all around (the rear is invisible to the lidar: check it by eye)")
    return d


class WallGuard:
    """A wall closer than FRONT_STOP_M counts only when it shows up as >= 2 points in the corridor in >= 2 consecutive scans: the LD06 gives
    stray single near-range returns (one at x = 0.16 m tripped a drive script)."""

    def __init__(self) -> None:
        self.n_seen = -1
        self.streak = 0
        self.dist: float | None = None

    def update(self, scan_n: int, pts: np.ndarray | None) -> float | None:
        if scan_n == self.n_seen or pts is None:
            return self.dist if self.streak >= 2 else None
        self.n_seen = scan_n
        close = pts[(np.abs(pts[:, 1]) <= 0.20) & (pts[:, 0] >= 0.15) & (pts[:, 0] < FRONT_STOP_M)] if len(pts) else pts
        if len(close) >= 2:
            self.streak += 1
            self.dist = float(np.min(close[:, 0]))
        else:
            self.streak, self.dist = 0, None
        return self.dist if self.streak >= 2 else None


_GUARDS: dict[int, WallGuard] = {}


def wall_hit(rig: "Rig") -> float | None:
    g = _GUARDS.setdefault(id(rig), WallGuard())
    return g.update(rig.stats["scan"]["n"], rig.scan_points())


def guarded_drive(rig: Rig, vx: float, wz: float, until, max_s: float, forward: bool, hold_s: float = 0.0) -> str:
    """Publish (vx, wz) at 20 Hz until until() is true, a safety stop, or max_s. Returns why it ended. Zero is published at the end."""
    why = "time"
    t0 = time.monotonic()
    last_scan = rig.stats["scan"]["n"]
    last_scan_t = t0
    try:
        while time.monotonic() - t0 < max_s:
            rig.drive(vx, wz)
            rig.spin(0.05)
            now = time.monotonic()
            if rig.estop() is not False:
                why = "e-stop latched (or lost)"
                break
            if rig.stats["scan"]["n"] != last_scan:
                last_scan, last_scan_t = rig.stats["scan"]["n"], now
            elif now - last_scan_t > 0.8:
                why = "lidar stopped"
                break
            if forward:
                hit = wall_hit(rig)
                if hit is not None:
                    why = f"wall {hit:.2f} m ahead"
                    break
            if until():
                why = "done"
                break
    finally:
        rig.stop(0.8)
    return why


def odom_progress(rig: Rig, key: str, i0: int) -> tuple[float, float]:
    """(forward distance, yaw change) of rig.rec[key] since index i0, forward measured along the start heading."""
    rec = rig.rec[key]
    if len(rec) <= i0 + 1:
        return 0.0, 0.0
    t, x0, y0, th0 = rec[i0]
    _t, x1, y1, _th = rec[-1]
    yaw = th0
    for r in rec[i0 + 1:]:
        yaw = unwrap(yaw, r[3])
    return (x1 - x0) * math.cos(th0) + (y1 - y0) * math.sin(th0), yaw - th0


def settle(rig: Rig, seconds: float = 1.5) -> None:
    rig.stop(0.3)
    rig.spin(seconds)


def test_fwd(rig: Rig, dist: float, speed: float, id_: str, title: str, tol_frac: float, wall_margin: float) -> sc.Result:
    preconditions(rig, front_min=dist + wall_margin, front_max=6.0)
    settle(rig, 0.5)
    before = rig.mean_scan_points(1.0)
    w0 = sc.front_wall_distance(before)
    i_o, i_e = len(rig.rec["odom"]), len(rig.rec["ekf"])
    end_ok = lambda: odom_progress(rig, "odom", i_o)[0] >= dist - 0.005       # noqa: E731
    why = guarded_drive(rig, speed, 0.0, end_ok, dist / speed * 1.8 + 3.0, True)
    settle(rig, 2.0)
    after = rig.mean_scan_points(1.0)
    w1 = sc.front_wall_distance(after) if after is not None else None
    odom = {"wheel /odom": odom_progress(rig, "odom", i_o)[0]}
    if len(rig.rec["ekf"]) > i_e + 1:
        odom["EKF"] = odom_progress(rig, "ekf", i_e)[0]
    lidar = None if w0 is None or w1 is None else w0 - w1
    res = sc.check_distance(id_, title, dist, odom, lidar, tol_frac=tol_frac)
    if why != "done":
        res.status = sc.worst(res.status, sc.WARN)
        res.detail += f"; stopped early: {why}"
    if id_ == "linear_scale" and lidar and odom.get("wheel /odom", 0) > 0.05:
        k = lidar / odom["wheel /odom"]
        res.detail += (f"; true/odom {k:.3f} => effective wheel_radius {sc.wheel_radius_from_scale(WHEEL_RADIUS_M, k):.4f} m "
                       f"(set now: {WHEEL_RADIUS_M:g} m; physical 0.050 m) if all of it is wheel scale")
    return res


def test_turn90(rig: Rig) -> sc.Result:
    preconditions(rig, clear_radius=0.60)
    settle(rig, 0.5)
    before = rig.mean_scan_points(1.0)
    i_o, i_e = len(rig.rec["odom"]), len(rig.rec["ekf"])
    g0 = rig.gyro_int
    target = math.radians(90.0)
    end_ok = lambda: (rig.gyro_int - g0 if rig.stats["imu"]["n"] else odom_progress(rig, "odom", i_o)[1]) >= target - math.radians(1.0)    # noqa: E731
    why = guarded_drive(rig, 0.0, 0.25, end_ok, target / 0.25 * 1.6 + 3.0, False)
    settle(rig, 2.0)
    after = rig.mean_scan_points(1.0)
    srcs = {"wheel /odom": math.degrees(odom_progress(rig, "odom", i_o)[1])}
    if len(rig.rec["ekf"]) > i_e + 1:
        srcs["EKF"] = math.degrees(odom_progress(rig, "ekf", i_e)[1])
    if rig.stats["imu"]["n"]:
        srcs["gyro"] = math.degrees(rig.gyro_int - g0)
    m = sc.robot_yaw_change(before, after, guess_deg=srcs.get("gyro", srcs["wheel /odom"])) if before is not None and after is not None else {"yaw_deg": None, "rms": None}
    res = sc.check_turn("turn90", "Turn in place 90 deg: odom vs gyro vs scan match", 90.0, srcs, m["yaw_deg"], m["rms"])
    if why != "done":
        res.status = sc.worst(res.status, sc.WARN)
        res.detail += f"; stopped early: {why}"
    return res


def test_ramp(rig: Rig) -> list[sc.Result]:
    preconditions(rig, front_min=0.9, front_max=6.0)
    lim = rig.params(LIMITER_NODE, ["max_linear_accel", "watchdog_timeout_s"])
    acc, wd = lim.get("max_linear_accel", 0.5), lim.get("watchdog_timeout_s", 0.5)
    settle(rig, 0.5)
    n0 = len(rig.rec["cmd_vel"])
    t_start = time.monotonic()
    why = guarded_drive(rig, 0.10, 0.0, lambda: time.monotonic() - t_start > 1.3, 3.0, True)       # a step 0 -> 0.10 m/s, held ~1.3 s (~10 cm)
    samples = [(t - t_start, v) for t, v, _w in rig.rec["cmd_vel"][n0:] if t - t_start < 1.3]
    res = [sc.check_ramp(samples, 0.10, acc)]
    if why not in ("done", "time"):
        res[0].status = sc.worst(res[0].status, sc.WARN)
        res[0].detail += f"; stopped early: {why}"
    # watchdog: the input went quiet at the end of guarded_drive's zero burst, so test it separately with one short command
    rig.drive(0.05, 0.0)
    rig.spin(0.3)
    t_quiet = time.monotonic()
    rig.spin(wd + 1.2)
    after = [(t, v) for t, v, w in rig.rec["cmd_vel"] if t > t_quiet]
    zero_t = next((t for t, v in after if abs(v) < 1e-3), None)
    res.append(sc.check_watchdog(t_quiet, zero_t, wd))
    settle(rig, 0.5)
    return res


def test_estop_stop(rig: Rig) -> sc.Result:
    preconditions(rig, front_min=0.9, front_max=6.0)
    set_cli = rig.create_client(SetBool, f"/{SAFETY_NODE}/set_estop")
    if not set_cli.wait_for_service(timeout_sec=2.0):
        raise Refuse(f"/{SAFETY_NODE}/set_estop is not available")
    settle(rig, 0.5)
    i_o = len(rig.rec["odom"])
    t0 = time.monotonic()
    t_latch = None
    try:
        while time.monotonic() - t0 < 4.0:
            rig.drive(0.08, 0.0)
            rig.spin(0.05)
            d = wall_hit(rig)
            if time.monotonic() - t0 > 1.2 and t_latch is None:
                t_latch = time.monotonic()
                rig.call(set_cli, SetBool.Request(data=True), 2.0)
                break
            if d is not None:
                break
    finally:
        rig.stop(0.3)
    rig.spin(2.0)
    rec = [(t, x, y) for t, x, y, _th in rig.rec["odom"][i_o:]]
    if t_latch is None:
        return sc.Result("estop_stop", "motion", "E-stop while moving", sc.FAIL, None, "", "never got to latch: a wall was in the way")
    dist, t_stop = sc.stop_distance(rec, t_latch)
    res = sc.check_stop(dist, t_stop, 0.08)
    res.detail += "; THE E-STOP IS NOW LATCHED: clear it yourself when you are ready"
    return res


def test_spin_truth(rig: Rig) -> sc.Result:
    preconditions(rig, clear_radius=0.60)
    rows = []
    for direction, sgn in (("CCW", 1.0), ("CW", -1.0)):
        for speed in (0.25, 0.50):
            settle(rig, 0.5)
            before = rig.mean_scan_points(1.0)
            i_o, i_e = len(rig.rec["odom"]), len(rig.rec["ekf"])
            use = "ekf" if len(rig.rec["ekf"]) > 5 else "odom"
            idx = i_e if use == "ekf" else i_o
            end_ok = lambda: abs(odom_progress(rig, use, idx)[1]) >= math.radians(360.0) - math.radians(1.5)       # noqa: E731
            why = guarded_drive(rig, 0.0, sgn * speed, end_ok, 2 * math.pi / speed * 1.5 + 4.0, False)
            settle(rig, 2.0)
            after = rig.mean_scan_points(1.0)
            reported = abs(math.degrees(odom_progress(rig, use, idx)[1]))
            if before is None or after is None or why != "done":
                rows.append({"dir": direction, "speed": speed, "reported": reported, "residual": 0.0, "rms": None, "why": why})
                if why != "done":
                    break
                continue
            m = sc.robot_yaw_change(before, after, 0.0)         # the robot should be back where it started: the residual is small
            rows.append({"dir": direction, "speed": speed, "reported": reported, "residual": sgn * m["yaw_deg"], "rms": m["rms"]})
    res = sc.check_spin_truth(rows)
    res.detail += f"; closed on {'the EKF' if len(rig.rec['ekf']) > 5 else 'wheel odometry'} reaching 360 deg"
    return res


MOTION = {
    "fwd10": ("10 cm forward: odom vs lidar", lambda r: [test_fwd(r, 0.10, 0.05, "fwd10", "Forward 10 cm: odom vs lidar wall distance", 0.10, 0.50)]),
    "turn90": ("90 deg turn: odom vs gyro vs scan match", lambda r: [test_turn90(r)]),
    "ramp": ("limiter acceleration ramp and watchdog", test_ramp),
    "estop_stop": ("e-stop latched while moving (leaves it latched)", lambda r: [test_estop_stop(r)]),
    "linear_scale": ("1 m straight line: wheel scale (wheel_radius)", lambda r: [test_fwd(r, 1.0, 0.10, "linear_scale", "Forward 1 m: odom vs lidar (wheel_radius)", 0.03, 0.70)]),
    "spin_truth": ("full turns CCW/CW at two speeds with scan-match ground truth", lambda r: [test_spin_truth(r)]),
}


def run_motion(rig: Rig, names: list[str]) -> list[sc.Result]:
    out: list[sc.Result] = []
    for n in names:
        try:
            out += MOTION[n][1](rig)
        except Refuse as exc:
            out.append(sc.Result(n, "motion", MOTION[n][0], sc.SKIP, None, "preconditions", f"not run: {exc}"))
        if n == "estop_stop":
            break                                       # the e-stop is latched now: nothing after it can run
    return out


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="selftest", description=__doc__.split("\n\n")[0], formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--motion", nargs="*", choices=sorted(MOTION), help="guided motion tests to run (they move the robot)")
    ap.add_argument("--i-am-at-the-estop", action="store_true", help="required for --motion: you are next to the e-stop and the way is clear")
    ap.add_argument("--no-countdown", action="store_true")
    ap.add_argument("--estop-roundtrip", action="store_true", help="read-only run: also latch and clear the e-stop once (only from clear)")
    ap.add_argument("--skip-read", action="store_true", help="with --motion: do not run the read-only checks first")
    ap.add_argument("--wheel-radius", type=float, default=WHEEL_RADIUS_M, help="the effective wheel_radius currently in ob15_kinematics.yaml (default 0.045)")
    ap.add_argument("--json", help="write the results as JSON to this file")
    ap.add_argument("--limiter-node", default=LIMITER_NODE, help="name of the limiter node to look for (default cmd_vel_limiter; the simulated tests use a selftest_ name)")
    ap.add_argument("--safety-node", default=SAFETY_NODE, help="name of the safety monitor node whose set/reset_estop services are used (default safety_monitor)")
    a = ap.parse_args(argv)
    if a.motion and not a.i_am_at_the_estop:
        print("REFUSED: motion tests need --i-am-at-the-estop (you are beside the e-stop, the robot has room, nobody is in the way)")
        return 2
    globals()["WHEEL_RADIUS_M"] = a.wheel_radius
    globals()["LIMITER_NODE"], globals()["SAFETY_NODE"] = a.limiter_node, a.safety_node
    rclpy.init()
    rig = Rig()

    def bye(*_):
        try:
            rig.stop(0.5)
        finally:
            rclpy.try_shutdown()
            os._exit(130)
    signal.signal(signal.SIGINT, bye)
    signal.signal(signal.SIGTERM, bye)
    results: list[sc.Result] = []
    try:
        if not a.skip_read or not a.motion:
            results += run_read_only(rig, a.estop_roundtrip)
        else:
            rig.spin(4.0)
        if a.motion:
            if not a.no_countdown:
                print("Motion tests start in 5 s. Ctrl-C cancels. Keep a hand on the e-stop.", flush=True)
                for i in range(5, 0, -1):
                    rig.spin(1.0)
            results += run_motion(rig, a.motion)
    finally:
        rig.stop(0.5)
    meta = {"time": time.strftime("%Y-%m-%d %H:%M:%S"), "host": os.uname().nodename, "motion": a.motion or []}
    print(sc.table(results))
    if a.json:
        Path(a.json).expanduser().write_text(sc.to_json(results, meta))
    rig.destroy_node()
    rclpy.try_shutdown()
    return 0 if sc.summarize(results)["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
