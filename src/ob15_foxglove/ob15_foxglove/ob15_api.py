"""ROS node: the simple operator interface. /ob15/do_task (service), /ob15/stop (service), /ob15/status and /ob15/zones (topics).

A facade over the existing nodes (they keep working): go_to_zone_node, the task launcher, the click-to-navigate relay and the mission runner.
(Foxglove can call services but not actions, hence a service for do_task: it returns when the request is accepted or refused and progress is on /ob15/status.)
Started by the launch file in every profile; the services are only reachable by a client in the interact / drive / tasks profiles (profiles.py)."""

import json
import math
import os
import threading
import time

import rclpy
from action_msgs.srv import CancelGoal
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import PoseStamped, Twist
from ob15_interfaces.msg import Position, Positions, Status, TaskInfo, Tasks, Zones
from ob15_interfaces.srv import DoTask
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import Trigger

from ob15_foxglove.api_logic import check_zone, merge_status, resolve_do_task, stop_summary, task_rows, zone_lists
from ob15_foxglove.position_logic import check_go_to_position, position_rows


def _loads(s: str):
    try:
        return json.loads(s)
    except ValueError:
        return None


class Api(Node):
    def __init__(self) -> None:
        super().__init__("ob15_api")
        self.declare_parameter("allow_policy", False)       # launch: tasks:=true. Without it do_task only drives to a zone (skip_policy: true)
        self.declare_parameter("status_hz", 2.0)
        self.declare_parameter("reply_wait_s", 8.0)
        self.declare_parameter("waypoints_file", "~/ob15_missions/waypoints.yaml")
        self.declare_parameter("mission_node_name", "ob15_mission_runner")
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.lock = threading.Lock()
        self.cond = threading.Condition(self.lock)
        self.estop: bool | None = None
        self.goto: dict = {}
        self.nav: dict = {}
        self.task: dict = {}
        self.event: dict | None = None
        self.goto_zones: list = []
        self.task_reg: dict = {}
        self.last_error = ""
        self.stopping_until = 0.0
        self.seq = {"goto": 0, "task": 0, "nav": 0}
        self.map_id: str | None = None
        self.wp_label: tuple[str, float, float] | None = None       # the saved position GO TO POSITION last sent: (name, x, y)
        self.wp_file = os.path.expanduser(str(self.get_parameter("waypoints_file").value))
        cb = ReentrantCallbackGroup()
        self.create_subscription(Bool, "/e_stop", self._on_estop, 10, callback_group=cb)
        for topic, key in (("/go_to_zone/status", "goto"), ("/ob15/nav_goal/status", "nav"), ("/ob15/task/status", "task")):
            self.create_subscription(String, topic, lambda m, k=key: self._on_json(k, m), latched, callback_group=cb)
        self.create_subscription(String, "/go_to_zone/zones", self._on_goto_zones, latched, callback_group=cb)
        self.create_subscription(String, "/ob15/task/list", self._on_task_list, latched, callback_group=cb)
        self.create_subscription(String, "/ob15/mission/events", self._on_event, 10, callback_group=cb)
        self.cmd_source: dict | None = None
        self.cmd_source_t = 0.0
        self.create_subscription(String, "/ob15/cmd_vel_source", self._on_cmd_source, latched, callback_group=cb)
        self.gate_event: dict | None = None
        self.gate_event_t = 0.0
        self.create_subscription(String, "/ob15/gate_event", self._on_gate_event, latched, callback_group=cb)
        self.status_pub = self.create_publisher(Status, "/ob15/status", latched)
        self.zones_pub = self.create_publisher(Zones, "/ob15/zones", latched)
        self.tasks_pub = self.create_publisher(Tasks, "/ob15/tasks", latched)
        self.positions_pub = self.create_publisher(Positions, "/ob15/positions", latched)
        self.nav_goal_pub = self.create_publisher(PoseStamped, "/ob15/nav_goal", 10)
        self.goal_pub = self.create_publisher(String, "/go_to_zone/goal", 10)
        self.task_pub = self.create_publisher(String, "/ob15/task/start", 10)
        self.stop_pub = self.create_publisher(Empty, "/ob15/mission/stop", 10)
        self.vel_pub = self.create_publisher(Twist, "/cmd_vel/teleop_foxglove", 10)     # the stop's zero burst: priority 90 beats nav and dock
        self.create_service(DoTask, "/ob15/do_task", self._do_task, callback_group=cb)
        self.create_service(Trigger, "/ob15/stop", self._stop, callback_group=cb)
        self.goto_cancel = self.create_client(Trigger, "/go_to_zone/cancel", callback_group=cb)
        self.nav_cancel = self.create_client(Trigger, "/ob15/nav_goal/cancel", callback_group=cb)
        self.estop_trigger = self.create_client(Trigger, "/safety_monitor/trigger_estop", callback_group=cb)
        self.nav2_cancel = self.create_client(CancelGoal, "/navigate_to_pose/_action/cancel_goal", callback_group=cb)
        self.create_timer(1.0 / float(self.get_parameter("status_hz").value), self._publish_status, callback_group=cb)
        self._last_key = None
        threading.Thread(target=self._positions_loop, daemon=True, name="positions").start()
        self.get_logger().info(f"ob15 api: /ob15/do_task /ob15/stop /ob15/status /ob15/zones (policy runs {'enabled' if self.get_parameter('allow_policy').value else 'NOT enabled'})")

    # -- inputs ---------------------------------------------------------------
    def _on_estop(self, m: Bool) -> None:
        with self.lock:
            self.estop = bool(m.data)

    def _on_gate_event(self, m: String) -> None:
        with self.lock:
            d = _loads(m.data)
            self.gate_event, self.gate_event_t = (d if isinstance(d, dict) else None), time.monotonic()

    def _on_cmd_source(self, m: String) -> None:
        d = _loads(m.data)
        with self.lock:
            self.cmd_source, self.cmd_source_t = (d if isinstance(d, dict) else None), time.monotonic()

    def _on_json(self, key: str, m: String) -> None:
        d = _loads(m.data)
        if isinstance(d, dict):
            with self.cond:
                setattr(self, key, d)
                if key in self.seq:
                    self.seq[key] += 1
                self.cond.notify_all()

    def _on_goto_zones(self, m: String) -> None:
        d = _loads(m.data)
        if isinstance(d, list):
            with self.lock:
                self.goto_zones = d
            self._publish_zones()

    def _on_task_list(self, m: String) -> None:
        d = _loads(m.data)
        if isinstance(d, dict):
            with self.lock:
                self.task_reg = d
            self._publish_zones()
            self._publish_tasks()

    def _on_event(self, m: String) -> None:
        d = _loads(m.data)
        if isinstance(d, dict):
            with self.lock:
                self.event = d

    # -- outputs --------------------------------------------------------------
    def _publish_zones(self) -> None:
        with self.lock:
            zones, tasks = zone_lists(self.goto_zones, self.task_reg)
        self.zones_pub.publish(Zones(zones=zones, tasks=tasks))

    # -- saved positions ---------------------------------------------------------
    def _refresh_map(self) -> None:
        try:
            from ob15_mission.mapid import fetch_current_map_id
            self.map_id = fetch_current_map_id(self, timeout=2.0, spin=False, wait_s=2.0)
        except Exception:
            self.map_id = None

    def _load_positions(self) -> dict:
        try:
            from ob15_mission.waypoints import load_waypoints
            return load_waypoints(self.wp_file)
        except Exception:
            return {}

    def _publish_positions(self) -> None:
        from ob15_mission.mapid import check
        rows = position_rows(self._load_positions(), self.map_id, check)
        self.positions_pub.publish(Positions(positions=[Position(**r) for r in rows], current_map=self.map_id or ""))

    def _positions_loop(self) -> None:
        """Publish /ob15/positions, and again when waypoints.yaml changes or another map is loaded."""
        last, t_map = None, -1e9
        while rclpy.ok():
            if time.monotonic() - t_map > 10.0:
                self._refresh_map()
                t_map = time.monotonic()
            try:
                st = os.stat(self.wp_file)
                stamp = (st.st_mtime_ns, st.st_size)
            except OSError:
                stamp = None
            if (stamp, self.map_id) != last:
                try:
                    self._publish_positions()
                    last = (stamp, self.map_id)
                except Exception as exc:
                    self.get_logger().warn(f"positions: {type(exc).__name__}: {exc}")
            time.sleep(1.0)

    def _mission_running(self) -> bool:
        names = {n for n, _ns in self.get_node_names_and_namespaces()}
        with self.lock:
            return self.task.get("state") == "running" or str(self.get_parameter("mission_node_name").value) in names

    def _publish_tasks(self) -> None:
        with self.lock:
            rows, cur, problems = task_rows(self.task_reg)
        self.tasks_pub.publish(Tasks(tasks=[TaskInfo(**r) for r in rows], current_map=cur, problems=problems))

    def _snapshot(self) -> dict:
        with self.lock:
            d = merge_status(self.estop, self.goto, self.nav, self.task, self.event, self.last_error, time.monotonic() < self.stopping_until, self.wp_label,
                             self.cmd_source if time.monotonic() - self.cmd_source_t < 3.0 else None,       # a silent tracker says nothing
                             self.gate_event if time.monotonic() - self.gate_event_t < 60.0 else None)      # the last gate event is shown for a minute
            if d["last_error"] != self.last_error and d["last_error"]:
                self.last_error = d["last_error"]
        return d

    def _publish_status(self) -> None:
        d = self._snapshot()
        m = Status()
        now = self.get_clock().now().to_msg()
        m.stamp = TimeMsg(sec=now.sec, nanosec=now.nanosec)
        m.mode, m.phase, m.zone, m.last_error, m.detail = d["mode"], d["phase"], d["zone"], d["last_error"], d["detail"]
        m.task = d["task"]
        m.estop, m.estop_known, m.remaining_m = d["estop"], d["estop_known"], float(d["remaining_m"])
        self.status_pub.publish(m)

    # -- do_task ----------------------------------------------------------------
    def _wait_for(self, pred, timeout: float) -> bool:
        end = time.monotonic() + timeout
        with self.cond:
            while not pred():
                left = end - time.monotonic()
                if left <= 0:
                    return False
                self.cond.wait(left)
        return True

    def _do_task(self, req: DoTask.Request, res: DoTask.Response) -> DoTask.Response:
        res.accepted, res.steps = False, []
        with self.lock:
            names = [t["name"] for t in task_rows(self.task_reg)[0]]
        kind, name, err = resolve_do_task(req.task, req.zone, bool(req.skip_policy), names, req.waypoint)
        if err:
            res.message = err
            return res
        st = self._snapshot()
        if st["mode"] != "idle":
            res.message = f"busy ({st['mode']}, {st['phase'] or 'working'}): press STOP first"
            return res
        if not req.dry_run and (not st["estop_known"] or st["estop"]):
            res.message = "e-stop is latched (or its state is unknown): clear it first"
            return res
        with self.lock:
            self.last_error = "" if not req.dry_run else self.last_error
        if kind == "waypoint":
            return self._go_to_position(req, res, name)
        if kind == "zone" and req.skip_policy:
            return self._go_to_zone(req, res)
        return self._full_task(req, res, kind, name)

    def _go_to_position(self, req, res, name: str):
        """Drive to a saved position (waypoints.yaml) with Nav2 through the click-to-navigate relay (which also checks the goal against the map and the e-stop)."""
        from ob15_mission.mapid import check
        if self.map_id is None:
            self._refresh_map()
        with self.lock:
            estop, seq0 = self.estop, self.seq["nav"]
        w, why = check_go_to_position(name, self._load_positions(), self.map_id, estop, self._mission_running(), check, bool(req.dry_run))
        if why:
            res.message = why
            return res
        res.steps = [f"nav2: drive to saved position '{name}' (x {w.x:.2f}, y {w.y:.2f}, yaw {math.degrees(w.yaw):.0f} deg)"]
        if req.dry_run:
            res.accepted, res.message = True, f"PLAN ONLY: would drive to '{name}'; nothing moved"
            return res
        m = PoseStamped()
        m.header.frame_id = "map"
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.position.x, m.pose.position.y = float(w.x), float(w.y)
        m.pose.orientation.z, m.pose.orientation.w = math.sin(w.yaw / 2.0), math.cos(w.yaw / 2.0)
        with self.lock:
            self.wp_label = (name, float(w.x), float(w.y))
        self.nav_goal_pub.publish(m)
        self._wait_for(lambda: self.seq["nav"] > seq0 and self.nav.get("state") in ("navigating", "refused", "aborted"), 4.0)
        with self.lock:
            n, fresh = dict(self.nav), self.seq["nav"] > seq0
        if not fresh or n.get("state") not in ("navigating", "succeeded"):
            with self.lock:
                self.wp_label = None
            res.message = str(n.get("reason") or "no answer from the navigation relay in time (is Nav2 running?)") if fresh else "no answer from the navigation relay in time (is Nav2 running?)"
        else:
            res.accepted, res.message = True, f"driving to saved position '{name}'"
        return res

    def _go_to_zone(self, req, res):
        with self.lock:
            zones = {str(z.get("name")): z for z in self.goto_zones}
            seq0 = self.seq["goto"]
        z = zones.get(req.zone)
        if z is None:
            res.message = f"unknown zone '{req.zone}'; known: {', '.join(sorted(zones)) or '(none yet: is go_to_zone running?)'}"
            return res
        if z.get("unmeasured"):
            res.message = f"zone '{req.zone}' has no measured pose yet"
            return res
        res.steps = [f"go-to-zone: Nav2 to '{req.zone}'"]
        if req.dry_run:
            res.accepted, res.message = True, f"PLAN ONLY: would drive to '{req.zone}'; nothing moved"
            return res
        self.goal_pub.publish(String(data=req.zone))
        self._wait_for(lambda: self.seq["goto"] > seq0, 3.0)
        with self.lock:
            g = dict(self.goto)
        if self.seq["goto"] <= seq0:
            res.message = "no answer from go_to_zone: is it running?"
        elif g.get("state") == "navigating":
            res.accepted, res.message = True, f"driving to '{req.zone}'"
        else:
            res.message = str(g.get("message") or g.get("state") or "refused")
        return res

    def _full_task(self, req, res, kind: str, name: str):
        if not bool(self.get_parameter("allow_policy").value):
            res.message = "starting a task (dock + policy) is not enabled: launch the bridge with tasks:=true (or use skip_policy to only drive there)"
            return res
        if self.count_publishers("/ob15/task/status") == 0:
            res.message = "the task launcher is not running"
            return res
        with self.lock:
            seq0 = self.seq["task"]
        self.task_pub.publish(String(data=json.dumps({"task_name" if kind == "task" else "zone": name, "dry_run": bool(req.dry_run)})))
        self._wait_for(lambda: self.seq["task"] > seq0 and self.task.get("state") not in ("planning", None), float(self.get_parameter("reply_wait_s").value))
        with self.lock:
            t = dict(self.task)
            fresh = self.seq["task"] > seq0
        if not fresh or t.get("state") == "planning":
            res.message = "no answer from the task launcher in time"
            return res
        res.steps = [str(s) for s in t.get("steps", [])]
        state = t.get("state")
        if state == "planned":
            hint = str(t.get("hint") or "nothing moved")
            res.accepted, res.message = True, hint if hint.startswith("PLAN ONLY") else "PLAN ONLY: " + hint
        elif state == "running":
            res.accepted, res.message = True, f"task started: {name}"
        else:
            res.message = str(t.get("reason") or t.get("hint") or state)
        return res

    # -- stop -------------------------------------------------------------------
    def _call(self, cli, req, wait: float) -> str:
        if not cli.service_is_ready():
            return "not running"
        fut = cli.call_async(req)
        end = time.monotonic() + wait
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.02)
        return "ok" if fut.done() else "no answer"

    def _latch_estop(self, wait: float = 2.0) -> str:
        """Assert the software e-stop (safety_monitor/trigger_estop). "ok" only when the service answered success."""
        if not self.estop_trigger.wait_for_service(timeout_sec=0.5):
            return "not running"
        fut = self.estop_trigger.call_async(Trigger.Request())
        end = time.monotonic() + wait
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.02)
        if not fut.done():
            return "no answer"
        r = fut.result()
        return "ok" if r is not None and r.success else f"refused: {getattr(r, 'message', '')}"

    def _stop(self, _req, res):
        """Cancel everything that can move the base, zero it, then latch the e-stop (clearing it is not possible from here). Safe to call any number of times."""
        self.stopping_until = time.monotonic() + 2.0
        self.stop_pub.publish(Empty())                                           # the mission runner (dock, policy, undock)
        parts = {"mission": "sent"}
        parts["go_to_zone"] = self._call(self.goto_cancel, Trigger.Request(), 1.0)
        parts["nav_goal"] = self._call(self.nav_cancel, Trigger.Request(), 1.0)
        parts["nav2"] = self._call(self.nav2_cancel, CancelGoal.Request(), 1.0)      # an empty goal id + zero stamp cancels every Nav2 goal
        zero = Twist()
        end = time.monotonic() + 0.5
        while time.monotonic() < end:
            self.vel_pub.publish(zero)
            time.sleep(0.05)
        self.stop_pub.publish(Empty())
        res.success, res.message = stop_summary(parts, self._latch_estop())
        self.get_logger().warn(res.message)
        return res


def main() -> None:
    rclpy.init()
    node = Api()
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
