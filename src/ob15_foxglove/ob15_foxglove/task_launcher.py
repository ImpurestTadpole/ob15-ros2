"""ROS node: start a task (go to a zone, dock at its station, run the station's policy, undock) from Foxglove.

It does exactly what `ros2 run ob15_mission do_task ZONE` does: plan_task() builds and checks the graph (every problem is reported, nothing moves),
the graph is written to ~/ob15_missions/graphs and `mission_runner` runs it. Stopping is the existing /ob15/mission/stop. Started by the launch
file ONLY with tasks:=true. dry_run defaults to true. One task at a time; refused while a mission is running or the e-stop is latched.
Topics: /ob15/task/start (String JSON, in), /ob15/task/status and /ob15/task/list (latched JSON, out)."""

import json
import os
import subprocess
import threading
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Empty, String

from ob15_foxglove.task_logic import parse_request


class TaskLauncher(Node):
    def __init__(self) -> None:
        super().__init__("foxglove_task_launcher")
        for k, v in (("stations_file", "~/ob15_missions/stations.yaml"), ("policies_file", ""), ("graph_dir", "~/ob15_missions/graphs"),
                     ("log_dir", "~/ob15_missions"), ("mission_node_name", "ob15_mission_runner"), ("stop_wait_s", 20.0)):
            self.declare_parameter(k, v)
        g = lambda k: self.get_parameter(k).value  # noqa: E731
        self.stations_file = os.path.expanduser(str(g("stations_file")))
        self.policies_file = os.path.expanduser(str(g("policies_file"))) or self._share_policies()
        self.graph_dir, self.log_dir = Path(os.path.expanduser(str(g("graph_dir")))), Path(os.path.expanduser(str(g("log_dir"))))
        self.mission_node = str(g("mission_node_name"))
        self.estop: bool | None = None
        self.proc: subprocess.Popen | None = None
        self.busy = False
        self.stop_requested = False
        self.desc: dict = {}
        self.last: dict = {"state": "idle"}
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.status_pub = self.create_publisher(String, "/ob15/task/status", latched)
        self.list_pub = self.create_publisher(String, "/ob15/task/list", latched)
        self.stop_pub = self.create_publisher(Empty, "/ob15/mission/stop", 10)
        self.create_subscription(Bool, "/e_stop", lambda m: setattr(self, "estop", bool(m.data)), 10)
        self.create_subscription(String, "/ob15/task/start", self._on_start, 10)
        self.create_subscription(Empty, "/ob15/mission/stop", lambda _m: setattr(self, "stop_requested", True), 10)
        self._status("idle")
        threading.Thread(target=self._publish_list, daemon=True).start()
        self.get_logger().info("task launcher: /ob15/task/start -> plan_task -> mission_runner (dry_run defaults to true)")

    @staticmethod
    def _share_policies() -> str:
        try:
            from ament_index_python.packages import get_package_share_directory
            return os.path.join(get_package_share_directory("ob15_mission"), "config/policies.yaml")
        except Exception:
            return ""

    def _status(self, state: str, **kw) -> None:
        d = {"state": state, **self.desc, **kw}
        if state != "refused" or not self.busy:
            self.last = d
        self.status_pub.publish(String(data=json.dumps(d, default=str)))
        self.get_logger().info(f"task: {d}")

    def _publish_list(self) -> None:
        try:
            from ob15_mission.tasks import registry
            reg = registry(self.stations_file, policies_file=self.policies_file or None)
            self.list_pub.publish(String(data=json.dumps(reg, default=str)))
        except Exception as exc:
            self.list_pub.publish(String(data=json.dumps({"error": f"cannot list tasks: {type(exc).__name__}: {exc}"})))

    def _mission_running(self) -> bool:
        names = {n for n, _ns in self.get_node_names_and_namespaces()}
        return self.mission_node in names or (self.proc is not None and self.proc.poll() is None)

    def _on_start(self, m: String) -> None:
        if self.busy:
            d = {**self.last, "refused_request": "busy planning or running another request"}      # keep showing what is running
            return self.status_pub.publish(String(data=json.dumps(d, default=str)))
        self.busy = True
        threading.Thread(target=self._handle, args=(m.data,), daemon=True).start()

    def _handle(self, text: str) -> None:
        try:
            req, err = parse_request(text)
            self.desc = {"zone": req.get("zone", ""), "dry_run": req.get("dry_run", True)}
            if err:
                return self._status("refused", reason=err)
            from ob15_mission.tasks import plan_task
            self._status("planning")
            plan = plan_task(req["zone"], station=req.get("station"), policy=req.get("policy"), task_text=req.get("task"),
                             duration_s=req.get("duration_s"), return_to=req.get("return_to"), relocalize=req["relocalize"],
                             undock=req["undock"], align=req["align"], stations_file=self.stations_file,
                             policies_file=self.policies_file or None)
            self.desc.update({"station": plan.station, "policy": plan.policy, "task": plan.task_text, "duration_s": plan.duration_s})
            steps = [f"{s['id']} ({s['backend']})" for s in plan.to_dict()["steps"]]
            if not plan.ok:
                return self._status("refused", reason="; ".join(plan.reasons), notes=plan.notes)
            if req["dry_run"]:
                return self._status("planned", steps=steps, notes=plan.notes, hint="PLAN ONLY: nothing moved. Send the same request with \"dry_run\": false to run it.")
            if self.estop is None or self.estop:
                return self._status("refused", reason="e-stop is latched (or its state is unknown): clear it first", steps=steps)
            if self._mission_running():
                return self._status("refused", reason="a mission is already running: stop it first (STOP MISSION)", steps=steps)
            self.graph_dir.mkdir(parents=True, exist_ok=True)
            path = self.graph_dir / f"{plan.graph['name']}.json"
            path.write_text(json.dumps(plan.graph, indent=2))
            cmd = ["ros2", "run", "ob15_mission", "mission_runner", "--ros-args", "-p", f"mission:={path}",
                   "-p", f"policies_file:={self.policies_file}", "-p", f"stations_file:={self.stations_file}"]
            self.log_dir.mkdir(parents=True, exist_ok=True)
            log = open(self.log_dir / f"foxglove_task_{plan.graph['name']}.log", "ab")
            self.stop_requested = False
            # a new session: a Ctrl-C / relaunch of the bridge must not kill a mission in the middle of a policy run (see destroy_node)
            self.proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            self._status("running", steps=steps, pid=self.proc.pid, log=str(log.name))
            code = self.proc.wait()
            state = "stopped" if self.stop_requested else "succeeded" if code == 0 else "failed"
            self._status(state, exit_code=code, hint="details: /ob15/mission/events and the log file")
        except Exception as exc:
            self._status("refused", reason=f"{type(exc).__name__}: {exc}")
        finally:
            self.busy = False
            self._publish_list()

    def destroy_node(self):
        """The bridge is being stopped: ask a running mission to stop and give it time to hand the robot back, never kill it."""
        p = self.proc
        if p is not None and p.poll() is None:
            self.get_logger().warn("shutting down with a task running: publishing /ob15/mission/stop and waiting for it to hand the robot back")
            end = time.monotonic() + float(self.get_parameter("stop_wait_s").value)
            while p.poll() is None and time.monotonic() < end:
                self.stop_pub.publish(Empty())
                time.sleep(0.5)
        return super().destroy_node()


def main() -> None:
    rclpy.init()
    node = TaskLauncher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
