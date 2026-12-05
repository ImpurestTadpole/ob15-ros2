#!/usr/bin/env python3
"""PASSIVE e-stop latency probe: records what moves after /e_stop turns true, and reports how long each part of the robot took to stop.

It never publishes, never calls a service and never touches the e-stop: a person (at the physical e-stop) asserts the software e-stop while the
robot does the thing under test (a Nav2 goal, a dock, a policy run). The probe only listens:
    /e_stop (Bool), /cmd_vel (Twist, the limiter's output), /odom (base speed), /joint_states (arm / head / lift speed from successive positions).

Run (any shell with the workspace sourced; use the live domain, it only listens):
    python3 estop_probe.py --seconds 60 --out /tmp/estop_probe.json
    ... start the task, then assert the e-stop (ros2 service call /safety_monitor/set_estop std_srvs/srv/SetBool "{data: true}") ...
Prints one line per channel: ms from the /e_stop edge until the channel was still, or "NEVER (still moving at the end)". A channel that does not move at all
before the edge is reported as "was not moving" (nothing to stop). `analyze()` is pure and tested.

2026-12-04 finding behind this tool: during a policy run the base and arms are driven on the motor bus by lerobot-rollout, outside the ROS chain; the code has no
/e_stop check in that path (mission_node.run_policy, ob15_client). This probe measures what actually happens.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from typing import Any, Iterable

# thresholds: below these a channel counts as still
STILL = {"cmd_vel": 0.005, "odom": 0.01, "joints": 0.02}        # m/s and rad/s (cmd_vel: max of |vx|,|vy|, |wz|*0.3)
HOLD_S = 0.3                                                     # must stay still this long
LIMITER_BUDGET_MS = 100.0                                        # the plan's requirement: /e_stop true zeroes /cmd_vel within 100 ms


def analyze(events: Iterable[tuple[float, str, float]], still: dict[str, float] | None = None, hold_s: float = HOLD_S) -> dict[str, Any]:
    """events: (t_seconds, channel, speed) with channel in cmd_vel | odom | joints | e_stop (speed 1.0 = true, 0.0 = false). Returns per-channel stop latencies."""
    still = {**STILL, **(still or {})}
    ev = sorted(events)
    edge = next((t for t, ch, v in ev if ch == "e_stop" and v >= 0.5), None)
    if edge is None:
        return {"edge": None, "verdict": "no /e_stop true edge recorded", "channels": {}}
    out: dict[str, Any] = {"edge": edge, "channels": {}}
    for ch in ("cmd_vel", "odom", "joints"):
        series = [(t, v) for t, c, v in ev if c == ch]
        before = [v for t, v in series if t < edge and edge - t <= 1.0]
        after = [(t, v) for t, v in series if t >= edge]
        if not after:
            out["channels"][ch] = {"status": "no data after the edge"}
            continue
        if before and max(before) < still[ch]:
            out["channels"][ch] = {"status": "was not moving", "max_before": round(max(before), 4)}
            continue
        stopped_at = None
        run_start = None
        for t, v in after:
            if v < still[ch]:
                run_start = t if run_start is None else run_start
                if t - run_start >= hold_s and stopped_at is None:
                    stopped_at = run_start
            else:
                run_start = None
                stopped_at = None
        if stopped_at is None:
            out["channels"][ch] = {"status": "NEVER", "last_speed": round(after[-1][1], 4), "max_before": round(max(before), 4) if before else None}
        else:
            out["channels"][ch] = {"status": "stopped", "ms": round((stopped_at - edge) * 1000.0, 1), "max_before": round(max(before), 4) if before else None}
    lim = out["channels"].get("cmd_vel", {})
    out["limiter_within_budget"] = lim.get("status") == "stopped" and lim["ms"] <= LIMITER_BUDGET_MS
    never = [c for c, r in out["channels"].items() if r.get("status") == "NEVER"]
    out["verdict"] = ("e-stop did NOT stop: " + ", ".join(never)) if never else "everything that moved stopped"
    return out


def _ros_record(seconds: float) -> list[tuple[float, str, float]]:
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Bool

    rclpy.init()
    node = rclpy.create_node("ob15_estop_probe")
    ev: list[tuple[float, str, float]] = []
    t0 = time.monotonic()
    last_js: dict[str, tuple[float, float]] = {}

    def now() -> float:
        return time.monotonic() - t0

    node.create_subscription(Bool, "/e_stop", lambda m: ev.append((now(), "e_stop", 1.0 if m.data else 0.0)), 10)
    node.create_subscription(Twist, "/cmd_vel", lambda m: ev.append((now(), "cmd_vel", max(abs(m.linear.x), abs(m.linear.y), abs(m.angular.z) * 0.3))), 10)
    node.create_subscription(Odometry, "/odom", lambda m: ev.append((now(), "odom", max(math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y),
                                                                                       abs(m.twist.twist.angular.z) * 0.3))), 10)

    def on_js(m: JointState) -> None:
        t = now()
        fastest = 0.0
        for n, p in zip(m.name, m.position):
            if n in last_js and t > last_js[n][0]:
                fastest = max(fastest, abs(p - last_js[n][1]) / (t - last_js[n][0]))
            last_js[n] = (t, p)
        ev.append((t, "joints", fastest))

    node.create_subscription(JointState, "/joint_states", on_js, 10)
    end = t0 + seconds
    try:
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
    return ev


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--seconds", type=float, default=60.0)
    ap.add_argument("--out", default="")
    a = ap.parse_args()
    ev = _ros_record(a.seconds)
    res = analyze(ev)
    for ch, r in res["channels"].items():
        print(f"{ch:8s} {r}")
    print("limiter within 100 ms:", res.get("limiter_within_budget"), "|", res["verdict"])
    if a.out:
        with open(a.out, "w") as f:
            json.dump({"result": res, "events": ev}, f)
    return 0 if res["verdict"] == "everything that moved stopped" else 1


if __name__ == "__main__":
    sys.exit(main())
