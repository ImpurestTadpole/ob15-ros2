"""Isolation for tests that start REAL nodes (rclpy). RULE for every package: a node test must not be able to reach the live robot, even by accident.

2026-12-04: running the node tests on the Jetson made the live /e_stop flap for ~8 s and left the real safety_monitor latched, because the test nodes had the
live nodes' names and topics. Three independent layers, all used here:
  1. own DDS island: ROS_LOCALHOST_ONLY=1 and a ROS_DOMAIN_ID that is FORCED (never setdefault: `source setup.bash` leaves 0);
  2. own names: every node lives in a unique namespace (/ostest_<pid>_<n>), so its `~/` services (set_estop, trigger_estop, reset_estop...) can never be the live
     /safety_monitor/* ones, and every topic is a parameter / name inside that namespace (/ostest_.../e_stop), never the live /e_stop or /cmd_vel;
  3. a guard: refuse to run when the graph already shows a node called safety_monitor, cmd_vel_limiter or anything that is not ours.
Harness notes: (a) `ros2 node list` (or any ros2cli command) on the test domain leaves a ros2cli daemon in the graph and the guard then, correctly, refuses: run `ros2 daemon stop`
(or use `--no-daemon`). (b) robot_safety and ob15_description each carry their own copy of this module (different helpers): run each package's tests in its OWN pytest call,
not both directories in one (the second import finds the first module and fails with "no attribute ...").
"""
from __future__ import annotations

import itertools
import os
import time

_counter = itertools.count()
LIVE_NAMES = ("safety_monitor", "cmd_vel_limiter", "kiwi_drive_node")


def force_env(domain: int) -> None:
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    os.environ["ROS_DOMAIN_ID"] = str(domain)


def new_namespace() -> str:
    return f"/ostest_{os.getpid()}_{next(_counter)}"


def topic(ns: str, name: str) -> str:
    return f"{ns}/{name.lstrip('/')}"


def refuse_if_live_graph(rclpy, ns: str, wait_s: float = 1.0) -> None:
    """Fail loudly if anything that is not one of ours is on this domain (the live robot, another test run)."""
    probe = rclpy.create_node("probe", namespace=ns)
    try:
        end = time.monotonic() + wait_s
        while time.monotonic() < end:
            rclpy.spin_once(probe, timeout_sec=0.05)
        others = [(n, s) for n, s in probe.get_node_names_and_namespaces() if not s.startswith("/ostest_") and n != "probe" or n in LIVE_NAMES and not s.startswith("/ostest_")]
        if others:
            raise RuntimeError(f"REFUSING to run a node test: the ROS graph on domain {os.environ.get('ROS_DOMAIN_ID')} is not empty ({others}). "
                               "A test must never share a graph with the live robot.")
    finally:
        probe.destroy_node()
