"""Isolation for tests that start REAL or FAKE ROS nodes (same rules as robot_safety/test/_ros_isolation.py; every package's node tests follow them).

2026-12-04: a node test reached the live robot (the live /e_stop flapped and the real safety_monitor ended latched) because test nodes had the live nodes' names
and topics. Layers: (1) own DDS island: LOCALHOST_ONLY + a FORCED ROS_DOMAIN_ID; (2) own names: every test node lives in a unique namespace and every ABSOLUTE
topic/service it uses is remapped into that namespace (remap_args); (3) a guard that refuses to run when the graph already shows a non-test node.
"""
from __future__ import annotations

import itertools
import os
import time

_counter = itertools.count()


def force_env(domain: int) -> None:
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    os.environ["ROS_DOMAIN_ID"] = str(domain)


def new_namespace() -> str:
    return f"/ostest_{os.getpid()}_{next(_counter)}"


def remap_args(ns: str, names) -> list[str]:
    """--ros-args remaps that move each absolute topic/service name under the test namespace."""
    out = ["--ros-args"]
    for n in names:
        out += ["-r", f"{n}:={ns}{n}"]
    return out


def refuse_if_live_graph(rclpy, ns: str, wait_s: float = 1.0) -> None:
    """Fail loudly if anything that is not ours is on this domain (the live robot, another test run)."""
    probe = rclpy.create_node("probe", namespace=ns)
    try:
        end = time.monotonic() + wait_s
        while time.monotonic() < end:
            rclpy.spin_once(probe, timeout_sec=0.05)
        others = [(n, s) for n, s in probe.get_node_names_and_namespaces() if n != "probe" and not s.startswith("/ostest_")]
        if others:
            raise RuntimeError(f"REFUSING to run a node test: the ROS graph on domain {os.environ.get('ROS_DOMAIN_ID')} is not empty ({others}). "
                               "A test must never share a graph with the live robot.")
    finally:
        probe.destroy_node()
