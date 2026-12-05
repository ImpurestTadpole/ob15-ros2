"""Test-suite guard (same file in ob15_description, ob15_mission and robot_web_ui): no test may start rclpy on the live robot's graph.

2026-12-04: a node test reached the live robot (the live /e_stop flapped, the real safety_monitor ended latched). rclpy.init is wrapped here so that a test that
did not force LOCALHOST_ONLY=1 and a private ROS_DOMAIN_ID (not unset, not 0 = the robot's) fails immediately, before any node exists. Node names and topics
are isolated per test (see _ros_isolation.py where a test creates fakes with real names).
"""
import os

try:
    import rclpy
except ImportError:           # pure-Python test runs
    rclpy = None

if rclpy is not None and not getattr(rclpy.init, "_ob15_guarded", False):
    _real_init = rclpy.init

    def _guarded_init(*args, **kwargs):
        domain = os.environ.get("ROS_DOMAIN_ID", "")
        if os.environ.get("ROS_LOCALHOST_ONLY") != "1" or domain in ("", "0"):
            raise RuntimeError(
                f"REFUSING rclpy.init in a test: ROS_LOCALHOST_ONLY={os.environ.get('ROS_LOCALHOST_ONLY')!r}, ROS_DOMAIN_ID={domain!r}. "
                "Node tests must force LOCALHOST_ONLY=1 and a private, non-zero domain so they can never reach the live robot.")
        return _real_init(*args, **kwargs)

    _guarded_init._ob15_guarded = True
    rclpy.init = _guarded_init
