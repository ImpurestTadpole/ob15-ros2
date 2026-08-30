#!/usr/bin/env python3
"""
Follow a sequence of poses in the map frame via Nav2's FollowWaypoints action.

Requires Nav2 running (e.g. ros2 launch bob_1 navigation.launch.py map_mode:=slam).
Start robot bringup + lidar first so slam_toolbox publishes map→odom before launching Nav2.

Usage:
  ros2 run bob_1 nav2_follow_waypoints.py --file ~/my_waypoints.txt

  Waypoint file: one pose per line —   x_m  y_m  yaw_rad   (# comments ok)

Edit DEFAULT_WAYPOINTS below for a quick test without a file.
"""

from __future__ import annotations

import argparse
import math
import sys
from typing import Iterable

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator


# Demo poses in map frame (metres, radians yaw).
DEFAULT_WAYPOINTS: list[tuple[float, float, float]] = [
    (1.0, 0.0, 0.0),
    (2.0, 0.5, math.pi / 2),
]


def load_waypoints(path: str) -> list[tuple[float, float, float]]:
    out: list[tuple[float, float, float]] = []
    with open(path, "r", encoding="utf-8") as f:
        for line in f:
            line = line.split("#", 1)[0].strip()
            if not line:
                continue
            parts = line.replace(",", " ").split()
            if len(parts) != 3:
                raise ValueError(f"Need three numbers per line (x y yaw_rad): {line!r}")
            out.append((float(parts[0]), float(parts[1]), float(parts[2])))
    return out


def make_pose(nav: BasicNavigator, x: float, y: float, yaw: float) -> PoseStamped:
    p = PoseStamped()
    p.header.frame_id = "map"
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x = x
    p.pose.position.y = y
    p.pose.position.z = 0.0
    half = yaw * 0.5
    p.pose.orientation.x = 0.0
    p.pose.orientation.y = 0.0
    p.pose.orientation.z = math.sin(half)
    p.pose.orientation.w = math.cos(half)
    return p


def wait_follow_waypoints_ready(nav: BasicNavigator) -> None:
    """Do not use waitUntilNav2Active() — it waits for AMCL, which SLAM mode does not run."""
    nav.get_logger().info("Waiting for action server follow_waypoints...")
    while not nav.follow_waypoints_client.wait_for_server(timeout_sec=2.0):
        nav.get_logger().info("Still waiting for Nav2 FollowWaypoints...")


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Nav2 sequential waypoints (map frame)")
    ap.add_argument(
        "--file",
        "-f",
        metavar="PATH",
        help="Text file: each line is  x y yaw_rad",
    )
    args = ap.parse_args(argv)

    waypoints: Iterable[tuple[float, float, float]]
    if args.file:
        waypoints = load_waypoints(args.file)
    else:
        waypoints = DEFAULT_WAYPOINTS

    poses_list = list(waypoints)
    if not poses_list:
        print("No waypoints.", file=sys.stderr)
        return 1

    rclpy.init()
    nav = BasicNavigator()
    wait_follow_waypoints_ready(nav)

    poses = [make_pose(nav, x, y, yaw) for x, y, yaw in poses_list]
    ok = nav.followWaypoints(poses)
    if not ok:
        print("followWaypoints goal was rejected.", file=sys.stderr)
        rclpy.shutdown()
        return 2

    while not nav.isTaskComplete():
        fb = nav.getFeedback()
        if fb is not None:
            idx = fb.current_waypoint + 1
            print(f"\rWaypoint {idx} / {len(poses_list)}", end="", flush=True)
    print()

    result = nav.getResult()
    print("Result:", result)
    nav.destroy_node()
    rclpy.shutdown()
    return 0 if result.name == "SUCCEEDED" else 3


if __name__ == "__main__":
    raise SystemExit(main())
