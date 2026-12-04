"""Save the robot's current map pose as a named waypoint.

    ros2 run ob15_mission save_waypoint packing_station
    ros2 run ob15_mission save_waypoint shelf --file ~/ob15_missions/waypoints.yaml --note "facing shelf"
    ros2 run ob15_mission save_waypoint --list

Drive (teleop or Nav2) to the spot where the policy should start, face the work area, then run
this. Poses are in the ``map`` frame: they only stay valid with the same saved map (AMCL /
localize mode, or the same slam_toolbox session).
"""

from __future__ import annotations

import argparse
import math
import os
import time

DEFAULT_FILE = os.path.expanduser("~/ob15_missions/waypoints.yaml")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("name", nargs="?")
    ap.add_argument("--file", default=DEFAULT_FILE)
    ap.add_argument("--frame", default="map")
    ap.add_argument("--note", default="")
    ap.add_argument("--list", action="store_true")
    a, _ros = ap.parse_known_args()

    from ob15_mission.waypoints import NavPose, load_waypoints, upsert_waypoint
    if a.list or not a.name:
        wps = load_waypoints(a.file)
        print(f"{a.file}: {len(wps)} waypoint(s)")
        for w in wps.values():
            print(f"  {w.name:24s} x={w.x:+.3f} y={w.y:+.3f} yaw={math.degrees(w.yaw):+.1f} deg  [{w.frame_id}] map={w.map_id or '(untagged)'}")
        if not a.name:
            return

    import rclpy
    from rclpy.duration import Duration
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener
    rclpy.init()
    node = rclpy.create_node("ob15_save_waypoint")
    buf = Buffer()
    TransformListener(buf, node)
    t0 = time.monotonic()
    tf = None
    while time.monotonic() - t0 < 5.0 and tf is None:
        rclpy.spin_once(node, timeout_sec=0.1)
        try:
            tf = buf.lookup_transform(a.frame, "base_link", Time(), Duration(seconds=0.1)).transform
        except Exception:
            tf = None
    if tf is None:
        raise SystemExit(f"No {a.frame} -> base_link transform. Is nav_bringup (SLAM or AMCL) running?")
    q = tf.rotation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    from ob15_mission.mapid import fetch_current_map_id
    mid = fetch_current_map_id(node, spin=True) or ""
    pose = NavPose(a.name, tf.translation.x, tf.translation.y, yaw, a.frame, mid)
    upsert_waypoint(a.file, pose, a.note)
    print(f"saved {a.name}: x={pose.x:+.3f} y={pose.y:+.3f} yaw={math.degrees(yaw):+.1f} deg on map {mid or '(unknown: not tagged)'} -> {a.file}")
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
