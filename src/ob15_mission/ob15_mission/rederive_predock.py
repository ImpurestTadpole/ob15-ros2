"""Re-derive a station's predock pose on the CURRENT map (after re-mapping, or on a new map).

Stand the robot at the station's predock spot (or anywhere the table is in view), run `measure_only` for the station, then:

    ros2 run ob15_mission rederive_predock packing --rel -0.579 0.045 1.7      # rel = the measure's (x m, y m, yaw deg) in the target frame

It reads the robot's pose in the map (AMCL), computes  target = P_map o inverse(rel)  and  predock = target o predock_offset,
writes them into stations.yaml (tagged with the map) and updates the station's predock waypoint if it names one.
`--dry-run` only prints.
"""

from __future__ import annotations

import argparse
import math
import time

from ob15_mission.landmarks import rederive_predock
from ob15_mission.mapid import LIVE, fetch_current_map_id
from ob15_mission.save_waypoint import DEFAULT_FILE as WAYPOINTS_FILE
from ob15_mission.station import DEFAULT_FILE as STATIONS_FILE


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("name")
    ap.add_argument("--rel", nargs=3, type=float, metavar=("X", "Y", "YAW_DEG"), required=True)
    ap.add_argument("--stations", default=STATIONS_FILE)
    ap.add_argument("--waypoints", default=WAYPOINTS_FILE)
    ap.add_argument("--dry-run", action="store_true")
    a, _ = ap.parse_known_args()
    import rclpy
    from rclpy.duration import Duration
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener
    rclpy.init()
    node = rclpy.create_node("ob15_rederive_predock")
    buf = Buffer()
    TransformListener(buf, node)
    tf, t0 = None, time.monotonic()
    while tf is None and time.monotonic() - t0 < 5.0:
        rclpy.spin_once(node, timeout_sec=0.1)
        try:
            tf = buf.lookup_transform("map", "base_link", Time(), Duration(seconds=0.1)).transform
        except Exception:
            tf = None
    mid = fetch_current_map_id(node, spin=True)
    node.destroy_node()
    rclpy.try_shutdown()
    if tf is None:
        raise SystemExit("no map -> base_link transform: is AMCL / SLAM running and localized?")
    if not mid or mid == LIVE:
        print("warning: no saved map is loaded; the predock will be tagged 'live' (re-tag it after saving the map)")
        mid = LIVE
    q = tf.rotation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    out = rederive_predock(a.stations, a.name, (tf.translation.x, tf.translation.y, yaw), (a.rel[0], a.rel[1], math.radians(a.rel[2])),
                           mid, a.waypoints, a.dry_run)
    t, p = out["target"], out["predock"]
    print(f"{a.name}: target in map ({t[0]:+.3f}, {t[1]:+.3f}, {math.degrees(t[2]):+.1f} deg); predock ({p[0]:+.3f}, {p[1]:+.3f}, {math.degrees(p[2]):+.1f} deg) on {mid}"
          + (" [dry run: nothing written]" if a.dry_run else " -> written"))


if __name__ == "__main__":
    main()
