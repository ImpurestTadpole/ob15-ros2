"""Stamp waypoints and station predock poses with the map they belong to.

    ros2 run ob15_mission tag_map --dry-run                 # untagged entries -> the map that is loaded now (shows what it would do)
    ros2 run ob15_mission tag_map                           # do it (only for entries you have checked belong to this map)
    ros2 run ob15_mission tag_map --from live --to ~/maps/workroom_v1.yaml   # a SLAM session was saved as that map
    ros2 run ob15_mission tag_map --from any --to ~/maps/workroom_v1.yaml    # re-bind everything (you checked it is the same place)
"""

from __future__ import annotations

import argparse
import os

from ob15_mission.landmarks import retag
from ob15_mission.mapid import map_id
from ob15_mission.station import DEFAULT_FILE as STATIONS_FILE
from ob15_mission.save_waypoint import DEFAULT_FILE as WAYPOINTS_FILE


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--to", help="map yaml the entries belong to (default: the map the running stack uses)")
    ap.add_argument("--from", dest="src", choices=("live", "any"), default=None, help="which entries to re-tag (default: untagged only)")
    ap.add_argument("--waypoints", default=WAYPOINTS_FILE)
    ap.add_argument("--stations", default=STATIONS_FILE)
    ap.add_argument("--dry-run", action="store_true")
    a, _ = ap.parse_known_args()
    if a.to:
        new = map_id(os.path.expanduser(a.to))
    else:
        import rclpy
        from ob15_mission.mapid import LIVE, fetch_current_map_id
        rclpy.init()
        node = rclpy.create_node("ob15_tag_map")
        new = fetch_current_map_id(node, spin=True)
        node.destroy_node()
        rclpy.try_shutdown()
        if not new or new == LIVE:
            raise SystemExit("no saved map is loaded (is the stack in localize mode?): pass --to <map.yaml>")
    changes = retag(a.waypoints, a.stations, new, a.src, a.dry_run)
    print(f"map id: {new}")
    print("\n".join(("would change: " if a.dry_run else "changed: ") + c for c in changes) or "nothing to change")


if __name__ == "__main__":
    main()
