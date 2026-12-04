"""Teach a station by demonstration: save what the robot sees from the policy's recording pose.

    # 1. place the robot BY HAND at the exact pose the policy was recorded from (arms as in the recording), then:
    ros2 run ob15_mission teach_station packing --region packing_zone --policy-profile blockpass
    # 2. place the robot ~0.7 m straight back from there (nav2's predock; same heading) and:
    ros2 run ob15_mission teach_station packing --predock --back 0.70 [--predock-waypoint packing_predock]
    ros2 run ob15_mission teach_station --list

Nothing moves: it only listens (lidar /scan, the self-filtered depth cloud, TF). Step 1 averages >= 20 frames,
refuses a scene that is noisy, has no tabletop, or is degenerate (a wall/flat edge alone cannot fix the lateral
position), and saves the signature (lidar legs and edge, depth table-band edges + tabletop height, expected
occupancy under the footprint/arms) next to stations.yaml. Step 2 saves the predock signature and the predock
pose relative to the target; if the target signature can localise it, the measured offset is cross-checked
against --back and the larger disagreement is reported. The predock pose in the map (TF map->base_link) is stored
too when available, so nav2 can be sent to it.
"""

from __future__ import annotations

import argparse
import math
import os
import time

import numpy as np

DEFAULT_CLOUD = "/camera/camera/depth/color/points_self_filtered"


def collect(node, n: int, timeout: float):
    """n (lidar xy, depth xyz) frames in base_link, one per new cloud."""
    import rclpy
    from rclpy.duration import Duration
    from rclpy.time import Time
    from sensor_msgs_py import point_cloud2
    from ob15_mission.shape_match import quat_to_rot, scan_to_xy

    frames, last, t_end = [], None, time.monotonic() + timeout
    while len(frames) < n and time.monotonic() < t_end:
        rclpy.spin_once(node, timeout_sec=0.1)
        cloud, scan = node.cloud, node.scan
        if cloud is None or scan is None or cloud is last:
            continue
        last = cloud
        try:
            tc = node.tf.lookup_transform("base_link", cloud.header.frame_id, Time(), Duration(seconds=0.3)).transform
            ts = node.tf.lookup_transform("base_link", scan.header.frame_id, Time(), Duration(seconds=0.3)).transform
        except Exception:
            continue
        q = tc.rotation
        pts = point_cloud2.read_points_numpy(cloud, field_names=("x", "y", "z"), skip_nans=True)
        pb = pts @ quat_to_rot(q.x, q.y, q.z, q.w).T + np.array([tc.translation.x, tc.translation.y, tc.translation.z])
        pb = pb[(pb[:, 2] >= 0.05) & (pb[:, 2] <= 1.6) & (pb[:, 0] >= -0.3) & (np.hypot(pb[:, 0], pb[:, 1]) <= 2.6)]
        if len(pb) > 20000:
            pb = pb[:: int(math.ceil(len(pb) / 20000))]
        r = ts.rotation
        syaw = math.atan2(2 * (r.w * r.z + r.x * r.y), 1 - 2 * (r.y * r.y + r.z * r.z))
        lid = scan_to_xy(scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max,
                         ts.translation.x, ts.translation.y, syaw)
        frames.append((lid, pb))
        print(f"\r  frame {len(frames)}/{n}", end="", flush=True)
    print()
    return frames


def main() -> None:
    from ob15_mission.station import DEFAULT_FILE, load_stations, upsert_station

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("name", nargs="?")
    ap.add_argument("--file", default=DEFAULT_FILE, help="stations.yaml (signatures go in <dir>/stations/)")
    ap.add_argument("--predock", action="store_true", help="teach the predock signature (robot ~--back m behind the target)")
    ap.add_argument("--back", type=float, default=0.70, help="how far straight back from the target the predock pose is (m)")
    ap.add_argument("--predock-waypoint", default=None, help="name of the nav2 waypoint (waypoints.yaml) for the predock pose")
    ap.add_argument("--region", default=None)
    ap.add_argument("--policy-profile", default=None)
    ap.add_argument("--tol-xy", type=float, default=None, help="target tolerance, m (default 0.02)")
    ap.add_argument("--tol-yaw", type=float, default=None, help="target tolerance, deg (default 2)")
    ap.add_argument("--frames", type=int, default=30)
    ap.add_argument("--cloud-topic", default=DEFAULT_CLOUD)
    ap.add_argument("--list", action="store_true")
    a, _ros = ap.parse_known_args()

    if a.list or not a.name:
        sts = load_stations(a.file)
        print(f"{a.file}: {len(sts)} station(s)")
        for st in sts.values():
            print(f"  {st.name:20s} region={st.region or '-':14s} signature={'yes' if st.signature else 'NO '} "
                  f"predock={'yes' if st.predock_signature else 'NO '} profile={st.policy_profile or '-'} "
                  f"tol={st.tol_xy_m*1000:.0f}mm/{st.tol_yaw_deg:.0f}deg")
        if not a.name:
            return

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan, PointCloud2
    from tf2_ros import Buffer, TransformListener
    from ob15_mission.shape_match import ShapeConfig, build_signature, localize
    from ob15_mission.station import resolve_station

    rclpy.init()
    node = Node("ob15_teach_station")
    node.cloud = node.scan = None
    node.js = {}

    def _on_js(m):
        t = time.monotonic()
        for n_, p_ in zip(m.name, m.position):
            node.js[n_] = (p_, t)
    from sensor_msgs.msg import JointState
    node.create_subscription(JointState, "/joint_states", _on_js, 20)
    node.create_subscription(PointCloud2, a.cloud_topic, lambda m: setattr(node, "cloud", m), qos_profile_sensor_data)
    node.create_subscription(LaserScan, "/scan", lambda m: setattr(node, "scan", m), qos_profile_sensor_data)
    node.tf = Buffer()
    TransformListener(node.tf, node)
    print(f"teaching station {a.name!r} ({'predock' if a.predock else 'target'}): robot must be standing still...")
    frames = collect(node, a.frames, 30.0)
    cfg = ShapeConfig()
    if len(frames) < cfg.min_frames:
        raise SystemExit(f"only {len(frames)} frames in 30 s; are /scan and {a.cloud_topic} publishing?")
    sig, rep = build_signature([f[0] for f in frames], [f[1] for f in frames], cfg)
    print("  " + ", ".join(f"{k}={v}" for k, v in rep.stats.items()))
    if sig is None:
        print("NOT SAVED:")
        for p in rep.problems:
            print("  -", p)
        raise SystemExit(1)

    from ob15_mission.view_check import compare_head, head_from_js, taught_head
    for _ in range(20):                                       # the head joints are published a few Hz: allow a moment
        if all(j in head_from_js(node.js, time.monotonic()) for j in ("head_pan_joint", "head_tilt_joint")):
            break
        rclpy.spin_once(node, timeout_sec=0.1)
    head = head_from_js(node.js, time.monotonic())
    if "head_tilt_joint" in head:
        print(f"  head at teach time: tilt {math.degrees(head['head_tilt_joint']):+.1f} deg, pan {math.degrees(head.get('head_pan_joint', 0.0)):+.1f} deg"
              f", gantry_axis {head.get('gantry_axis', 'n/a')}  (the dock refuses to start when the head is off by more than 1.5 deg)")
        sig.meta["head"] = head
    else:
        print("  WARNING: no head joint feedback on /joint_states: the head angle was NOT recorded with this signature")
    base = os.path.dirname(os.path.expanduser(a.file))
    rel = f"stations/{a.name}{'_predock' if a.predock else ''}.npz"
    sig.save(os.path.join(base, rel))
    taught = {"time": time.strftime("%Y-%m-%d %H:%M:%S"), **{k: v for k, v in rep.stats.items()}}
    if not a.predock:
        had_predock = bool(load_stations(a.file).get(a.name) and load_stations(a.file)[a.name].predock_signature)
        upsert_station(a.file, a.name, region=a.region, policy_profile=a.policy_profile, signature=rel,
                       target={"x": 0.0, "y": 0.0, "yaw_deg": 0.0, "taught": True},
                       tolerance={"xy_m": a.tol_xy if a.tol_xy is not None else 0.02,
                                  "yaw_deg": a.tol_yaw if a.tol_yaw is not None else 2.0},
                       checks={"see_table_at_predock": True, "table_z_m": round(sig.table_z, 3)}, taught=taught, head=head or None)
        print(f"saved target signature -> {os.path.join(base, rel)}  (tabletop {sig.table_z:.3f} m, "
              f"{len(sig.lidar)} lidar + {len(sig.depth2d)} depth points, {len(sig.occ)} occupied voxels)")
        try:
            from ob15_mission.map_pose import wait_pose
            from ob15_mission.mapid import fetch_current_map_id
            here = wait_pose(node, node.tf, "map")
            mid = fetch_current_map_id(node, spin=True) if here is not None else None
            if here is not None and mid:
                upsert_station(a.file, a.name, target_map={"x": round(here[0], 3), "y": round(here[1], 3),
                                                            "yaw_deg": round(math.degrees(here[2]), 1), "frame_id": "map",
                                                            "map_id": mid, "source": "teach (AMCL pose when taught)"})
                print(f"recorded the target's map pose ({here[0]:+.3f}, {here[1]:+.3f}, {math.degrees(here[2]):+.1f} deg) on {mid}: "
                      f"the predock teach cross-checks against it. (AUTO-LOCALIZE first for a good pose.)")
            else:
                print("no map pose / map id: the target's map pose was NOT recorded (SET STATION FROM HERE writes it later)")
        except Exception as exc:
            print(f"target map pose not recorded ({exc})")
        if had_predock:
            print(f"  WARNING: {a.name!r} already has a predock signature + offset, taught against the OLD target. The offset between the two is now "
                  f"stale (a new hand placement shifts it by centimetres): re-teach the predock now.")
        print("next: put the robot ~0.7 m straight back and run:  teach_station " + a.name + " --predock --back 0.70")
        return

    fields = {"predock_signature": rel, "predock_offset": {"x": -abs(a.back), "y": 0.0, "yaw_deg": 0.0}}
    fields["predock_taught"] = {"time": time.strftime("%Y-%m-%d %H:%M:%S")}
    if head:
        fields["predock_head"] = head
    st = None
    try:
        st = resolve_station(a.name, a.file)
        tsig = st.load_signature(False)
        okh, msgh, _inf = compare_head(taught_head(st.head, tsig.meta), head)
        print(f"head check against the target signature: {msgh}" if okh else f"  WARNING: {msgh}: the two signatures were taught from different views")
        frames_ = frames[len(frames) // 2:]
        fx = [localize(f[0], f[1], tsig, (-abs(a.back), 0.0, 0.0), cfg, search=True) for f in frames_]
        good = [f for f in fx if f.reliable]
        if len(good) >= max(3, len(fx) // 2):
            m = (float(np.median([f.pose[0] for f in good])), float(np.median([f.pose[1] for f in good])),
                 float(np.median([f.pose[2] for f in good])))
            print(f"cross-check: the target signature places this pose at ({m[0]:+.3f}, {m[1]:+.3f}) m, "
                  f"{math.degrees(m[2]):+.1f} deg (you said {-abs(a.back):+.3f}, 0, 0)")
            if abs(m[0] + abs(a.back)) > 0.05 or abs(m[1]) > 0.05 or abs(math.degrees(m[2])) > 3:
                print("  WARNING: that differs by > 5 cm / 3 deg from --back: was the robot straight behind the target?")
            fields["predock_offset"] = {"x": round(m[0], 3), "y": round(m[1], 3), "yaw_deg": round(math.degrees(m[2]), 1)}
            print("  using the MEASURED offset")
        else:
            print("cross-check skipped: the target signature cannot localise from here "
                  f"({len(good)}/{len(fx)} reliable); using --back {a.back} (straight back, same heading)")
    except Exception as exc:
        print(f"cross-check skipped ({exc}); using --back {a.back}")
    try:
        from ob15_mission.map_pose import wait_pose
        here = wait_pose(node, node.tf, "map")
        pre = {}
        if here is not None:
            pre.update({"x": round(here[0], 3), "y": round(here[1], 3),
                        "yaw_deg": round(math.degrees(here[2]), 1), "frame_id": "map"})
            from ob15_mission.mapid import fetch_current_map_id
            mid = fetch_current_map_id(node, spin=True)
            if mid:
                pre["map_id"] = mid
        if a.predock_waypoint:
            pre["waypoint"] = a.predock_waypoint
        if pre:
            fields["predock"] = pre
            tm = (st.target_map if st is not None else {}) or {}
            if tm.get("map_id") and tm.get("map_id") == pre.get("map_id") and "x" in pre:
                from ob15_mission.landmarks import predock_consistent
                off = fields["predock_offset"]
                ok, why = predock_consistent((tm["x"], tm["y"], math.radians(tm["yaw_deg"])),
                                             (off["x"], off["y"], math.radians(off["yaw_deg"])),
                                             (pre["x"], pre["y"], math.radians(pre["yaw_deg"])))
                print("map check: the predock pose agrees with the target's map pose" if ok else
                      f"  WARNING map check: {why}. Is the target's map pose (AMCL at teach time) or this one off? "
                      f"SET STATION FROM HERE on the working spot rewrites both from one pose.")
    except Exception:
        pass
    upsert_station(a.file, a.name, **fields)
    print(f"saved predock signature -> {os.path.join(base, rel)}; offset {fields['predock_offset']}")


if __name__ == "__main__":
    main()
