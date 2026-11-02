#!/usr/bin/env python3
"""Render apartment_zones.yaml on top of a Nav2 map (map.yaml + .pgm) to a PNG.

Draws each zone's region_polygon (filled, labelled) and parking_pose (dot +
heading arrow), plus a 1 m grid in map-frame coordinates, so zone geometry
can be sanity-checked without launching RViz.

    render_zones.py ~/ros_maps/apartment.yaml config/apartment_zones.yaml out.png
"""

import argparse
import math
import os

import cv2
import numpy as np
import yaml

COLORS = [(230, 25, 75), (60, 180, 75), (0, 130, 200), (245, 130, 48),
          (145, 30, 180), (70, 240, 240), (240, 50, 230), (128, 128, 0),
          (0, 128, 128), (170, 110, 40)]


def check_approach(appr: dict, park: dict) -> list[str]:
    """approach -> parking must keep yaw and be a forward (never reverse) move."""
    problems = []
    dyaw = math.atan2(math.sin(park["yaw"] - appr["yaw"]), math.cos(park["yaw"] - appr["yaw"]))
    if abs(dyaw) > 1e-3:
        problems.append(f"approach yaw differs from parking yaw by {math.degrees(dyaw):.1f} deg")
    fwd = (park["x"] - appr["x"]) * math.cos(appr["yaw"]) + (park["y"] - appr["y"]) * math.sin(appr["yaw"])
    if fwd <= 0:
        problems.append(f"parking is {fwd:.2f} m along heading from approach (needs forward motion)")
    return problems


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("map_yaml")
    ap.add_argument("zones_yaml")
    ap.add_argument("out_png")
    ap.add_argument("--scale", type=int, default=4, help="pixels per map cell")
    args = ap.parse_args()

    with open(args.map_yaml) as fh:
        meta = yaml.safe_load(fh)
    img_path = os.path.join(os.path.dirname(os.path.abspath(args.map_yaml)), meta["image"])
    grid = cv2.imread(img_path, cv2.IMREAD_GRAYSCALE)
    res = float(meta["resolution"])
    ox, oy = meta["origin"][:2]
    h, w = grid.shape
    s = args.scale

    canvas = cv2.cvtColor(cv2.resize(grid, (w * s, h * s), interpolation=cv2.INTER_NEAREST),
                          cv2.COLOR_GRAY2BGR)

    def px(x: float, y: float) -> tuple[int, int]:
        # map frame -> image pixel (image row 0 is the TOP, map y grows up)
        return int((x - ox) / res * s), int((h - (y - oy) / res) * s)

    # 1 m grid
    for gx in range(math.floor(ox), math.ceil(ox + w * res) + 1):
        cv2.line(canvas, px(gx, oy), px(gx, oy + h * res), (210, 210, 210), 1)
        cv2.putText(canvas, str(gx), (px(gx, oy)[0] + 2, h * s - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (120, 120, 120), 1)
    for gy in range(math.floor(oy), math.ceil(oy + h * res) + 1):
        cv2.line(canvas, px(ox, gy), px(ox + w * res, gy), (210, 210, 210), 1)
        cv2.putText(canvas, str(gy), (2, px(ox, gy)[1] - 2), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (120, 120, 120), 1)
    cv2.circle(canvas, px(0, 0), 5, (0, 0, 0), -1)

    with open(args.zones_yaml) as fh:
        zones = (yaml.safe_load(fh) or {}).get("zones", [])

    overlay = canvas.copy()
    for i, z in enumerate(zones):
        poly = z.get("region_polygon")
        if poly and len(poly) >= 3:
            pts = np.array([px(*p) for p in poly], np.int32)
            cv2.fillPoly(overlay, [pts], COLORS[i % len(COLORS)][::-1])
    canvas = cv2.addWeighted(overlay, 0.3, canvas, 0.7, 0)

    for i, z in enumerate(zones):
        c = COLORS[i % len(COLORS)][::-1]
        poly = z.get("region_polygon")
        if poly and len(poly) >= 3:
            pts = np.array([px(*p) for p in poly], np.int32)
            cv2.polylines(canvas, [pts], True, c, 2)
            cx, cy = pts.mean(axis=0).astype(int)
            cv2.putText(canvas, z["name"], (cx - 30, cy), cv2.FONT_HERSHEY_SIMPLEX, 0.5, c, 2)
        pose = z.get("parking_pose")
        if pose:
            p = px(pose["x"], pose["y"])
            q = px(pose["x"] + 0.4 * math.cos(pose["yaw"]), pose["y"] + 0.4 * math.sin(pose["yaw"]))
            cv2.circle(canvas, p, 6, c, -1)
            cv2.arrowedLine(canvas, p, q, c, 2, tipLength=0.3)
            cv2.putText(canvas, z["name"], (p[0] + 8, p[1] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 0), 1)
        appr = z.get("approach_pose")
        if pose and appr:
            a = px(appr["x"], appr["y"])
            cv2.circle(canvas, a, 5, c, 2)
            cv2.line(canvas, a, px(pose["x"], pose["y"]), c, 1)
            for problem in check_approach(appr, pose):
                print(f"WARNING {z['name']}: {problem}")

    cv2.imwrite(args.out_png, canvas)
    print(f"wrote {args.out_png} ({canvas.shape[1]}x{canvas.shape[0]})")


if __name__ == "__main__":
    main()
