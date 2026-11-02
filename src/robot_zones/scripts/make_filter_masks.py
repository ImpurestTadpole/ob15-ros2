#!/usr/bin/env python3
"""Generate Nav2 keepout + speed filter masks from config/costmap_filters.yaml.

Writes maps/keepout_mask.{pgm,yaml} and maps/speed_mask.{pgm,yaml} on the same
grid as the nav map, so they align with apartment_zones.yaml. Run from the
robot_zones package directory (or pass --pkg).
"""

import argparse
import math
import os

import cv2
import numpy as np
import yaml


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--pkg", default=os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    ap.add_argument("--config", default="config/costmap_filters.yaml")
    args = ap.parse_args()
    pkg = args.pkg

    with open(os.path.join(pkg, args.config)) as fh:
        cfg = yaml.safe_load(fh)
    map_yaml = os.path.join(pkg, cfg["nav_map"])
    with open(map_yaml) as fh:
        meta = yaml.safe_load(fh)
    grid = cv2.imread(os.path.join(os.path.dirname(map_yaml), meta["image"]), cv2.IMREAD_GRAYSCALE)
    h, w = grid.shape
    res = float(meta["resolution"])
    ox, oy = meta["origin"][:2]

    with open(os.path.join(pkg, cfg["zones_file"])) as fh:
        rooms = {z["name"]: z["region_polygon"]
                 for z in yaml.safe_load(fh)["zones"] if z.get("region_polygon")}

    def to_px(pts) -> np.ndarray:
        return np.array([[round((x - ox) / res), round(h - (y - oy) / res)] for x, y in pts], np.int32)

    def area_polygon(area: dict):
        if "room" in area:
            if area["room"] not in rooms:
                raise SystemExit(f"costmap_filters: no region_polygon for room '{area['room']}'")
            return rooms[area["room"]]
        return area["polygon"]

    # Keepout: 0 (black) = lethal, 254 (white) = free. Trinary mode.
    keepout = np.full((h, w), 254, np.uint8)
    for area in cfg.get("keepout") or []:
        cv2.fillPoly(keepout, [to_px(area_polygon(area))], 0)

    # Speed: mask occupancy = 100 - percent (0 = no limit), lowest percent wins.
    percent = np.full((h, w), 100, np.uint8)

    def apply(poly_px: np.ndarray, pct: int) -> None:
        layer = np.zeros((h, w), np.uint8)
        cv2.fillPoly(layer, [poly_px], 1)
        percent[(layer == 1) & (percent > pct)] = pct

    for area in cfg.get("speed_limits") or []:
        apply(to_px(area_polygon(area)), int(area["percent"]))
    hw = float(cfg.get("doorway_half_width_m", 0.35))
    for door in cfg.get("doorways") or []:
        (ax, ay), (bx, by) = door["a"], door["b"]
        length = math.hypot(bx - ax, by - ay)
        ux, uy = (bx - ax) / length, (by - ay) / length   # along the door
        nx, ny = -uy, ux                                  # across the door
        rect = [(ax - nx * hw, ay - ny * hw), (bx - nx * hw, by - ny * hw),
                (bx + nx * hw, by + ny * hw), (ax + nx * hw, ay + ny * hw)]
        apply(to_px(rect), int(cfg["doorway_speed_percent"]))
    # map_server scale mode (free 0, occupied 1): occupancy = 100 * (255 - px) / 255
    occupancy = 100 - percent.astype(np.float64)
    speed = np.round(255.0 * (1.0 - occupancy / 100.0)).astype(np.uint8)

    out_dir = os.path.join(pkg, "maps")
    for name, img, mode, free_t, occ_t in [("keepout_mask", keepout, "trinary", 0.25, 0.65),
                                           ("speed_mask", speed, "scale", 0.0, 1.0)]:
        cv2.imwrite(os.path.join(out_dir, f"{name}.pgm"), img)
        with open(os.path.join(out_dir, f"{name}.yaml"), "w") as fh:
            yaml.safe_dump({"image": f"{name}.pgm", "mode": mode, "resolution": res,
                            "origin": [ox, oy, 0.0], "negate": 0,
                            "occupied_thresh": occ_t, "free_thresh": free_t},
                           fh, default_flow_style=None, sort_keys=False)
        print(f"wrote maps/{name}.pgm/.yaml")
    print(f"keepout cells: {(keepout == 0).sum()}, speed-limited cells: "
          + ", ".join(f"{p}%={(percent == p).sum()}" for p in sorted(set(percent.flat)) if p < 100))


if __name__ == "__main__":
    main()
