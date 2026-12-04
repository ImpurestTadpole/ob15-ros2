"""Click-to-navigate from Foxglove: the checks on a goal (pure, tested). The node around them is nav_relay.py.

The 3D panel's "Publish pose" tool publishes a PoseStamped on /ob15/nav_goal. nav_relay validates it with `check_goal` and only then sends it to Nav2's
NavigateToPose action. Nothing here relaxes Nav2's own limits, the velocity limiter or the e-stop.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

OCCUPIED = 65          # occupancy value from which a cell counts as a wall (Nav2's default lethal threshold is higher; this is the "do not even try" line)


@dataclass(frozen=True)
class MapInfo:
    origin_x: float
    origin_y: float
    resolution: float
    width: int
    height: int
    data: tuple | list | None = None       # row-major occupancy, -1 unknown, 0..100
    origin_yaw: float = 0.0


def quaternion_yaw(x: float, y: float, z: float, w: float) -> float | None:
    """Yaw of a (roughly unit) quaternion, or None if it is not a usable orientation."""
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if not math.isfinite(n) or n < 1e-6:
        return None
    x, y, z, w = x / n, y / n, z / n, w / n
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def check_goal(frame_id: str, x: float, y: float, quat: tuple[float, float, float, float], info: MapInfo | None, estop: bool | None) -> tuple[bool, str, float]:
    """(ok, reason, yaw). reason is "" when ok."""
    if str(frame_id).lstrip("/") != "map":
        return False, f"goal frame is '{frame_id}', not 'map' (in the 3D panel set the display frame to map)", 0.0
    if not (math.isfinite(x) and math.isfinite(y)):
        return False, "goal position is not a number", 0.0
    yaw = quaternion_yaw(*quat)
    if yaw is None:
        return False, "goal orientation is not a valid quaternion", 0.0
    if estop is None:
        return False, "no /e_stop state yet: not navigating", yaw
    if estop:
        return False, "e-stop is latched: clear it first", yaw
    if info is None:
        return False, "no /map received yet: cannot check the goal against the map", yaw
    if abs(info.origin_yaw) > 1e-3 or info.resolution <= 0 or info.width <= 0 or info.height <= 0:
        return False, "the map has a rotated origin or no size: cannot check bounds", yaw
    cx, cy = (x - info.origin_x) / info.resolution, (y - info.origin_y) / info.resolution
    if not (0.0 <= cx < info.width and 0.0 <= cy < info.height):
        return False, f"goal ({x:.2f}, {y:.2f}) is outside the loaded map", yaw
    if info.data is not None and len(info.data) >= info.width * info.height:
        v = info.data[int(cy) * info.width + int(cx)]
        if v >= OCCUPIED:
            return False, f"goal ({x:.2f}, {y:.2f}) is on an occupied cell of the map", yaw
    return True, "", yaw
