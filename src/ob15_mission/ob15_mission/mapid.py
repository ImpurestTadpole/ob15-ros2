"""Map identity for landmarks: a waypoint or station predock pose is only meaningful on the map it was recorded on.

An id is ``<name>@<12 hex>`` for a saved map (the hash covers the pgm bytes, resolution and origin, so renaming or moving the
files keeps the id and re-exporting a different map changes it), or ``live`` for the live SLAM map of a session that has not
been saved (poses recorded there only become valid on a saved map after `tag_map --from live --to <map.yaml>`).

    map_id("/home/jetson/maps/workroom_v1.yaml")  ->  "workroom_v1@9f3a0c11b2d4"
    check("workroom_v1@9f3a0c11b2d4", current)    ->  ("ok" | "untagged" | "mismatch" | "unknown", why)
"""

from __future__ import annotations

import hashlib
import os
from pathlib import Path

import yaml

LIVE = "live"


def map_id(yaml_path: str | Path) -> str:
    p = Path(yaml_path).expanduser()
    meta = yaml.safe_load(p.read_text(encoding="utf-8"))
    img = Path(meta["image"])
    img = img if img.is_absolute() else p.parent / img
    h = hashlib.sha256(img.read_bytes())
    h.update(f"|{float(meta['resolution']):.6f}|{[round(float(v), 6) for v in meta['origin'][:2]]}".encode())
    return f"{p.stem}@{h.hexdigest()[:12]}"


def sha_of(mid: str) -> str:
    return mid.split("@", 1)[1] if "@" in mid else ""


def check(entry_id: str | None, current: str | None) -> tuple[str, str]:
    """Is a landmark recorded on `entry_id` usable on the map that is loaded now (`current`)?
    -> ("ok" | "untagged" | "mismatch" | "unknown", human reason)."""
    entry_id = (entry_id or "").strip()
    if not entry_id:
        return "untagged", "no map id recorded (saved before maps were tracked): verify it, then run `tag_map`"
    if not current:
        return "unknown", "cannot tell which map is loaded (no map_server / SLAM map)"
    if entry_id == current:
        return "ok", ""
    if entry_id == LIVE:
        return "mismatch", f"recorded in an unsaved live SLAM session, but {current} is loaded (see `tag_map --from live --to <map.yaml>`)"
    if current == LIVE:
        return "mismatch", f"recorded on {entry_id}, but only the live SLAM map is loaded"
    if sha_of(entry_id) and sha_of(entry_id) == sha_of(current):
        return "ok", ""                                      # same map content under another name
    return "mismatch", f"recorded on map {entry_id}, but {current} is loaded"


def fetch_current_map_id(node, timeout: float = 2.0, spin: bool = False, wait_s: float = 6.0) -> str | None:
    """The id of the map the running stack uses: /map_server's yaml_filename (localize), `live` when slam_toolbox publishes /map.

    spin=True for a command-line tool whose node nobody spins (rederive_predock, tag_map, save_waypoint, teach_station): the reply
    only arrives if we spin it ourselves (without that the call always timed out and the id fell back to `live` / unknown).
    The service is waited for up to wait_s (DDS discovery of a ~40-node graph is slow) and the call retried once; `live` is
    answered only when slam_toolbox is in the graph and map_server is not."""
    import time
    try:
        from rcl_interfaces.srv import GetParameters
        import rclpy
        cli = node.create_client(GetParameters, "/map_server/get_parameters")
        try:
            for _attempt in range(2):
                if not cli.wait_for_service(timeout_sec=wait_s):
                    break
                req = GetParameters.Request()
                req.names = ["yaml_filename"]
                fut = cli.call_async(req)
                if spin:
                    rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout)
                else:
                    end = time.monotonic() + timeout
                    while not fut.done() and time.monotonic() < end:
                        time.sleep(0.05)
                if fut.done() and fut.result().values and fut.result().values[0].string_value:
                    return map_id(fut.result().values[0].string_value)
        finally:
            node.destroy_client(cli)
        names = {n for n, _ns in node.get_node_names_and_namespaces()}
        if "map_server" not in names and "slam_toolbox" in names:
            return LIVE
    except Exception:
        pass
    return None


def describe(path: str | None) -> str:
    return os.path.basename(path) if path else "-"
