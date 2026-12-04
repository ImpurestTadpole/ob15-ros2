"""ROS node: SAVE MAP. Service /ob15/save_map (ob15_interfaces/SaveMap): save the map being built as ~/maps/<name>.yaml/.pgm/.posegraph with slam_toolbox's
save_map + serialize_map (what the web panel's SAVE MAP does), then re-tag positions / stations saved on the unsaved `live` map with the new map's id.
It never switches the stack mode: with no SLAM session (localize mode) it refuses and says so. Started by the launch file in the interact / drive / tasks profiles."""

import os
import time
from pathlib import Path

import rclpy
from ob15_interfaces.srv import SaveMap
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from ob15_foxglove.position_logic import check_save_map

SAVE_RETRIES = 2                 # slam_toolbox's map_saver sometimes times out waiting for /map


class MapSaver(Node):
    def __init__(self) -> None:
        super().__init__("foxglove_map_saver")
        self.declare_parameter("maps_dir", "~/maps")
        self.declare_parameter("waypoints_file", "~/ob15_missions/waypoints.yaml")
        self.declare_parameter("stations_file", "~/ob15_missions/stations.yaml")
        self.maps_dir = Path(os.path.expanduser(str(self.get_parameter("maps_dir").value)))
        self.cb = ReentrantCallbackGroup()
        from slam_toolbox.srv import SaveMap as SlamSaveMap, SerializePoseGraph
        self.SlamSaveMap, self.Serialize = SlamSaveMap, SerializePoseGraph
        self.save_cli = self.create_client(SlamSaveMap, "/slam_toolbox/save_map", callback_group=self.cb)
        self.ser_cli = self.create_client(SerializePoseGraph, "/slam_toolbox/serialize_map", callback_group=self.cb)
        self.create_service(SaveMap, "/ob15/save_map", self._on_save, callback_group=self.cb)
        self.get_logger().info(f"map saver: /ob15/save_map -> {self.maps_dir}/<name>.yaml (SLAM mode only)")

    def _modes(self) -> tuple[bool, bool]:
        """(slam_toolbox is up, a map_server is up = localize mode)."""
        names = {n for n, _ns in self.get_node_names_and_namespaces()}
        return ("slam_toolbox" in names and self.save_cli.service_is_ready()), "map_server" in names

    def _call(self, cli, req, secs: float):
        fut = cli.call_async(req)
        end = time.monotonic() + secs
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.05)
        return fut.result() if fut.done() else None

    def _on_save(self, req: SaveMap.Request, res: SaveMap.Response) -> SaveMap.Response:
        from std_msgs.msg import String
        name = req.name.strip()
        slam, localize = self._modes()
        err = check_save_map(name, bool(req.overwrite), (self.maps_dir / f"{name}.yaml").exists(), slam, localize)
        if err:
            res.ok, res.message = False, err
            return res
        self.maps_dir.mkdir(parents=True, exist_ok=True)
        base = str(self.maps_dir / name)
        step = {}
        for key, cli, make in (("map image", self.save_cli, lambda: self._req(self.SlamSaveMap, name=String(data=base))),
                               ("pose graph", self.ser_cli, lambda: self._req(self.Serialize, filename=base))):
            step[key] = "no reply"
            for attempt in range(SAVE_RETRIES):
                r = self._call(cli, make(), 30.0)
                if r is not None and r.result == 0:
                    step[key] = "ok"
                    break
                step[key] = "no reply (is slam_toolbox running?)" if r is None else f"failed (result {r.result})"
                time.sleep(1.0)
        if any(v != "ok" for v in step.values()):
            res.ok, res.message = False, "saving failed: " + ", ".join(f"{k}: {v}" for k, v in step.items())
            return res
        from ob15_mission.landmarks import retag
        from ob15_mission.mapid import map_id
        yaml_path = f"{base}.yaml"
        try:
            res.map_id = map_id(yaml_path)
        except Exception as exc:
            res.ok, res.message = False, f"saved, but the map id could not be read: {type(exc).__name__}: {exc}"
            return res
        retagged: list[str] = []
        try:                                          # positions / stations recorded on the unsaved live map now belong to this saved one
            retagged = retag(os.path.expanduser(str(self.get_parameter("waypoints_file").value)),
                             os.path.expanduser(str(self.get_parameter("stations_file").value)), res.map_id, "live", False)
        except Exception as exc:
            self.get_logger().warn(f"re-tagging live positions failed: {exc}")
        res.ok, res.path = True, yaml_path
        res.message = f"saved {yaml_path} (+ .pgm, .posegraph) as {res.map_id}" + (f"; {len(retagged)} live position(s) re-tagged" if retagged else "")
        self.get_logger().info(res.message)
        return res

    @staticmethod
    def _req(srv, **fields):
        r = srv.Request()
        for k, v in fields.items():
            setattr(r, k, v)
        return r


def main() -> None:
    rclpy.init()
    node = MapSaver()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
