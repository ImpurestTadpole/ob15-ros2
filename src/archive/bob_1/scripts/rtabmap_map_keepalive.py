#!/usr/bin/env python3
"""Hold subscriptions to RTAB-Map map outputs so MapsManager publishes assembled maps.

Upstream rtabmap only fills /rtabmap/cloud_map and the OccupancyGrid when
cloud_map or grid topics have at least one subscriber. RViz on another PC may not
match from the Jetson's DDS view; this node runs on the robot and subscribes
locally so mapping always publishes.

QoS matches rtabmap_util MapsManager (reliable + transient local when latch=true).
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import PointCloud2


def _qos_map():
    return QoSProfile(
        depth=5,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
        history=HistoryPolicy.KEEP_LAST,
    )


class RtabmapMapKeepalive(Node):
    def __init__(self):
        super().__init__("rtabmap_map_keepalive")
        qos = _qos_map()
        self.create_subscription(PointCloud2, "/rtabmap/cloud_map", self._drop, qos)
        self.create_subscription(OccupancyGrid, "/rtabmap/map", self._drop, qos)
        self.get_logger().info(
            "rtabmap_map_keepalive: subscribing to /rtabmap/cloud_map and /rtabmap/map "
            "(enables RTAB-Map map assembly when remote RViz has no DDS match)"
        )

    @staticmethod
    def _drop(_msg):
        pass


def main():
    rclpy.init()
    node = RtabmapMapKeepalive()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
