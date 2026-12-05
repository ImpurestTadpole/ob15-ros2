#!/usr/bin/env python3
"""auto_map_wander.py — simple reactive forward/strafe wander for autonomous mapping.

Drives the holonomic base around using only /scan (LD06 lidar) for obstacle
avoidance -- no Nav2, no path planning, just: go forward when clear (with
periodic strafe bursts for broader lateral scan coverage), and rotate in place
toward whichever side reads more open once something blocks the way ahead.
Deliberately does NOT strafe as a wall-avoidance response -- against a flat
wall the side sectors point along the wall, not at it, so they read "clear"
almost regardless of how close the wall in front is, which made an earlier
revision just slide sideways forever without ever escaping. Run this on top
of an already-running SLAM session (nav_bringup.launch.py ... map_mode:=slam)
so slam_toolbox builds /map while this drives.

Publishes to /cmd_vel/nav (twist_mux input, NOT /cmd_vel directly) so the existing
cmd_vel_limiter safety node (E-stop, speed clipping, 0.5s watchdog) is always
between this node and the wheels -- if this node dies or stops publishing,
cmd_vel_limiter zeros the output on its own.

Safety notes:
  - Never reverses. The LD06 is angle-cropped (see ldlidar launch args) with a
    blind arc at the rear from the mounting, so backing up blind is avoided
    entirely -- if boxed in, it only rotates in place.
  - Auto-stops after `max_duration_s` (default 300s / 5 min) regardless of
    what it's doing, publishing an explicit zero twist before exiting.
  - Treats a stale /scan (no message within `scan_timeout_s`) as unsafe and
    stops driving until fresh scans resume.
  - inf/nan range readings are treated as "no obstacle" (standard LaserScan
    convention for out-of-range), not as walls -- only finite readings below
    the safety thresholds count as obstacles.
"""

import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def sector_min_range(scan: LaserScan, center_rad: float, half_width_rad: float) -> float:
    """Smallest finite range within [center-half_width, center+half_width], or
    +inf if no finite reading falls in that sector (i.e. that direction reads clear)."""
    best = math.inf
    for i, r in enumerate(scan.ranges):
        if not math.isfinite(r) or r < scan.range_min or r > scan.range_max:
            continue
        angle = scan.angle_min + i * scan.angle_increment
        # Normalize the angle relative to the sector center into [-pi, pi] so
        # sectors that straddle the +/-pi wraparound (e.g. directly behind)
        # are handled correctly too.
        a = math.atan2(math.sin(angle - center_rad), math.cos(angle - center_rad))
        if -half_width_rad <= a <= half_width_rad:
            best = min(best, r)
    return best


class AutoMapWander(Node):
    def __init__(self) -> None:
        super().__init__("auto_map_wander")

        self.declare_parameter("forward_speed", 0.12)
        self.declare_parameter("strafe_speed", 0.10)
        self.declare_parameter("rotate_speed", 0.4)
        self.declare_parameter("slow_dist_m", 0.6)
        self.declare_parameter("stop_dist_m", 0.35)
        self.declare_parameter("sector_half_width_deg", 25.0)
        self.declare_parameter("periodic_strafe_interval_s", 8.0)
        self.declare_parameter("periodic_strafe_duration_s", 2.0)
        self.declare_parameter("max_duration_s", 300.0)
        self.declare_parameter("scan_timeout_s", 1.0)
        self.declare_parameter("control_rate_hz", 10.0)

        self._forward_speed = float(self.get_parameter("forward_speed").value)
        self._strafe_speed = float(self.get_parameter("strafe_speed").value)
        self._rotate_speed = float(self.get_parameter("rotate_speed").value)
        self._slow_dist = float(self.get_parameter("slow_dist_m").value)
        self._stop_dist = float(self.get_parameter("stop_dist_m").value)
        self._half_width = math.radians(float(self.get_parameter("sector_half_width_deg").value))
        self._strafe_interval = float(self.get_parameter("periodic_strafe_interval_s").value)
        self._strafe_duration = float(self.get_parameter("periodic_strafe_duration_s").value)
        self._max_duration = float(self.get_parameter("max_duration_s").value)
        self._scan_timeout = float(self.get_parameter("scan_timeout_s").value)

        self._latest_scan: LaserScan | None = None
        self._last_scan_time = self.get_clock().now()
        self._start_time = self.get_clock().now()
        self._last_periodic_strafe_time = self.get_clock().now()
        self._periodic_strafe_dir = 1.0  # alternates +1 (left) / -1 (right)
        self._periodic_strafe_until: float | None = None  # monotonic seconds, None = not active
        self._rotate_dir = 1.0  # sticky rotation direction while boxed in

        self._cmd_pub = self.create_publisher(Twist, "/cmd_vel/nav", 10)
        # Lidar drivers publish sensor data as BEST_EFFORT; a default (RELIABLE)
        # subscription is QoS-incompatible with that and silently receives
        # nothing -- no error either side, just an eternally stale scan.
        self.create_subscription(LaserScan, "scan", self._on_scan, qos_profile_sensor_data)

        rate_hz = float(self.get_parameter("control_rate_hz").value)
        self.create_timer(1.0 / rate_hz, self._control_tick)

        self.get_logger().info(
            f"auto_map_wander started: forward={self._forward_speed}m/s "
            f"strafe={self._strafe_speed}m/s max_duration={self._max_duration}s "
            f"(publishing to /cmd_vel/nav, cmd_vel_limiter remains the safety floor)"
        )

    def _on_scan(self, msg: LaserScan) -> None:
        self._latest_scan = msg
        self._last_scan_time = self.get_clock().now()

    def _elapsed(self, since) -> float:
        return (self.get_clock().now() - since).nanoseconds / 1e9

    def _control_tick(self) -> None:
        elapsed_total = self._elapsed(self._start_time)
        if elapsed_total > self._max_duration:
            self._publish(0.0, 0.0, 0.0)
            self.get_logger().info(
                f"max_duration_s ({self._max_duration}s) reached -- stopping and shutting down."
            )
            self._cmd_pub.publish(Twist())
            rclpy.shutdown()
            return

        if self._latest_scan is None or self._elapsed(self._last_scan_time) > self._scan_timeout:
            self._publish(0.0, 0.0, 0.0)
            self.get_logger().warn("no recent /scan -- holding position", throttle_duration_sec=2.0)
            return

        scan = self._latest_scan
        front = sector_min_range(scan, 0.0, self._half_width)
        left = sector_min_range(scan, math.pi / 2, self._half_width)
        right = sector_min_range(scan, -math.pi / 2, self._half_width)

        if front > self._slow_dist:
            # Clear ahead -- drive forward, with an occasional periodic strafe
            # burst for broader lateral scan coverage while mapping.
            vx, vy, wz = self._forward_with_periodic_strafe(left, right)
        elif front > self._stop_dist:
            # Getting close -- creep forward at reduced speed.
            vx, vy, wz = (self._forward_speed * 0.4, 0.0, 0.0)
        else:
            # Too close ahead -- rotate toward a new heading. NOTE: strafing
            # here (as a previous revision did) doesn't work against a flat
            # wall: the side sectors point along the wall, not at it, so they
            # almost always read "clear" too, and the robot just slides
            # sideways forever without ever finding a heading that's actually
            # open ahead. Always rotate instead, toward whichever side reads
            # more open (sticky direction so it doesn't flip-flop mid-turn).
            if left != right:
                self._rotate_dir = 1.0 if left > right else -1.0
            vx, vy, wz = (0.0, 0.0, self._rotate_dir * self._rotate_speed)

        self._publish(vx, vy, wz)

    def _forward_with_periodic_strafe(self, left: float, right: float) -> tuple[float, float, float]:
        now_s = self._elapsed(self._start_time)
        if self._periodic_strafe_until is not None:
            if now_s < self._periodic_strafe_until:
                # Still mid-burst -- keep strafing that direction (mixed with
                # forward motion) as long as that side stays clear.
                side_clear = left if self._periodic_strafe_dir > 0 else right
                if side_clear > self._stop_dist:
                    return (self._forward_speed * 0.5, self._periodic_strafe_dir * self._strafe_speed, 0.0)
                # Side closed up mid-burst -- end it early.
                self._periodic_strafe_until = None
            else:
                self._periodic_strafe_until = None
                self._last_periodic_strafe_time = self.get_clock().now()

        if self._periodic_strafe_until is None and self._elapsed(self._last_periodic_strafe_time) > self._strafe_interval:
            candidate_dir = self._periodic_strafe_dir
            candidate_clear = left if candidate_dir > 0 else right
            if candidate_clear > self._stop_dist:
                self._periodic_strafe_until = now_s + self._strafe_duration
                self._periodic_strafe_dir *= -1.0  # alternate side next time
                return (self._forward_speed * 0.5, candidate_dir * self._strafe_speed, 0.0)
            # That side's blocked right now -- skip this cycle, try again later.
            self._last_periodic_strafe_time = self.get_clock().now()

        return (self._forward_speed, 0.0, 0.0)

    def _publish(self, vx: float, vy: float, wz: float) -> None:
        msg = Twist()
        msg.linear.x = vx
        msg.linear.y = vy
        msg.angular.z = wz
        self._cmd_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AutoMapWander()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node._cmd_pub.publish(Twist())
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
