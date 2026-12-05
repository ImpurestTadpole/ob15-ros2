"""ROS node for driving from Foxglove: /foxglove/cmd_vel -> /cmd_vel/teleop_foxglove through DriveCore (see drive_logic.py). Started by
`ros2 launch ob15_foxglove foxglove.launch.py drive:=true`."""

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool

from ob15_foxglove.drive_logic import DriveCore, DriveLimits


class DriveRelay(Node):
    def __init__(self) -> None:
        super().__init__("foxglove_drive_relay")
        d = {"allow_strafe": False, "rate_hz": 20.0, "deadman_s": 0.3, "zero_hold_s": 1.0, "vx_max": 0.15, "vx_min": -0.08, "wz_max": 0.40,
             "vy_max": 0.10, "yield_window_s": 0.5, "ignore_other_zero": False}
        for k, v in d.items():
            self.declare_parameter(k, v)
        g = lambda k: self.get_parameter(k).value  # noqa: E731
        lim = DriveLimits(vx_max=float(g("vx_max")), vx_min=float(g("vx_min")), wz_max=float(g("wz_max")), vy_max=float(g("vy_max")),
                          allow_strafe=bool(g("allow_strafe")), deadman_s=float(g("deadman_s")), zero_hold_s=float(g("zero_hold_s")),
                          yield_window_s=float(g("yield_window_s")), ignore_other_zero=bool(g("ignore_other_zero")))
        self.core = DriveCore(lim)
        self.pub = self.create_publisher(Twist, "/cmd_vel/teleop_foxglove", 10)     # twist_mux input, priority 90
        self.create_subscription(Twist, "/foxglove/cmd_vel", self._on_cmd, 10)
        # "another driver": the mux inputs of the tasks (Nav2's chain, docking). Not /cmd_vel_raw any more: that is the mux OUTPUT, which carries this relay's own commands.
        for topic in ("/cmd_vel/nav", "/cmd_vel/dock"):
            self.create_subscription(Twist, topic, self._on_other, 10)
        self.create_subscription(Bool, "/e_stop", lambda m: self.core.on_estop(m.data), 10)
        self.create_timer(1.0 / float(g("rate_hz")), self._tick)
        self._last_status = ""
        self.get_logger().info(f"drive relay: /foxglove/cmd_vel -> /cmd_vel/teleop_foxglove, vx {lim.vx_min:+.2f}..{lim.vx_max:+.2f} m/s, wz +-{lim.wz_max:.2f} rad/s, "
                               f"strafe {'+-%.2f m/s' % lim.vy_max if lim.allow_strafe else 'off'}, deadman {lim.deadman_s:.1f} s")

    @staticmethod
    def _vel(m: Twist):
        return (float(m.linear.x), float(m.linear.y), float(m.angular.z))

    def _on_cmd(self, m: Twist) -> None:
        self.core.on_cmd(time.monotonic(), self._vel(m))

    def _on_other(self, m: Twist) -> None:
        self.core.on_other(time.monotonic(), self._vel(m))

    def _tick(self) -> None:
        now = time.monotonic()
        out = self.core.tick(now)
        if self.core.status != self._last_status:
            self._last_status = self.core.status
            self.get_logger().info(f"drive relay: {self.core.status}")
        if out is None:
            return
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = out
        self.pub.publish(msg)


def main() -> None:
    rclpy.init()
    node = DriveRelay()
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
