#!/usr/bin/env python3
"""xbox_teleop_node.py -- Xbox controller drive + activate/deactivate + speed control + mapping toggle.

Replaces joy + teleop_twist_joy's role for OB15 (see teleop_joy.launch.py,
which now launches joy_node + this node instead of teleop_twist_joy_node).
teleop_twist_joy can't do two things this node needs: a continuously
adjustable speed scale (only supports one fixed "turbo" alternate speed) and
arbitrary button-triggered actions (mapping toggle).

Controls (see xbox_teleop.yaml for the actual indices -- defaults below
match the standard xpad button/axis ordering; VERIFY against
`ros2 topic echo /joy` before trusting this, same caveat as everywhere else
in this workspace that reads Xbox input):
  Left  stick   -> linear.x  (Y axis) / linear.y (X axis), holonomic strafe
  Right stick X -> angular.z
  A             -> ACTIVATE: sticks start driving. Starts INACTIVE on launch
                   (safe default -- won't move on its own until A is pressed).
  B             -> DEACTIVATE: stop all input immediately -- sticks are
                   ignored and a zero Twist is published right away, not just
                   left to cmd_vel_limiter's 0.5s watchdog. No held deadman;
                   this is a toggle (press A once to drive, press B once to
                   stop), not hold-to-enable.
  LB / RB       -> speed_scale down / up, one step per press (not held-repeat)
  X             -> resume slam_toolbox mapping (unpause new measurements)
  Y             -> pause slam_toolbox mapping (stop incorporating new scans)

Publishes to /cmd_vel/teleop_joy (twist_mux input, priority 100, NOT /cmd_vel):
twist_mux -> /cmd_vel_raw -> cmd_vel_limiter is the only way to /cmd_vel.
It publishes ONLY while a stick is outside the deadzone, plus one zero when the
sticks come back to centre or the teleop is deactivated: an idle stream of
zeros would hold priority 100 and block Nav2 and docking for as long as the
controller is plugged in.

Mapping toggle calls slam_toolbox's /slam_toolbox/pause_new_measurements
service. That service is a bare TOGGLE (empty request, `bool status`
response reporting the state AFTER toggling) -- not a set-true/set-false
call -- so this node tracks its own belief of whether mapping is currently
paused and only calls the service when a transition is actually needed,
assuming nothing else toggles that service behind its back (true for this
single-controller workflow). Starts assuming "resumed" (slam_toolbox's
default state on launch).
"""

from __future__ import annotations

import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Joy
from slam_toolbox.srv import Pause


class XboxTeleopNode(Node):
    def __init__(self) -> None:
        super().__init__("xbox_teleop_node")

        self.declare_parameter("axis_linear_x", 1)
        self.declare_parameter("axis_linear_y", 0)
        self.declare_parameter("axis_angular_yaw", 3)
        self.declare_parameter("button_speed_down", 4)  # LB
        self.declare_parameter("button_speed_up", 5)  # RB
        self.declare_parameter("button_activate", 0)  # A
        self.declare_parameter("button_deactivate", 1)  # B
        self.declare_parameter("button_mapping_resume", 2)  # X
        self.declare_parameter("button_mapping_pause", 3)  # Y
        self.declare_parameter("deadzone", 0.08)
        self.declare_parameter("max_linear_vel", 0.3)  # m/s at speed_scale=1.0
        self.declare_parameter("max_angular_vel", 1.0)  # rad/s at speed_scale=1.0
        self.declare_parameter("speed_scale_initial", 0.5)
        self.declare_parameter("speed_scale_step", 0.1)
        self.declare_parameter("speed_scale_min", 0.2)
        self.declare_parameter("speed_scale_max", 1.0)
        self.declare_parameter("joy_timeout_s", 0.5)
        self.declare_parameter("publish_rate_hz", 20.0)
        self.declare_parameter(
            "pause_service", "/slam_toolbox/pause_new_measurements"
        )

        self._axis_x = int(self.get_parameter("axis_linear_x").value)
        self._axis_y = int(self.get_parameter("axis_linear_y").value)
        self._axis_yaw = int(self.get_parameter("axis_angular_yaw").value)
        self._btn_speed_down = int(self.get_parameter("button_speed_down").value)
        self._btn_speed_up = int(self.get_parameter("button_speed_up").value)
        self._btn_activate = int(self.get_parameter("button_activate").value)
        self._btn_deactivate = int(self.get_parameter("button_deactivate").value)
        self._btn_map_resume = int(self.get_parameter("button_mapping_resume").value)
        self._btn_map_pause = int(self.get_parameter("button_mapping_pause").value)
        self._deadzone = float(self.get_parameter("deadzone").value)
        self._max_linear = float(self.get_parameter("max_linear_vel").value)
        self._max_angular = float(self.get_parameter("max_angular_vel").value)
        self._speed_step = float(self.get_parameter("speed_scale_step").value)
        self._speed_min = float(self.get_parameter("speed_scale_min").value)
        self._speed_max = float(self.get_parameter("speed_scale_max").value)
        self._joy_timeout_s = float(self.get_parameter("joy_timeout_s").value)

        self._speed_scale = float(self.get_parameter("speed_scale_initial").value)
        self._active = False  # safe default -- must press A before sticks do anything
        self._mapping_paused = False  # slam_toolbox's own default state on launch
        self._prev_buttons: list[int] = []
        self._last_joy_time = 0.0
        self._latest_axes: list[float] = []

        self._cmd_pub = self.create_publisher(Twist, "/cmd_vel/teleop_joy", 10)
        self._moving = False  # the last published Twist was non-zero: one zero is owed when the sticks come back
        self.create_subscription(Joy, "joy", self._on_joy, 10)

        self._pause_client = self.create_client(
            Pause, self.get_parameter("pause_service").value
        )

        rate_hz = float(self.get_parameter("publish_rate_hz").value)
        self.create_timer(1.0 / rate_hz, self._on_timer)

        self.get_logger().info(
            f"xbox_teleop_node ready — INACTIVE (press A to activate), "
            f"speed_scale={self._speed_scale:.2f}, LB/RB adjust speed, X/Y toggle mapping"
        )

    @staticmethod
    def _apply_deadzone(value: float, deadzone: float) -> float:
        return 0.0 if abs(value) < deadzone else value

    def _on_joy(self, msg: Joy) -> None:
        self._last_joy_time = time.monotonic()
        self._latest_axes = list(msg.axes)

        prev = self._prev_buttons or [0] * len(msg.buttons)
        buttons = list(msg.buttons)

        def pressed(idx: int) -> bool:
            return (
                idx < len(buttons)
                and idx < len(prev)
                and buttons[idx] == 1
                and prev[idx] == 0
            )

        if pressed(self._btn_speed_up):
            self._speed_scale = min(self._speed_max, self._speed_scale + self._speed_step)
            self.get_logger().info(f"speed_scale -> {self._speed_scale:.2f}")
        if pressed(self._btn_speed_down):
            self._speed_scale = max(self._speed_min, self._speed_scale - self._speed_step)
            self.get_logger().info(f"speed_scale -> {self._speed_scale:.2f}")

        if pressed(self._btn_activate) and not self._active:
            self._active = True
            self.get_logger().info("teleop ACTIVATED")
        if pressed(self._btn_deactivate) and self._active:
            self._active = False
            self.get_logger().info("teleop DEACTIVATED — all input stopped")
            self._cmd_pub.publish(Twist())  # zero immediately, don't wait for the timer tick
            self._moving = False

        if pressed(self._btn_map_resume) and self._mapping_paused:
            self._call_pause_toggle(desired_paused=False)
        if pressed(self._btn_map_pause) and not self._mapping_paused:
            self._call_pause_toggle(desired_paused=True)

        self._prev_buttons = buttons

    def _call_pause_toggle(self, desired_paused: bool) -> None:
        if not self._pause_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warning(
                "slam_toolbox pause service unavailable -- is nav_bringup.launch.py "
                "running with map_mode:=slam?"
            )
            return
        # Optimistically update local state before the async response lands so a
        # rapid second press isn't misread against stale state; service call
        # failures are rare enough (service already confirmed available above)
        # that this tradeoff favors responsiveness over perfect correctness here.
        self._mapping_paused = desired_paused
        self.get_logger().info("mapping paused" if desired_paused else "mapping resumed")
        self._pause_client.call_async(Pause.Request())

    def _on_timer(self) -> None:
        if not self._latest_axes:
            return
        if time.monotonic() - self._last_joy_time > self._joy_timeout_s:
            return  # stale /joy (controller unplugged/joy_node died) -- publish nothing;
            # cmd_vel_limiter's own 0.5s watchdog zeros /cmd_vel independently anyway

        twist = Twist()
        if self._active:
            def axis(idx: int) -> float:
                return self._latest_axes[idx] if idx < len(self._latest_axes) else 0.0

            x = self._apply_deadzone(axis(self._axis_x), self._deadzone)
            y = self._apply_deadzone(axis(self._axis_y), self._deadzone)
            yaw = self._apply_deadzone(axis(self._axis_yaw), self._deadzone)

            twist.linear.x = x * self._max_linear * self._speed_scale
            twist.linear.y = y * self._max_linear * self._speed_scale
            twist.angular.z = yaw * self._max_angular * self._speed_scale
        # else: stays zero Twist() -- deactivated, sticks ignored
        self._publish_if_driving(twist)

    def _publish_if_driving(self, twist: Twist) -> None:
        """Publish while driving; one zero on release; silence otherwise (see the module docstring)."""
        driving = bool(twist.linear.x or twist.linear.y or twist.angular.z)
        if driving or self._moving:
            self._cmd_pub.publish(twist)
        self._moving = driving


def main(args=None) -> None:
    rclpy.init(args=args)
    node = XboxTeleopNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
