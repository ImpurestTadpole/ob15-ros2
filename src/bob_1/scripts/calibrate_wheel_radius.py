#!/usr/bin/env python3
"""Wheel radius calibration for Bob-1.

Drives Bob-1 forward a commanded distance, asks you to measure the actual
distance with a tape measure, then calculates the corrected wheel_radius and
outputs the exact line to paste into config/kinematics.yaml.

Run AFTER:
  ros2 launch bob_1 bringup.launch.py   (robot running)

Usage:
  ros2 run bob_1 calibrate_wheel_radius.py

Repeat 2-3 times and take the average correction factor.
"""

import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


COMMANDED_DISTANCE = 1.0   # metres — drive this far forward
DRIVE_SPEED = 0.15         # m/s  — slow and steady for accuracy


class WheelCalibrator(Node):
    """Interactive wheel-radius calibration node."""

    def __init__(self):
        """Initialise publisher, subscriber and calibration state."""
        super().__init__("calibrate_wheel_radius")

        self.declare_parameter("wheel_radius", 0.030)
        self._current_radius = self.get_parameter("wheel_radius").value

        self._pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self._odom_dist = 0.0
        self._odom_start = None
        self._x0 = 0.0
        self._y0 = 0.0

        self._sub = self.create_subscription(
            Odometry, "/odom", self._odom_cb, 10)

    def _odom_cb(self, msg: Odometry) -> None:
        """Track cumulative displacement from the calibration start point."""
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        if self._odom_start is None:
            self._odom_start = 0.0
            self._x0 = x
            self._y0 = y
        else:
            self._odom_dist = math.hypot(x - self._x0, y - self._y0)

    def run(self) -> None:
        """Run the interactive calibration sequence."""
        print("\n" + "=" * 60)
        print("  Bob-1  Wheel Radius Calibration")
        print("=" * 60)
        print(f"\n  Current wheel_radius : {self._current_radius * 1000:.1f} mm")
        print(f"  Will drive forward   : {COMMANDED_DISTANCE:.2f} m")
        print(f"  Speed                : {DRIVE_SPEED:.2f} m/s")
        print(
            "\n  Place the robot at the START mark."
            "\n  Mark the START position on the floor."
            "\n  Press ENTER when ready..."
        )
        input()

        rclpy.spin_once(self, timeout_sec=0.5)
        self._odom_start = None
        self._odom_dist = 0.0
        self._x0 = self._y0 = 0.0
        rclpy.spin_once(self, timeout_sec=0.5)

        print(f"\n  Driving {COMMANDED_DISTANCE:.2f} m ...", end="", flush=True)

        twist = Twist()
        twist.linear.x = DRIVE_SPEED
        duration = COMMANDED_DISTANCE / DRIVE_SPEED

        t0 = time.monotonic()
        while time.monotonic() - t0 < duration:
            self._pub.publish(twist)
            rclpy.spin_once(self, timeout_sec=0.05)

        self._pub.publish(Twist())
        time.sleep(0.3)
        rclpy.spin_once(self, timeout_sec=0.3)

        odom_dist = self._odom_dist
        print(" done.\n")
        print(f"  Odometry reported  : {odom_dist * 100:.1f} cm")
        print(
            "\n  Mark the STOP position and measure the actual distance"
            "\n  between START and STOP with a tape measure."
        )

        while True:
            try:
                actual_str = input("\n  Enter measured distance (cm) -> ").strip()
                actual_m = float(actual_str) / 100.0
                break
            except ValueError:
                print("  Please enter a number.")

        if odom_dist < 1e-4:
            print("\n  ERROR: odometry did not change. Check /odom is publishing.")
            return

        correction = actual_m / odom_dist
        new_radius = self._current_radius * correction

        print("\n" + "-" * 60)
        print(f"  Commanded distance : {COMMANDED_DISTANCE * 100:.1f} cm")
        print(f"  Odometry reported  : {odom_dist * 100:.1f} cm")
        print(f"  Actual measured    : {actual_m * 100:.1f} cm")
        print(f"  Correction factor  : {correction:.4f}")
        print(f"  Old wheel_radius   : {self._current_radius * 1000:.3f} mm")
        print(f"  New wheel_radius   : {new_radius * 1000:.3f} mm")
        print("\n  Paste this line into  config/kinematics.yaml :")
        print(f"\n    wheel_radius: {new_radius:.5f}   # calibrated\n")
        print("-" * 60)
        print(
            "\n  Tip: run 2-3 times and average new_radius values"
            "\n       before writing to kinematics.yaml.\n"
        )


def main(args=None):
    """Entry point."""
    rclpy.init(args=args)
    node = WheelCalibrator()
    try:
        node.run()
    except KeyboardInterrupt:
        node._pub.publish(Twist())
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
