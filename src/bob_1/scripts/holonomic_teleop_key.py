#!/usr/bin/env python3
"""
holonomic_teleop_key.py  –  Full 3-DOF keyboard teleop for Bob-1

Bob-1 is a holonomic (kiwi-drive) robot: it can move forward/back, strafe
left/right, AND rotate — all independently, including simultaneously.
This replaces the standard teleop_twist_keyboard which only gives vx + wz.

Key layout
──────────────────────────────────────────────────────────────────────────
  Drive:

    w              forward
    s              backward
    a / d          strafe left / right  (side-to-side)
    q / e          rotate left (CCW) / right (CW)

  Speed:

    +  =           increase linear speed
    -  _           decrease linear speed
    ]              increase angular speed
    [              decrease angular speed

  Stop:

    k  <Space>     STOP all motion

  Quit:

    Ctrl-C

  Motion only continues while the terminal is delivering key events (hold a
  drive key so autorepeat keeps sending characters). When you release, motion
  stops after a short idle (see ``stop_after_idle_sec``). A longer grace
  applies only before the first autorepeat so the robot does not stutter on
  the initial press.
──────────────────────────────────────────────────────────────────────────
"""

import sys
import select
import termios
import tty
import os
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

# Open /dev/tty directly so keyboard input works even when stdin is a pipe
# (e.g. when launched via `ros2 launch`).
_tty = open('/dev/tty', 'rb+', buffering=0)
sys.stdin = os.fdopen(_tty.fileno(), 'r', closefd=False)


# ── Key → (vx, vy, wz) increments ───────────────────────────────────────────
# REP-103 body frame: +x forward, +y left → strafe left uses +vy.
MOVE_BINDINGS: dict[str, tuple[float, float, float]] = {
    # key:  (vx,   vy,   wz)
    'w':  ( 1.0,  0.0,  0.0),   # forward
    's':  (-1.0,  0.0,  0.0),   # backward
    'a':  ( 0.0,  1.0,  0.0),   # strafe left
    'd':  ( 0.0, -1.0,  0.0),   # strafe right
    'q':  ( 0.0,  0.0,  1.0),   # rotate left (CCW)
    'e':  ( 0.0,  0.0, -1.0),   # rotate right (CW)
    'A':  ( 0.0,  1.0,  0.0),   # strafe left (Shift+a)
    'D':  ( 0.0, -1.0,  0.0),   # strafe right (Shift+d)
}

SPEED_BINDINGS: dict[str, tuple[float, float]] = {
    # key: (linear_mult, angular_mult)
    '+': (1.05, 1.0),
    '=': (1.05, 1.0),
    '-': (0.95, 1.0),
    '_': (0.95, 1.0),
    ']': (1.0,  1.05),
    '[': (1.0,  0.95),
}

STOP_KEYS = {'k', ' '}


def get_key(settings, timeout_sec: float) -> str:
    tty.setraw(sys.stdin.fileno())
    rlist, _, _ = select.select([sys.stdin], [], [], timeout_sec)
    key = sys.stdin.read(1) if rlist else ''
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key


def drain_keys(settings) -> str:
    """Append any further buffered keypresses (non-blocking)."""
    out = []
    while True:
        tty.setraw(sys.stdin.fileno())
        rlist, _, _ = select.select([sys.stdin], [], [], 0.0)
        if not rlist:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
            break
        chunk = sys.stdin.read(1)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        if not chunk:
            break
        out.append(chunk)
    return "".join(out)


def print_header(lin: float, ang: float, stop_idle: float) -> None:
    print(
        f"\033[2J\033[H"                    # clear screen
        f"Bob-1  Holonomic Keyboard Teleop\n"
        f"{'─'*50}\n"
        f"  w             ↑  forward\n"
        f"  s             ↓  backward\n"
        f"  a / d         ← / →  strafe left / right\n"
        f"  q / e         ↺ / ↻  rotate left / right\n"
        f"\n"
        f"  +/- speed   ] / [ angular\n"
        f"  k  Space    STOP\n"
        f"  Ctrl-C      quit\n"
        f"{'─'*50}\n"
        f"  Motion only while keys repeat; stops ~{stop_idle:.2f}s after release.\n"
        f"  Linear  speed : {lin:.3f} m/s\n"
        f"  Angular speed : {ang:.3f} rad/s\n",
        end='',
        flush=True,
    )


class HolonomicTeleop(Node):

    def __init__(self):
        super().__init__("holonomic_teleop_key")

        self.declare_parameter("linear_speed",  0.2)
        self.declare_parameter("angular_speed", 1.0)
        self.declare_parameter("cmd_topic",     "/cmd_vel")
        # After the last movement key, publish zero once idle exceeds this (seconds).
        # Keep small so the robot stops soon after you release; must stay below
        # typical autorepeat interval (~25–40 ms) once repeat has started.
        self.declare_parameter("stop_after_idle_sec", 0.08)
        # Before the first autorepeat, Linux can be silent ~500 ms while the key
        # is still held. While in this "first key" window, do not zero on idle.
        self.declare_parameter("first_repeat_grace_sec", 0.52)
        # Two motion keys closer than this are treated as hold/autorepeat stream.
        self.declare_parameter("repeat_stream_gap_sec", 0.55)
        self.declare_parameter("poll_sec", 0.04)

        self._lin = self.get_parameter("linear_speed").value
        self._ang = self.get_parameter("angular_speed").value
        topic     = self.get_parameter("cmd_topic").value

        self._pub = self.create_publisher(Twist, topic, 10)

        self._settings = termios.tcgetattr(sys.stdin)
        self.get_logger().info(
            f"holonomic_teleop_key ready  →  publishing {topic}"
        )

    def run(self) -> None:
        idle_stop = float(self.get_parameter("stop_after_idle_sec").value)
        grace_first = float(self.get_parameter("first_repeat_grace_sec").value)
        repeat_gap = float(self.get_parameter("repeat_stream_gap_sec").value)
        poll_sec = float(self.get_parameter("poll_sec").value)
        msg = Twist()
        last_motion_mono = -1e9
        burst_start_mono = -1e9
        motion_count_burst = 0
        repeat_stream = False

        try:
            print_header(self._lin, self._ang, idle_stop)
            while rclpy.ok():
                key = get_key(self._settings, poll_sec)
                buf = key + drain_keys(self._settings)

                if '\x03' in buf:   # Ctrl-C
                    break

                for ch in buf:
                    now = time.monotonic()
                    if ch in MOVE_BINDINGS:
                        gap = (
                            now - last_motion_mono
                            if last_motion_mono > -1e8
                            else repeat_gap + 1.0
                        )
                        if last_motion_mono > -1e8 and gap < repeat_gap:
                            repeat_stream = True
                        if burst_start_mono < -1e7 or gap > repeat_gap + 0.15:
                            burst_start_mono = now
                            motion_count_burst = 0
                            repeat_stream = False
                        motion_count_burst += 1
                        vx, vy, wz = MOVE_BINDINGS[ch]
                        msg.linear.x = vx * self._lin
                        msg.linear.y = vy * self._lin
                        msg.angular.z = wz * self._ang
                        last_motion_mono = now

                    elif ch in SPEED_BINDINGS:
                        lm, am = SPEED_BINDINGS[ch]
                        self._lin = round(self._lin * lm, 3)
                        self._ang = round(self._ang * am, 3)
                        print_header(self._lin, self._ang, idle_stop)
                        msg = Twist()
                        last_motion_mono = -1e9
                        burst_start_mono = -1e9
                        motion_count_burst = 0
                        repeat_stream = False

                    elif ch in STOP_KEYS:
                        msg = Twist()
                        last_motion_mono = -1e9
                        burst_start_mono = -1e9
                        motion_count_burst = 0
                        repeat_stream = False

                if buf and not any(
                    c in MOVE_BINDINGS or c in SPEED_BINDINGS or c in STOP_KEYS
                    for c in buf
                ):
                    msg = Twist()
                    last_motion_mono = -1e9
                    burst_start_mono = -1e9
                    motion_count_burst = 0
                    repeat_stream = False

                now = time.monotonic()

                if not buf:
                    idle = now - last_motion_mono
                    in_first_grace = (
                        motion_count_burst == 1
                        and not repeat_stream
                        and (now - burst_start_mono) < grace_first
                    )
                    if repeat_stream:
                        limit = idle_stop
                    elif in_first_grace:
                        limit = grace_first
                    else:
                        limit = idle_stop
                    if last_motion_mono > -1e8 and idle > limit:
                        msg = Twist()
                        last_motion_mono = -1e9
                        burst_start_mono = -1e9
                        motion_count_burst = 0
                        repeat_stream = False

                self._pub.publish(msg)

        finally:
            # Always send a stop on exit
            self._pub.publish(Twist())
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self._settings)


def main(args=None):
    rclpy.init(args=args)
    node = HolonomicTeleop()
    try:
        node.run()
    except Exception as exc:
        print(f"\n[holonomic_teleop_key] {exc}")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
