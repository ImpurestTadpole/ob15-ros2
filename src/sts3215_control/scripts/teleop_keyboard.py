#!/usr/bin/env python3
"""
teleop_keyboard.py  –  keyboard teleop for sts3215_control

ARCHITECTURE (how this relates to SCServo / sts3215_node)
--------------------------------------------------------
**JOINT mode** publishes **goal positions** (Float32MultiArray on
`~/position_cmd`).  The driver turns those into **WritePosEx** — *servo /
position mode* on the bus (default `operating_mode: servo` in your YAML).

**WHEEL mode** publishes **angular rates** (Float32MultiArray on
`~/velocity_cmd`) in **rad/s per joint**.  The driver uses **WriteSpe /
SyncWriteSpe** (*wheel / velocity mode*).  You must launch the node with
`operating_mode: wheel` so **InitMotor** sets **SMS_STS_MODE_WHEEL_CLOSED**.
Position teleop and wheel teleop use different bus modes — pick one per launch
(or run two nodes on separate buses).

**TWIST mode** only publishes **geometry_msgs/Twist** on `/cmd_vel`; nothing
moves until a **kinematics node** (e.g. in your robot package) converts that
to `velocity_cmd`.

Smooth motion (trapezoidal profile) is determined by **speed and acceleration
in raw units** on the bus, not by this teleop. Tune `default_speed`,
`default_acc`, and per-joint `joint_speeds` / `joint_accs` in your motors.yaml
to match the SDK examples (e.g. V≈1500–2400, A≈30–50 for comfortable moves).

To change **bus-level** behaviour (sync writes, timing, modes), edit
`sts3215_node.cpp`; to change **how often / how far** goals are sent from the
keyboard, edit this script or switch to MoveIt / trajectory control.

STS3215 — why motion “stops” while cmd keeps growing
------------------------------------------------------
The horn is **single-turn** (raw position 0–4095 ≈ one revolution). The
driver maps commanded radians into that range and **saturates**. If teleop
adds many steps, `cmd` can read +40 rad but the bus keeps sending the **same
maxed raw goal**, so the motor stops. Default `fold_single_turn:=true` folds
each move to the **equivalent** angle within ±π of live feedback so goals
stay achievable. EEPROM min/max angle limits on the servo can also hard-stop
motion before 0–4095; use Feetech software to widen limits if needed.

Modes (--mode):
  joint  (default)  : position goals per joint → position_cmd (servo mode)
  wheel             : rad/s per joint → velocity_cmd (needs operating_mode:=wheel)
  twist             : /cmd_vel only (needs a kinematics node to reach the motors)

JOINT mode bindings
-------------------
  Select joint :  TAB / Shift-TAB  (cycle forward/back through joint list)
  Move +step   :  → or d
  Move -step   :  ← or a
  Increase step:  ↑ or w
  Decrease step:  ↓ or s
  Centre joint :  c   (sends π rad = 2048 raw ≈ midpoint)
  Disable torque: t   (toggle)
  QUIT         :  q or Ctrl-C

WHEEL mode bindings (constant-velocity / wheel mode on the servo)
----------------------------------------------------------------
  Select joint :  TAB / Shift-TAB
  Slower CCW   :  ← or a     (subtract step from selected joint rad/s)
  Faster CW    :  → or d     (add step)
  Finer step   :  ↓ or s
  Coarser step :  ↑ or w
  All stop     :  SPACE
  t            :  torque toggle
  q / Ctrl-C   :  quit (sends zero velocity first)

TWIST mode bindings
-------------------
  Forward      :  w / ↑
  Backward     :  s / ↓
  Turn left    :  a / ←
  Turn right   :  d / →
  Increase speed:  e
  Decrease speed:  z
  Stop         :  spacebar
  QUIT         :  q or Ctrl-C

Parameters (ros2 run):
  ~step_rad           position step per key (default: 0.05)
  ~linear_speed       twist mode (default: 0.2)
  ~angular_speed      twist mode (default: 1.0)
  ~position_topic     position commands (default: /sts3215_node/position_cmd)
  ~velocity_topic     wheel mode (default: /sts3215_node/velocity_cmd)
  ~wheel_step_rads    rad/s step per key in wheel mode (default: 0.5)
  ~wheel_max_rads     clamp each joint |ω| (default: 15.0)
  ~joint_states_topic feedback (default: /sts3215_node/joint_states)
  ~torque_topic       torque enable (default: /sts3215_node/torque_enable)
  ~cmd_vel_topic      twist output (default: /cmd_vel)
  ~fold_single_turn   fold cmd near feedback for single-turn servos (default: true)
"""

import sys
import select
import termios
import tty
import argparse
import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, Bool
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState

BANNER = """
╔══════════════════════════════════════════════════════╗
║           STS3215 Keyboard Teleop                    ║
╠══════════════════════════════════════════════════════╣
║  MODE: {mode:<44}║
╠══════════════════════════════════════════════════════╣
║  JOINT mode:  TAB/S-TAB select joint                 ║
║               ←/→ or a/d  move  ↑/↓ or w/s step     ║
║               c=centre  r=resync  t=torque toggle    ║
║─────────────────────────────────────────────────────║
║  WHEEL mode: press →/d for +ω, ←/a for −ω (0=no bus cmd)║
║              TAB joint  w/s step size  SPACE=stop     ║
║  TWIST mode:  w/s forward/back   a/d turn            ║
║               e/z speed up/down  SPACE=stop          ║
╠══════════════════════════════════════════════════════╣
║  q / Ctrl-C  =  quit                                 ║
╚══════════════════════════════════════════════════════╝
"""

# ANSI escape sequences for arrow keys
ARROW_UP    = '\x1b[A'
ARROW_DOWN  = '\x1b[B'
ARROW_RIGHT = '\x1b[C'
ARROW_LEFT  = '\x1b[D'


def get_key(timeout=0.1):
    """Non-blocking single-keypress read."""
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        ready, _, _ = select.select([sys.stdin], [], [], timeout)
        if ready:
            ch = sys.stdin.read(1)
            if ch == '\x1b':          # possible escape sequence
                ready2, _, _ = select.select([sys.stdin], [], [], 0.05)
                if ready2:
                    ch += sys.stdin.read(2)
            return ch
        return ''
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)


class TeleopKeyboard(Node):
    def __init__(self, mode: str):
        super().__init__('sts3215_teleop_keyboard')

        self.mode = mode

        # ── parameters ────────────────────────────────────────────────────
        self.declare_parameter('step_rad',       0.05)
        self.declare_parameter('linear_speed',   0.2)
        self.declare_parameter('angular_speed',  1.0)
        self.declare_parameter('position_topic', '/sts3215_node/position_cmd')
        self.declare_parameter('velocity_topic', '/sts3215_node/velocity_cmd')
        self.declare_parameter('wheel_step_rads', 0.5)
        self.declare_parameter('wheel_max_rads', 15.0)
        self.declare_parameter('joint_states_topic', '/sts3215_node/joint_states')
        self.declare_parameter('torque_topic',   '/sts3215_node/torque_enable')
        self.declare_parameter('cmd_vel_topic',  '/cmd_vel')

        self.declare_parameter('fold_single_turn', True)

        self.step_rad      = self.get_parameter('step_rad').value
        self.linear_speed  = self.get_parameter('linear_speed').value
        self.angular_speed = self.get_parameter('angular_speed').value
        self.fold_single_turn = self.get_parameter('fold_single_turn').value
        self.wheel_step_rads  = float(self.get_parameter('wheel_step_rads').value)
        self.wheel_max_rads   = float(self.get_parameter('wheel_max_rads').value)
        pos_topic    = self.get_parameter('position_topic').value
        vel_topic    = self.get_parameter('velocity_topic').value
        js_topic     = self.get_parameter('joint_states_topic').value
        torq_topic   = self.get_parameter('torque_topic').value
        twist_topic  = self.get_parameter('cmd_vel_topic').value

        # ── state ─────────────────────────────────────────────────────────
        self.joint_names    = []
        self.cmd_pos        = []   # commanded positions sent to the motor
        self.cmd_vel_rads   = []   # wheel mode: rad/s per joint
        self.feedback_pos   = []   # live readback (display only, never sent)
        self.selected_idx   = 0
        self.torque_enabled = True
        self._initialised   = False

        # ── publishers ────────────────────────────────────────────────────
        self.pos_pub   = self.create_publisher(Float32MultiArray, pos_topic,  10)
        self.vel_pub   = self.create_publisher(Float32MultiArray, vel_topic, 10)
        self.torq_pub  = self.create_publisher(Bool,              torq_topic, 10)
        self.twist_pub = self.create_publisher(Twist,             twist_topic, 10)

        # ── subscriber: track current joint positions ──────────────────────
        self.create_subscription(JointState, js_topic, self._js_cb, 10)

        self.get_logger().info(f'Teleop started in {mode.upper()} mode.')
        if mode == 'wheel':
            self.get_logger().info(
                'Wheel mode: motor stays still until you press → or d (positive ω) / ← or a (negative).'
            )

    def _fold_joint_to_feedback(self, i: int) -> None:
        """Map cmd[i] to the equivalent angle closest to feedback (single-turn)."""
        if not self.fold_single_turn:
            return
        if not self.feedback_pos or i >= len(self.feedback_pos):
            return
        if i >= len(self.cmd_pos):
            return
        delta = self.cmd_pos[i] - self.feedback_pos[i]
        delta = math.atan2(math.sin(delta), math.cos(delta))
        self.cmd_pos[i] = self.feedback_pos[i] + delta

    # -----------------------------------------------------------------------
    def _js_cb(self, msg: JointState):
        self.feedback_pos = list(msg.position)
        if not self._initialised and msg.position:
            # Seed the commanded position once from actual motor position
            self.joint_names  = list(msg.name)
            self.cmd_pos      = list(msg.position)
            self.cmd_vel_rads = [0.0] * len(self.joint_names)
            self._initialised = True
            self.get_logger().info(f'Tracking joints: {self.joint_names}')

    # -----------------------------------------------------------------------
    def _send_position(self):
        if not self._initialised:
            self.get_logger().warn('No joint state received yet – waiting...')
            return
        m = Float32MultiArray()
        m.data = [float(p) for p in self.cmd_pos]
        self.pos_pub.publish(m)

    def _send_twist(self, linear: float, angular: float):
        t = Twist()
        t.linear.x  = linear
        t.angular.z = angular
        self.twist_pub.publish(t)

    def _send_velocity(self):
        if not self._initialised or not self.cmd_vel_rads:
            self.get_logger().warn('No joint state yet – waiting...')
            return
        m = Float32MultiArray()
        m.data = [
            float(max(-self.wheel_max_rads, min(self.wheel_max_rads, w)))
            for w in self.cmd_vel_rads
        ]
        self.cmd_vel_rads = list(m.data)
        self.vel_pub.publish(m)

    # -----------------------------------------------------------------------
    def run(self):
        print(BANNER.format(mode=self.mode.upper()))

        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.0)
            key = get_key(timeout=0.05)

            if not key:
                continue

            # ── universal quit ─────────────────────────────────────────────
            if key in ('q', '\x03'):
                self.get_logger().info('Quit – disabling torque.')
                msg = Bool(); msg.data = False
                self.torq_pub.publish(msg)
                if self.mode == 'twist':
                    self._send_twist(0.0, 0.0)
                elif self.mode == 'wheel':
                    for i in range(len(self.cmd_vel_rads)):
                        self.cmd_vel_rads[i] = 0.0
                    self._send_velocity()
                break

            # ── JOINT mode ─────────────────────────────────────────────────
            if self.mode == 'joint':
                self._handle_joint_key(key)

            elif self.mode == 'wheel':
                self._handle_wheel_key(key)

            # ── TWIST mode ─────────────────────────────────────────────────
            elif self.mode == 'twist':
                self._handle_twist_key(key)

    # -----------------------------------------------------------------------
    def _handle_joint_key(self, key: str):
        if not self._initialised:
            print('  Waiting for joint_states ...')
            return

        n = len(self.joint_names)

        if key == '\t':                                   # TAB → next joint
            self.selected_idx = (self.selected_idx + 1) % n
        elif key == '\x1b[Z':                             # Shift-TAB → prev
            self.selected_idx = (self.selected_idx - 1) % n

        elif key in (ARROW_RIGHT, 'd'):                   # move +step
            self.cmd_pos[self.selected_idx] += self.step_rad
            self._fold_joint_to_feedback(self.selected_idx)
            self._send_position()
        elif key in (ARROW_LEFT, 'a'):                    # move -step
            self.cmd_pos[self.selected_idx] -= self.step_rad
            self._fold_joint_to_feedback(self.selected_idx)
            self._send_position()

        elif key in (ARROW_UP, 'w'):                      # increase step size
            self.step_rad = min(self.step_rad + 0.05, 1.0)
        elif key in (ARROW_DOWN, 's'):                    # decrease step size
            self.step_rad = max(self.step_rad - 0.05, 0.01)

        elif key == 'c':                                  # centre selected joint
            self.cmd_pos[self.selected_idx] = 3.14159
            self._fold_joint_to_feedback(self.selected_idx)
            self._send_position()

        elif key == 'r':                                  # resync cmd to actual
            self.cmd_pos = list(self.feedback_pos)
            print('\n  [Resynced commanded position to actual motor position]')

        elif key == 't':                                  # toggle torque
            self.torque_enabled = not self.torque_enabled
            msg = Bool(); msg.data = self.torque_enabled
            self.torq_pub.publish(msg)

        else:
            return   # unknown key – no status update

        self._print_joint_status()

    def _print_joint_status(self):
        n = len(self.joint_names)
        sel = self.joint_names[self.selected_idx]
        cmd = self.cmd_pos[self.selected_idx]
        actual = self.feedback_pos[self.selected_idx] if self.feedback_pos else 0.0
        print(f'\r  [{self.selected_idx+1}/{n}] {sel:<18}'
              f'  cmd={cmd:+.3f}  actual={actual:+.3f} rad'
              f'  step={self.step_rad:.2f}'
              f'  torque={"ON " if self.torque_enabled else "OFF"}'
              f'  (r=resync)     ',
              end='', flush=True)

    def _handle_wheel_key(self, key: str):
        if not self._initialised:
            print('  Waiting for joint_states ...')
            return

        n = len(self.joint_names)
        changed = False

        if key == '\t':
            self.selected_idx = (self.selected_idx + 1) % n
        elif key == '\x1b[Z':
            self.selected_idx = (self.selected_idx - 1) % n

        elif key in (ARROW_RIGHT, 'd'):
            self.cmd_vel_rads[self.selected_idx] += self.wheel_step_rads
            changed = True
        elif key in (ARROW_LEFT, 'a'):
            self.cmd_vel_rads[self.selected_idx] -= self.wheel_step_rads
            changed = True

        elif key in (ARROW_UP, 'w'):
            self.wheel_step_rads = min(self.wheel_step_rads + 0.1, 5.0)
        elif key in (ARROW_DOWN, 's'):
            self.wheel_step_rads = max(self.wheel_step_rads - 0.1, 0.1)

        elif key == ' ':
            self.cmd_vel_rads = [0.0] * n
            changed = True

        elif key == 't':
            self.torque_enabled = not self.torque_enabled
            msg = Bool()
            msg.data = self.torque_enabled
            self.torq_pub.publish(msg)

        else:
            return

        if changed:
            self._send_velocity()

        om = self.cmd_vel_rads[self.selected_idx]
        print(f'\r  [{self.selected_idx+1}/{n}] {self.joint_names[self.selected_idx]:<18}'
              f'  ω={om:+.2f} rad/s  step={self.wheel_step_rads:.2f}'
              f'  torque={"ON " if self.torque_enabled else "OFF"}'
              f'  SPACE=stop     ',
              end='', flush=True)

    # -----------------------------------------------------------------------
    def _handle_twist_key(self, key: str):
        linear = angular = 0.0
        changed = True

        if   key in (ARROW_UP,    'w'): linear  =  self.linear_speed
        elif key in (ARROW_DOWN,  's'): linear  = -self.linear_speed
        elif key in (ARROW_LEFT,  'a'): angular =  self.angular_speed
        elif key in (ARROW_RIGHT, 'd'): angular = -self.angular_speed
        elif key == ' ':                pass      # stop (zero already set)
        elif key == 'e':
            self.linear_speed  = min(self.linear_speed  + 0.05, 2.0)
            self.angular_speed = min(self.angular_speed + 0.1,  3.0)
        elif key == 'z':
            self.linear_speed  = max(self.linear_speed  - 0.05, 0.05)
            self.angular_speed = max(self.angular_speed - 0.1,  0.1)
        else:
            changed = False

        if changed:
            self._send_twist(linear, angular)
            print(f'\r  linear={linear:+.2f} m/s  angular={angular:+.2f} rad/s'
                  f'  (max lin={self.linear_speed:.2f}  ang={self.angular_speed:.2f})     ',
                  end='', flush=True)


# ---------------------------------------------------------------------------
def main():
    parser = argparse.ArgumentParser(add_help=False)
    parser.add_argument('--mode', choices=['joint', 'twist', 'wheel'], default='joint')
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = TeleopKeyboard(mode=args.mode)
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
        print('\nTeleop stopped.')


if __name__ == '__main__':
    main()
