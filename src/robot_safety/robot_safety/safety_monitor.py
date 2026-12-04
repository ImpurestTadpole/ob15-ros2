#!/usr/bin/env python3
"""
safety_monitor.py — Higher-level safety monitor.

Watches for indications of collision or runaway motion, and triggers E-stop
if detected. Enabled by default (see safety.launch.py); expand detection
sources as more hardware becomes available to test with.

Detection sources:
  - IMU spike: linear acceleration above threshold suggests impact
  - IMU staleness: no IMU message within imu_timeout_s fails safe to E-stop
  - Self-collision: /self_collision (from self_collision_monitor, a MoveIt
    collision check against live joint_states) latches E-stop when true.
    Opt-in via require_self_collision_monitor -- if that node isn't
    launched (e.g. arms not attached yet), silence on this topic does NOT
    fail-safe, unlike the IMU.
  - Wheel current spike: motor stall against an obstacle (TODO)
  - Velocity mismatch: commanded velocity vs measured velocity disagreement (TODO)

Outputs:
  /e_stop  std_msgs/Bool   true = stop everything

Services (the ONLY way for anything else to trigger or clear the E-stop: publishing
/e_stop directly is overwritten by this node's 10 Hz timer within 0.1 s):
  ~/set_estop      std_srvs/SetBool   true = latch E-stop, false = clear it
  ~/trigger_estop  std_srvs/Trigger   latch E-stop
  ~/reset_estop    std_srvs/Trigger   clear it
A latched E-stop stays on until cleared, whatever the detection sources say, AND ACROSS RESTARTS: the latch is saved to `estop_latch_file` whenever it
changes and a restarted monitor starts latched if it was latched (or if it has no valid saved state); see estop_state.py and `estop_startup_policy`. A restart of
the nav stack therefore never releases a latched e-stop; only a deliberate reset does.

This is the single authoritative /e_stop publisher -- other nodes (e.g.
self_collision_monitor) publish their own narrower topic and this node
folds it in, rather than also publishing /e_stop directly. See
robot_web_ui/README.md's "E-STOP" section for why two uncoordinated
publishers on one topic is a real bug.

Parameters:
  imu_topic                    default /imu
  imu_target_frame             default ''   (empty = use the IMU's own axes, z assumed
                               vertical). Set e.g. 'base_link' for an IMU that isn't
                               mounted z-up, like the head RealSense (optical frame, and
                               the head tilts): accel is rotated into that frame via TF
                               before z is dropped.
  require_imu                  default True (False = no IMU on this robot: skip the
                               stale-IMU fail-safe and impact detection entirely)
  startup_grace_s              default 10.0 (no stale-IMU E-stop before this)
  cmd_vel_topic                default /cmd_vel
  odom_topic                   default /odom
  accel_threshold_m_s2         default 8.0  (about 0.8g — heavy bump)
  imu_timeout_s                default 0.5  (fail safe to E-stop if IMU goes silent)
  self_collision_topic         default /self_collision
  require_self_collision_monitor default False (fail safe if that topic goes silent too)
  self_collision_timeout_s     default 0.5
  velocity_mismatch_threshold  default 0.5 m/s for 1.0s sustained
  estop_startup_policy         default persist  (persist | latched | clear: see estop_state.py)
  estop_latch_file             default ~/.ros/ob15_estop_latch.json
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from robot_safety.estop_state import DEFAULT_FILE, decide_start, read_state, write_state


def _rotate(q, v):
    """Rotate vector v=(x, y, z) by unit quaternion q=(x, y, z, w)."""
    qx, qy, qz, qw = q
    vx, vy, vz = v
    # t = 2 * cross(q.xyz, v); v' = v + w*t + cross(q.xyz, t)
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    return (
        vx + qw * tx + (qy * tz - qz * ty),
        vy + qw * ty + (qz * tx - qx * tz),
        vz + qw * tz + (qx * ty - qy * tx),
    )


class SafetyMonitor(Node):
    def __init__(self, **node_kwargs):                # node_kwargs: parameter_overrides etc. (tests); the launch file never passes any
        super().__init__('safety_monitor', **node_kwargs)

        self.declare_parameter('imu_topic', '/imu')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('estop_topic', '/e_stop')
        self.declare_parameter('accel_threshold_m_s2', 8.0)
        self.declare_parameter('velocity_mismatch_threshold', 0.5)
        self.declare_parameter('velocity_mismatch_duration_s', 1.0)
        self.declare_parameter('imu_timeout_s', 0.5)
        self.declare_parameter('self_collision_topic', '/self_collision')
        self.declare_parameter('require_self_collision_monitor', False)
        self.declare_parameter('self_collision_timeout_s', 0.5)
        self.declare_parameter('startup_grace_s', 10.0)
        self.declare_parameter('imu_target_frame', '')
        self.declare_parameter('require_imu', True)
        self.declare_parameter('estop_startup_policy', 'persist')
        self.declare_parameter('estop_latch_file', DEFAULT_FILE)

        self.accel_threshold = self.get_parameter('accel_threshold_m_s2').value
        self.imu_timeout_s = self.get_parameter('imu_timeout_s').value
        self.require_self_collision_monitor = self.get_parameter(
            'require_self_collision_monitor'
        ).value
        self.self_collision_timeout_s = self.get_parameter('self_collision_timeout_s').value
        self.startup_grace_s = self.get_parameter('startup_grace_s').value
        self.imu_target_frame = self.get_parameter('imu_target_frame').value
        self.require_imu = self.get_parameter('require_imu').value

        # Rotation target_frame <- imu frame, refreshed at 20 Hz rather than per message
        # (the RealSense IMU runs at ~200 Hz; the head joints only move at servo speed).
        self._imu_rotation = None
        self._imu_frame = None
        if self.imu_target_frame:
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.create_timer(0.05, self._refresh_imu_rotation)

        if self.require_imu:
            # Sensor-data (best-effort) QoS: a RELIABLE subscriber never matches a
            # best-effort publisher such as realsense2_camera's /camera/camera/imu, so the
            # stale-IMU fail-safe would latch E-stop with the IMU publishing fine.
            self.imu_sub = self.create_subscription(
                Imu, self.get_parameter('imu_topic').value, self._on_imu, qos_profile_sensor_data,
            )
        else:
            self.get_logger().warn(
                'require_imu=false: no IMU impact detection and no stale-IMU fail-safe'
            )
        self.self_collision_sub = self.create_subscription(
            Bool, self.get_parameter('self_collision_topic').value, self._on_self_collision, 10,
        )
        self.cmd_sub = self.create_subscription(
            Twist, self.get_parameter('cmd_vel_topic').value, self._on_cmd, 10,
        )
        self.odom_sub = self.create_subscription(
            Odometry, self.get_parameter('odom_topic').value, self._on_odom, 10,
        )
        self.estop_pub = self.create_publisher(
            Bool, self.get_parameter('estop_topic').value, 10,
        )
        self.reset_estop_srv = self.create_service(
            Trigger, '~/reset_estop', self._on_reset_estop,
        )
        self.set_estop_srv = self.create_service(SetBool, '~/set_estop', self._on_set_estop)
        self.trigger_estop_srv = self.create_service(Trigger, '~/trigger_estop', self._on_trigger_estop)
        self.external_estop = False   # latched by set_estop/trigger_estop until cleared

        # The e-stop survives a restart: start latched when it was latched (or when nothing valid was saved), see estop_state.py.
        self.latch_file = str(self.get_parameter('estop_latch_file').value)
        policy = str(self.get_parameter('estop_startup_policy').value)
        saved = read_state(self.latch_file)
        start_latched, why = decide_start(policy, saved)
        # keep the ORIGINAL reason across restarts (do not nest "latched because it was latched because ...")
        self.latch_reason = str(saved.get('reason') or 'unknown') if (policy == 'persist' and saved and saved['latched']) else 'startup latch'
        self._persisted: bool | None = None
        self.estop_state = start_latched
        self.external_estop = start_latched
        if start_latched:
            self.get_logger().warn(
                f'E-STOP STARTS LATCHED ({why}). Clear it deliberately (/safety_monitor/reset_estop or the web panel) once it is safe.'
            )
        self.latest_cmd = Twist()
        self.latest_odom = Odometry()
        self.last_imu_time = None
        self.last_self_collision_time = None
        self.self_collision_active = False
        self.start_time = self.get_clock().now()

        # Publish initial state, and fail-safe if the IMU goes stale
        self.create_timer(0.1, self._publish_estop)

        self.get_logger().info(
            f'safety_monitor: accel_threshold={self.accel_threshold} m/s², '
            f'imu_topic={self.get_parameter("imu_topic").value if self.require_imu else "none"}, '
            f'imu_target_frame={self.imu_target_frame or "(imu axes)"}'
        )

    def _refresh_imu_rotation(self):
        if self._imu_frame is None:
            return
        try:
            tf = self.tf_buffer.lookup_transform(
                self.imu_target_frame, self._imu_frame, Time()
            )
        except TransformException as exc:
            self.get_logger().warn(
                f'No TF {self.imu_target_frame} <- {self._imu_frame} yet ({exc}); '
                f'IMU impact detection paused (stale-IMU fail-safe still active)',
                throttle_duration_sec=10.0,
            )
            return
        r = tf.transform.rotation
        self._imu_rotation = (r.x, r.y, r.z, r.w)

    def _on_imu(self, msg: Imu):
        self.last_imu_time = self.get_clock().now()
        a = (msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z)
        if self.imu_target_frame:
            self._imu_frame = msg.header.frame_id
            if self._imu_rotation is None:
                return  # message still counts as a heartbeat; no impact check without TF
            a = _rotate(self._imu_rotation, a)
        ax, ay = a[0], a[1]
        # Don't include z because it includes gravity; we want only horizontal impacts
        magnitude = (ax * ax + ay * ay) ** 0.5
        if magnitude > self.accel_threshold:
            if not self.estop_state:
                self.get_logger().warn(
                    f'IMU impact detected: {magnitude:.2f} m/s² > '
                    f'{self.accel_threshold} m/s² — triggering E-stop'
                )
            self.estop_state = True
            self.latch_reason = f'IMU impact {magnitude:.1f} m/s2'

    def _on_self_collision(self, msg: Bool):
        self.last_self_collision_time = self.get_clock().now()
        if msg.data:
            if not self.estop_state:
                self.get_logger().warn(
                    'Self-collision detected (self_collision_monitor) — triggering E-stop'
                )
            self.self_collision_active = True
            self.estop_state = True
            self.latch_reason = 'self-collision'
        else:
            self.self_collision_active = False

    def _on_cmd(self, msg: Twist):
        self.latest_cmd = msg

    def _on_odom(self, msg: Odometry):
        self.latest_odom = msg
        # TODO: velocity mismatch detection (compare cmd_vel to odom.twist.twist)

    def _publish_estop(self):
        # Grace period: BNO055 (and self_collision_monitor, if required) take longer to
        # publish their first message than the stale timeouts below -- without this, the
        # stale check always trips at startup (before the driver has even configured the
        # device), latches E-stop, and nothing ever clears it. Don't fail-safe on a sensor
        # we haven't seen YET; only on one we've seen and then lost, once past this window.
        past_grace = (
            (self.get_clock().now() - self.start_time).nanoseconds
            > self.startup_grace_s * 1e9
        )

        imu_stale = self.require_imu and past_grace and (
            self.last_imu_time is None
            or (self.get_clock().now() - self.last_imu_time).nanoseconds
            > self.imu_timeout_s * 1e9
        )
        if imu_stale and not self.estop_state:
            self.get_logger().error(
                f'IMU data stale (no message for >{self.imu_timeout_s}s) — '
                f'failing safe, triggering E-stop'
            )

        self_collision_stale = past_grace and (
            self.require_self_collision_monitor
            and (
                self.last_self_collision_time is None
                or (self.get_clock().now() - self.last_self_collision_time).nanoseconds
                > self.self_collision_timeout_s * 1e9
            )
        )
        if self_collision_stale and not self.estop_state:
            self.get_logger().error(
                f'self_collision_monitor data stale (no message for '
                f'>{self.self_collision_timeout_s}s) — failing safe, triggering E-stop'
            )

        if (imu_stale or self_collision_stale) and not self.estop_state:
            self.latch_reason = 'IMU data stale' if imu_stale else 'self_collision_monitor data stale'
        self.estop_state = (
            self.estop_state or imu_stale or self.self_collision_active or self_collision_stale
            or self.external_estop
        )

        msg = Bool()
        msg.data = self.estop_state
        self.estop_pub.publish(msg)
        self._persist()

    def _persist(self, why: str = '') -> None:
        """Save the latch whenever it changes. A failed write is retried every tick and reported; a latch that cannot be saved is the dangerous case."""
        if self._persisted is self.estop_state:
            return
        if self.estop_state and why:
            self.latch_reason = why
        try:
            write_state(self.latch_file, self.estop_state, self.latch_reason if self.estop_state else 'cleared')
            self._persisted = self.estop_state
        except OSError as exc:
            self.get_logger().error(
                f'cannot save the e-stop state to {self.latch_file} ({exc}): a restart would NOT remember it',
                throttle_duration_sec=30.0,
            )

    def _latch_external(self, why: str) -> None:
        if not self.estop_state:
            self.get_logger().warn(f'E-stop latched by {why}')
        self.external_estop = True
        self.estop_state = True
        msg = Bool()
        msg.data = True
        self.estop_pub.publish(msg)   # don't wait for the 10 Hz timer
        self._persist(why)

    def _on_set_estop(self, request, response):
        if request.data:
            self._latch_external('set_estop service')
            response.message = 'E-stop latched'
        else:
            self._clear()
            response.message = 'E-stop cleared'
        response.success = True
        return response

    def _on_trigger_estop(self, _request, response):
        self._latch_external('trigger_estop service')
        response.success = True
        response.message = 'E-stop latched'
        return response

    def _clear(self) -> None:
        self.external_estop = False
        self.self_collision_active = False
        self.estop_state = False
        msg = Bool()
        msg.data = False
        self.estop_pub.publish(msg)
        self._persist()

    def _on_reset_estop(self, _request, response):
        self.external_estop = False
        self.estop_state = False
        self._persist()
        self.get_logger().info('E-stop cleared')
        response.success = True
        response.message = 'E-stop cleared'
        return response


def main(args=None):
    rclpy.init(args=args)
    node = SafetyMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
