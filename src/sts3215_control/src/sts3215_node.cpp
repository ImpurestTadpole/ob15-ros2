/**
 * sts3215_node.cpp  –  Pure hardware driver for Feetech STS3215 serial bus servos
 *
 * This node is deliberately robot-agnostic. It knows about MOTORS, not robots.
 * Kinematics (diff-drive, kiwi, arm trajectory) belong in the robot description
 * package — see my_robot_description/scripts/ for examples.
 *
 * ── Topics published ─────────────────────────────────────────────────────────
 *   ~/joint_states    sensor_msgs/JointState       position (rad), velocity (rad/s), effort
 *   /diagnostics      diagnostic_msgs/DiagnosticArray  voltage, temp, load per motor
 *
 * ── Topics subscribed ────────────────────────────────────────────────────────
 *   ~/position_cmd    std_msgs/Float32MultiArray   target positions in radians (one per joint)
 *   ~/velocity_cmd    std_msgs/Float32MultiArray   target velocities in rad/s  (one per joint)
 *   ~/torque_enable   std_msgs/Bool                enable / disable torque on all motors
 *
 * ── Services ─────────────────────────────────────────────────────────────────
 *   ~/set_zero_offset sts3215_control/SetZeroOffset  set current position as zero
 *   ~/scan_bus        sts3215_control/ScanBus         discover all motor IDs on bus
 *   ~/torque_enable_srv std_srvs/SetBool              enable/disable torque via service
 *
 * ── Parameters ───────────────────────────────────────────────────────────────
 *   port              string    /dev/sts_servos   serial port (udev symlink)
 *   baud_rate         int       1000000
 *   motor_ids         int[]     [1]               bus IDs
 *   joint_names       string[]  ["joint_1"]       matching ROS joint names
 *   feedback_hz       double    50.0              joint_states publish rate
 *   diag_hz           double    1.0               diagnostics publish rate
 *   default_speed     int       1500              raw speed fallback (0–3400)
 *   default_acc       int       50                raw accel fallback (0–254)
 *   joint_speeds      int[]     []                per-joint speed overrides
 *   joint_accs        int[]     []                per-joint accel overrides
 *   joint_offsets     double[]  []                per-joint zero offsets (rad)
 *   joint_directions  int[]     []                per-joint direction: 1 or -1
 *   operating_mode    string    "servo"           "servo" (position) or "wheel" (velocity / WriteSpe)
 *   allow_mode_switch bool      false             let position/velocity_cmd rewrite EEPROM mode
 *   cmd_timeout_sec   double    0.0               wheel mode: zero speeds if velocity_cmd stops (0 = off)
 */

#include <algorithm>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <diagnostic_updater/diagnostic_updater.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>

#include "sts3215_control/srv/set_zero_offset.hpp"
#include "sts3215_control/srv/scan_bus.hpp"

#include "SCServo.h"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>
#include <mutex>
#include <chrono>
#include <thread>

// ── SDK limits ────────────────────────────────────────────────────────────────
static constexpr int    STS_MAX_SPEED_RAW = 3400;
static constexpr int    STS_MAX_ACC_RAW   = 254;

static uint16_t clampSpeedRaw(int v)
{ return static_cast<uint16_t>(std::max(0, std::min(STS_MAX_SPEED_RAW, v))); }

static uint8_t clampAccRaw(int v)
{ return static_cast<uint8_t>(std::max(0, std::min(STS_MAX_ACC_RAW, v))); }

// ── Physical constants ────────────────────────────────────────────────────────
static constexpr double RAW_MAX     = 4095.0;
static constexpr double RAW_TO_RAD  = (2.0 * M_PI) / RAW_MAX;
static constexpr double RAD_TO_RAW  = RAW_MAX / (2.0 * M_PI);
// 1 raw speed unit = 0.0146 rpm = 0.001529 rad/s
static constexpr double SPD_TO_RADS = 0.001529;
static constexpr double RADS_TO_SPD = 1.0 / SPD_TO_RADS;
static constexpr double LOAD_TO_EFF = 1.0 / 1000.0;

// ── Diagnostics thresholds ────────────────────────────────────────────────────
static constexpr double VOLTAGE_WARN  = 10.0;
static constexpr double VOLTAGE_ERROR =  8.5;
static constexpr double TEMP_WARN     = 65.0;
static constexpr double TEMP_ERROR    = 75.0;
static constexpr double LOAD_WARN     = 0.80;
static constexpr double LOAD_ERROR    = 0.95;

// ─────────────────────────────────────────────────────────────────────────────

class Sts3215Node : public rclcpp::Node
{
public:
  Sts3215Node()
  : Node("sts3215_node"),
    diag_updater_(this)
  {
    // ── parameters ───────────────────────────────────────────────────────────
    declare_parameter("port",             "/dev/sts_servos");
    declare_parameter("baud_rate",        1000000);
    declare_parameter("motor_ids",        std::vector<int64_t>{1});
    declare_parameter("joint_names",      std::vector<std::string>{"joint_1"});
    declare_parameter("feedback_hz",      50.0);
    declare_parameter("diag_hz",          1.0);
    declare_parameter("default_speed",    1500);
    declare_parameter("default_acc",      50);
    declare_parameter("joint_speeds",     std::vector<int64_t>{});
    declare_parameter("joint_accs",       std::vector<int64_t>{});
    declare_parameter("joint_offsets",    std::vector<double>{});
    // Read-only motors: other servos sharing this bus (e.g. an arm driven by LeRobot)
    // whose positions we only report. Never InitMotor'd, torqued, commanded, or
    // de-torqued on shutdown -- only ReadPos. Published on ~/readonly_joint_states.
    declare_parameter("readonly_ids",         std::vector<int64_t>{});
    declare_parameter("readonly_joint_names", std::vector<std::string>{});
    declare_parameter("readonly_directions",  std::vector<int64_t>{});
    declare_parameter("readonly_offsets",     std::vector<double>{});
    declare_parameter("readonly_hz",          10.0);
    // Opt-in commanding of the read-only group (MoveIt trajectory execution). Stays
    // read-only until ~/readonly_torque true: that first sets Goal_Position to the
    // present position (so the arm can't snap to a stale goal register) and only then
    // enables torque. Speed-capped: raw steps/s (4096 steps = 1 rev), 1500 ~ 130 deg/s.
    declare_parameter("readonly_max_speed",   1500);
    declare_parameter("readonly_acc",         50);
    declare_parameter("joint_directions", std::vector<int64_t>{});
    declare_parameter("operating_mode",   "servo");
    // A velocity_cmd to a servo-mode node (or position_cmd to a wheel-mode node) used
    // to silently rewrite every motor's EEPROM Operating_Mode -- e.g. a stray message
    // to head_feedback_node would turn the head into a continuous-rotation wheel.
    // Now such commands are rejected unless this is true.
    declare_parameter("allow_mode_switch", false);
    // Wheel-mode watchdog: if no velocity_cmd arrives for this long, command zero speed
    // (covers the kinematics node crashing mid-motion). 0 = off (keyboard teleop sends
    // one message per keypress and relies on the speed latching).
    declare_parameter("cmd_timeout_sec",  0.0);

    port_          = get_parameter("port").as_string();
    baud_rate_     = static_cast<int>(get_parameter("baud_rate").as_int());
    auto ids_p     = get_parameter("motor_ids").as_integer_array();
    joint_names_   = get_parameter("joint_names").as_string_array();
    feedback_hz_   = get_parameter("feedback_hz").as_double();
    diag_hz_       = get_parameter("diag_hz").as_double();
    default_speed_ = static_cast<int>(get_parameter("default_speed").as_int());
    default_acc_   = static_cast<int>(get_parameter("default_acc").as_int());

    for (auto id : ids_p) motor_ids_.push_back(static_cast<uint8_t>(id));
    n_motors_ = motor_ids_.size();

    if (joint_names_.size() != n_motors_) {
      joint_names_.clear();
      for (size_t i = 0; i < n_motors_; ++i)
        joint_names_.push_back("joint_" + std::to_string(i + 1));
    }

    auto spd_p = get_parameter("joint_speeds").as_integer_array();
    auto acc_p = get_parameter("joint_accs").as_integer_array();
    auto ofs_p = get_parameter("joint_offsets").as_double_array();
    auto dir_p = get_parameter("joint_directions").as_integer_array();

    joint_speeds_.assign(n_motors_, default_speed_);
    joint_accs_.assign(n_motors_, default_acc_);
    joint_offsets_.assign(n_motors_, 0.0);
    joint_directions_.assign(n_motors_, 1);
    joint_pos_.assign(n_motors_, 0.0);
    joint_vel_.assign(n_motors_, 0.0);
    joint_eff_.assign(n_motors_, 0.0);
    motor_voltage_.assign(n_motors_, 0.0);
    motor_temp_.assign(n_motors_, 0.0);

    for (size_t i = 0; i < n_motors_ && i < spd_p.size(); ++i)
      joint_speeds_[i] = static_cast<int>(spd_p[i]);
    for (size_t i = 0; i < n_motors_ && i < acc_p.size(); ++i)
      joint_accs_[i]   = static_cast<int>(acc_p[i]);
    for (size_t i = 0; i < n_motors_ && i < ofs_p.size(); ++i)
      joint_offsets_[i] = ofs_p[i];
    for (size_t i = 0; i < n_motors_ && i < dir_p.size(); ++i)
      joint_directions_[i] = (dir_p[i] >= 0) ? 1 : -1;

    auto ro_ids = get_parameter("readonly_ids").as_integer_array();
    ro_names_   = get_parameter("readonly_joint_names").as_string_array();
    auto ro_dir = get_parameter("readonly_directions").as_integer_array();
    auto ro_ofs = get_parameter("readonly_offsets").as_double_array();
    if (ro_names_.size() != ro_ids.size()) {
      throw std::runtime_error("readonly_joint_names must match readonly_ids in length");
    }
    for (size_t i = 0; i < ro_ids.size(); ++i) {
      auto id = static_cast<uint8_t>(ro_ids[i]);
      if (std::find(motor_ids_.begin(), motor_ids_.end(), id) != motor_ids_.end()) {
        throw std::runtime_error("readonly id " + std::to_string(id) + " is also in motor_ids");
      }
      ro_ids_.push_back(id);
      ro_dirs_.push_back(i < ro_dir.size() && ro_dir[i] < 0 ? -1 : 1);
      ro_offs_.push_back(i < ro_ofs.size() ? ro_ofs[i] : 0.0);
    }
    ro_pos_.assign(ro_ids_.size(), 0.0);
    ro_max_speed_ = clampSpeedRaw(static_cast<int>(get_parameter("readonly_max_speed").as_int()));
    if (ro_max_speed_ == 0) {  // STS reads speed 0 as "maximum speed" -- never for an arm
      RCLCPP_WARN(get_logger(), "readonly_max_speed 0 means full speed on STS; using 1500");
      ro_max_speed_ = 1500;
    }
    ro_acc_       = clampAccRaw(static_cast<int>(get_parameter("readonly_acc").as_int()));

    // ── open bus ─────────────────────────────────────────────────────────────
    if (!servo_.begin(baud_rate_, port_.c_str())) {
      RCLCPP_FATAL(get_logger(), "Cannot open %s at %d baud -- if the error above is "
                   "\"Device or resource busy\" or \"already locked\", another process "
                   "owns this bus (a second nav_bringup, or LeRobot). Find it with: fuser -v %s",
                   port_.c_str(), baud_rate_, port_.c_str());
      throw std::runtime_error("Cannot open servo port");
    }
    RCLCPP_INFO(get_logger(), "Opened %s @ %d baud, %zu motor(s)",
                port_.c_str(), baud_rate_, n_motors_);

    const std::string op_mode = get_parameter("operating_mode").as_string();
    uint8_t boot_mode = SMS_STS_MODE_SERVO;
    if (op_mode == "wheel" || op_mode == "velocity") {
      boot_mode = SMS_STS_MODE_WHEEL_CLOSED;
    }
    RCLCPP_INFO(get_logger(), "operating_mode=%s → InitMotor mode %u",
                op_mode.c_str(), boot_mode);

    boot_mode_ = boot_mode;  // initMotorLocked's WriteSpe uses default_acc_, already set
    for (auto id : motor_ids_) {
      if (initMotorLocked(id, boot_mode)) RCLCPP_INFO(get_logger(), "Motor ID %d OK", id);
      else RCLCPP_ERROR(get_logger(), "InitMotor failed for ID %d after retries", id);
    }
    hw_wheel_mode_ = (boot_mode == SMS_STS_MODE_WHEEL_CLOSED);

    allow_mode_switch_ = get_parameter("allow_mode_switch").as_bool();
    cmd_timeout_sec_   = get_parameter("cmd_timeout_sec").as_double();
    feedback_fail_.assign(n_motors_, 0);

    // ── publishers ───────────────────────────────────────────────────────────
    js_pub_ = create_publisher<sensor_msgs::msg::JointState>("~/joint_states", 10);

    // ── subscribers ──────────────────────────────────────────────────────────
    pos_sub_ = create_subscription<std_msgs::msg::Float32MultiArray>(
      "~/position_cmd", 10,
      [this](std_msgs::msg::Float32MultiArray::SharedPtr m){ positionCb(m); });

    vel_sub_ = create_subscription<std_msgs::msg::Float32MultiArray>(
      "~/velocity_cmd", 10,
      [this](std_msgs::msg::Float32MultiArray::SharedPtr m){ velocityCb(m); });

    torque_sub_ = create_subscription<std_msgs::msg::Bool>(
      "~/torque_enable", 10,
      [this](std_msgs::msg::Bool::SharedPtr m){ setTorque(m->data); });

    // ── services ─────────────────────────────────────────────────────────────
    zero_srv_ = create_service<sts3215_control::srv::SetZeroOffset>(
      "~/set_zero_offset",
      [this](const sts3215_control::srv::SetZeroOffset::Request::SharedPtr req,
                   sts3215_control::srv::SetZeroOffset::Response::SharedPtr res)
      { setZeroOffsetCb(req, res); });

    scan_srv_ = create_service<sts3215_control::srv::ScanBus>(
      "~/scan_bus",
      [this](const sts3215_control::srv::ScanBus::Request::SharedPtr req,
                   sts3215_control::srv::ScanBus::Response::SharedPtr res)
      { scanBusCb(req, res); });

    torque_srv_ = create_service<std_srvs::srv::SetBool>(
      "~/torque_enable_srv",
      [this](const std_srvs::srv::SetBool::Request::SharedPtr req,
                   std_srvs::srv::SetBool::Response::SharedPtr res)
      {
        setTorque(req->data);
        res->success = true;
        res->message = req->data ? "Torque enabled" : "Torque disabled";
      });

    // Hands the serial port to another process (LeRobot's ob15_host / pre-position
    // runner) and takes it back. false: zero wheel speeds, close the port (torque is
    // left as-is so the head/arms keep holding), keep publishing last-known joint
    // states so TF stays connected. true: reopen + InitMotor. Two processes on one
    // Feetech bus corrupt each other's packets, so nothing else may open this port
    // until this returns success for false.
    enable_bus_srv_ = create_service<std_srvs::srv::SetBool>(
      "~/enable_bus",
      [this](const std_srvs::srv::SetBool::Request::SharedPtr req,
                   std_srvs::srv::SetBool::Response::SharedPtr res)
      { enableBusCb(req->data, res); });

    // ── diagnostics ──────────────────────────────────────────────────────────
    diag_updater_.setHardwareID("STS3215-bus@" + port_);
    for (size_t i = 0; i < n_motors_; ++i) {
      std::string name = "Motor ID " + std::to_string(motor_ids_[i])
                       + " (" + joint_names_[i] + ")";
      diag_updater_.add(name,
        [this, i](diagnostic_updater::DiagnosticStatusWrapper & stat)
        { motorDiag(stat, i); });
    }

    // ── timers ───────────────────────────────────────────────────────────────
    auto fb_ms   = std::chrono::milliseconds(static_cast<int>(1000.0 / feedback_hz_));
    auto diag_ms = std::chrono::milliseconds(static_cast<int>(1000.0 / diag_hz_));
    feedback_timer_ = create_wall_timer(fb_ms,   [this](){ publishFeedback(); });
    if (!ro_ids_.empty()) {
      ro_pub_ = create_publisher<sensor_msgs::msg::JointState>("~/readonly_joint_states", 10);
      auto ro_ms = std::chrono::milliseconds(
        static_cast<int>(1000.0 / get_parameter("readonly_hz").as_double()));
      ro_timer_ = create_wall_timer(ro_ms, [this](){ publishReadonly(); });
      ro_torque_srv_ = create_service<std_srvs::srv::SetBool>(
        "~/readonly_torque",
        [this](const std_srvs::srv::SetBool::Request::SharedPtr req,
                     std_srvs::srv::SetBool::Response::SharedPtr res)
        { readonlyTorqueCb(req->data, res); });
      ro_cmd_sub_ = create_subscription<std_msgs::msg::Float32MultiArray>(
        "~/readonly_position_cmd", 10,
        [this](std_msgs::msg::Float32MultiArray::SharedPtr m){ readonlyPositionCb(m); });
      RCLCPP_INFO(get_logger(), "%zu read-only motor(s) reported on ~/readonly_joint_states",
                  ro_ids_.size());
    }
    diag_timer_     = create_wall_timer(diag_ms, [this](){ diag_updater_.force_update(); });

    RCLCPP_INFO(get_logger(),
      "sts3215_node ready — %zu joint(s), feedback %.0f Hz, diag %.0f Hz",
      n_motors_, feedback_hz_, diag_hz_);
  }

  ~Sts3215Node()
  {
    std::lock_guard<std::mutex> lock(servo_mutex_);
    if (!bus_enabled_) return;  // released to another process -- not ours to touch
    for (auto id : motor_ids_) servo_.EnableTorque(id, 0);
    servo_.end();
    RCLCPP_INFO(get_logger(), "Servo bus closed.");
  }

private:
  // ── Helpers ──────────────────────────────────────────────────────────────
  static int clampRaw(int v) { return std::max(0, std::min(4095, v)); }

  int toRaw(size_t i, double rad) const
  {
    double adj = joint_directions_[i] * rad + joint_offsets_[i];
    return clampRaw(static_cast<int>(adj * RAD_TO_RAW));
  }

  double fromRaw(size_t i, int raw) const
  {
    return joint_directions_[i] * (raw * RAW_TO_RAD - joint_offsets_[i]);
  }

  /**
   * Call with servo_mutex_ held (or before any timer/callback exists).
   * Puts one motor in `mode` with torque on. Retries, because a single dropped
   * packet at boot used to leave a wheel dead until the next mode switch.
   * Operating_Mode lives in EEPROM: only rewrite it when it actually differs, so a
   * restart doesn't burn an EEPROM write cycle per motor. In wheel mode the goal
   * speed is zeroed BEFORE torque-on -- a stale GOAL_SPEED left by LeRobot (or a
   * crash) would otherwise start the wheel spinning the moment torque engages.
   */
  bool initMotorLocked(uint8_t id, uint8_t mode, int attempts = 3)
  {
    for (int a = 1; a <= attempts; ++a) {
      int cur = servo_.readByte(id, SMS_STS_MODE);
      bool ok;
      if (cur == mode) {
        if (mode != SMS_STS_MODE_SERVO) servo_.WriteSpe(id, 0, clampAccRaw(default_acc_));
        ok = servo_.EnableTorque(id, 1) != 0;
      } else {
        ok = servo_.InitMotor(id, mode, 0) != 0;
        if (ok && mode != SMS_STS_MODE_SERVO) {
          // STS/SMS needs a short settle time after a mode switch before GOAL_SPEED
          // works (see SCServo_Linux/examples/SMS_STS/WriteSpe/WriteSpe.cpp).
          std::this_thread::sleep_for(std::chrono::milliseconds(120));
          servo_.WriteSpe(id, 0, clampAccRaw(default_acc_));
        }
        ok = ok && servo_.EnableTorque(id, 1) != 0;
      }
      if (ok) return true;
      RCLCPP_WARN(get_logger(), "init ID %u (mode %u) attempt %d/%d failed",
                  id, mode, a, attempts);
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return false;
  }

  void setTorque(bool enable)
  {
    std::lock_guard<std::mutex> lock(servo_mutex_);
    if (!bus_enabled_) {
      RCLCPP_WARN(get_logger(), "torque_enable ignored: bus released");
      return;
    }
    uint8_t en = enable ? 1 : 0;
    for (auto id : motor_ids_) servo_.EnableTorque(id, en);
    RCLCPP_INFO(get_logger(), "Torque %s", enable ? "ENABLED" : "DISABLED");
  }

  /** Call with servo_mutex_ held. STS ignores WriteSpe while in servo mode.
   *  Returns false (command must be dropped) if a switch is needed but not allowed. */
  bool ensureWheelModeLocked()
  {
    if (hw_wheel_mode_) {
      return true;
    }
    if (!allow_mode_switch_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "velocity_cmd ignored: motors are in servo mode (operating_mode:=wheel, "
        "or allow_mode_switch:=true to let this rewrite their EEPROM mode)");
      return false;
    }
    RCLCPP_WARN(get_logger(), "velocity_cmd: switching all motors to wheel mode (InitMotor)");
    for (auto id : motor_ids_) {
      if (!initMotorLocked(id, SMS_STS_MODE_WHEEL_CLOSED)) {
        RCLCPP_WARN(get_logger(), "InitMotor(wheel) failed for ID %u", id);
      }
    }
    hw_wheel_mode_ = true;
    return true;
  }

  /** Call with servo_mutex_ held. Position commands need servo mode. */
  bool ensureServoModeLocked()
  {
    if (!hw_wheel_mode_) {
      return true;
    }
    if (!allow_mode_switch_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "position_cmd ignored: motors are in wheel mode (operating_mode:=servo, "
        "or allow_mode_switch:=true to let this rewrite their EEPROM mode)");
      return false;
    }
    RCLCPP_INFO(get_logger(),
      "position_cmd: switching all motors to servo mode (InitMotor)");
    for (auto id : motor_ids_) {
      if (!initMotorLocked(id, SMS_STS_MODE_SERVO)) {
        RCLCPP_WARN(get_logger(), "InitMotor(servo) failed for ID %u", id);
      }
    }
    hw_wheel_mode_ = false;
    return true;
  }

  // ── Feedback ─────────────────────────────────────────────────────────────
  void publishFeedback()
  {
    auto msg      = sensor_msgs::msg::JointState();
    msg.header.stamp = now();
    msg.name         = joint_names_;
    msg.position.resize(n_motors_, 0.0);
    msg.velocity.resize(n_motors_, 0.0);
    msg.effort.resize(n_motors_, 0.0);

    std::lock_guard<std::mutex> lock(servo_mutex_);
    if (!bus_enabled_) {
      // Last-known positions, so robot_state_publisher keeps the TF subtree connected
      // while another process owns the bus.
      msg.position = joint_pos_;
      js_pub_->publish(msg);
      return;
    }
    checkCmdTimeoutLocked();
    for (size_t i = 0; i < n_motors_; ++i) {
      // SMS_STS::FeedBack returns 1 on success and 0 on failure (NOT -1). The old
      // `!= -1` test was always true, so a dropped read decoded the PREVIOUS motor's
      // cached Mem[] as this motor -- e.g. wheel_2 reporting wheel_1's speed, which
      // kiwi odometry then integrated as real motion.
      if (servo_.FeedBack(motor_ids_[i]) == 1) {
        feedback_fail_[i] = 0;
        int rp = servo_.ReadPos(-1);
        int rv = servo_.ReadSpeed(-1);
        int rl = servo_.ReadLoad(-1);
        int vo = servo_.ReadVoltage(-1);
        int te = servo_.ReadTemper(-1);

        if (rp != -1) { msg.position[i] = fromRaw(i, rp);
                        joint_pos_[i]   = msg.position[i]; }
        if (rv != -1) { msg.velocity[i] = joint_directions_[i] * rv * SPD_TO_RADS;
                        joint_vel_[i]   = msg.velocity[i]; }
        if (rl != -1) { msg.effort[i]   = joint_directions_[i] * rl * LOAD_TO_EFF;
                        joint_eff_[i]   = msg.effort[i]; }
        if (vo != -1) motor_voltage_[i] = vo * 0.1;
        if (te != -1) motor_temp_[i]    = static_cast<double>(te);
      } else {
        // Hold last-known values instead of publishing 0.0: a zero position jerks the
        // TF, a zero velocity is a false "stopped" to odometry. After a few misses in
        // a row the motor is treated as gone and its velocity/effort drop to 0 so a
        // stale speed isn't integrated forever.
        ++feedback_fail_[i];
        if (feedback_fail_[i] > FEEDBACK_STALE_MISSES) {
          joint_vel_[i] = 0.0;
          joint_eff_[i] = 0.0;
        }
        msg.position[i] = joint_pos_[i];
        msg.velocity[i] = joint_vel_[i];
        msg.effort[i]   = joint_eff_[i];
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
          "FeedBack failed for ID %d (%d in a row)", motor_ids_[i], feedback_fail_[i]);
      }
    }
    js_pub_->publish(msg);
  }

  /** Call with servo_mutex_ held and bus enabled. */
  void checkCmdTimeoutLocked()
  {
    if (cmd_timeout_sec_ <= 0.0 || !hw_wheel_mode_ || !vel_nonzero_) return;
    double age = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - last_vel_cmd_).count();
    if (age < cmd_timeout_sec_) return;
    std::vector<uint8_t> ids(motor_ids_);
    std::vector<int16_t> spd(n_motors_, 0);
    std::vector<uint8_t> acc(n_motors_, clampAccRaw(default_acc_));
    servo_.SyncWriteSpe(ids.data(), static_cast<uint8_t>(n_motors_), spd.data(), acc.data());
    vel_nonzero_ = false;
    RCLCPP_WARN(get_logger(), "velocity_cmd timeout (%.2f s > %.2f s): wheels stopped",
                age, cmd_timeout_sec_);
  }

  void publishReadonly()
  {
    auto msg = sensor_msgs::msg::JointState();
    msg.header.stamp = now();
    msg.name = ro_names_;
    std::lock_guard<std::mutex> lock(servo_mutex_);
    if (bus_enabled_) {
      for (size_t i = 0; i < ro_ids_.size(); ++i) {
        int raw = servo_.ReadPos(ro_ids_[i]);
        if (raw != -1) ro_pos_[i] = ro_dirs_[i] * (raw * RAW_TO_RAD - ro_offs_[i]);
      }
    }  // released: republish last-known positions so TF stays connected
    msg.position = ro_pos_;
    ro_pub_->publish(msg);
  }

  int roToRaw(size_t i, double rad) const
  {
    // inverse of publishReadonly: rad = dir*(raw*RAW_TO_RAD - off), dir is +/-1
    return clampRaw(static_cast<int>(std::lround((ro_dirs_[i] * rad + ro_offs_[i]) * RAD_TO_RAW)));
  }

  void readonlyTorqueCb(bool enable, std_srvs::srv::SetBool::Response::SharedPtr res)
  {
    std::lock_guard<std::mutex> lock(servo_mutex_);
    if (!bus_enabled_) {
      res->success = false;
      res->message = "Bus released -- call ~/enable_bus true first";
      return;
    }
    if (!enable) {
      for (auto id : ro_ids_) servo_.EnableTorque(id, 0);
      ro_torque_ = false;
      res->success = true;
      res->message = "read-only group torque OFF";
      RCLCPP_INFO(get_logger(), "%s", res->message.c_str());
      return;
    }
    // Hold where it is before powering: Goal_Position := Present_Position.
    std::vector<uint8_t> ids(ro_ids_);
    std::vector<int16_t> pos(ro_ids_.size());
    std::vector<uint16_t> spd(ro_ids_.size(), ro_max_speed_);
    std::vector<uint8_t> acc(ro_ids_.size(), ro_acc_);
    for (size_t i = 0; i < ro_ids_.size(); ++i) {
      int raw = servo_.ReadPos(ro_ids_[i]);
      if (raw == -1) {
        res->success = false;
        res->message = "Could not read ID " + std::to_string(ro_ids_[i]) + " -- torque left off";
        return;
      }
      pos[i] = static_cast<int16_t>(raw);
    }
    servo_.SyncWritePosEx(ids.data(), static_cast<uint8_t>(ids.size()),
                          pos.data(), spd.data(), acc.data());
    for (auto id : ro_ids_) servo_.EnableTorque(id, 1);
    ro_torque_ = true;
    res->success = true;
    res->message = "read-only group torque ON, holding present position";
    RCLCPP_INFO(get_logger(), "%s", res->message.c_str());
  }

  void readonlyPositionCb(const std_msgs::msg::Float32MultiArray::SharedPtr msg)
  {
    if (msg->data.size() != ro_ids_.size()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "readonly_position_cmd needs %zu values, got %zu", ro_ids_.size(), msg->data.size());
      return;
    }
    std::lock_guard<std::mutex> lock(servo_mutex_);
    if (!bus_enabled_ || !ro_torque_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "readonly_position_cmd ignored: %s", bus_enabled_ ? "torque off (~/readonly_torque true first)" : "bus released");
      return;
    }
    size_t n = ro_ids_.size();
    std::vector<uint8_t> ids(ro_ids_);
    std::vector<int16_t> pos(n);
    std::vector<uint16_t> spd(n, ro_max_speed_);
    std::vector<uint8_t> acc(n, ro_acc_);
    for (size_t i = 0; i < n; ++i) pos[i] = static_cast<int16_t>(roToRaw(i, msg->data[i]));
    servo_.SyncWritePosEx(ids.data(), static_cast<uint8_t>(n), pos.data(), spd.data(), acc.data());
  }

  // ── Diagnostics ──────────────────────────────────────────────────────────
  void motorDiag(diagnostic_updater::DiagnosticStatusWrapper & stat, size_t i)
  {
    double v = motor_voltage_[i];
    double t = motor_temp_[i];
    double l = std::abs(joint_eff_[i]);
    stat.add("Voltage (V)",     v);
    stat.add("Temperature (C)", t);
    stat.add("Load (norm)",     l);
    stat.add("Position (rad)",  joint_pos_[i]);

    stat.add("Consecutive read failures", feedback_fail_[i]);

    if (feedback_fail_[i] > FEEDBACK_STALE_MISSES) {
      stat.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR, "NO RESPONSE");
    } else if (v < VOLTAGE_ERROR || t > TEMP_ERROR || l > LOAD_ERROR) {
      stat.summary(diagnostic_msgs::msg::DiagnosticStatus::ERROR,
        t > TEMP_ERROR    ? "OVERTEMP"     :
        v < VOLTAGE_ERROR ? "UNDERVOLTAGE" : "OVERLOAD");
    } else if (v < VOLTAGE_WARN || t > TEMP_WARN || l > LOAD_WARN) {
      stat.summary(diagnostic_msgs::msg::DiagnosticStatus::WARN,
        t > TEMP_WARN    ? "Temp high"   :
        v < VOLTAGE_WARN ? "Voltage low" : "Load high");
    } else {
      stat.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "OK");
    }
  }

  // ── Position command (rad per joint) ─────────────────────────────────────
  void positionCb(const std_msgs::msg::Float32MultiArray::SharedPtr msg)
  {
    size_t n = std::min(msg->data.size(), n_motors_);
    if (n == 0) return;

    std::vector<uint8_t>  ids(n);
    std::vector<int16_t>  pos(n);
    std::vector<uint16_t> spd(n);
    std::vector<uint8_t>  acc(n);

    for (size_t i = 0; i < n; ++i) {
      ids[i] = motor_ids_[i];
      pos[i] = static_cast<int16_t>(toRaw(i, msg->data[i]));
      spd[i] = clampSpeedRaw(joint_speeds_[i]);
      acc[i] = clampAccRaw(joint_accs_[i]);
    }

    std::lock_guard<std::mutex> lock(servo_mutex_);
    if (!bus_enabled_ || !ensureServoModeLocked()) return;
    if (n == 1)
      servo_.WritePosEx(ids[0], pos[0], spd[0], acc[0]);
    else
      servo_.SyncWritePosEx(ids.data(), static_cast<uint8_t>(n),
                            pos.data(), spd.data(), acc.data());
  }

  // ── Velocity command (rad/s per joint) ───────────────────────────────────
  // If motors booted in servo mode, the first velocity_cmd triggers InitMotor
  // to wheel mode (see ensureWheelModeLocked). operating_mode:=wheel avoids that.
  void velocityCb(const std_msgs::msg::Float32MultiArray::SharedPtr msg)
  {
    size_t n = std::min(msg->data.size(), n_motors_);
    if (n == 0) return;

    std::vector<uint8_t> ids(n);
    std::vector<int16_t> spd(n);
    std::vector<uint8_t> acc(n, clampAccRaw(default_acc_));

    for (size_t i = 0; i < n; ++i) {
      ids[i] = motor_ids_[i];
      double omega = static_cast<double>(msg->data[i]);  // rad/s
      int raw = static_cast<int>(
        std::clamp(joint_directions_[i] * omega * RADS_TO_SPD,
                   -3400.0, 3400.0));
      spd[i] = static_cast<int16_t>(raw);
    }

    std::lock_guard<std::mutex> lock(servo_mutex_);
    if (!bus_enabled_ || !ensureWheelModeLocked()) return;
    last_vel_cmd_ = std::chrono::steady_clock::now();
    vel_nonzero_  = std::any_of(spd.begin(), spd.end(), [](int16_t s){ return s != 0; });
    if (n == 1) {
      if (servo_.WriteSpe(ids[0], spd[0], acc[0]) == 0) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 500,
          "WriteSpe failed for ID %u (still in wrong mode or bus error?)", ids[0]);
      }
    } else {
      servo_.SyncWriteSpe(ids.data(), static_cast<uint8_t>(n),
                          spd.data(), acc.data());
    }
  }

  // ── Service: SetZeroOffset ────────────────────────────────────────────────
  void setZeroOffsetCb(
    const sts3215_control::srv::SetZeroOffset::Request::SharedPtr req,
          sts3215_control::srv::SetZeroOffset::Response::SharedPtr res)
  {
    bool all   = req->joint_name.empty();
    bool found = false;

    for (size_t i = 0; i < n_motors_; ++i) {
      if (!all && joint_names_[i] != req->joint_name) continue;
      found = true;

      std::lock_guard<std::mutex> lock(servo_mutex_);
      if (!bus_enabled_) {
        res->success = false;
        res->message = "Bus released -- call ~/enable_bus true first";
        return;
      }
      int raw = servo_.ReadPos(motor_ids_[i]);
      if (raw == -1) {
        res->success = false;
        res->message = "Could not read position for " + joint_names_[i];
        return;
      }
      joint_offsets_[i] = raw * RAW_TO_RAD;
      RCLCPP_INFO(get_logger(),
        "Zero offset set for %s: raw=%d  offset=%.4f rad",
        joint_names_[i].c_str(), raw, joint_offsets_[i]);
    }

    if (!found && !all) {
      res->success = false;
      res->message = "Joint '" + req->joint_name + "' not found";
      return;
    }
    res->success = true;
    res->message = (all ? "All joints" : req->joint_name)
                 + " zeroed.\nUpdate joint_offsets in motors.yaml to persist.";
  }

  // ── Service: ScanBus ─────────────────────────────────────────────────────
  void scanBusCb(
    const sts3215_control::srv::ScanBus::Request::SharedPtr,
          sts3215_control::srv::ScanBus::Response::SharedPtr res)
  {
    std::lock_guard<std::mutex> lock(servo_mutex_);
    if (!bus_enabled_) {
      res->success = false;
      res->message = "Bus released -- call ~/enable_bus true first";
      return;
    }
    RCLCPP_INFO(get_logger(), "Bus scan started (IDs 1-253)…");

    for (int id = 1; id <= 253; ++id) {
      if (servo_.Ping(static_cast<uint8_t>(id)) != -1) {
        int raw_v = servo_.ReadVoltage(id);
        int raw_p = servo_.ReadPos(id);
        res->motor_ids.push_back(id);
        res->voltages.push_back(raw_v != -1 ? raw_v * 0.1f : 0.0f);
        res->positions.push_back(raw_p != -1 ?
          static_cast<float>(raw_p * RAW_TO_RAD) : 0.0f);
        RCLCPP_INFO(get_logger(), "  Found ID=%d  V=%.1fV  pos=%.3f rad",
          id, raw_v != -1 ? raw_v * 0.1 : 0.0,
          raw_p != -1 ? raw_p * RAW_TO_RAD : 0.0);
      }
    }
    res->success = !res->motor_ids.empty();
    res->message = res->success
      ? "Found " + std::to_string(res->motor_ids.size()) + " motor(s)"
      : "No motors found – check wiring and power";
  }

  // ── Service: EnableBus ───────────────────────────────────────────────────
  void enableBusCb(bool enable, std_srvs::srv::SetBool::Response::SharedPtr res)
  {
    std::lock_guard<std::mutex> lock(servo_mutex_);
    if (enable == bus_enabled_) {
      res->success = true;
      res->message = enable ? "Bus already held" : "Bus already released";
      return;
    }

    if (!enable) {
      if (hw_wheel_mode_) {
        for (auto id : motor_ids_) servo_.WriteSpe(id, 0, clampAccRaw(default_acc_));
      }
      servo_.end();
      bus_enabled_ = false;
      RCLCPP_INFO(get_logger(), "Bus %s released to another process", port_.c_str());
      res->success = true;
      res->message = "Released " + port_;
      return;
    }

    if (!servo_.begin(baud_rate_, port_.c_str())) {
      res->success = false;
      res->message = "Cannot reopen " + port_ + " (still held by another process? fuser -v " + port_ + ")";
      RCLCPP_ERROR(get_logger(), "%s", res->message.c_str());
      return;
    }
    int failed = 0;
    for (auto id : motor_ids_) {
      if (!initMotorLocked(id, boot_mode_)) {
        RCLCPP_WARN(get_logger(), "InitMotor failed for ID %d on reacquire", id);
        ++failed;
      }
    }
    hw_wheel_mode_ = (boot_mode_ == SMS_STS_MODE_WHEEL_CLOSED);
    vel_nonzero_ = false;  // initMotorLocked zeroed the wheels
    std::fill(feedback_fail_.begin(), feedback_fail_.end(), 0);
    bus_enabled_ = true;
    // Whatever held the bus (LeRobot) may have changed torque/goals on the read-only
    // group -- require an explicit ~/readonly_torque true before commanding it again.
    ro_torque_ = false;
    RCLCPP_INFO(get_logger(), "Bus %s reacquired", port_.c_str());
    // Still success on InitMotor failures: the port is ours again, and velocityCb /
    // positionCb re-run InitMotor on the next command (same fallback as boot).
    res->success = true;
    res->message = "Reacquired " + port_ +
      (failed ? " (" + std::to_string(failed) + " InitMotor failure(s), will retry on first command)" : "");
  }

  // ── Members ──────────────────────────────────────────────────────────────
  SMS_STS    servo_;
  std::mutex servo_mutex_;

  std::string              port_;
  int                      baud_rate_;
  std::vector<uint8_t>     motor_ids_;
  std::vector<std::string> joint_names_;
  size_t                   n_motors_{0};
  double                   feedback_hz_, diag_hz_;
  int                      default_speed_, default_acc_;
  std::vector<int>         joint_speeds_, joint_accs_, joint_directions_;
  std::vector<double>      joint_offsets_;

  bool hw_wheel_mode_{false};
  bool bus_enabled_{true};  // guarded by servo_mutex_
  bool allow_mode_switch_{false};

  static constexpr int FEEDBACK_STALE_MISSES = 5;  // 100 ms at 50 Hz
  std::vector<int> feedback_fail_;                 // consecutive FeedBack misses per motor

  double cmd_timeout_sec_{0.0};
  std::chrono::steady_clock::time_point last_vel_cmd_{};  // guarded by servo_mutex_
  bool vel_nonzero_{false};                               // guarded by servo_mutex_

  std::vector<uint8_t>     ro_ids_;
  std::vector<std::string> ro_names_;
  std::vector<int>         ro_dirs_;
  std::vector<double>      ro_offs_, ro_pos_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr ro_pub_;
  rclcpp::TimerBase::SharedPtr                               ro_timer_;
  bool     ro_torque_{false};  // guarded by servo_mutex_
  uint16_t ro_max_speed_{1500};
  uint8_t  ro_acc_{50};
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr                ro_torque_srv_;
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr ro_cmd_sub_;
  uint8_t boot_mode_{SMS_STS_MODE_SERVO};

  std::vector<double> joint_pos_, joint_vel_, joint_eff_;
  std::vector<double> motor_voltage_, motor_temp_;

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr            js_pub_;
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr     pos_sub_, vel_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr                  torque_sub_;
  rclcpp::Service<sts3215_control::srv::SetZeroOffset>::SharedPtr       zero_srv_;
  rclcpp::Service<sts3215_control::srv::ScanBus>::SharedPtr             scan_srv_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr                    torque_srv_, enable_bus_srv_;
  rclcpp::TimerBase::SharedPtr                                          feedback_timer_, diag_timer_;
  diagnostic_updater::Updater                                           diag_updater_;
};

// ─────────────────────────────────────────────────────────────────────────────
int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<Sts3215Node>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("sts3215_node"), "Fatal: %s", e.what());
  }
  rclcpp::shutdown();
  return 0;
}
