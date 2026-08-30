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
 */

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
    declare_parameter("joint_directions", std::vector<int64_t>{});
    declare_parameter("operating_mode",   "servo");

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

    // ── open bus ─────────────────────────────────────────────────────────────
    if (!servo_.begin(baud_rate_, port_.c_str())) {
      RCLCPP_FATAL(get_logger(), "Cannot open %s at %d baud",
                   port_.c_str(), baud_rate_);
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

    for (auto id : motor_ids_) {
      int ret = servo_.InitMotor(id, boot_mode, 1);
      if (ret == 0) RCLCPP_WARN(get_logger(), "InitMotor failed for ID %d", id);
      else          RCLCPP_INFO(get_logger(), "Motor ID %d OK", id);
    }
    if (boot_mode == SMS_STS_MODE_WHEEL_CLOSED) {
      std::this_thread::sleep_for(std::chrono::milliseconds(120));
    }
    hw_wheel_mode_                 = (boot_mode == SMS_STS_MODE_WHEEL_CLOSED);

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
    diag_timer_     = create_wall_timer(diag_ms, [this](){ diag_updater_.force_update(); });

    RCLCPP_INFO(get_logger(),
      "sts3215_node ready — %zu joint(s), feedback %.0f Hz, diag %.0f Hz",
      n_motors_, feedback_hz_, diag_hz_);
  }

  ~Sts3215Node()
  {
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

  void setTorque(bool enable)
  {
    uint8_t en = enable ? 1 : 0;
    for (auto id : motor_ids_) servo_.EnableTorque(id, en);
    RCLCPP_INFO(get_logger(), "Torque %s", enable ? "ENABLED" : "DISABLED");
  }

  /** Call with servo_mutex_ held. STS ignores WriteSpe while in servo mode. */
  void ensureWheelModeLocked()
  {
    if (hw_wheel_mode_) {
      return;
    }
    RCLCPP_WARN(get_logger(),
      "velocity_cmd: switching all motors to wheel mode (InitMotor). "
      "Set operating_mode:=wheel in YAML to boot in wheel mode and skip this.");
    for (auto id : motor_ids_) {
      if (servo_.InitMotor(id, SMS_STS_MODE_WHEEL_CLOSED, 1) == 0) {
        RCLCPP_WARN(get_logger(), "InitMotor(wheel) failed for ID %u", id);
      }
    }
    // STS/SMS needs a short settle time after mode switch before GOAL_SPEED works
    // (see SCServo_Linux/examples/SMS_STS/WriteSpe/WriteSpe.cpp).
    std::this_thread::sleep_for(std::chrono::milliseconds(120));
    hw_wheel_mode_ = true;
  }

  /** Call with servo_mutex_ held. Position commands need servo mode. */
  void ensureServoModeLocked()
  {
    if (!hw_wheel_mode_) {
      return;
    }
    RCLCPP_INFO(get_logger(),
      "position_cmd: switching all motors to servo mode (InitMotor)");
    for (auto id : motor_ids_) {
      if (servo_.InitMotor(id, SMS_STS_MODE_SERVO, 1) == 0) {
        RCLCPP_WARN(get_logger(), "InitMotor(servo) failed for ID %u", id);
      }
    }
    hw_wheel_mode_ = false;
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
    for (size_t i = 0; i < n_motors_; ++i) {
      if (servo_.FeedBack(motor_ids_[i]) != -1) {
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
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
          "FeedBack failed for ID %d", motor_ids_[i]);
      }
    }
    js_pub_->publish(msg);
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

    if (v < VOLTAGE_ERROR || t > TEMP_ERROR || l > LOAD_ERROR) {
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
    ensureServoModeLocked();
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
    ensureWheelModeLocked();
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
    RCLCPP_INFO(get_logger(), "Bus scan started (IDs 1-253)…");
    std::lock_guard<std::mutex> lock(servo_mutex_);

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

  std::vector<double> joint_pos_, joint_vel_, joint_eff_;
  std::vector<double> motor_voltage_, motor_temp_;

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr            js_pub_;
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr     pos_sub_, vel_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr                  torque_sub_;
  rclcpp::Service<sts3215_control::srv::SetZeroOffset>::SharedPtr       zero_srv_;
  rclcpp::Service<sts3215_control::srv::ScanBus>::SharedPtr             scan_srv_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr                    torque_srv_;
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
