// self_collision_monitor_node.cpp
//
// Continuously checks the live robot state (from /joint_states) for
// self-collision against the URDF/SRDF that MoveIt already plans with, and
// publishes the result on /self_collision (std_msgs/Bool).
//
// This node does NOT publish /e_stop directly. robot_safety's
// safety_monitor.py already owns /e_stop as the single authoritative
// publisher (see robot_web_ui/README.md's "E-STOP" section for why having
// two uncoordinated publishers on one topic is a real bug, not a style
// nit) -- it subscribes to /self_collision the same way it already
// subscribes to /imu, and folds this in alongside its existing IMU-impact
// and IMU-staleness checks.
//
// IMPORTANT: ob15_moveit_config/config/ob15.srdf's own comments say its
// <disable_collisions> matrix is a hand-authored subset (structurally
// adjacent links only), not the full Default/Never/Adjacent sampling pass
// MoveIt Setup Assistant's "Regenerate Default Collision Matrix" would
// produce. Any link pair that touches at rest but isn't in that matrix
// (e.g. an unchecked wrist-camera/forearm mesh overlap) will report as a
// self-collision here even when nothing is actually wrong. Regenerate that
// matrix before trusting this node to gate a real E-stop -- otherwise
// expect false-positive trips.

#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>

#include <moveit/robot_model_loader/robot_model_loader.h>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/collision_detection/collision_common.h>

using std::placeholders::_1;

class SelfCollisionMonitor : public rclcpp::Node
{
public:
  SelfCollisionMonitor()
  : Node("self_collision_monitor")
  {
    declare_parameter("joint_states_topic", "joint_states");
    declare_parameter("self_collision_topic", "self_collision");
  }

  // robot_model_loader needs a shared_ptr to this node, which isn't
  // available yet inside the constructor -- call this right after
  // std::make_shared<SelfCollisionMonitor>().
  void init()
  {
    robot_model_loader::RobotModelLoader loader(shared_from_this(), "robot_description");
    robot_model_ = loader.getModel();
    if (!robot_model_) {
      throw std::runtime_error(
        "self_collision_monitor: failed to load robot_description / "
        "robot_description_semantic -- is move_group (or something else "
        "publishing both params) running?");
    }
    scene_ = std::make_shared<planning_scene::PlanningScene>(robot_model_);

    const auto joint_states_topic = get_parameter("joint_states_topic").as_string();
    const auto self_collision_topic = get_parameter("self_collision_topic").as_string();

    collision_pub_ = create_publisher<std_msgs::msg::Bool>(self_collision_topic, 10);
    joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      joint_states_topic, 10, std::bind(&SelfCollisionMonitor::onJointState, this, _1));

    RCLCPP_INFO(
      get_logger(),
      "self_collision_monitor ready -- model '%s', watching '%s', publishing '%s'",
      robot_model_->getName().c_str(), joint_states_topic.c_str(), self_collision_topic.c_str());
  }

private:
  void onJointState(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    moveit::core::RobotState & state = scene_->getCurrentStateNonConst();
    for (size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {
      if (state.getRobotModel()->hasJointModel(msg->name[i])) {
        state.setJointPositions(msg->name[i], &msg->position[i]);
      }
    }
    state.update();

    collision_detection::CollisionRequest req;
    req.contacts = true;
    req.max_contacts = 10;
    collision_detection::CollisionResult res;
    scene_->checkSelfCollision(req, res);

    std_msgs::msg::Bool out;
    out.data = res.collision;
    collision_pub_->publish(out);

    if (res.collision) {
      std::string pairs;
      for (const auto & contact : res.contacts) {
        pairs += contact.first.first + "<->" + contact.first.second + "  ";
      }
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "Self-collision detected: %s", pairs.c_str());
    }
  }

  moveit::core::RobotModelPtr robot_model_;
  planning_scene::PlanningScenePtr scene_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr collision_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<SelfCollisionMonitor>();
  try {
    node->init();
  } catch (const std::exception & e) {
    RCLCPP_FATAL(node->get_logger(), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
