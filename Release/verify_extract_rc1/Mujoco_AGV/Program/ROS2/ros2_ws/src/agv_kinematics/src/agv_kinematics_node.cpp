#include "agv_kinematics/node_logic.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

namespace agv_kinematics
{
class KinematicsNode : public rclcpp::Node
{
public:
  KinematicsNode() : Node("agv_kinematics_node")
  {
    const auto default_path = ament_index_cpp::get_package_share_directory("agv_description") +
      "/config/robot.yaml";
    const auto path = declare_parameter<std::string>("geometry_path", default_path);
    const auto rate = declare_parameter<double>("command_rate", 100.0);
    const auto timeout = declare_parameter<double>("command_timeout", 0.5);
    const double period_seconds = 1.0 / rate;
    const double max_seconds = std::chrono::duration<double>(
      std::chrono::nanoseconds::max()).count();
    if (!std::isfinite(rate) || rate <= 0.0 || !std::isfinite(period_seconds) ||
      period_seconds < 1e-9 || period_seconds >= max_seconds)
    {
      throw std::invalid_argument("command_rate must yield a representable positive timer period");
    }
    logic_ = std::make_unique<NodeLogic>(load_robot_geometry(path), timeout);
    const auto qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile();
    // A depth of one avoids retaining a backlog of stale unstamped cmd_vel values.
    const auto command_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile();
    command_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("/wheel/command", qos);
    twist_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("/kinematics/twist", qos);
    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", command_qos, std::bind(&KinematicsNode::on_command, this, std::placeholders::_1));
    joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", qos, std::bind(&KinematicsNode::on_joints, this, std::placeholders::_1));
    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(period_seconds));
    timer_ = create_wall_timer(period, std::bind(&KinematicsNode::publish_command, this));
  }

private:
  void on_command(const geometry_msgs::msg::Twist::SharedPtr message)
  {
    const bool finite = std::isfinite(message->linear.x) && std::isfinite(message->linear.y) &&
      std::isfinite(message->linear.z) && std::isfinite(message->angular.x) &&
      std::isfinite(message->angular.y) && std::isfinite(message->angular.z);
    if (!finite || !logic_->set_command(
        {message->linear.x, message->linear.y, message->angular.z},
        std::chrono::steady_clock::now()))
    {
      logic_->clear_command();
      publish_command();  // Invalidate the previously published target immediately.
      RCLCPP_WARN_THROTTLE(get_logger(), log_clock_, 1000, "Rejected invalid cmd_vel; command set to zero");
    }
  }

  void on_joints(const sensor_msgs::msg::JointState::SharedPtr message)
  {
    BodyTwist twist{};
    if (!logic_->estimate(message->name, message->velocity, twist)) {
      RCLCPP_WARN_THROTTLE(get_logger(), log_clock_, 1000, "Rejected invalid joint velocity data");
      return;
    }
    geometry_msgs::msg::TwistStamped result;
    result.header.stamp = message->header.stamp;
    result.header.frame_id = "base_link";
    result.twist.linear.x = twist.vx_m_s;
    result.twist.linear.y = twist.vy_m_s;
    result.twist.angular.z = twist.yaw_rate_rad_s;
    twist_pub_->publish(result);
  }

  void publish_command()
  {
    const auto speeds = logic_->command_at(std::chrono::steady_clock::now());
    std_msgs::msg::Float64MultiArray result;
    result.data.assign(speeds.begin(), speeds.end());
    command_pub_->publish(result);
  }

  std::unique_ptr<NodeLogic> logic_;
  rclcpp::Clock log_clock_{RCL_STEADY_TIME};
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr command_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr twist_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace agv_kinematics

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<agv_kinematics::KinematicsNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("agv_kinematics_node"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
