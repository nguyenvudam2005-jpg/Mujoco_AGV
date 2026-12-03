#include "agv_controller/motor_control_logic.hpp"
#include "agv_controller/encoder_timing.hpp"
#include "agv_controller/torque_model_limits.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace agv_controller
{
using std::placeholders::_1;
using std::placeholders::_2;
namespace
{
template<typename T>
T readMotorSetting(const YAML::Node & settings, const std::string & key,
  const std::string & path, const std::string & expected)
{
  const auto message = "YAML file '" + path + "', parameter 'motor_controller." + key +
    "': expected " + expected;
  try {
    if (!settings.IsMap() || !settings[key] || settings[key].IsNull()) {
      throw std::invalid_argument(message + " (missing, null, or invalid parent)");
    }
    return settings[key].as<T>();
  } catch (const YAML::Exception & error) {
    throw std::invalid_argument(message + "; " + error.what());
  }
}
}  // namespace
const char * stateName(ControlState state)
{
  switch (state) {
    case ControlState::WAITING: return "waiting";
    case ControlState::ACTIVE: return "active";
    case ControlState::STOPPED: return "stopped_zero_torque";
    case ControlState::COMMAND_TIMEOUT: return "command_timeout";
    case ControlState::ENCODER_TIMEOUT: return "encoder_timeout";
    case ControlState::INVALID_COMMAND: return "invalid_command";
    case ControlState::INVALID_ENCODER: return "invalid_encoder";
    case ControlState::CLOCK_ERROR: return "clock_error_reset_required";
    case ControlState::PID_ERROR: return "pid_error";
    case ControlState::EMERGENCY_STOP: return "emergency_stop";
  }
  return "unknown";
}

class MotorControllerNode : public rclcpp::Node
{
public:
  MotorControllerNode() : Node("agv_motor_controller_node")
  {
    const auto share = ament_index_cpp::get_package_share_directory("agv_controller");
    const auto description = ament_index_cpp::get_package_share_directory("agv_description");
    const auto pid_path = declare_parameter<std::string>("pid_config_path", share + "/config/pid.yaml");
    const auto robot_path = declare_parameter<std::string>("robot_config_path", description + "/config/robot.yaml");
    const auto torque_path = declare_parameter<std::string>("torque_model_path", "");
    const auto debug_pid_samples = declare_parameter<bool>("debug_pid_samples", false);
    YAML::Node settings;
    try {
      settings = YAML::LoadFile(pid_path)["motor_controller"];
    } catch (const YAML::Exception & error) {
      throw std::invalid_argument("YAML file '" + pid_path + "': " + error.what());
    }
    const double rate = declare_parameter<double>("control_rate", readMotorSetting<double>(settings, "control_rate", pid_path, "number (double)"));
    const double diag_rate = declare_parameter<double>("diagnostic_rate", readMotorSetting<double>(settings, "diagnostic_rate", pid_path, "number (double)"));
    const double command_timeout = declare_parameter<double>("command_timeout", readMotorSetting<double>(settings, "command_timeout", pid_path, "number (double)"));
    command_timeout_ms_ = command_timeout * 1000.0;
    const double encoder_timeout = declare_parameter<double>("encoder_timeout", readMotorSetting<double>(settings, "encoder_timeout", pid_path, "number (double)"));
    encoder_timeout_ms_ = encoder_timeout * 1000.0;
    names_ = declare_parameter<std::vector<std::string>>("wheel_joint_names",
      readMotorSetting<std::vector<std::string>>(settings, "wheel_joint_names", pid_path, "sequence of strings"));
    if (names_.size() != 4 || std::set<std::string>(names_.begin(), names_.end()).size() != 4 ||
      std::any_of(names_.begin(), names_.end(), [](const auto & s) {return s.empty();}))
    {throw std::invalid_argument("wheel_joint_names must contain four unique nonempty names");}
    auto period = [](double hz) {
        if (!std::isfinite(hz) || hz < 0.000001 || hz > 1000000.0) {
          throw std::invalid_argument("Invalid timer frequency");
        }
        const auto ns = std::chrono::duration<double>(1.0 / hz);
        return std::chrono::duration_cast<std::chrono::nanoseconds>(ns);
      };
    const auto control_period = period(rate);
    const auto diagnostic_period = period(diag_rate);
    const auto config = loadWheelPIDConfig(pid_path, robot_path);
    const auto limits = loadTorqueModelLimits(torque_path);
    logic_ = std::make_unique<MotorControlLogic>(config, limits, command_timeout, encoder_timeout);
    torque_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("/wheel/torque_command", 10);
    diagnostic_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
    if (debug_pid_samples) {
      sample_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/motor_controller/pid_samples", 1000);
    }
    command_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>("/wheel/command", 10,
      std::bind(&MotorControllerNode::command, this, _1));
    encoder_sub_ = create_subscription<sensor_msgs::msg::JointState>("/joint_states", 10,
      std::bind(&MotorControllerNode::encoder, this, _1));
    stop_service_ = create_service<std_srvs::srv::SetBool>("/motor_controller/emergency_stop",
      std::bind(&MotorControllerNode::stop, this, _1, _2));
    reset_service_ = create_service<std_srvs::srv::Trigger>("/motor_controller/reset",
      std::bind(&MotorControllerNode::reset, this, _1, _2));
    control_timer_ = create_wall_timer(control_period, [this]() {
        const auto before = logic_->pidUpdateCount();
        const auto steady_now = std::chrono::steady_clock::now();
        const auto sim_now = get_clock()->now().nanoseconds();
        const auto tick_start = std::chrono::steady_clock::now();
        publish(logic_->tick(steady_now, sim_now));
        tick_elapsed_ns_ += std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - tick_start).count();
        ++tick_count_;
        if (logic_->state() == ControlState::ENCODER_TIMEOUT) {recordEncoderFault(steady_now, sim_now, logic_->encoderAgeMs(steady_now));}
        if (sample_pub_ && logic_->pidUpdateCount() != before) {diagnostics(true);}
      });
    diagnostic_timer_ = create_wall_timer(diagnostic_period, [this]() {diagnostics();});
    publish({});
  }
  ~MotorControllerNode() override
  {
    // Best effort only: a receiver-side watchdog is still mandatory on process loss.
    if (rclcpp::ok() && torque_pub_) {publish({});}
  }

private:
  void recordEncoderFault(std::chrono::steady_clock::time_point now, std::int64_t sim_ns, double age_ms)
  {
    if (encoder_fault_recorded_) {return;}
    encoder_fault_recorded_ = true;
    encoder_fault_steady_ns_ = std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count();
    encoder_fault_sim_ns_ = sim_ns;
    encoder_fault_wall_ns_ = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
    encoder_fault_age_ms_ = age_ms;
  }
  void publish(const WheelValues & values)
  {
    std_msgs::msg::Float64MultiArray msg;
    msg.data.assign(values.begin(), values.end());
    torque_pub_->publish(msg);
  }
  void command(const std_msgs::msg::Float64MultiArray::SharedPtr msg)
  {
    if (msg->data.size() != 4 || !std::all_of(msg->data.begin(), msg->data.end(),
      [](double x) {return std::isfinite(x);}))
    {logic_->invalidCommand(); publish({}); return;}
    WheelValues v{};
    std::copy(msg->data.begin(), msg->data.end(), v.begin());
    if (!logic_->command(v, std::chrono::steady_clock::now())) {publish({});}
  }
  void encoder(const sensor_msgs::msg::JointState::SharedPtr msg)
  {
    const auto received = std::chrono::steady_clock::now();
    struct CallbackTimer {
      std::chrono::steady_clock::time_point start; std::int64_t & total; std::uint64_t & count;
      ~CallbackTimer() {total += std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now()-start).count(); ++count;}
    } callback_timer{received, encoder_callback_ns_, encoder_callback_count_};
    encoder_timing_.observe(received, encoder_timeout_ms_);
    if (msg->name.size() != msg->velocity.size() ||
      !std::all_of(msg->velocity.begin(), msg->velocity.end(), [](double x) {return std::isfinite(x);}) ||
      msg->header.stamp.sec < 0 ||
      msg->header.stamp.nanosec >= 1000000000U)
    {logic_->invalidEncoder("invalid_layout_velocity_or_timestamp"); publish({}); return;}
    WheelValues v{};
    for (std::size_t i = 0; i < 4; ++i) {
      const auto first = std::find(msg->name.begin(), msg->name.end(), names_[i]);
      if (first == msg->name.end() || std::find(first + 1, msg->name.end(), names_[i]) != msg->name.end()) {
        logic_->invalidEncoder("missing_or_duplicate_wheel_joint"); publish({}); return;
      }
      v[i] = msg->velocity[static_cast<std::size_t>(first - msg->name.begin())];
      if (!std::isfinite(v[i])) {logic_->invalidEncoder(); publish({}); return;}
    }
    const auto stamp = static_cast<std::int64_t>(msg->header.stamp.sec) * 1000000000LL + msg->header.stamp.nanosec;
    const double age_before_ms = logic_->encoderAgeMs(received);
    const bool timeout_on_arrival = logic_->hasEncoder() && age_before_ms >= encoder_timeout_ms_;
    if (!logic_->encoder(v, stamp, received) &&
      (logic_->state() == ControlState::CLOCK_ERROR || logic_->state() == ControlState::INVALID_ENCODER))
    {publish({});}
    if (timeout_on_arrival && logic_->state() == ControlState::ENCODER_TIMEOUT) {
      recordEncoderFault(received, get_clock()->now().nanoseconds(), age_before_ms);
      publish({});
    }
  }
  void stop(const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
    std::shared_ptr<std_srvs::srv::SetBool::Response> res)
  {
    stop_asserted_ = req->data;
    if (stop_asserted_) {logic_->emergencyStop(); publish({});}
    res->success = true;
    res->message = stop_asserted_ ? "Emergency stop latched" : "Stop deasserted; explicit reset required";
  }
  void reset(const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res)
  {
    if (stop_asserted_) {res->success = false; res->message = "Deassert emergency stop first"; return;}
    logic_->reset(); publish({});
    res->success = true;
    res->message = "Reset; fresh command and encoder samples required";
  }
  void diagnostics(bool sample = false)
  {
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = get_clock()->now();
    diagnostic_msgs::msg::DiagnosticStatus status;
    const auto state = logic_->state();
    status.name = "agv_motor_controller";
    status.hardware_id = "four_wheel_pid";
    status.message = stateName(state);
    status.level = (state == ControlState::ACTIVE || state == ControlState::STOPPED) ?
      diagnostic_msgs::msg::DiagnosticStatus::OK : diagnostic_msgs::msg::DiagnosticStatus::WARN;
    auto add = [&status](const std::string & key, const std::string & value) {
        diagnostic_msgs::msg::KeyValue item; item.key = key; item.value = value; status.values.push_back(item);
      };
    add("state", stateName(state));
    add("command_timeout", state == ControlState::COMMAND_TIMEOUT ? "true" : "false");
    add("encoder_timeout", state == ControlState::ENCODER_TIMEOUT ? "true" : "false");
    add("encoder_age_ms", std::to_string(logic_->encoderAgeMs(std::chrono::steady_clock::now())));
    add("encoder_timeout_threshold_ms", std::to_string(encoder_timeout_ms_));
    add("command_timeout_threshold_ms", std::to_string(command_timeout_ms_));
    add("command_age_ms", std::to_string(logic_->commandAgeMs(std::chrono::steady_clock::now())));
    add("encoder_callback_mean_ms", encoder_callback_count_ ? std::to_string(encoder_callback_ns_ * 1e-6 / encoder_callback_count_) : "unavailable");
    add("control_tick_publish_mean_ms", tick_count_ ? std::to_string(tick_elapsed_ns_ * 1e-6 / tick_count_) : "unavailable");
    add("encoder_dt_ms", std::to_string(logic_->encoderDtMs()));
    add("encoder_samples_received", std::to_string(logic_->encoderReceived()));
    add("encoder_samples_rejected", std::to_string(logic_->encoderRejected()));
    add("encoder_reject_reason", logic_->encoderRejectReason());
    add("controller_encoder_gap_mean_ms", std::to_string(encoder_timing_.mean()));
    add("controller_encoder_gap_p95_ms", std::to_string(encoder_timing_.percentile(0.95)));
    add("controller_encoder_gap_p99_ms", std::to_string(encoder_timing_.percentile(0.99)));
    add("controller_encoder_gap_max_ms", std::to_string(encoder_timing_.maximum()));
    add("controller_encoder_gap_count", std::to_string(encoder_timing_.total()));
    add("controller_encoder_late_count", std::to_string(encoder_timing_.late()));
    add("controller_encoder_missing_count", "unavailable_no_source_sequence");
    add("encoder_fault_steady_ns", encoder_fault_recorded_ ? std::to_string(encoder_fault_steady_ns_) : "unavailable");
    add("encoder_fault_sim_ns", encoder_fault_recorded_ ? std::to_string(encoder_fault_sim_ns_) : "unavailable");
    add("encoder_fault_wall_ns", encoder_fault_recorded_ ? std::to_string(encoder_fault_wall_ns_) : "unavailable");
    add("encoder_fault_age_ms", encoder_fault_recorded_ ? std::to_string(encoder_fault_age_ms_) : "unavailable");
    add("pid_error_reason", logic_->pidErrorReason());
    const auto & result = logic_->result();
    add("pid_sample_valid", result.sample_valid ? "true" : "false");
    add("pid_encoder_stamp_ns", std::to_string(result.encoder_stamp_ns));
    add("pid_update_sequence", std::to_string(logic_->pidUpdateCount()));
    add("pid_dt_ms", std::to_string(result.dt_s * 1000.0));
    const char * labels[] = {"fl", "fr", "rl", "rr"};
    for (std::size_t i = 0; i < 4; ++i) {
      const std::string prefix = labels[i];
      const auto & wheel = result.wheels[i];
      add(prefix + ".setpoint_rad_s", std::to_string(wheel.setpoint_rad_s));
      add(prefix + ".limited_setpoint_rad_s", std::to_string(wheel.limited_setpoint_rad_s));
      add(prefix + ".measurement_rad_s", std::to_string(wheel.measurement_rad_s));
      add(prefix + ".latest_encoder_rad_s", std::to_string(logic_->measurements()[i]));
      add(prefix + ".error_rad_s", std::to_string(wheel.error_rad_s));
      add(prefix + ".p", std::to_string(wheel.terms.proportional));
      add(prefix + ".i", std::to_string(wheel.terms.integral));
      add(prefix + ".d", std::to_string(wheel.terms.derivative));
      add(prefix + ".torque_nm", std::to_string(result.torque_nm[i]));
      add(prefix + ".saturated", wheel.at_torque_limit ? "true" : "false");
    }
    add("setpoint_limited", result.setpoint_limited ? "true" : "false");
    array.status.push_back(status);
    if (sample) {sample_pub_->publish(array);} else {diagnostic_pub_->publish(array);}
  }
  std::unique_ptr<MotorControlLogic> logic_;
  std::vector<std::string> names_;
  bool stop_asserted_{false};
  EncoderTiming encoder_timing_;
  double encoder_timeout_ms_{0.0}, command_timeout_ms_{0.0}, encoder_fault_age_ms_{-1.0};
  std::int64_t encoder_callback_ns_{0}, tick_elapsed_ns_{0};
  std::uint64_t encoder_callback_count_{0}, tick_count_{0};
  std::int64_t encoder_fault_steady_ns_{0}, encoder_fault_sim_ns_{0}, encoder_fault_wall_ns_{0};
  bool encoder_fault_recorded_{false};
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr torque_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostic_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr sample_pub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr command_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr encoder_sub_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr stop_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_service_;
  rclcpp::TimerBase::SharedPtr control_timer_, diagnostic_timer_;
};
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<agv_controller::MotorControllerNode>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("agv_motor_controller_node"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
