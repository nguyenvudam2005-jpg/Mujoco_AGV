#include "agv_controller/wheel_pid_manager.hpp"

#include <yaml-cpp/yaml.h>

#include <array>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

namespace agv_controller
{
namespace
{
YAML::Node loadFile(const std::string & path)
{
  try {
    return YAML::LoadFile(path);
  } catch (const YAML::Exception & error) {
    throw std::invalid_argument("YAML file '" + path + "': " + error.what());
  }
}

YAML::Node field(const YAML::Node & parent, const std::string & key,
  const std::string & path, const std::string & parameter, const std::string & expected)
{
  if (!parent.IsMap() || !parent[key] || parent[key].IsNull()) {
    throw std::invalid_argument("YAML file '" + path + "', parameter '" + parameter +
            "': expected " + expected + " (missing, null, or invalid parent)");
  }
  return parent[key];
}

template<typename T>
T value(const YAML::Node & parent, const std::string & key, const std::string & path,
  const std::string & parameter, const std::string & expected)
{
  const auto node = field(parent, key, path, parameter, expected);
  try {
    return node.as<T>();
  } catch (const YAML::Exception & error) {
    throw std::invalid_argument("YAML file '" + path + "', parameter '" + parameter +
            "': expected " + expected + "; " + error.what());
  }
}

double number(const YAML::Node & parent, const std::string & key, const std::string & path,
  const std::string & parameter)
{
  const auto result = value<double>(parent, key, path, parameter, "finite number (double)");
  if (!std::isfinite(result)) {
    throw std::invalid_argument("YAML file '" + path + "', parameter '" + parameter +
            "': expected finite number (double)");
  }
  return result;
}
}  // namespace

WheelPIDConfig loadWheelPIDConfig(const std::string & pid_yaml, const std::string & robot_yaml)
{
  const auto robot_file = loadFile(robot_yaml);
  const auto robot = field(robot_file, "robot_geometry", robot_yaml, "robot_geometry", "mapping");
  const auto frame = value<std::string>(robot, "reference_frame", robot_yaml,
      "robot_geometry.reference_frame", "string 'base_link'");
  const auto order = value<std::vector<std::string>>(robot, "wheel_order", robot_yaml,
      "robot_geometry.wheel_order", "sequence of four strings [FL, FR, RL, RR]");
  if (frame != "base_link") {
    throw std::invalid_argument("YAML file '" + robot_yaml +
            "', parameter 'robot_geometry.reference_frame': expected string 'base_link'");
  }
  if (order != std::vector<std::string>{"FL", "FR", "RL", "RR"}) {
    throw std::invalid_argument("YAML file '" + robot_yaml +
            "', parameter 'robot_geometry.wheel_order': expected [FL, FR, RL, RR]");
  }
  WheelPIDConfig config{};
  config.max_setpoint_rad_s = number(robot, "max_wheel_angular_velocity_rad_s", robot_yaml,
      "robot_geometry.max_wheel_angular_velocity_rad_s");
  const auto pid_file = loadFile(pid_yaml);
  const auto root = field(pid_file, "wheel_pid", pid_yaml, "wheel_pid", "mapping");
  const std::array<std::string, kWheelCount> names{{"FL", "FR", "RL", "RR"}};
  for (std::size_t i = 0; i < kWheelCount; ++i) {
    const auto prefix = "wheel_pid." + names[i];
    const auto wheel = field(root, names[i], pid_yaml, prefix, "mapping");
    const auto read = [&](const std::string & key) {
        return number(wheel, key, pid_yaml, prefix + "." + key);
      };
    config.pid[i] = {read("kp"), read("ki"), read("kd"), read("torque_min"),
      read("torque_max"), read("integral_min"), read("integral_max"),
      read("derivative_filter"), read("max_dt_s")};
  }
  return config;
}
}  // namespace agv_controller
