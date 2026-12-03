#include "agv_controller/wheel_pid_manager.hpp"
#include "agv_controller/torque_model_limits.hpp"

#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

using namespace agv_controller;

int main(int argc, char ** argv)
{
  if (argc != 4) {return 2;}
  // Read the installed configuration and check it against the actual torque model.
  try {
    const auto config = loadWheelPIDConfig(argv[1], argv[2]);
    const auto limits = loadTorqueModelLimits(argv[3]);
    WheelPIDManager manager(config, limits);
    const auto result = manager.update({{1, 1, 1, 1}}, {{0, 0, 0, 0}}, 0.01, 1);
    if (result.status != ManagerStatus::OK) {throw std::runtime_error("PID update failed");}
    for (std::size_t i = 0; i < kWheelCount; ++i) {
      if (config.pid[i].kp != 0.15 || config.pid[i].ki != 0.05 || config.pid[i].kd != 0 ||
        config.pid[i].output_min != -0.2 || config.pid[i].output_max != 0.2 ||
        result.torque_nm[i] <= 0 || result.torque_nm[i] > limits[i].maximum)
      {throw std::runtime_error("Invalid PI experiment 3 configuration or torque");}
    }
  } catch (const std::exception & error) {
    std::cerr << "Installed PID configuration: " << error.what() << '\n';
    return 1;
  }

  // Synthetic values for a parser/constructor test; not robot tuning.
  const auto path = std::filesystem::current_path() / "b41_test_pid_config.yaml";
  {
    std::ofstream out(path);
    if (!out) {return 1;}
    out << "wheel_pid:\n";
    for (const auto * wheel : {"FL", "FR", "RL", "RR"}) {
      out << "  " << wheel << ": {kp: 0.1, ki: 0.2, kd: 0, torque_min: -0.5, "
        "torque_max: 0.5, integral_min: -0.2, integral_max: 0.2, "
        "derivative_filter: 0, max_dt_s: 0.1}\n";
    }
  }
  try {
    const auto config = loadWheelPIDConfig(path.string(), argv[2]);
    if (config.max_setpoint_rad_s != 20.0 || config.pid[2].kp != 0.1 ||
      config.pid[2].output_max != 0.5)
    {
      std::cerr << "Unexpected config values\n";
      return 1;
    }
    const std::array<TorqueLimits, 4> limits{{{-1, 1}, {-1, 1}, {-1, 1}, {-1, 1}}};
    WheelPIDManager manager(config, limits);
    const auto result = manager.update({{1, 1, 1, 1}}, {{0, 0, 0, 0}}, 0.01, 1);
    if (result.status != ManagerStatus::OK) {return 1;}
    for (const auto * invalid : {"null", "not_a_number", "[1, 2]", ".nan"}) {
      std::ofstream out(path);
      out << "wheel_pid:\n  FL: {kp: " << invalid << "}\n";
      out.close();
      try {
        (void)loadWheelPIDConfig(path.string(), argv[2]);
        throw std::runtime_error("Invalid PID value accepted");
      } catch (const std::invalid_argument & error) {
        const std::string message = error.what();
        if (message.find(path.string()) == std::string::npos ||
          message.find("wheel_pid.FL.kp") == std::string::npos ||
          message.find("finite number (double)") == std::string::npos)
        {throw std::runtime_error("Missing PID error context: " + message);}
      }
    }
    const auto robot_path = path.string() + ".robot";
    {
      std::ofstream out(robot_path);
      out << "robot_geometry:\n  reference_frame: base_link\n"
        "  wheel_order: [FL, FR, RL, RR]\n  max_wheel_angular_velocity_rad_s: bad\n";
    }
    try {
      (void)loadWheelPIDConfig(path.string(), robot_path);
      std::filesystem::remove(robot_path);
      throw std::runtime_error("Invalid robot value accepted");
    } catch (const std::invalid_argument & error) {
      std::filesystem::remove(robot_path);
      const std::string message = error.what();
      if (message.find(robot_path) == std::string::npos ||
        message.find("robot_geometry.max_wheel_angular_velocity_rad_s") == std::string::npos ||
        message.find("finite number (double)") == std::string::npos)
      {throw std::runtime_error("Missing robot error context: " + message);}
    }
    std::filesystem::remove(path);
  } catch (const std::exception & error) {
    std::filesystem::remove(path);
    std::cerr << error.what() << '\n';
    return 1;
  }
  std::cout << "Wheel PID YAML tests passed\n";
  return 0;
}
