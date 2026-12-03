#include "agv_kinematics/mecanum_kinematics.hpp"

#include <stdexcept>
#include <string>
#include <yaml-cpp/yaml.h>

namespace agv_kinematics
{
RobotGeometry load_robot_geometry(const std::string & yaml_path)
{
  try {
    const auto node = YAML::LoadFile(yaml_path)["robot_geometry"];
    const auto order = node["wheel_order"];
    if (node["reference_frame"].as<std::string>() != "base_link" ||
      !order.IsSequence() || order.size() != 4 ||
      order[0].as<std::string>() != "FL" || order[1].as<std::string>() != "FR" ||
      order[2].as<std::string>() != "RL" || order[3].as<std::string>() != "RR")
    {
      throw std::invalid_argument("Expected base_link and wheel order FL, FR, RL, RR");
    }
    RobotGeometry geometry{
      node["wheel_radius_m"].as<double>(), node["wheelbase_m"].as<double>(),
      node["track_width_m"].as<double>(), node["wheel_center_x_m"].as<double>(),
      node["wheel_center_y_m"].as<double>(), node["roller_angle_rad"].as<double>(),
      node["max_wheel_angular_velocity_rad_s"].as<double>()};
    // Reuse the constructor's validation, without duplicating configuration rules.
    (void)MecanumKinematics(geometry);
    return geometry;
  } catch (const YAML::Exception & e) {
    throw std::invalid_argument(std::string("Cannot load robot geometry YAML: ") + e.what());
  }
}
}  // namespace agv_kinematics
