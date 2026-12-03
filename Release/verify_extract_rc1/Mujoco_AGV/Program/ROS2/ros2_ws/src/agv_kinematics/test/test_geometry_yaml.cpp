#include "agv_kinematics/mecanum_kinematics.hpp"

#include <cmath>
#include <iostream>
#include <stdexcept>

int main(int argc, char ** argv)
{
  if (argc != 2) {return 2;}
  const auto geometry = agv_kinematics::load_robot_geometry(argv[1]);
  if (std::abs(geometry.wheel_radius_m - 0.05) > 1e-12 ||
    std::abs(geometry.wheelbase_m - 0.330346) > 1e-12 ||
    std::abs(geometry.track_width_m - 0.3399) > 1e-12 ||
    std::abs(geometry.wheel_center_x_m + 0.002827) > 1e-12 ||
    std::abs(geometry.wheel_center_y_m - 0.000005) > 1e-12 ||
    std::abs(geometry.max_wheel_angular_velocity_rad_s - 20.0) > 1e-12)
  {
    std::cerr << "Unexpected B30 geometry\n";
    return 1;
  }
  const agv_kinematics::MecanumKinematics ik(geometry);
  const auto wheels = ik.inverse({0.05, 0, 0});
  for (const auto wheel : wheels) {
    if (std::abs(wheel - 1.0) > 1e-12) {return 1;}
  }
  try {
    agv_kinematics::load_robot_geometry(std::string(argv[1]) + ".missing");
  } catch (const std::invalid_argument &) {
    return 0;
  }
  std::cerr << "Missing YAML was not rejected\n";
  return 1;
}
