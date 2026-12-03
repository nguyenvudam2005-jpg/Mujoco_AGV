#include "agv_controller/torque_model_limits.hpp"
#include <tinyxml2.h>
#include <algorithm>
#include <cmath>
#include <sstream>
#include <stdexcept>
#include <string>

namespace agv_controller
{
namespace
{
std::pair<double, double> range(const char * text)
{
  if (!text) {throw std::runtime_error("Missing actuator range");}
  std::istringstream stream(text);
  double lo, hi;
  std::string extra;
  if (!(stream >> lo >> hi) || (stream >> extra) || !std::isfinite(lo) ||
    !std::isfinite(hi) || lo >= 0.0 || hi <= 0.0)
  {throw std::runtime_error("Invalid actuator range");}
  return {lo, hi};
}
}
std::array<TorqueLimits, 4> loadTorqueModelLimits(const std::string & path)
{
  tinyxml2::XMLDocument doc;
  if (path.empty() || doc.LoadFile(path.c_str()) != tinyxml2::XML_SUCCESS) {
    throw std::runtime_error("Cannot load torque robot XML: " + path);
  }
  const auto * root = doc.RootElement();
  if (!root || root->FirstChildElement("default") || root->FirstChildElement("include")) {
    throw std::runtime_error("Torque XML must have explicit actuator parameters without defaults/includes");
  }
  const auto * actuator = root->FirstChildElement("actuator");
  if (!actuator || actuator->NextSiblingElement("actuator")) {
    throw std::runtime_error("Expected one actuator section");
  }
  const std::array<std::string, 4> motors = {"motor_fl", "motor_fr", "motor_rl", "motor_rr"};
  const std::array<std::string, 4> joints = {"wheel_fl_joint", "wheel_fr_joint", "wheel_rl_joint", "wheel_rr_joint"};
  std::array<TorqueLimits, 4> limits{};
  std::array<bool, 4> found{};
  for (const auto * m = actuator->FirstChildElement(); m; m = m->NextSiblingElement()) {
    const char * name = m->Attribute("name");
    const char * joint = m->Attribute("joint");
    if (std::string(m->Name()) != "motor" || !name || !joint || m->Attribute("class")) {
      throw std::runtime_error("Only explicit torque motors are supported");
    }
    const auto it = std::find(motors.begin(), motors.end(), name);
    if (it == motors.end()) {throw std::runtime_error("Unexpected actuator");}
    const auto i = static_cast<std::size_t>(it - motors.begin());
    double gear = 0;
    if (found[i] || joints[i] != joint || m->QueryDoubleAttribute("gear", &gear) != tinyxml2::XML_SUCCESS ||
      gear != 1.0 || !m->Attribute("ctrllimited", "true") || !m->Attribute("forcelimited", "true"))
    {throw std::runtime_error("Invalid or duplicate torque motor");}
    const auto ctrl = range(m->Attribute("ctrlrange"));
    const auto force = range(m->Attribute("forcerange"));
    limits[i] = {std::max(ctrl.first, force.first), std::min(ctrl.second, force.second)};
    found[i] = true;
  }
  if (!std::all_of(found.begin(), found.end(), [](bool x) {return x;})) {
    throw std::runtime_error("Four torque motors are required");
  }
  return limits;
}
}
