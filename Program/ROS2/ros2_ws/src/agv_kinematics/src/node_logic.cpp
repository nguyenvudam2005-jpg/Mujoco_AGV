#include "agv_kinematics/node_logic.hpp"

#include <array>
#include <cmath>
#include <stdexcept>

namespace agv_kinematics
{
NodeLogic::NodeLogic(const RobotGeometry & geometry, double timeout_seconds)
: kinematics_(geometry), timeout_seconds_(timeout_seconds)
{
  if (!std::isfinite(timeout_seconds_) || timeout_seconds_ <= 0.0) {
    throw std::invalid_argument("command_timeout must be finite and positive");
  }
}

bool NodeLogic::set_command(const BodyTwist & command, TimePoint now)
{
  try {
    command_ = kinematics_.inverse(command);
    last_command_ = now;
    has_command_ = true;
    return true;
  } catch (const std::invalid_argument &) {
    clear_command();
    return false;
  } catch (const std::overflow_error &) {
    clear_command();
    return false;
  }
}

void NodeLogic::clear_command()
{
  command_.fill(0.0);
  has_command_ = false;
}

WheelSpeeds NodeLogic::command_at(TimePoint now) const
{
  if (!has_command_ || now < last_command_ ||
    std::chrono::duration<double>(now - last_command_).count() >= timeout_seconds_)
  {
    return {};
  }
  return command_;
}

bool NodeLogic::estimate(const std::vector<std::string> & names,
  const std::vector<double> & velocities, BodyTwist & result) const
{
  if (names.size() != velocities.size()) {return false;}
  static const std::array<std::string, 4> expected{{
    "wheel_fl_joint", "wheel_fr_joint", "wheel_rl_joint", "wheel_rr_joint"}};
  WheelSpeeds speeds{};
  std::array<bool, 4> found{};
  for (std::size_t i = 0; i < names.size(); ++i) {
    if (!std::isfinite(velocities[i])) {return false;}
    for (std::size_t j = 0; j < expected.size(); ++j) {
      if (names[i] == expected[j]) {
        if (found[j]) {return false;}
        speeds[j] = velocities[i];
        found[j] = true;
      }
    }
  }
  for (const bool present : found) {
    if (!present) {return false;}
  }
  try {
    result = kinematics_.forward(speeds);
    return true;
  } catch (const std::invalid_argument &) {
    return false;
  } catch (const std::overflow_error &) {
    return false;
  }
}
}  // namespace agv_kinematics
