#ifndef AGV_KINEMATICS__NODE_LOGIC_HPP_
#define AGV_KINEMATICS__NODE_LOGIC_HPP_

#include "agv_kinematics/mecanum_kinematics.hpp"

#include <chrono>
#include <string>
#include <vector>

namespace agv_kinematics
{
// Used from a single-threaded executor. Time is injected for deterministic tests.
class NodeLogic
{
public:
  using TimePoint = std::chrono::steady_clock::time_point;
  NodeLogic(const RobotGeometry & geometry, double timeout_seconds);
  bool set_command(const BodyTwist & command, TimePoint now);
  void clear_command();
  WheelSpeeds command_at(TimePoint now) const;
  bool estimate(const std::vector<std::string> & names,
    const std::vector<double> & velocities, BodyTwist & result) const;

private:
  MecanumKinematics kinematics_;
  double timeout_seconds_;
  WheelSpeeds command_{};
  TimePoint last_command_{};
  bool has_command_{false};
};
}  // namespace agv_kinematics
#endif  // AGV_KINEMATICS__NODE_LOGIC_HPP_
