#include "agv_kinematics/node_logic.hpp"

#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

using agv_kinematics::BodyTwist;
using agv_kinematics::NodeLogic;
using agv_kinematics::RobotGeometry;
using agv_kinematics::WheelSpeeds;

int main()
{
  int failures = 0;
  const auto check = [&failures](bool ok, const char * name) {
      if (!ok) {std::cerr << name << " failed\n"; ++failures;}
    };
  const auto near = [](double a, double b) {return std::abs(a - b) < 1e-10;};
  const auto equal = [&near](const WheelSpeeds & a, const WheelSpeeds & b) {
      for (std::size_t i = 0; i < 4; ++i) {if (!near(a[i], b[i])) {return false;}}
      return true;
    };
  const RobotGeometry geometry{0.1, 0.4, 0.6, 0, 0, 0.7853981633974483, 20};
  NodeLogic logic(geometry, 0.5);
  const NodeLogic::TimePoint start{};
  check(equal(logic.command_at(start), {{0, 0, 0, 0}}), "startup zero");
  check(logic.set_command({0.2, 0.1, 0}, start), "valid command");
  check(equal(logic.command_at(start), {{1, 3, 3, 1}}), "IK command");
  check(equal(logic.command_at(start + std::chrono::milliseconds(499)), {{1, 3, 3, 1}}), "before timeout");
  check(equal(logic.command_at(start + std::chrono::milliseconds(500)), {{0, 0, 0, 0}}), "at timeout");
  check(equal(logic.command_at(start - std::chrono::milliseconds(1)), {{0, 0, 0, 0}}), "backward time");
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  check(!logic.set_command({nan, 0, 0}, start), "invalid command rejected");
  check(equal(logic.command_at(start), {{0, 0, 0, 0}}), "invalid clears old command");
  check(logic.set_command({3, 1, 2}, start), "saturation command");
  check(equal(logic.command_at(start), {{4, 20, 12, 12}}), "ratio preserved");
  logic.clear_command();
  check(equal(logic.command_at(start), {{0, 0, 0, 0}}), "explicit clear");

  const std::vector<std::string> names{"wheel_rr_joint", "extra", "wheel_fl_joint",
    "wheel_rl_joint", "wheel_fr_joint"};
  const std::vector<double> speeds{3, 42, 1, 3, 5};
  BodyTwist result{};
  check(logic.estimate(names, speeds, result), "permuted names");
  check(near(result.vx_m_s, 0.3) && near(result.vy_m_s, 0.1) &&
    near(result.yaw_rate_rad_s, 0.2), "FK from joints");
  check(!logic.estimate(names, {3, 42, 1, 3}, result), "wrong length");
  check(!logic.estimate({"wheel_fl_joint"}, {1}, result), "missing wheels");
  check(!logic.estimate({"wheel_fl_joint", "wheel_fr_joint", "wheel_rl_joint", "wheel_fl_joint", "wheel_rr_joint"},
    {1, 2, 3, 4, 5}, result), "duplicate wheel");
  auto bad_speeds = speeds;
  bad_speeds[2] = nan;
  check(!logic.estimate(names, bad_speeds, result), "NaN encoder");
  bad_speeds[2] = inf;
  check(!logic.estimate(names, bad_speeds, result), "Inf encoder");
  try {
    NodeLogic invalid(geometry, 0);
    check(false, "invalid timeout");
  } catch (const std::invalid_argument &) {}
  if (failures) {return 1;}
  std::cout << "Node logic tests passed\n";
  return 0;
}
