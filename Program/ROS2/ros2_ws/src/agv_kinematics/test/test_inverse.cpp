#include "agv_kinematics/mecanum_kinematics.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

using agv_kinematics::BodyTwist;
using agv_kinematics::MecanumKinematics;
using agv_kinematics::RobotGeometry;
using agv_kinematics::WheelSpeeds;

namespace
{
int failures = 0;
void expect_wheels(const std::string & name, const WheelSpeeds & actual, const WheelSpeeds & expected)
{
  for (std::size_t i = 0; i < actual.size(); ++i) {
    if (!std::isfinite(actual[i]) || std::abs(actual[i] - expected[i]) > 1e-10) {
      std::cerr << name << " wheel " << i << ": got " << actual[i] << " expected " << expected[i] << '\n';
      ++failures;
    }
  }
}
template<typename Exception, typename Fn>
void expect_throw(const std::string & name, Fn fn)
{
  try {
    fn();
    std::cerr << name << ": expected exception\n";
    ++failures;
  } catch (const Exception &) {
  } catch (...) {
    std::cerr << name << ": wrong exception\n";
    ++failures;
  }
}
}  // namespace

int main()
{
  // Synthetic geometry makes the expected values independently checkable.
  const RobotGeometry g{0.1, 0.4, 0.6, 0.0, 0.0, 0.7853981633974483, 20.0};
  const MecanumKinematics ik(g);
  expect_wheels("zero", ik.inverse({0, 0, 0}), {{0, 0, 0, 0}});
  expect_wheels("forward", ik.inverse({0.2, 0, 0}), {{2, 2, 2, 2}});
  expect_wheels("backward", ik.inverse({-0.2, 0, 0}), {{-2, -2, -2, -2}});
  expect_wheels("left", ik.inverse({0, 0.2, 0}), {{-2, 2, 2, -2}});
  expect_wheels("right", ik.inverse({0, -0.2, 0}), {{2, -2, -2, 2}});
  expect_wheels("ccw", ik.inverse({0, 0, 0.2}), {{-1, 1, -1, 1}});
  expect_wheels("cw", ik.inverse({0, 0, -0.2}), {{1, -1, 1, -1}});
  expect_wheels("diagonal", ik.inverse({0.2, 0.2, 0}), {{0, 4, 4, 0}});
  expect_wheels("combined", ik.inverse({0.3, 0.1, 0.2}), {{1, 5, 3, 3}});
  expect_wheels("saturation", ik.inverse({3.0, 1.0, 2.0}), {{4, 20, 12, 12}});
  RobotGeometry shifted = g;
  shifted.wheel_center_x_m = -0.02;
  shifted.wheel_center_y_m = 0.03;
  const MecanumKinematics offset(shifted);
  expect_wheels("offset yaw", offset.inverse({0, 0, 1}), {{-5.1, 4.5, -5.5, 4.9}});
  expect_wheels("offset compensated", offset.inverse({0.03, 0.02, 1}), {{-5, 5, -5, 5}});

  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  for (const BodyTwist input : std::array<BodyTwist, 6>{{{nan, 0, 0}, {0, nan, 0},
      {0, 0, nan}, {inf, 0, 0}, {0, -inf, 0}, {0, 0, inf}}})
  {
    expect_throw<std::invalid_argument>("non-finite input", [&] {ik.inverse(input);});
  }
  for (const double radius : {0.0, -1.0, nan, inf}) {
    auto bad = g;
    bad.wheel_radius_m = radius;
    expect_throw<std::invalid_argument>("invalid radius", [&] {MecanumKinematics value(bad);});
  }
  auto bad = g;
  bad.max_wheel_angular_velocity_rad_s = 0;
  expect_throw<std::invalid_argument>("invalid limit", [&] {MecanumKinematics value(bad);});
  bad = g;
  bad.wheelbase_m = -1;
  expect_throw<std::invalid_argument>("invalid wheelbase", [&] {MecanumKinematics value(bad);});
  bad = g;
  bad.track_width_m = nan;
  expect_throw<std::invalid_argument>("invalid track", [&] {MecanumKinematics value(bad);});
  bad = g;
  bad.wheel_center_x_m = inf;
  expect_throw<std::invalid_argument>("invalid offset", [&] {MecanumKinematics value(bad);});
  bad = g;
  bad.roller_angle_rad = 0.5;
  expect_throw<std::invalid_argument>("unsupported angle", [&] {MecanumKinematics value(bad);});
  expect_throw<std::overflow_error>("overflow", [&] {ik.inverse({1e308, 1e308, 1e308});});
  if (failures != 0) {
    std::cerr << failures << " failures\n";
    return 1;
  }
  std::cout << "Inverse kinematics tests passed\n";
  return 0;
}
