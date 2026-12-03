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
void expect_near(const std::string & name, double actual, double expected)
{
  if (!std::isfinite(actual) || std::abs(actual - expected) > 1e-10) {
    std::cerr << name << ": got " << actual << " expected " << expected << '\n';
    ++failures;
  }
}
void expect_twist(const std::string & name, const BodyTwist & actual, const BodyTwist & expected)
{
  expect_near(name + " vx", actual.vx_m_s, expected.vx_m_s);
  expect_near(name + " vy", actual.vy_m_s, expected.vy_m_s);
  expect_near(name + " wz", actual.yaw_rate_rad_s, expected.yaw_rate_rad_s);
}
void expect_wheels(const std::string & name, const WheelSpeeds & actual, const WheelSpeeds & expected)
{
  for (std::size_t i = 0; i < actual.size(); ++i) {
    expect_near(name + " wheel " + std::to_string(i), actual[i], expected[i]);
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
  const RobotGeometry geometry{0.1, 0.4, 0.6, 0.0, 0.0, 0.7853981633974483, 20.0};
  const MecanumKinematics fk(geometry);
  expect_twist("zero", fk.forward({{0, 0, 0, 0}}), {0, 0, 0});
  expect_twist("forward", fk.forward({{2, 2, 2, 2}}), {0.2, 0, 0});
  expect_twist("backward", fk.forward({{-2, -2, -2, -2}}), {-0.2, 0, 0});
  expect_twist("left", fk.forward({{-2, 2, 2, -2}}), {0, 0.2, 0});
  expect_twist("right", fk.forward({{2, -2, -2, 2}}), {0, -0.2, 0});
  expect_twist("ccw", fk.forward({{-1, 1, -1, 1}}), {0, 0, 0.2});
  expect_twist("cw", fk.forward({{1, -1, 1, -1}}), {0, 0, -0.2});
  expect_twist("diagonal", fk.forward({{0, 4, 4, 0}}), {0.2, 0.2, 0});
  expect_twist("combined", fk.forward({{1, 5, 3, 3}}), {0.3, 0.1, 0.2});
  expect_twist("encoder above limit", fk.forward({{50, 50, 50, 50}}), {5, 0, 0});

  RobotGeometry shifted = geometry;
  shifted.wheel_center_x_m = -0.02;
  shifted.wheel_center_y_m = 0.03;
  const MecanumKinematics offset(shifted);
  expect_twist("offset yaw", offset.forward({{-5.1, 4.5, -5.5, 4.9}}), {0, 0, 1});
  expect_twist("center rotation", offset.forward({{-5, 5, -5, 5}}), {0.03, 0.02, 1});
  for (const auto input : std::array<BodyTwist, 4>{{{0, 0, 0}, {0.2, -0.1, 0.3},
      {-0.4, 0.2, -0.5}, {0, 0, 1}}})
  {
    expect_twist("IK to FK", offset.forward(offset.inverse(input)), input);
  }
  // Feasible vectors lie in the IK image: FL + FR = RL + RR.
  for (const auto wheels : std::array<WheelSpeeds, 3>{{{{1, 2, 4, -1}},
      {{-3, 3, -5, 5}}, {{0, 4, 4, 0}}}})
  {
    expect_wheels("FK to IK", offset.inverse(offset.forward(wheels)), wheels);
  }
  const BodyTwist requested{3.0, 1.0, 2.0};
  const auto limited = fk.inverse(requested);
  expect_twist("saturated IK to FK", fk.forward(limited), {1.2, 0.4, 0.8});
  const BodyTwist shifted_request{3.0, 1.0, 2.0};
  auto unlimited_geometry = shifted;
  unlimited_geometry.max_wheel_angular_velocity_rad_s = 1000.0;
  const auto unlimited = MecanumKinematics(unlimited_geometry).inverse(shifted_request);
  double largest = 0.0;
  for (const auto wheel : unlimited) {largest = std::max(largest, std::abs(wheel));}
  const double scale = shifted.max_wheel_angular_velocity_rad_s / largest;
  expect_twist("saturation with offset", offset.forward(offset.inverse(shifted_request)),
    {scale * shifted_request.vx_m_s, scale * shifted_request.vy_m_s,
      scale * shifted_request.yaw_rate_rad_s});

  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < 4; ++i) {
    for (const double invalid : {nan, inf, -inf}) {
      WheelSpeeds values{{0, 0, 0, 0}};
      values[i] = invalid;
      expect_throw<std::invalid_argument>("invalid wheel", [&] {fk.forward(values);});
    }
  }
  auto invalid_geometry = geometry;
  invalid_geometry.wheel_radius_m = 0;
  expect_throw<std::invalid_argument>("invalid geometry", [&] {MecanumKinematics value(invalid_geometry);});
  auto large_geometry = geometry;
  large_geometry.wheel_radius_m = 1e308;
  expect_throw<std::overflow_error>("overflow", [&] {
    MecanumKinematics(large_geometry).forward({{10, 10, 10, 10}});
  });
  if (failures != 0) {
    std::cerr << failures << " failures\n";
    return 1;
  }
  std::cout << "Forward kinematics tests passed\n";
  return 0;
}
