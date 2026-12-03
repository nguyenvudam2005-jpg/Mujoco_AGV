#include "agv_kinematics/mecanum_kinematics.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace agv_kinematics
{
namespace
{
constexpr double kPiOverFour = 0.7853981633974483;

void check_geometry(const RobotGeometry & g)
{
  if (!std::isfinite(g.wheel_radius_m) || g.wheel_radius_m <= 0.0 ||
    !std::isfinite(g.wheelbase_m) || g.wheelbase_m <= 0.0 ||
    !std::isfinite(g.track_width_m) || g.track_width_m <= 0.0 ||
    !std::isfinite(g.wheel_center_x_m) || !std::isfinite(g.wheel_center_y_m) ||
    !std::isfinite(g.roller_angle_rad) ||
    std::abs(g.roller_angle_rad - kPiOverFour) > 1e-9 ||
    !std::isfinite(g.max_wheel_angular_velocity_rad_s) ||
    g.max_wheel_angular_velocity_rad_s <= 0.0)
  {
    throw std::invalid_argument("Invalid geometry, limit or unsupported roller angle (expected 45 degrees)");
  }
}
}  // namespace

MecanumKinematics::MecanumKinematics(const RobotGeometry & geometry)
: geometry_(geometry)
{
  check_geometry(geometry_);
}

BodyTwist MecanumKinematics::forward(const WheelSpeeds & wheel_speeds) const
{
  for (const auto speed : wheel_speeds) {
    if (!std::isfinite(speed)) {
      throw std::invalid_argument("Wheel speeds must be finite");
    }
  }
  const double fl = wheel_speeds[0] / 4.0;
  const double fr = wheel_speeds[1] / 4.0;
  const double rl = wheel_speeds[2] / 4.0;
  const double rr = wheel_speeds[3] / 4.0;
  const double r = geometry_.wheel_radius_m;
  const double arm = geometry_.wheelbase_m / 2.0 + geometry_.track_width_m / 2.0;
  if (!std::isfinite(arm) || arm <= 0.0) {
    throw std::overflow_error("Invalid derived wheel arm");
  }
  const double vx_center = r * (fl + fr + rl + rr);
  const double vy_center = r * (-fl + fr + rl - rr);
  const double yaw = (r / arm) * (-fl + fr - rl + rr);
  // v_base = v_center - omega cross (center - base), in base_link axes.
  const BodyTwist result{vx_center + yaw * geometry_.wheel_center_y_m,
    vy_center - yaw * geometry_.wheel_center_x_m, yaw};
  if (!std::isfinite(result.vx_m_s) || !std::isfinite(result.vy_m_s) ||
    !std::isfinite(result.yaw_rate_rad_s))
  {
    throw std::overflow_error("Forward kinematics produced a non-finite velocity");
  }
  return result;
}

WheelSpeeds MecanumKinematics::inverse(const BodyTwist & twist) const
{
  if (!std::isfinite(twist.vx_m_s) || !std::isfinite(twist.vy_m_s) ||
    !std::isfinite(twist.yaw_rate_rad_s))
  {
    throw std::invalid_argument("Twist must be finite");
  }

  // v_center = v_base + omega cross (center - base), in base_link axes.
  const double vx = twist.vx_m_s - twist.yaw_rate_rad_s * geometry_.wheel_center_y_m;
  const double vy = twist.vy_m_s + twist.yaw_rate_rad_s * geometry_.wheel_center_x_m;
  const double arm = geometry_.wheelbase_m / 2.0 + geometry_.track_width_m / 2.0;
  const double yaw = arm * twist.yaw_rate_rad_s;
  const double r = geometry_.wheel_radius_m;
  WheelSpeeds wheels{{(vx - vy - yaw) / r, (vx + vy + yaw) / r,
    (vx + vy - yaw) / r, (vx - vy + yaw) / r}};
  double max_abs = 0.0;
  for (const auto value : wheels) {
    if (!std::isfinite(value)) {
      throw std::overflow_error("Inverse kinematics produced a non-finite wheel speed");
    }
    max_abs = std::max(max_abs, std::abs(value));
  }
  if (max_abs > geometry_.max_wheel_angular_velocity_rad_s) {
    const double scale = geometry_.max_wheel_angular_velocity_rad_s / max_abs;
    for (auto & value : wheels) {
      value *= scale;
    }
  }
  return wheels;
}
}  // namespace agv_kinematics
