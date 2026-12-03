#ifndef AGV_KINEMATICS__MECANUM_KINEMATICS_HPP_
#define AGV_KINEMATICS__MECANUM_KINEMATICS_HPP_

#include <array>
#include <cstddef>
#include <string>

namespace agv_kinematics
{

// All geometry is relative to base_link; configuration comes from robot.yaml.
// a and b are derived from the wheelbase and track width, not stored separately.
struct RobotGeometry
{
  double wheel_radius_m;
  double wheelbase_m;
  double track_width_m;
  double wheel_center_x_m;
  double wheel_center_y_m;
  double roller_angle_rad;
  double max_wheel_angular_velocity_rad_s;
};

struct BodyTwist
{
  // Velocity at the base_link origin expressed in base_link, in m/s and rad/s.
  double vx_m_s;
  double vy_m_s;
  double yaw_rate_rad_s;
};

enum class Wheel : std::size_t { FL = 0, FR = 1, RL = 2, RR = 3 };
using WheelSpeeds = std::array<double, 4>;  // rad/s, order FL, FR, RL, RR.

// Load the B30 YAML explicitly; no path or robot dimensions are hardcoded.
// Throws std::invalid_argument for invalid or unsupported configuration.
RobotGeometry load_robot_geometry(const std::string & yaml_path);

// Pure mathematical library: no ROS node or MuJoCo dependency.
class MecanumKinematics
{
public:
  explicit MecanumKinematics(const RobotGeometry & geometry);
  // Input wheel speeds are measured values and are not limited by actuator speed.
  // Throws std::invalid_argument for non-finite input, std::overflow_error
  // when calculations cannot be represented as finite doubles.
  BodyTwist forward(const WheelSpeeds & wheel_speeds) const;
  // Throws std::invalid_argument for non-finite input, std::overflow_error
  // when intermediate results cannot be represented as finite doubles.
  WheelSpeeds inverse(const BodyTwist & twist) const;

private:
  RobotGeometry geometry_;
};

}  // namespace agv_kinematics

#endif  // AGV_KINEMATICS__MECANUM_KINEMATICS_HPP_
