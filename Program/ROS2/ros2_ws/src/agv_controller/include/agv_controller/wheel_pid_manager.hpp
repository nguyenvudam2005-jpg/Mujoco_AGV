#ifndef AGV_CONTROLLER__WHEEL_PID_MANAGER_HPP_
#define AGV_CONTROLLER__WHEEL_PID_MANAGER_HPP_

#include "agv_controller/pid_controller.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

namespace agv_controller
{
constexpr std::size_t kWheelCount = 4;
enum class WheelIndex : std::size_t { FL = 0, FR = 1, RL = 2, RR = 3 };
using WheelValues = std::array<double, kWheelCount>;

struct TorqueLimits {double minimum; double maximum;};
struct WheelPIDConfig
{
  double max_setpoint_rad_s;  // Provided by agv_description/config/robot.yaml.
  std::array<PIDConfig, kWheelCount> pid;
};

enum class ManagerStatus { OK, EMERGENCY_STOP, STALE_ENCODER, INVALID_INPUT, PID_FAILURE };
struct WheelDiagnostic
{
  double setpoint_rad_s{};
  double limited_setpoint_rad_s{};
  double measurement_rad_s{};
  double error_rad_s{};
  PIDTerms terms{};
  PIDStatus pid_status{PIDStatus::OK};
  bool at_torque_limit{false};  // Includes equality at a configured limit.
};
struct WheelPIDResult
{
  ManagerStatus status{ManagerStatus::OK};
  WheelValues torque_nm{};
  std::array<WheelDiagnostic, kWheelCount> wheels{};
  std::size_t failed_wheel{kWheelCount};  // kWheelCount means no specific wheel.
  bool setpoint_limited{false};
  bool sample_valid{false};
  std::int64_t encoder_stamp_ns{0};
  double dt_s{0.0};
};

// Read the sole PID YAML and the existing robot YAML; gain/limit null or missing
// values throw. The caller must supply independently verified actuator limits.
WheelPIDConfig loadWheelPIDConfig(const std::string & pid_yaml, const std::string & robot_yaml);

// Single-thread use: caller owns synchronization, sample timing and watchdogs.
// Encoder timestamps are simulation-time nanoseconds from one shared epoch;
// dt_s must be supplied consistently by the caller. No wheel speed is a torque.
class WheelPIDManager
{
public:
  WheelPIDManager(const WheelPIDConfig & config,
    const std::array<TorqueLimits, kWheelCount> & verified_actuator_limits);
  WheelPIDResult update(const WheelValues & setpoints_rad_s,
    const WheelValues & measured_rad_s, double dt_s, std::int64_t encoder_stamp_ns);
  void resetWheel(WheelIndex wheel);
  void resetAll();
  WheelPIDResult emergencyStop();
  void clearEmergencyStop();  // Explicit rearm, does not restore command or generate torque.
  // Only allowed while emergency-latched, after caller clears old transport data.
  bool resetEncoderEpoch();
  const WheelPIDResult & result() const {return result_;}

private:
  WheelPIDResult fail(ManagerStatus status, std::size_t wheel = kWheelCount,
    PIDStatus pid_status = PIDStatus::OK);
  WheelPIDConfig config_;
  std::array<PIDController, kWheelCount> controllers_;
  WheelPIDResult result_{};
  std::int64_t last_stamp_ns_{0};
  bool has_stamp_{false};
  bool emergency_latched_{false};
};
}  // namespace agv_controller
#endif  // AGV_CONTROLLER__WHEEL_PID_MANAGER_HPP_
