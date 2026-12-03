#ifndef AGV_CONTROLLER__MOTOR_CONTROL_LOGIC_HPP_
#define AGV_CONTROLLER__MOTOR_CONTROL_LOGIC_HPP_

#include "agv_controller/wheel_pid_manager.hpp"

#include <array>
#include <chrono>
#include <cstdint>
#include <string>

namespace agv_controller
{
enum class ControlState { WAITING, ACTIVE, STOPPED, COMMAND_TIMEOUT, ENCODER_TIMEOUT,
  INVALID_COMMAND, INVALID_ENCODER, CLOCK_ERROR, PID_ERROR, EMERGENCY_STOP };

// Single-threaded state machine. No ROS, publisher, watchdog thread or hardware access.
class MotorControlLogic
{
public:
  using TimePoint = std::chrono::steady_clock::time_point;
  MotorControlLogic(const WheelPIDConfig & config, const std::array<TorqueLimits, 4> & limits,
    double command_timeout_s, double encoder_timeout_s);
  bool command(const WheelValues & values, TimePoint now);
  bool encoder(const WheelValues & values, std::int64_t stamp_ns, TimePoint now);
  WheelValues tick(TimePoint now, std::int64_t clock_ns);
  void invalidCommand();
  void invalidEncoder(const std::string & reason = "invalid_values");
  void emergencyStop();
  void reset();  // Caller must flush/isolate stale transport data before reset.
  ControlState state() const {return state_;}
  const WheelPIDResult & result() const {return result_;}
  std::uint64_t pidUpdateCount() const {return pid_update_count_;}
  const WheelValues & setpoints() const {return setpoints_;}
  const WheelValues & measurements() const {return measurements_;}
  double encoderAgeMs(TimePoint now) const;
  double commandAgeMs(TimePoint now) const;
  bool hasEncoder() const {return have_encoder_;}
  double encoderDtMs() const {return encoder_dt_ms_;}
  std::uint64_t encoderReceived() const {return encoder_received_;}
  std::uint64_t encoderRejected() const {return encoder_rejected_;}
  const std::string & encoderRejectReason() const {return encoder_reject_reason_;}
  const std::string & pidErrorReason() const {return pid_error_reason_;}

private:
  void fault(ControlState state);
  WheelPIDManager manager_;
  double command_timeout_s_;
  double encoder_timeout_s_;
  WheelValues setpoints_{};
  WheelValues measurements_{};
  WheelPIDResult result_{};
  TimePoint command_arrival_{};
  TimePoint encoder_arrival_{};
  std::int64_t encoder_stamp_{0};
  std::int64_t last_seen_stamp_{0};
  std::int64_t last_pid_stamp_{0};
  std::int64_t last_clock_{0};
  bool have_command_{false};
  bool have_encoder_{false};
  bool have_seen_stamp_{false};
  bool have_pid_stamp_{false};
  bool have_clock_{false};
  bool emergency_{false};
  bool clock_fault_{false};
  bool encoder_fault_{false};
  bool command_fault_{false}, pid_fault_{false};
  bool have_arrival_{false};
  bool have_command_arrival_{false};
  double encoder_dt_ms_{-1.0};
  std::uint64_t encoder_received_{0}, encoder_rejected_{0};
  std::uint64_t pid_update_count_{0};
  std::string encoder_reject_reason_{"none"}, pid_error_reason_{"none"};
  ControlState state_{ControlState::WAITING};
};
}  // namespace agv_controller
#endif  // AGV_CONTROLLER__MOTOR_CONTROL_LOGIC_HPP_
