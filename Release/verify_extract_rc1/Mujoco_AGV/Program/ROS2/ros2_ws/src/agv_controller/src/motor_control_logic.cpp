#include "agv_controller/motor_control_logic.hpp"

#include <cmath>
#include <stdexcept>

namespace agv_controller
{
MotorControlLogic::MotorControlLogic(const WheelPIDConfig & config,
  const std::array<TorqueLimits, 4> & limits, double command_timeout_s, double encoder_timeout_s)
: manager_(config, limits), command_timeout_s_(command_timeout_s), encoder_timeout_s_(encoder_timeout_s)
{
  if (!std::isfinite(command_timeout_s_) || command_timeout_s_ <= 0 ||
    !std::isfinite(encoder_timeout_s_) || encoder_timeout_s_ <= 0)
  {throw std::invalid_argument("Watchdog timeouts must be finite and positive");}
}

void MotorControlLogic::fault(ControlState state)
{
  if (state == ControlState::ENCODER_TIMEOUT) {encoder_fault_ = true;}
  if (state == ControlState::COMMAND_TIMEOUT) {command_fault_ = true;}
  if (state == ControlState::PID_ERROR) {pid_fault_ = true;}
  manager_.resetAll();
  result_ = {};
  setpoints_.fill(0);
  measurements_.fill(0);
  have_command_ = false;
  have_encoder_ = false;
  have_pid_stamp_ = false;
  state_ = state;
}
void MotorControlLogic::invalidCommand() {if (!emergency_ && !clock_fault_ && !encoder_fault_ && !command_fault_ && !pid_fault_) {fault(ControlState::INVALID_COMMAND);}}
void MotorControlLogic::invalidEncoder(const std::string & reason)
{
  ++encoder_received_; ++encoder_rejected_; encoder_reject_reason_ = reason;
  if (!emergency_ && !clock_fault_ && !encoder_fault_ && !command_fault_ && !pid_fault_) {fault(ControlState::INVALID_ENCODER);}
}

double MotorControlLogic::encoderAgeMs(TimePoint now) const
{
  return have_arrival_ ? std::chrono::duration<double, std::milli>(now - encoder_arrival_).count() : -1.0;
}

double MotorControlLogic::commandAgeMs(TimePoint now) const
{
  return have_command_arrival_ ? std::chrono::duration<double, std::milli>(now - command_arrival_).count() : -1.0;
}

bool MotorControlLogic::command(const WheelValues & values, TimePoint now)
{
  if (emergency_ || clock_fault_ || encoder_fault_ || command_fault_ || pid_fault_) {return false;}
  for (const auto value : values) {
    if (!std::isfinite(value)) {invalidCommand(); return false;}
  }
  setpoints_ = values;
  command_arrival_ = now;
  have_command_arrival_ = true;
  have_command_ = true;
  return true;
}

bool MotorControlLogic::encoder(const WheelValues & values, std::int64_t stamp_ns, TimePoint now)
{
  if (emergency_ || clock_fault_ || encoder_fault_ || command_fault_ || pid_fault_) {
    ++encoder_received_; ++encoder_rejected_;
    encoder_reject_reason_ = encoder_fault_ ? "latched_encoder_timeout" : "latched_stop_clock_command_or_pid_fault";
    return false;
  }
  for (const auto value : values) {
    if (!std::isfinite(value)) {invalidEncoder(); return false;}
  }
  if (stamp_ns < 0) {invalidEncoder("negative_timestamp"); return false;}
  ++encoder_received_;
  if (have_seen_stamp_ && stamp_ns == last_seen_stamp_) {
    ++encoder_rejected_; encoder_reject_reason_ = "duplicate_timestamp"; return false;
  }
  if (have_seen_stamp_ && stamp_ns < last_seen_stamp_) {
    ++encoder_rejected_; encoder_reject_reason_ = "backward_timestamp";
    clock_fault_ = true;
    fault(ControlState::CLOCK_ERROR);
    return false;
  }
  if (have_encoder_ && (now < encoder_arrival_ ||
    std::chrono::duration<double>(now - encoder_arrival_).count() >= encoder_timeout_s_)) {
    fault(ControlState::ENCODER_TIMEOUT);
    return false;
  }
  if (have_seen_stamp_) {encoder_dt_ms_ = static_cast<double>(stamp_ns - last_seen_stamp_) * 1e-6;}
  measurements_ = values;
  encoder_stamp_ = stamp_ns;
  last_seen_stamp_ = stamp_ns;
  have_seen_stamp_ = true;
  encoder_arrival_ = now;
  have_arrival_ = true;
  have_encoder_ = true;
  if (state_ == ControlState::ENCODER_TIMEOUT || state_ == ControlState::INVALID_ENCODER) {
    state_ = ControlState::WAITING;
  }
  return true;
}

WheelValues MotorControlLogic::tick(TimePoint now, std::int64_t clock_ns)
{
  if (emergency_ || clock_fault_ || encoder_fault_ || command_fault_ || pid_fault_) {return {};}
  if (clock_ns < 0 || (have_clock_ && clock_ns < last_clock_)) {
    clock_fault_ = true;
    fault(ControlState::CLOCK_ERROR);
    return {};
  }
  have_clock_ = true;
  last_clock_ = clock_ns;
  if (have_command_ && (now < command_arrival_ ||
    std::chrono::duration<double>(now - command_arrival_).count() >= command_timeout_s_))
  {fault(ControlState::COMMAND_TIMEOUT); return {};}
  if (have_encoder_ && (now < encoder_arrival_ ||
    std::chrono::duration<double>(now - encoder_arrival_).count() >= encoder_timeout_s_))
  {fault(ControlState::ENCODER_TIMEOUT); return {};}
  if (!have_command_ || !have_encoder_) {return {};}
  // A message may arrive before its corresponding /clock; wait without using it.
  if (encoder_stamp_ > clock_ns) {result_ = {}; have_pid_stamp_ = false; return {};}
  bool stopped = true;
  for (const auto value : setpoints_) {if (value != 0.0) {stopped = false;}}
  if (stopped) {
    manager_.resetAll(); result_ = {}; have_pid_stamp_ = false; state_ = ControlState::STOPPED;
    return {};
  }
  if (!have_pid_stamp_) {
    last_pid_stamp_ = encoder_stamp_; have_pid_stamp_ = true; state_ = ControlState::WAITING;
    return {};
  }
  if (encoder_stamp_ == last_pid_stamp_) {return result_.torque_nm;}
  const double dt = static_cast<double>(encoder_stamp_ - last_pid_stamp_) * 1e-9;
  result_ = manager_.update(setpoints_, measurements_, dt, encoder_stamp_);
  last_pid_stamp_ = encoder_stamp_;
  if (result_.status != ManagerStatus::OK) {
    pid_error_reason_ = result_.status == ManagerStatus::PID_FAILURE ?
      "pid_update_failed_check_dt_and_limits" : "manager_update_failed";
    for (const auto & wheel : result_.wheels) {
      if (wheel.pid_status == PIDStatus::DT_TOO_LARGE) {pid_error_reason_ = "dt_exceeds_max_dt";}
    }
    fault(ControlState::PID_ERROR); return {};
  }
  state_ = ControlState::ACTIVE;
  ++pid_update_count_;
  return result_.torque_nm;
}

void MotorControlLogic::emergencyStop()
{
  emergency_ = true;
  manager_.emergencyStop();
  fault(ControlState::EMERGENCY_STOP);
}
void MotorControlLogic::reset()
{
  // Caller is responsible for discarding pre-reset transport queues.
  manager_.emergencyStop();
  manager_.resetEncoderEpoch();
  manager_.clearEmergencyStop();
  emergency_ = false; clock_fault_ = false; encoder_fault_ = false; command_fault_ = false; pid_fault_ = false;
  have_seen_stamp_ = false; have_clock_ = false;
  have_arrival_ = false; have_command_arrival_ = false; encoder_dt_ms_ = -1.0;
  fault(ControlState::WAITING);
}
}  // namespace agv_controller
