#include "agv_controller/wheel_pid_manager.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace agv_controller
{
WheelPIDManager::WheelPIDManager(const WheelPIDConfig & config,
  const std::array<TorqueLimits, kWheelCount> & limits)
: config_(config), controllers_{{PIDController(config.pid[0]), PIDController(config.pid[1]),
      PIDController(config.pid[2]), PIDController(config.pid[3])}}
{
  if (!std::isfinite(config.max_setpoint_rad_s) || config.max_setpoint_rad_s <= 0.0) {
    throw std::invalid_argument("Wheel setpoint limit must be finite and positive");
  }
  for (std::size_t i = 0; i < kWheelCount; ++i) {
    if (!std::isfinite(limits[i].minimum) || !std::isfinite(limits[i].maximum) ||
      limits[i].minimum > 0.0 || limits[i].maximum < 0.0 ||
      limits[i].minimum >= limits[i].maximum ||
      config.pid[i].output_min < limits[i].minimum || config.pid[i].output_max > limits[i].maximum)
    {
      throw std::invalid_argument("PID torque limits must fit supplied actuator limits");
    }
  }
}

void WheelPIDManager::resetAll()
{
  for (auto & controller : controllers_) {controller.reset();}
  result_ = {};
  if (emergency_latched_) {result_.status = ManagerStatus::EMERGENCY_STOP;}
  // Preserve encoder freshness watermark: reset must not make an old sample new.
}

void WheelPIDManager::resetWheel(WheelIndex wheel)
{
  const auto index = static_cast<std::size_t>(wheel);
  if (index >= kWheelCount) {throw std::out_of_range("Invalid wheel index");}
  controllers_[index].reset();
  result_.torque_nm[index] = 0.0;
  result_.wheels[index] = {};
}

WheelPIDResult WheelPIDManager::emergencyStop()
{
  emergency_latched_ = true;
  resetAll();
  return result_;
}

void WheelPIDManager::clearEmergencyStop()
{
  emergency_latched_ = false;
  resetAll();  // A fresh update is required; no cached command is restored.
}

bool WheelPIDManager::resetEncoderEpoch()
{
  if (!emergency_latched_) {return false;}
  has_stamp_ = false;
  last_stamp_ns_ = 0;
  return true;
}

WheelPIDResult WheelPIDManager::fail(ManagerStatus status, std::size_t wheel, PIDStatus pid_status)
{
  resetAll();
  result_.status = status;
  result_.failed_wheel = wheel;
  if (wheel < kWheelCount) {result_.wheels[wheel].pid_status = pid_status;}
  return result_;
}

WheelPIDResult WheelPIDManager::update(const WheelValues & setpoints,
  const WheelValues & measurements, double dt_s, std::int64_t stamp_ns)
{
  if (emergency_latched_) {
    if (stamp_ns >= 0 && (!has_stamp_ || stamp_ns > last_stamp_ns_)) {
      has_stamp_ = true;
      last_stamp_ns_ = stamp_ns;
    }
    return fail(ManagerStatus::EMERGENCY_STOP);
  }
  if (stamp_ns < 0 || (has_stamp_ && stamp_ns <= last_stamp_ns_)) {
    return fail(ManagerStatus::STALE_ENCODER);
  }
  // Consume even an invalid new sample so that a failed sample cannot be reused.
  has_stamp_ = true;
  last_stamp_ns_ = stamp_ns;
  if (!std::isfinite(dt_s) || dt_s <= 0.0) {return fail(ManagerStatus::INVALID_INPUT);}
  double max_abs = 0.0;
  for (std::size_t i = 0; i < kWheelCount; ++i) {
    if (!std::isfinite(setpoints[i]) || !std::isfinite(measurements[i])) {
      return fail(ManagerStatus::INVALID_INPUT, i, PIDStatus::INVALID_INPUT);
    }
    max_abs = std::max(max_abs, std::abs(setpoints[i]));
  }
  const bool limited = max_abs > config_.max_setpoint_rad_s;
  const double scale = limited ? config_.max_setpoint_rad_s / max_abs : 1.0;
  WheelPIDResult next{};
  next.setpoint_limited = limited;
  next.sample_valid = true;
  next.encoder_stamp_ns = stamp_ns;
  next.dt_s = dt_s;
  for (std::size_t i = 0; i < kWheelCount; ++i) {
    const double reference = setpoints[i] * scale;
    const PIDResult update_result = controllers_[i].update(reference, measurements[i], dt_s);
    if (update_result.status != PIDStatus::OK) {
      return fail(ManagerStatus::PID_FAILURE, i, update_result.status);
    }
    next.torque_nm[i] = update_result.output;
    next.wheels[i].setpoint_rad_s = setpoints[i];
    next.wheels[i].limited_setpoint_rad_s = reference;
    next.wheels[i].measurement_rad_s = measurements[i];
    next.wheels[i].error_rad_s = controllers_[i].getError();
    next.wheels[i].terms = controllers_[i].getTerms();
    next.wheels[i].pid_status = update_result.status;
    next.wheels[i].at_torque_limit = update_result.output <= config_.pid[i].output_min ||
      update_result.output >= config_.pid[i].output_max;
  }
  result_ = next;
  return result_;
}
}  // namespace agv_controller
