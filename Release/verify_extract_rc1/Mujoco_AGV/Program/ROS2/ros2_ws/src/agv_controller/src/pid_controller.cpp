#include "agv_controller/pid_controller.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace agv_controller
{
namespace
{
bool valid_gains(double kp, double ki, double kd)
{
  return std::isfinite(kp) && kp >= 0.0 && std::isfinite(ki) && ki >= 0.0 &&
         std::isfinite(kd) && kd >= 0.0;
}
bool valid_limits(double low, double high)
{
  return std::isfinite(low) && std::isfinite(high) && low <= 0.0 && high >= 0.0 && low < high;
}
bool valid_config(const PIDConfig & config)
{
  return valid_gains(config.kp, config.ki, config.kd) &&
         valid_limits(config.output_min, config.output_max) &&
         valid_limits(config.integral_min, config.integral_max) &&
         std::isfinite(config.derivative_filter_tau_s) && config.derivative_filter_tau_s >= 0.0 &&
         std::isfinite(config.max_dt_s) && config.max_dt_s > 0.0;
}
}  // namespace

PIDController::PIDController(const PIDConfig & config) : config_(config)
{
  if (!valid_config(config)) {
    throw std::invalid_argument("Invalid PID configuration");
  }
}

void PIDController::reset()
{
  terms_ = {};
  error_ = 0.0;
  output_ = 0.0;
  previous_measurement_ = 0.0;
  filtered_measurement_derivative_ = 0.0;
  initialized_ = false;
}

PIDResult PIDController::fail(PIDStatus status)
{
  reset();
  return {status, 0.0};
}

PIDResult PIDController::update(double setpoint, double measurement, double dt_s)
{
  if (!std::isfinite(setpoint) || !std::isfinite(measurement)) {
    return fail(PIDStatus::INVALID_INPUT);
  }
  if (!std::isfinite(dt_s) || dt_s <= 0.0) {
    return fail(PIDStatus::INVALID_DT);
  }
  if (dt_s > config_.max_dt_s) {
    return fail(PIDStatus::DT_TOO_LARGE);
  }

  const double error = setpoint - measurement;
  const double p = config_.kp * error;
  double filtered = 0.0;
  if (initialized_) {
    const double raw = (measurement - previous_measurement_) / dt_s;
    // Equivalent to tau/(tau+dt), avoiding overflow when tau + dt is huge.
    const double alpha = config_.derivative_filter_tau_s == 0.0 ? 0.0 :
      1.0 / (1.0 + dt_s / config_.derivative_filter_tau_s);
    filtered = alpha * filtered_measurement_derivative_ + (1.0 - alpha) * raw;
    if (!std::isfinite(raw) || !std::isfinite(alpha) || !std::isfinite(filtered)) {
      return fail(PIDStatus::NUMERICAL_ERROR);
    }
  }
  const double d = -config_.kd * filtered;
  const double delta_i = config_.ki * error * dt_s;
  const double raw_i = terms_.integral + delta_i;
  if (!std::isfinite(error) || !std::isfinite(p) || !std::isfinite(d) ||
    !std::isfinite(delta_i) || !std::isfinite(raw_i))
  {
    return fail(PIDStatus::NUMERICAL_ERROR);
  }
  const double proposed_i = std::clamp(raw_i, config_.integral_min, config_.integral_max);
  const double proposed_output = p + proposed_i + d;
  if (!std::isfinite(proposed_output)) {
    return fail(PIDStatus::NUMERICAL_ERROR);
  }
  // Stop integration at the output boundary, or at the previous integral if
  // P/D already saturate it; allow opposite-direction integration to unwind.
  double integral = proposed_i;
  if (proposed_output > config_.output_max && proposed_i > terms_.integral) {
    const double boundary = config_.output_max - p - d;
    if (!std::isfinite(boundary)) {return fail(PIDStatus::NUMERICAL_ERROR);}
    integral = std::clamp(boundary, terms_.integral, proposed_i);
  } else if (proposed_output < config_.output_min && proposed_i < terms_.integral) {
    const double boundary = config_.output_min - p - d;
    if (!std::isfinite(boundary)) {return fail(PIDStatus::NUMERICAL_ERROR);}
    integral = std::clamp(boundary, proposed_i, terms_.integral);
  }
  const double raw_output = p + integral + d;
  if (!std::isfinite(raw_output)) {
    return fail(PIDStatus::NUMERICAL_ERROR);
  }
  terms_ = {p, integral, d};
  error_ = error;
  output_ = std::clamp(raw_output, config_.output_min, config_.output_max);
  previous_measurement_ = measurement;
  filtered_measurement_derivative_ = filtered;
  initialized_ = true;
  return {PIDStatus::OK, output_};
}

bool PIDController::setGains(double kp, double ki, double kd)
{
  const bool valid = valid_gains(kp, ki, kd);
  if (valid) {config_.kp = kp; config_.ki = ki; config_.kd = kd;}
  reset();
  return valid;
}

bool PIDController::setOutputLimits(double minimum, double maximum)
{
  const bool valid = valid_limits(minimum, maximum);
  if (valid) {config_.output_min = minimum; config_.output_max = maximum;}
  reset();
  return valid;
}

bool PIDController::setIntegralLimits(double minimum, double maximum)
{
  const bool valid = valid_limits(minimum, maximum);
  if (valid) {config_.integral_min = minimum; config_.integral_max = maximum;}
  reset();
  return valid;
}

bool PIDController::setDerivativeFilter(double tau_s)
{
  const bool valid = std::isfinite(tau_s) && tau_s >= 0.0;
  if (valid) {config_.derivative_filter_tau_s = tau_s;}
  reset();
  return valid;
}

bool PIDController::setMaxDt(double max_dt_s)
{
  const bool valid = std::isfinite(max_dt_s) && max_dt_s > 0.0;
  if (valid) {config_.max_dt_s = max_dt_s;}
  reset();
  return valid;
}
}  // namespace agv_controller
