#include "agv_controller/wheel_pid_manager.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace agv_controller;

namespace
{
int failures = 0;
void check(bool ok, const char * name)
{
  if (!ok) {std::cerr << "FAIL: " << name << '\n'; ++failures;}
}
bool near(double a, double b) {return std::isfinite(a) && std::abs(a - b) < 1e-10;}
bool zero(const WheelValues & values)
{
  for (const auto value : values) {if (!near(value, 0.0)) {return false;}}
  return true;
}
}  // namespace

int main()
{
  const PIDConfig base{0.1, 0.2, 0.0, -1, 1, -1, 1, 0.0, 1};
  WheelPIDConfig config{20, {{base, base, base, base}}};
  const std::array<TorqueLimits, 4> actuator{{{-1, 1}, {-1, 1}, {-1, 1}, {-1, 1}}};
  WheelPIDManager manager(config, actuator);
  auto r = manager.update({{0, 0, 0, 0}}, {{0, 0, 0, 0}}, 0.1, 1);
  check(r.status == ManagerStatus::OK && zero(r.torque_nm), "zero");
  r = manager.update({{1, 1, 1, 1}}, {{0, 0, 0, 0}}, 0.1, 2);
  for (const auto torque : r.torque_nm) {check(near(torque, 0.12), "equal setpoint");}
  manager.resetAll();
  r = manager.update({{1, 2, 3, 4}}, {{0, 0, 0, 0}}, 0.1, 3);
  check(near(r.torque_nm[0], 0.12) && near(r.torque_nm[1], 0.24) &&
    near(r.torque_nm[2], 0.36) && near(r.torque_nm[3], 0.48), "different setpoints");
  check(near(r.wheels[2].error_rad_s, 3) && near(r.wheels[2].terms.proportional, 0.3) &&
    near(r.wheels[2].terms.integral, 0.06), "diagnostics");
  manager.resetAll();
  r = manager.update({{40, 20, -10, 0}}, {{0, 0, 0, 0}}, 0.1, 4);
  check(r.setpoint_limited && near(r.wheels[0].limited_setpoint_rad_s, 20) &&
    near(r.wheels[1].limited_setpoint_rad_s, 10) &&
    near(r.wheels[2].limited_setpoint_rad_s, -5), "proportional speed limit");
  check(r.wheels[0].at_torque_limit && near(r.torque_nm[0], 1), "torque limit");

  config.pid[0] = {0, 1, 0, -0.5, 0.5, -2, 2, 0, 1};
  config.pid[1] = {0, 1, 0, -1, 1, -2, 2, 0, 1};
  config.pid[2] = {0, 1, 0, -0.8, 0.8, -2, 2, 0, 1};
  config.pid[3] = {0, 1, 0, -1, 1, -2, 2, 0, 1};
  WheelPIDManager independent(config, actuator);
  for (std::int64_t stamp = 1; stamp <= 10; ++stamp) {
    r = independent.update({{10, 1, 0.2, 0}}, {{0, 0, 0, 0}}, 0.1, stamp);
  }
  check(near(r.torque_nm[0], 0.5) && r.wheels[0].at_torque_limit &&
    near(r.wheels[0].terms.integral, 0.5), "per-wheel limit and anti-windup");
  check(near(r.torque_nm[1], 1) && near(r.torque_nm[2], 0.2) &&
    near(r.torque_nm[3], 0), "independent integrators");
  independent.resetWheel(WheelIndex::FL);
  check(near(independent.result().torque_nm[0], 0) &&
    near(independent.result().torque_nm[1], 1), "reset one wheel output");
  r = independent.update({{1, -1, 0.2, 0}}, {{0, 0, 0, 0}}, 0.1, 11);
  check(near(r.wheels[0].terms.integral, 0.1) && near(r.wheels[1].terms.integral, 0.9) &&
    near(r.wheels[2].terms.integral, 0.22), "single reset and independent unwind");
  independent.resetAll();
  check(zero(independent.result().torque_nm), "reset all");
  r = independent.update({{1, 1, 1, 1}}, {{0, 0, 0, 0}}, 0.1, 12);
  check(near(r.wheels[0].terms.integral, 0.1) && near(r.wheels[1].terms.integral, 0.1),
    "reset all clears histories");

  auto invalid = WheelValues{{0, 0, std::numeric_limits<double>::quiet_NaN(), 0}};
  r = independent.update({{1, 1, 1, 1}}, invalid, 0.1, 13);
  check(r.status == ManagerStatus::INVALID_INPUT && r.failed_wheel == 2 && zero(r.torque_nm),
    "bad encoder zero all");
  r = independent.update({{1, 1, 1, 1}}, {{0, 0, 0, 0}}, 0.1, 14);
  check(near(r.wheels[1].terms.integral, 0.1), "bad encoder resets all integrals");
  r = independent.update({{1, 1, 1, 1}}, {{0, 0, 0, 0}}, 0, 15);
  check(r.status == ManagerStatus::INVALID_INPUT && zero(r.torque_nm), "bad dt");
  r = independent.update({{1, 1, 1, 1}}, {{0, 0, 0, 0}}, 0.1, 15);
  check(r.status == ManagerStatus::STALE_ENCODER && zero(r.torque_nm), "rejected sample cannot replay");
  r = independent.update({{1, 1, 1, 1}}, {{0, 0, 0, 0}}, 0.1, 14);
  check(r.status == ManagerStatus::STALE_ENCODER && zero(r.torque_nm), "older timestamp");
  r = independent.update({{1, 1, 1, 1}}, {{0, 0, 0, 0}}, 0.1, 16);
  check(r.status == ManagerStatus::OK && near(r.wheels[0].terms.integral, 0.1), "fresh recovery");
  r = independent.emergencyStop();
  check(r.status == ManagerStatus::EMERGENCY_STOP && zero(r.torque_nm), "emergency immediate zero");
  r = independent.update({{1, 1, 1, 1}}, {{0, 0, 0, 0}}, 0.1, 17);
  check(r.status == ManagerStatus::EMERGENCY_STOP && zero(r.torque_nm), "emergency latched");
  independent.clearEmergencyStop();
  check(zero(independent.result().torque_nm), "rearm no old command");
  r = independent.update({{1, 1, 1, 1}}, {{0, 0, 0, 0}}, 0.1, 17);
  check(r.status == ManagerStatus::STALE_ENCODER && zero(r.torque_nm), "emergency sample cannot replay");
  r = independent.update({{1, 1, 1, 1}}, {{0, 0, 0, 0}}, 0.1, 18);
  check(r.status == ManagerStatus::OK && near(r.wheels[0].terms.integral, 0.1), "fresh post-stop recovery");
  check(!independent.resetEncoderEpoch(), "epoch cannot reset while enabled");
  independent.emergencyStop();
  check(independent.resetEncoderEpoch(), "epoch reset while stopped");
  independent.clearEmergencyStop();
  r = independent.update({{0, 0, 0, 0}}, {{0, 0, 0, 0}}, 0.1, 0);
  check(r.status == ManagerStatus::OK, "new epoch after explicit reset");
  const double inf = std::numeric_limits<double>::infinity();
  r = independent.update({{0, inf, 0, 0}}, {{0, 0, 0, 0}}, 0.1, 1);
  check(r.status == ManagerStatus::INVALID_INPUT && r.failed_wheel == 1 && zero(r.torque_nm),
    "infinite setpoint");
  r = independent.update({{0, 0, 0, 0}}, {{0, 0, 0, 0}}, inf, 2);
  check(r.status == ManagerStatus::INVALID_INPUT && zero(r.torque_nm), "infinite dt");

  auto unsafe = config;
  unsafe.pid[2].output_max = 2;
  try {WheelPIDManager invalid_manager(unsafe, actuator); check(false, "actuator guard");}
  catch (const std::invalid_argument &) {}
  auto dt_config = config;
  dt_config.pid[2].max_dt_s = 0.05;
  WheelPIDManager atomic(dt_config, actuator);
  r = atomic.update({{1, 1, 1, 1}}, {{0, 0, 0, 0}}, 0.1, 1);
  check(r.status == ManagerStatus::PID_FAILURE && r.failed_wheel == 2 &&
    r.wheels[2].pid_status == PIDStatus::DT_TOO_LARGE && zero(r.torque_nm), "partial failure zero all");
  r = atomic.update({{1, 1, 1, 1}}, {{0, 0, 0, 0}}, 0.01, 2);
  check(near(r.wheels[0].terms.integral, 0.01), "partial failure resets earlier wheels");
  if (failures) {return 1;}
  std::cout << "WheelPIDManager tests passed\n";
  return 0;
}
