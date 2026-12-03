#include "agv_controller/motor_control_logic.hpp"
#include <cmath>
#include <iostream>
#include <limits>
using namespace agv_controller;
using namespace std::chrono_literals;
int main()
{
  int failures = 0;
  auto check = [&failures](bool ok, const char * name) {
      if (!ok) {std::cerr << "FAIL " << name << '\n'; ++failures;}
    };
  auto zero = [](const WheelValues & v) {for (double x : v) {if (x != 0) {return false;}} return true;};
  const PIDConfig pid{0.5, 0.1, 0, -1, 1, -1, 1, 0, 0.2};
  const WheelPIDConfig cfg{20, {{pid, pid, pid, pid}}};
  const std::array<TorqueLimits, 4> limits{{{-1, 1}, {-1, 1}, {-1, 1}, {-1, 1}}};
  MotorControlLogic logic(cfg, limits, 0.5, 0.1);
  const auto t = std::chrono::steady_clock::now();
  const WheelValues command{{1, 2, -1, 4}}, measured{{0, 0, 0, 0}};
  MotorControlLogic snapshot(cfg, limits, 0.5, 0.1);
  snapshot.command(command, t); snapshot.encoder(measured, 10000000, t);
  snapshot.tick(t, 10000000);
  const WheelValues first{{0.2, 0.3, 0.4, 0.5}}, later{{0.6, 0.7, 0.8, 0.9}};
  snapshot.encoder(first, 20000000, t + 10ms); snapshot.tick(t + 10ms, 20000000);
  snapshot.encoder(later, 30000000, t + 20ms);
  snapshot.command({{3, 3, 3, 3}}, t + 20ms);
  const auto & sample = snapshot.result();
  check(sample.sample_valid && sample.encoder_stamp_ns == 20000000 &&
    sample.wheels[0].measurement_rad_s == first[0] && snapshot.measurements()[0] == later[0] &&
    sample.wheels[0].setpoint_rad_s == command[0] &&
    std::abs(sample.wheels[0].error_rad_s -
    (sample.wheels[0].limited_setpoint_rad_s - sample.wheels[0].measurement_rad_s)) < 1e-12,
    "diagnostic PID snapshot remains coherent after new inputs");
  snapshot.reset();
  check(!snapshot.result().sample_valid, "reset invalidates PID diagnostic snapshot");
  check(zero(logic.tick(t, 0)), "startup");
  check(logic.command(command, t), "valid command");
  check(logic.commandAgeMs(t + 10ms) == 10.0, "command steady age measured");
  check(logic.encoder(measured, 10000000, t), "valid encoder");
  check(zero(logic.tick(t, 10000000)), "prime sample");
  check(logic.encoder(measured, 20000000, t + 10ms), "new sample");
  auto output = logic.tick(t + 10ms, 20000000);
  check(output[0] > 0 && output[1] == 1 && output[2] < 0 && output[3] == 1, "order and limits");
  const auto updates = logic.pidUpdateCount();
  const auto integral = logic.result().wheels[0].terms.integral;
  check(logic.tick(t + 11ms, 20000000) == output && logic.pidUpdateCount() == updates &&
    logic.result().wheels[0].terms.integral == integral, "old encoder holds torque without reintegration");
  check(logic.result().wheels[1].at_torque_limit, "saturation diagnostic");
  check(!logic.encoder(measured, 20000000, t + 50ms), "duplicate ignored");
  check(logic.tick(t + 50ms, 20000000) == output, "duplicate no PID update");
  check(zero(logic.tick(t + 111ms, 20000000)) && logic.state() == ControlState::ENCODER_TIMEOUT,
    "encoder timeout clears output");
  check(!logic.encoder(measured, 30000000, t + 112ms) && logic.state() == ControlState::ENCODER_TIMEOUT,
    "encoder timeout remains latched");
  check(!logic.command(command, t + 112ms) && zero(logic.tick(t + 112ms, 30000000)), "fresh inputs cannot auto-resume");
  logic.reset();
  check(logic.commandAgeMs(t + 112ms) < 0, "reset clears cached command age");
  check(logic.encoder(measured, 30000000, t + 112ms), "fresh encoder after explicit reset");
  check(zero(logic.tick(t + 112ms, 30000000)), "old command not restored");
  check(logic.command(command, t + 113ms), "new command after timeout");
  check(zero(logic.tick(t + 113ms, 30000000)), "recovery primes PID");
  check(logic.encoder(measured, 40000000, t + 122ms), "second recovery sample");
  check(!zero(logic.tick(t + 122ms, 40000000)), "fresh command and samples resume control");
  check(logic.encoderReceived() == 6 && logic.encoderRejected() == 2 &&
    logic.encoderRejectReason() == "latched_encoder_timeout", "sample counters and rejection reason");
  check(logic.encoderAgeMs(t + 127ms) == 5.0 && logic.encoderDtMs() == 10.0, "encoder timing diagnostics");
  logic.reset();
  logic.command(command, t); logic.encoder(measured, 10000000, t);
  check(zero(logic.tick(t, 1000000000)), "ROS clock age does not cause watchdog timeout");
  check(logic.state() == ControlState::WAITING, "ROS clock age separated from steady watchdog");
  logic.reset();
  logic.command(command, t); logic.encoder(measured, 10000000, t); logic.tick(t, 10000000);
  check(!logic.encoder(measured, 20000000, t + 120ms), "late callback rejected and fault latched");
  check(zero(logic.tick(t + 120ms, 20000000)) && logic.state() == ControlState::ENCODER_TIMEOUT,
    "late callback invalidates old command even before timer");
  PIDConfig short_pid = pid; short_pid.max_dt_s = 0.05;
  const WheelPIDConfig short_cfg{20, {{short_pid, short_pid, short_pid, short_pid}}};
  MotorControlLogic short_logic(short_cfg, limits, 0.5, 0.2);
  short_logic.command(command, t); short_logic.encoder(measured, 10000000, t);
  short_logic.tick(t, 10000000);
  short_logic.encoder(measured, 70000000, t + 60ms);
  check(zero(short_logic.tick(t + 60ms, 70000000)) &&
    short_logic.state() == ControlState::PID_ERROR && short_logic.pidErrorReason() == "dt_exceeds_max_dt",
    "large simulation dt is PID error, not encoder timeout");
  check(!short_logic.command(command, t + 61ms) && !short_logic.encoder(measured, 80000000, t + 61ms),
    "PID fault requires explicit reset");
  logic.reset();
  check(logic.command(command, t), "command after reset");
  check(zero(logic.tick(t + 501ms, 0)) && logic.state() == ControlState::COMMAND_TIMEOUT, "command timeout");
  check(!logic.command(command, t + 502ms) && !logic.encoder(measured, 1, t + 502ms), "command timeout requires reset");
  logic.reset();
  auto bad = command; bad[2] = std::numeric_limits<double>::quiet_NaN();
  check(!logic.command(bad, t) && logic.state() == ControlState::INVALID_COMMAND, "nan command");
  bad[2] = std::numeric_limits<double>::infinity();
  check(!logic.encoder(bad, 1, t) && logic.state() == ControlState::INVALID_ENCODER, "inf encoder");
  logic.reset(); logic.command(command, t); logic.encoder(measured, 10, t);
  check(!logic.encoder(measured, 9, t) && logic.state() == ControlState::CLOCK_ERROR, "backward timestamp");
  check(!logic.command(command, t), "clock fault latched");
  logic.reset(); logic.command(command, t); logic.encoder(measured, 0, t);
  logic.tick(t, 0); logic.encoder(measured, 10000000, t + 10ms);
  check(!zero(logic.tick(t + 10ms, 10000000)), "recovery requires fresh inputs");
  logic.emergencyStop();
  check(zero(logic.tick(t + 10ms, 10000000)) && !logic.command(command, t), "emergency latched");
  logic.reset(); check(zero(logic.tick(t, 0)), "reset does not replay output");
  logic.command({{0, 0, 0, 0}}, t); logic.encoder(measured, 1, t);
  check(zero(logic.tick(t, 1)) && logic.state() == ControlState::STOPPED, "normal zero torque stop");
  return failures ? 1 : 0;
}
