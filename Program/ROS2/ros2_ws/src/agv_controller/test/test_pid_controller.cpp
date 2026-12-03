#include "agv_controller/pid_controller.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

using agv_controller::PIDConfig;
using agv_controller::PIDController;
using agv_controller::PIDStatus;

namespace
{
int failures = 0;
void check(bool condition, const char * label)
{
  if (!condition) {std::cerr << "FAIL: " << label << '\n'; ++failures;}
}
bool near(double actual, double expected)
{
  return std::isfinite(actual) && std::abs(actual - expected) < 1e-10;
}
}  // namespace

int main()
{
  const PIDConfig base{2, 1, 3, -10, 10, -4, 4, 0, 2};
  PIDController pid(base);
  auto result = pid.update(1, 0, 0.5);
  check(result.status == PIDStatus::OK && near(result.output, 2.5), "P and I first sample");
  check(near(pid.getError(), 1) && near(pid.getOutput(), 2.5), "getters");
  check(near(pid.getTerms().derivative, 0), "first derivative is zero");
  result = pid.update(2, 0, 0.5);
  check(result.status == PIDStatus::OK && near(pid.getTerms().derivative, 0), "no setpoint derivative kick");
  result = pid.update(2, 0.5, 0.5);
  check(near(pid.getTerms().derivative, -3), "derivative on measurement");
  check(near(result.output, 2.25), "sum of P I D");
  pid.reset();
  check(near(pid.getOutput(), 0) && near(pid.getError(), 0) && near(pid.getTerms().integral, 0), "reset");
  check(near(pid.update(1, 9, 1).output, -10) && near(pid.getTerms().derivative, 0), "reset first sample");

  PIDController filter({0, 0, 1, -100, 100, -10, 10, 1, 2});
  filter.update(0, 0, 1);
  check(near(filter.update(0, 1, 1).output, -0.5), "filtered derivative");
  check(near(filter.update(0, 1, 1).output, -0.25), "filtered derivative decay");
  check(filter.setDerivativeFilter(0), "disable filter");
  check(near(filter.update(0, 5, 1).output, 0), "filter change resets history");
  check(near(filter.update(0, 6, 1).output, -1), "unfiltered derivative");

  PIDController integral({0, 1, 0, -10, 10, -0.5, 0.5, 0, 2});
  integral.update(1, 0, 1);
  check(near(integral.getTerms().integral, 0.5), "integral upper clamp");
  integral.update(-1, 0, 1);
  check(near(integral.getTerms().integral, -0.5), "integral lower clamp");

  PIDController aw({0, 1, 0, -1, 1, -5, 5, 0, 2});
  check(near(aw.update(2, 0, 1).output, 1), "integration reaches output boundary");
  for (int i = 0; i < 5; ++i) {aw.update(2, 0, 1);}
  check(near(aw.getTerms().integral, 1), "upper anti-windup");
  check(near(aw.update(-0.25, 0, 1).output, 0.75), "unwind upper saturation");
  aw.reset();
  for (int i = 0; i < 5; ++i) {aw.update(-2, 0, 1);}
  check(near(aw.getTerms().integral, -1), "lower anti-windup");
  check(near(aw.update(0.25, 0, 1).output, -0.75), "unwind lower saturation");
  PIDController proportional({3, 1, 0, -1, 1, -5, 5, 0, 2});
  check(near(proportional.update(1, 0, 1).output, 1) &&
    near(proportional.getTerms().integral, 0), "P saturation blocks integral");
  PIDController first({0, 1, 0, -10, 10, -5, 5, 0, 2});
  PIDController second({0, 1, 0, -10, 10, -5, 5, 0, 2});
  first.update(1, 0, 0.2);
  first.update(1, 0, 0.3);
  check(near(first.getTerms().integral, 0.5), "variable dt integration");
  check(near(second.getTerms().integral, 0), "independent controller state");
  first.reset();
  check(near(second.update(1, 0, 0.1).output, 0.1), "reset isolation");

  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  for (const double dt : {0.0, -1.0, nan, inf}) {
    pid.update(1, 0, 1);
    result = pid.update(1, 0, dt);
    check(result.status == PIDStatus::INVALID_DT && near(result.output, 0) &&
      near(pid.getTerms().integral, 0), "invalid dt safe reset");
  }
  check(pid.update(1, 0, 3).status == PIDStatus::DT_TOO_LARGE, "max dt");
  for (const double value : {nan, inf, -inf}) {
    check(pid.update(value, 0, 1).status == PIDStatus::INVALID_INPUT, "invalid setpoint");
    check(pid.update(0, value, 1).status == PIDStatus::INVALID_INPUT, "invalid measurement");
  }
  pid.update(1, 0, 1);
  result = pid.update(1, inf, 1);
  check(result.status == PIDStatus::INVALID_INPUT && near(pid.getOutput(), 0), "invalid input clears output");
  result = pid.update(0, 1e308, 1);
  check(result.status == PIDStatus::NUMERICAL_ERROR && near(result.output, 0), "overflow safe reset");
  check(near(pid.update(0, 0.1, 1).output, -0.3) && near(pid.getTerms().derivative, 0), "recovery reinitializes derivative");

  check(pid.setGains(1, 0, 0), "set gains");
  check(near(pid.update(2, 0, 1).output, 2), "updated gains");
  check(!pid.setGains(nan, 0, 0) && near(pid.getOutput(), 0), "invalid gain clears output");
  check(near(pid.update(2, 0, 1).output, 2), "rejected gains preserve configuration");
  check(pid.setOutputLimits(-0.5, 0.5), "set output limits");
  check(near(pid.update(2, 0, 1).output, 0.5), "output saturation");
  check(!pid.setOutputLimits(1, 2) && near(pid.getOutput(), 0), "unsafe limits rejected");
  check(pid.setIntegralLimits(-1, 1), "set integral limits");
  check(!pid.setIntegralLimits(0, 0), "invalid integral limits");
  check(!pid.setDerivativeFilter(-1) && !pid.setMaxDt(0) && pid.setMaxDt(0.1), "parameter validation");
  check(pid.update(0, 0, 0.11).status == PIDStatus::DT_TOO_LARGE, "updated max dt");
  try {
    PIDController invalid({1, 1, 1, 1, 2, -1, 1, 0, 1});
    check(false, "invalid constructor");
  } catch (const std::invalid_argument &) {}

  if (failures) {return 1;}
  std::cout << "PIDController tests passed\n";
  return 0;
}
