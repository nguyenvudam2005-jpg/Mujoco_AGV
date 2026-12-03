// Thin C ABI over the production PIDController; no alternative PID implementation.
#include "agv_controller/pid_controller.hpp"

#ifdef _WIN32
#define PID_EXPORT __declspec(dllexport)
#else
#define PID_EXPORT
#endif

extern "C" {
PID_EXPORT void * pid_create(double kp, double ki, double kd)
{
  try {
    const agv_controller::PIDConfig config{kp, ki, kd, -0.2, 0.2, -0.2, 0.2, 0.0, 0.05};
    return new agv_controller::PIDController(config);
  } catch (...) {return nullptr;}
}
PID_EXPORT int pid_update(void * ptr, double reference, double measured, double dt,
  double * output, double * p, double * i, double * d)
{
  auto & pid = *static_cast<agv_controller::PIDController *>(ptr);
  const auto result = pid.update(reference, measured, dt);
  const auto terms = pid.getTerms();
  *output = result.output; *p = terms.proportional; *i = terms.integral; *d = terms.derivative;
  return static_cast<int>(result.status);
}
PID_EXPORT void pid_destroy(void * ptr) {delete static_cast<agv_controller::PIDController *>(ptr);}
}
