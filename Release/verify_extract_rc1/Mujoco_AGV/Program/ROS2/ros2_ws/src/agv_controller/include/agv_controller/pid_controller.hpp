#ifndef AGV_CONTROLLER__PID_CONTROLLER_HPP_
#define AGV_CONTROLLER__PID_CONTROLLER_HPP_

namespace agv_controller
{

enum class PIDStatus { OK, INVALID_INPUT, INVALID_DT, DT_TOO_LARGE, NUMERICAL_ERROR };

struct PIDConfig
{
  double kp;
  double ki;
  double kd;
  double output_min;
  double output_max;
  // Limits apply to the integral contribution to the output, not raw error integral.
  double integral_min;
  double integral_max;
  double derivative_filter_tau_s;  // Zero disables filtering.
  double max_dt_s;                 // Explicit caller-supplied maximum interval.
};

struct PIDTerms
{
  double proportional;
  double integral;
  double derivative;
};

struct PIDResult
{
  PIDStatus status;
  double output;
};

// Pure computation; the caller owns timing, watchdog, motor mode and synchronization.
// Output and integral limits must be finite and include zero. Gains are nonnegative.
// Any update failure clears history and returns zero output with an explicit status.
class PIDController
{
public:
  explicit PIDController(const PIDConfig & config);  // Throws std::invalid_argument if invalid.
  PIDResult update(double setpoint, double measurement, double dt_s);
  void reset();

  // A successful change resets history. A rejected change keeps configuration but
  // also resets history/output; false signals the caller to stay in a safe state.
  bool setGains(double kp, double ki, double kd);
  bool setOutputLimits(double minimum, double maximum);
  bool setIntegralLimits(double minimum, double maximum);
  bool setDerivativeFilter(double tau_s);
  bool setMaxDt(double max_dt_s);

  double getError() const {return error_;}
  double getOutput() const {return output_;}
  PIDTerms getTerms() const {return terms_;}

private:
  PIDResult fail(PIDStatus status);
  PIDConfig config_;
  PIDTerms terms_{};
  double error_{0.0};
  double output_{0.0};
  double previous_measurement_{0.0};
  double filtered_measurement_derivative_{0.0};
  bool initialized_{false};
};

}  // namespace agv_controller
#endif  // AGV_CONTROLLER__PID_CONTROLLER_HPP_
