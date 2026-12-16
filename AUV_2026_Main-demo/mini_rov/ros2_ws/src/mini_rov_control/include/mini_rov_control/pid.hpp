// Copyright 2026 Huma AUV
//
// Header-only PID with the extras an underwater vehicle actually needs:
// integral clamping, a deadzone, angle wrapping, and derivative-on-measurement.

#ifndef MINI_ROV_CONTROL__PID_HPP_
#define MINI_ROV_CONTROL__PID_HPP_

#include <algorithm>
#include <cmath>

namespace mini_rov_control
{

/// Wrap an angle to (-pi, pi].
inline double wrap_pi(double angle)
{
  angle = std::fmod(angle + M_PI, 2.0 * M_PI);
  if (angle <= 0.0) {
    angle += 2.0 * M_PI;
  }
  return angle - M_PI;
}

struct PidGains
{
  double kp{0.0};
  double ki{0.0};
  double kd{0.0};
  double deadzone{0.0};      // |error| below this is treated as zero
  double output_limit{1.0};  // symmetric saturation on the output
  double integral_limit{0.0};  // 0 disables the clamp (falls back to output_limit)
  bool angular{false};       // wrap the error to (-pi, pi]
};

class Pid
{
public:
  Pid() = default;
  explicit Pid(const PidGains & gains)
  : gains_(gains) {}

  void set_gains(const PidGains & gains) {gains_ = gains;}
  const PidGains & gains() const {return gains_;}

  void reset()
  {
    integral_ = 0.0;
    prev_error_ = 0.0;
    has_prev_ = false;
  }

  /// One control step. `error` is setpoint - measurement.
  double compute(double error, double dt)
  {
    if (dt <= 0.0) {
      return 0.0;
    }

    if (gains_.angular) {
      error = wrap_pi(error);
    }

    // Deadzone: shrink the error toward zero instead of hard-zeroing it, so the
    // response stays continuous at the boundary rather than stepping.
    if (error > gains_.deadzone) {
      error -= gains_.deadzone;
    } else if (error < -gains_.deadzone) {
      error += gains_.deadzone;
    } else {
      error = 0.0;
      // Bleed the integral off inside the deadzone; otherwise a thruster keeps
      // buzzing at a fraction of a newton while the ROV is nominally on target.
      integral_ = 0.0;
    }

    const double p = gains_.kp * error;

    integral_ += error * dt;
    const double i_limit = integral_limit();
    if (gains_.ki > 0.0 && i_limit > 0.0) {
      const double clamp = i_limit / gains_.ki;
      integral_ = std::clamp(integral_, -clamp, clamp);
    }
    const double i = gains_.ki * integral_;

    double d = 0.0;
    if (has_prev_) {
      double delta = error - prev_error_;
      if (gains_.angular) {
        delta = wrap_pi(delta);
      }
      d = gains_.kd * delta / dt;
    }
    prev_error_ = error;
    has_prev_ = true;

    const double raw = p + i + d;
    const double limited = std::clamp(raw, -gains_.output_limit, gains_.output_limit);

    // Conditional integration: if we are saturated and the integral is pushing
    // further into the stop, undo this step's accumulation.
    if (raw != limited && gains_.ki > 0.0 && (raw > 0.0) == (error > 0.0)) {
      integral_ -= error * dt;
    }

    return limited;
  }

  double integral() const {return integral_;}

private:
  double integral_limit() const
  {
    return gains_.integral_limit > 0.0 ? gains_.integral_limit : gains_.output_limit;
  }

  PidGains gains_;
  double integral_{0.0};
  double prev_error_{0.0};
  bool has_prev_{false};
};

}  // namespace mini_rov_control

#endif  // MINI_ROV_CONTROL__PID_HPP_
