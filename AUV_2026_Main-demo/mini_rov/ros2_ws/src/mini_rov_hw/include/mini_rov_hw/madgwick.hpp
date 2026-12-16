// Copyright 2026 Huma AUV
//
// Madgwick IMU-only (6-axis) orientation filter.
//
// Header-only so both the driver node and its unit tests can use it without a
// link dependency. This mirrors the implementation already used by the main
// vehicle in auv_core/state_estimator_node.py, kept deliberately identical so
// the two vehicles report attitude with the same conventions.
//
// Magnetometer data is intentionally NOT fused: the mag sits centimetres from
// four thrusters whose current draw swamps the earth field. Yaw is therefore
// gyro-integrated and will drift slowly - fine for a pilot-in-the-loop ROV with
// a camera, and honest about what the hardware can actually deliver.

#ifndef MINI_ROV_HW__MADGWICK_HPP_
#define MINI_ROV_HW__MADGWICK_HPP_

#include <cmath>

namespace mini_rov_hw
{

class MadgwickFilter
{
public:
  explicit MadgwickFilter(double beta = 0.1)
  : beta_(beta) {}

  void set_beta(double beta) {beta_ = beta;}

  void reset()
  {
    q0_ = 1.0;
    q1_ = 0.0;
    q2_ = 0.0;
    q3_ = 0.0;
  }

  /// Gyro in rad/s, accel in any consistent unit (it is normalised), dt in s.
  void update(double gx, double gy, double gz, double ax, double ay, double az, double dt)
  {
    if (dt <= 0.0) {
      return;
    }

    double q0 = q0_, q1 = q1_, q2 = q2_, q3 = q3_;

    // Rate of change of quaternion from the gyroscope.
    double qd0 = 0.5 * (-q1 * gx - q2 * gy - q3 * gz);
    double qd1 = 0.5 * (q0 * gx + q2 * gz - q3 * gy);
    double qd2 = 0.5 * (q0 * gy - q1 * gz + q3 * gx);
    double qd3 = 0.5 * (q0 * gz + q1 * gy - q2 * gx);

    const double accel_norm_sq = ax * ax + ay * ay + az * az;
    if (accel_norm_sq > 1e-12) {
      const double recip = 1.0 / std::sqrt(accel_norm_sq);
      ax *= recip;
      ay *= recip;
      az *= recip;

      const double _2q0 = 2.0 * q0, _2q1 = 2.0 * q1, _2q2 = 2.0 * q2, _2q3 = 2.0 * q3;
      const double _4q0 = 4.0 * q0, _4q1 = 4.0 * q1, _4q2 = 4.0 * q2;
      const double _8q1 = 8.0 * q1, _8q2 = 8.0 * q2;
      const double q0q0 = q0 * q0, q1q1 = q1 * q1, q2q2 = q2 * q2, q3q3 = q3 * q3;

      // Gradient descent corrective step.
      double s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
      double s1 = _4q1 * q3q3 - _2q3 * ax + 4.0 * q0q0 * q1 - _2q0 * ay - _4q1 +
        _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
      double s2 = 4.0 * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 +
        _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
      double s3 = 4.0 * q1q1 * q3 - _2q1 * ax + 4.0 * q2q2 * q3 - _2q2 * ay;

      const double s_norm_sq = s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3;
      if (s_norm_sq > 1e-12) {
        const double s_recip = 1.0 / std::sqrt(s_norm_sq);
        s0 *= s_recip;
        s1 *= s_recip;
        s2 *= s_recip;
        s3 *= s_recip;

        qd0 -= beta_ * s0;
        qd1 -= beta_ * s1;
        qd2 -= beta_ * s2;
        qd3 -= beta_ * s3;
      }
    }

    q0 += qd0 * dt;
    q1 += qd1 * dt;
    q2 += qd2 * dt;
    q3 += qd3 * dt;

    const double norm_sq = q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3;
    if (norm_sq > 1e-12) {
      const double recip = 1.0 / std::sqrt(norm_sq);
      q0_ = q0 * recip;
      q1_ = q1 * recip;
      q2_ = q2 * recip;
      q3_ = q3 * recip;
    }
  }

  double w() const {return q0_;}
  double x() const {return q1_;}
  double y() const {return q2_;}
  double z() const {return q3_;}

  double roll() const
  {
    return std::atan2(
      2.0 * (q0_ * q1_ + q2_ * q3_),
      1.0 - 2.0 * (q1_ * q1_ + q2_ * q2_));
  }

  double pitch() const
  {
    const double sinp = 2.0 * (q0_ * q2_ - q3_ * q1_);
    if (std::abs(sinp) >= 1.0) {
      return std::copysign(M_PI / 2.0, sinp);
    }
    return std::asin(sinp);
  }

  double yaw() const
  {
    return std::atan2(
      2.0 * (q0_ * q3_ + q1_ * q2_),
      1.0 - 2.0 * (q2_ * q2_ + q3_ * q3_));
  }

private:
  double beta_;
  double q0_{1.0}, q1_{0.0}, q2_{0.0}, q3_{0.0};
};

}  // namespace mini_rov_hw

#endif  // MINI_ROV_HW__MADGWICK_HPP_
