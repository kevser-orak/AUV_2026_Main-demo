// Copyright 2026 Huma AUV
//
// Thruster allocation and mixing maths, kept free of ROS types so it can be
// unit tested directly.
//
// THE MIXER
// ---------
// The STM32F103 does no maths: it takes four floats in [-1, 1] and clocks them
// out over DShot. Every request that wants to move a motor must therefore be
// summed here, on the Pi, before transmission:
//
//     motor[i] = pilot[i] + stabilisation[i] + trim[i]      (then clamped)
//
// Worked example (the pilot pushes forward while a wave pitches the ROV down):
//
//     pilot          M0 = +0.5   M1 = +0.5
//     pitch PID      M0 = -0.2   M1 = +0.2
//     ------------------------------------
//     final          M0 =  0.3   M1 =  0.7
//
// In this codebase the pilot and PID contributions arrive as 6-DOF *wrenches*
// rather than as per-motor numbers, and are summed in wrench space before being
// mapped through the allocation matrix. That is exactly equivalent, because the
// mapping is linear:
//
//     pinv * (tau_pilot + tau_pid)  ==  pinv * tau_pilot  +  pinv * tau_pid
//
// `test_allocation.cpp` asserts this identity directly, so the wrench-space
// implementation is provably the same mixer as the per-motor description above.
// Working in wrench space is what lets a single `tam` parameter describe any
// thruster geometry instead of hard-coding which motor does what.

#ifndef MINI_ROV_CONTROL__ALLOCATION_HPP_
#define MINI_ROV_CONTROL__ALLOCATION_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <string>
#include <vector>

#include "Eigen/Dense"

namespace mini_rov_control
{

constexpr int kDof = 6;
constexpr int kThrusters = 4;

using TamMatrix = Eigen::Matrix<double, kDof, kThrusters>;
using TamPinv = Eigen::Matrix<double, kThrusters, kDof>;
using WrenchVector = Eigen::Matrix<double, kDof, 1>;
using ThrustVector = Eigen::Matrix<double, kThrusters, 1>;

/// Default layout: 2 horizontal thrusters (surge + yaw), 2 vertical (heave + roll).
///
///        bow
///     M0     M1      horizontal, +/-0.15 m off the centreline
///     M2     M3      vertical,   +/-0.12 m off the centreline
///
/// The Fy (sway) and My (pitch) rows are all-zero because this arrangement
/// physically cannot generate them. Override `tam` in YAML if the mechanical
/// team settles on a vectored layout instead.
inline const std::vector<double> & default_tam()
{
  static const std::vector<double> tam = {
    //  M0     M1     M2     M3
    1.00, 1.00, 0.00, 0.00,      // Fx  surge
    0.00, 0.00, 0.00, 0.00,      // Fy  sway   (unreachable)
    0.00, 0.00, 1.00, 1.00,      // Fz  heave
    0.00, 0.00, 0.12, -0.12,     // Mx  roll
    0.00, 0.00, 0.00, 0.00,      // My  pitch  (unreachable)
    -0.15, 0.15, 0.00, 0.00,     // Mz  yaw
  };
  return tam;
}

/// Build a TAM from a row-major flat list. Returns false on a size mismatch.
inline bool tam_from_flat(const std::vector<double> & flat, TamMatrix & out)
{
  if (flat.size() != static_cast<std::size_t>(kDof * kThrusters)) {
    return false;
  }
  for (int row = 0; row < kDof; ++row) {
    for (int col = 0; col < kThrusters; ++col) {
      out(row, col) = flat[static_cast<std::size_t>(row * kThrusters + col)];
    }
  }
  return true;
}

/// SVD-based Moore-Penrose pseudo-inverse with singular-value thresholding.
///
/// Four thrusters cannot span six DOF, so this is deliberately a least-squares
/// solve: unreachable axes are simply not produced rather than corrupting the
/// axes that are reachable.
inline TamPinv pseudo_inverse(const TamMatrix & matrix)
{
  Eigen::JacobiSVD<TamMatrix> svd(matrix, Eigen::ComputeFullU | Eigen::ComputeFullV);

  const auto & singular = svd.singularValues();
  const double largest = singular.size() > 0 ? singular(0) : 0.0;
  const double tolerance = 1e-9 * std::max(kDof, kThrusters) * largest;

  Eigen::Matrix<double, kThrusters, kDof> inverse_singular =
    Eigen::Matrix<double, kThrusters, kDof>::Zero();
  for (int i = 0; i < singular.size(); ++i) {
    if (singular(i) > tolerance) {
      inverse_singular(i, i) = 1.0 / singular(i);
    }
  }
  return svd.matrixV() * inverse_singular * svd.matrixU().transpose();
}

/// What to do when the summed demand exceeds a motor's [-1, 1] range.
enum class Saturation
{
  /// Clamp each motor independently. Motors that are not saturated keep their
  /// full commanded value. This is the behaviour the vehicle spec calls for.
  Clamp,
  /// Scale the whole vector down until the worst motor fits. Preserves the
  /// direction of the resulting wrench at the cost of overall authority.
  Scale,
};

inline Saturation saturation_from_string(const std::string & name, bool & ok)
{
  ok = true;
  if (name == "clamp") {return Saturation::Clamp;}
  if (name == "scale") {return Saturation::Scale;}
  ok = false;
  return Saturation::Clamp;
}

struct AllocationConfig
{
  double max_thrust{30.0};
  double deadband{0.02};
  Saturation saturation{Saturation::Clamp};
  std::array<double, kThrusters> directions{{1.0, 1.0, 1.0, 1.0}};
};

/// Map a wrench onto normalised per-motor demand in "fraction of max thrust",
/// WITHOUT saturating.
///
/// This is the linear half of the pipeline. Because it is linear, summing
/// wrenches first and calling this once is identical to calling it per wrench
/// and summing the results - which is what makes wrench-space mixing and
/// per-motor mixing the same operation.
inline ThrustVector normalised_demand(
  const TamPinv & tam_pinv, const WrenchVector & tau, double max_thrust)
{
  if (max_thrust <= 0.0) {
    return ThrustVector::Zero();
  }
  return (tam_pinv * tau) / max_thrust;
}

/// The mixer: apply per-motor direction, saturate, and squelch numerical dust.
///
/// `total_demand` is the SUM of every normalised contribution (pilot,
/// stabilisation, trim, ...). Output is the final [-1, 1] command the STM32
/// expects, one float per motor.
inline std::array<float, kThrusters> mix(
  const ThrustVector & total_demand, const AllocationConfig & config)
{
  ThrustVector value = total_demand;

  // Direction correction belongs before saturation: flipping a motor must not
  // change which motor is the one that saturates.
  for (int i = 0; i < kThrusters; ++i) {
    value(i) *= config.directions[static_cast<std::size_t>(i)];
  }

  if (config.saturation == Saturation::Scale) {
    double peak = 0.0;
    for (int i = 0; i < kThrusters; ++i) {
      peak = std::max(peak, std::abs(value(i)));
    }
    if (peak > 1.0) {
      value /= peak;
    }
  }

  std::array<float, kThrusters> commands{};
  for (int i = 0; i < kThrusters; ++i) {
    double command = value(i);
    if (std::abs(command) < config.deadband) {
      command = 0.0;  // stop ESCs humming on numerical dust
    }
    // Always clamp last, whichever policy ran: the STM32 contract is a hard
    // [-1, 1] and nothing downstream should ever have to re-check it.
    commands[static_cast<std::size_t>(i)] =
      static_cast<float>(std::clamp(command, -1.0, 1.0));
  }
  return commands;
}

/// Convenience: wrench -> normalised demand -> mixed command, with an optional
/// extra per-motor contribution summed in before saturation.
inline std::array<float, kThrusters> allocate(
  const TamPinv & tam_pinv, const WrenchVector & tau, const AllocationConfig & config,
  const ThrustVector & extra = ThrustVector::Zero())
{
  return mix(normalised_demand(tam_pinv, tau, config.max_thrust) + extra, config);
}

/// Fraction of the demanded wrench the layout cannot deliver, in [0, 1].
inline double unachievable_fraction(
  const TamMatrix & tam, const TamPinv & tam_pinv, const WrenchVector & tau)
{
  const double demand = tau.norm();
  if (demand < 1e-9) {
    return 0.0;
  }
  return (tam * (tam_pinv * tau) - tau).norm() / demand;
}

}  // namespace mini_rov_control

#endif  // MINI_ROV_CONTROL__ALLOCATION_HPP_
