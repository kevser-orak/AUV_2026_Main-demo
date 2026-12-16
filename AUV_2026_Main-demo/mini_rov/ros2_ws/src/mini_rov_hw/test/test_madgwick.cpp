// Copyright 2026 Huma AUV

#include <gtest/gtest.h>

#include <cmath>

#include "mini_rov_hw/madgwick.hpp"

using mini_rov_hw::MadgwickFilter;

namespace
{
constexpr double kG = 9.80665;
constexpr double kDeg = M_PI / 180.0;

/// Run the filter to convergence against a static accelerometer reading.
void settle(MadgwickFilter & filter, double ax, double ay, double az, int iterations = 4000)
{
  for (int i = 0; i < iterations; ++i) {
    filter.update(0.0, 0.0, 0.0, ax, ay, az, 0.01);
  }
}
}  // namespace

TEST(Madgwick, StartsLevel)
{
  MadgwickFilter filter;
  EXPECT_NEAR(filter.roll(), 0.0, 1e-9);
  EXPECT_NEAR(filter.pitch(), 0.0, 1e-9);
  EXPECT_DOUBLE_EQ(filter.w(), 1.0);
}

TEST(Madgwick, ConvergesToLevelWhenFlat)
{
  MadgwickFilter filter(0.5);
  settle(filter, 0.0, 0.0, kG);
  EXPECT_NEAR(filter.roll(), 0.0, 1.0 * kDeg);
  EXPECT_NEAR(filter.pitch(), 0.0, 1.0 * kDeg);
}

// A stationary accelerometer measures gravity rotated into the body frame:
//   a = g * [ -sin(pitch), cos(pitch)*sin(roll), cos(pitch)*cos(roll) ]
// (ZYX / yaw-pitch-roll convention, matching MadgwickFilter's Euler extraction.)

TEST(Madgwick, RecoversStaticRollFromGravity)
{
  const double roll = 30.0 * kDeg;
  MadgwickFilter filter(0.5);
  settle(filter, 0.0, kG * std::sin(roll), kG * std::cos(roll));
  EXPECT_NEAR(filter.roll(), roll, 3.0 * kDeg);
  EXPECT_NEAR(filter.pitch(), 0.0, 3.0 * kDeg);
}

TEST(Madgwick, RecoversStaticPitchFromGravity)
{
  const double pitch = -20.0 * kDeg;
  MadgwickFilter filter(0.5);
  settle(filter, -kG * std::sin(pitch), 0.0, kG * std::cos(pitch));
  EXPECT_NEAR(filter.pitch(), pitch, 3.0 * kDeg);
  EXPECT_NEAR(filter.roll(), 0.0, 3.0 * kDeg);
}

TEST(Madgwick, IntegratesYawFromGyro)
{
  // With beta = 0 the accelerometer correction is disabled, so yaw is a pure
  // integration of the z gyro - which is exactly how yaw behaves in flight
  // since we deliberately do not fuse the magnetometer.
  MadgwickFilter filter(0.0);
  const double rate = 10.0 * kDeg;  // rad/s
  for (int i = 0; i < 900; ++i) {   // 9 s -> 90 deg
    filter.update(0.0, 0.0, rate, 0.0, 0.0, kG, 0.01);
  }
  EXPECT_NEAR(filter.yaw(), 90.0 * kDeg, 2.0 * kDeg);
}

TEST(Madgwick, IgnoresZeroAccelSampleWithoutNaN)
{
  MadgwickFilter filter(0.5);
  filter.update(0.1, 0.1, 0.1, 0.0, 0.0, 0.0, 0.01);
  EXPECT_FALSE(std::isnan(filter.w()));
  EXPECT_FALSE(std::isnan(filter.roll()));
}

TEST(Madgwick, IgnoresNonPositiveDt)
{
  MadgwickFilter filter(0.5);
  filter.update(1.0, 1.0, 1.0, 0.0, 0.0, kG, 0.0);
  EXPECT_DOUBLE_EQ(filter.w(), 1.0);
  filter.update(1.0, 1.0, 1.0, 0.0, 0.0, kG, -0.01);
  EXPECT_DOUBLE_EQ(filter.w(), 1.0);
}

TEST(Madgwick, KeepsQuaternionNormalised)
{
  MadgwickFilter filter(0.3);
  for (int i = 0; i < 500; ++i) {
    filter.update(0.5, -0.3, 0.2, 1.0, 2.0, 9.0, 0.01);
  }
  const double norm = std::sqrt(
    filter.w() * filter.w() + filter.x() * filter.x() +
    filter.y() * filter.y() + filter.z() * filter.z());
  EXPECT_NEAR(norm, 1.0, 1e-6);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
