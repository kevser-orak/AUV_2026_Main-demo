// Copyright 2026 Huma AUV

#include <gtest/gtest.h>

#include <cmath>

#include "mini_rov_control/pid.hpp"

using mini_rov_control::Pid;
using mini_rov_control::PidGains;
using mini_rov_control::wrap_pi;

TEST(WrapPi, LeavesInRangeAnglesAlone)
{
  EXPECT_NEAR(wrap_pi(0.0), 0.0, 1e-12);
  EXPECT_NEAR(wrap_pi(1.0), 1.0, 1e-12);
  EXPECT_NEAR(wrap_pi(-1.0), -1.0, 1e-12);
}

TEST(WrapPi, WrapsAcrossTheDiscontinuity)
{
  // Turning from +179 deg to -179 deg is a 2 deg turn, not a 358 deg one.
  const double error = wrap_pi(-179.0 * M_PI / 180.0 - 179.0 * M_PI / 180.0);
  EXPECT_NEAR(error, 2.0 * M_PI / 180.0, 1e-9);
}

TEST(WrapPi, HandlesManyRevolutions)
{
  // 10*pi is exactly 5 full turns, so this comes back to 0.5.
  EXPECT_NEAR(wrap_pi(0.5 + 10.0 * M_PI), 0.5, 1e-9);
  EXPECT_NEAR(wrap_pi(0.5 - 10.0 * M_PI), 0.5, 1e-9);
  // An odd multiple of pi lands on the opposite side.
  EXPECT_NEAR(wrap_pi(0.5 + 9.0 * M_PI), 0.5 - M_PI, 1e-9);
}

TEST(Pid, ProportionalOnly)
{
  PidGains gains;
  gains.kp = 2.0;
  gains.output_limit = 100.0;
  Pid pid(gains);
  EXPECT_NEAR(pid.compute(3.0, 0.1), 6.0, 1e-9);
}

TEST(Pid, IntegralAccumulatesOverTime)
{
  PidGains gains;
  gains.ki = 1.0;
  gains.output_limit = 100.0;
  Pid pid(gains);

  double output = 0.0;
  for (int i = 0; i < 10; ++i) {
    output = pid.compute(1.0, 0.1);
  }
  EXPECT_NEAR(output, 1.0, 1e-9);  // 10 steps * 0.1 s * error 1.0 * ki 1.0
}

TEST(Pid, RespectsOutputLimit)
{
  PidGains gains;
  gains.kp = 100.0;
  gains.output_limit = 5.0;
  Pid pid(gains);
  EXPECT_DOUBLE_EQ(pid.compute(10.0, 0.1), 5.0);
  EXPECT_DOUBLE_EQ(pid.compute(-10.0, 0.1), -5.0);
}

TEST(Pid, DoesNotWindUpWhileSaturated)
{
  PidGains gains;
  gains.kp = 1.0;
  gains.ki = 10.0;
  gains.output_limit = 1.0;
  Pid pid(gains);

  // Hold a large error long enough to blow up a naive integrator.
  for (int i = 0; i < 500; ++i) {
    pid.compute(10.0, 0.01);
  }
  // The error flips sign; a wound-up controller would stay pinned high for a
  // long time. Ours should reverse essentially immediately.
  const double output = pid.compute(-10.0, 0.01);
  EXPECT_LT(output, 0.0) << "integral windup kept the output positive";
}

TEST(Pid, DeadzoneSuppressesSmallErrors)
{
  PidGains gains;
  gains.kp = 1.0;
  gains.deadzone = 0.1;
  gains.output_limit = 100.0;
  Pid pid(gains);

  EXPECT_DOUBLE_EQ(pid.compute(0.05, 0.1), 0.0);
  // Just outside the deadzone the response is continuous, not a step.
  EXPECT_NEAR(pid.compute(0.11, 0.1), 0.01, 1e-9);
}

TEST(Pid, DeadzoneClearsTheIntegral)
{
  PidGains gains;
  gains.ki = 1.0;
  gains.deadzone = 0.1;
  gains.output_limit = 100.0;
  Pid pid(gains);

  for (int i = 0; i < 20; ++i) {
    pid.compute(1.0, 0.1);
  }
  ASSERT_GT(pid.integral(), 0.5);

  pid.compute(0.0, 0.1);
  EXPECT_DOUBLE_EQ(pid.integral(), 0.0);
}

TEST(Pid, AngularModeTakesTheShortWayAround)
{
  PidGains gains;
  gains.kp = 1.0;
  gains.angular = true;
  gains.output_limit = 100.0;
  Pid pid(gains);

  // A raw error of +350 deg is really -10 deg.
  const double output = pid.compute(350.0 * M_PI / 180.0, 0.1);
  EXPECT_NEAR(output, -10.0 * M_PI / 180.0, 1e-9);
}

TEST(Pid, ReturnsZeroForNonPositiveDt)
{
  PidGains gains;
  gains.kp = 1.0;
  gains.output_limit = 100.0;
  Pid pid(gains);
  EXPECT_DOUBLE_EQ(pid.compute(5.0, 0.0), 0.0);
  EXPECT_DOUBLE_EQ(pid.compute(5.0, -0.1), 0.0);
}

TEST(Pid, ResetClearsState)
{
  PidGains gains;
  gains.ki = 1.0;
  gains.output_limit = 100.0;
  Pid pid(gains);

  for (int i = 0; i < 10; ++i) {
    pid.compute(1.0, 0.1);
  }
  ASSERT_GT(pid.integral(), 0.0);
  pid.reset();
  EXPECT_DOUBLE_EQ(pid.integral(), 0.0);
}

TEST(Pid, DerivativeOpposesRisingError)
{
  PidGains gains;
  gains.kd = 1.0;
  gains.output_limit = 100.0;
  Pid pid(gains);

  pid.compute(0.0, 0.1);
  // Error jumped by 1.0 over 0.1 s -> derivative term = +10.
  EXPECT_NEAR(pid.compute(1.0, 0.1), 10.0, 1e-9);
}

TEST(Pid, ConvergesOnAFirstOrderPlant)
{
  // Sanity check that the assembled controller actually regulates something.
  PidGains gains;
  gains.kp = 2.0;
  gains.ki = 0.5;
  gains.kd = 0.05;
  gains.output_limit = 10.0;
  Pid pid(gains);

  double state = 0.0;
  const double setpoint = 1.0;
  const double dt = 0.01;
  for (int i = 0; i < 2000; ++i) {
    const double effort = pid.compute(setpoint - state, dt);
    state += (effort - 0.5 * state) * dt;  // plant: xdot = u - 0.5x
  }
  EXPECT_NEAR(state, setpoint, 0.02);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
