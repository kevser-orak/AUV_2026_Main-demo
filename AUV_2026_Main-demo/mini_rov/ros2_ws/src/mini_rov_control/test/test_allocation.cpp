// Copyright 2026 Huma AUV

#include <gtest/gtest.h>

#include "mini_rov_control/allocation.hpp"

using mini_rov_control::AllocationConfig;
using mini_rov_control::Saturation;
using mini_rov_control::mix;
using mini_rov_control::normalised_demand;
using mini_rov_control::saturation_from_string;
using mini_rov_control::TamMatrix;
using mini_rov_control::TamPinv;
using mini_rov_control::ThrustVector;
using mini_rov_control::WrenchVector;
using mini_rov_control::allocate;
using mini_rov_control::default_tam;
using mini_rov_control::pseudo_inverse;
using mini_rov_control::tam_from_flat;
using mini_rov_control::unachievable_fraction;

namespace
{

TamMatrix default_matrix()
{
  TamMatrix tam;
  EXPECT_TRUE(tam_from_flat(default_tam(), tam));
  return tam;
}

WrenchVector wrench(double fx, double fy, double fz, double mx, double my, double mz)
{
  WrenchVector tau;
  tau << fx, fy, fz, mx, my, mz;
  return tau;
}

}  // namespace

TEST(Tam, RejectsWrongSize)
{
  TamMatrix tam;
  EXPECT_FALSE(tam_from_flat({1.0, 2.0, 3.0}, tam));
  EXPECT_TRUE(tam_from_flat(default_tam(), tam));
}

TEST(Tam, IsRowMajor)
{
  TamMatrix tam;
  ASSERT_TRUE(tam_from_flat(default_tam(), tam));
  // Row 0 (Fx) drives both horizontal thrusters and neither vertical one.
  EXPECT_DOUBLE_EQ(tam(0, 0), 1.0);
  EXPECT_DOUBLE_EQ(tam(0, 1), 1.0);
  EXPECT_DOUBLE_EQ(tam(0, 2), 0.0);
  // Row 5 (Mz) is the differential horizontal pair.
  EXPECT_DOUBLE_EQ(tam(5, 0), -0.15);
  EXPECT_DOUBLE_EQ(tam(5, 1), 0.15);
}

TEST(PseudoInverse, ReproducesReachableWrenches)
{
  const auto tam = default_matrix();
  const auto pinv = pseudo_inverse(tam);

  // Surge, heave, roll and yaw are all inside the layout's column space.
  for (const auto & tau : {
    wrench(20.0, 0, 0, 0, 0, 0),
    wrench(0, 0, 15.0, 0, 0, 0),
    wrench(0, 0, 0, 1.2, 0, 0),
    wrench(0, 0, 0, 0, 0, 2.5),
    wrench(10.0, 0, 8.0, 0.5, 0, 1.0)})
  {
    const WrenchVector achieved = tam * (pinv * tau);
    EXPECT_LT((achieved - tau).norm(), 1e-9)
      << "reachable wrench was not reproduced:\n" << tau.transpose();
  }
}

TEST(PseudoInverse, DropsUnreachableAxesWithoutCorruptingOthers)
{
  const auto tam = default_matrix();
  const auto pinv = pseudo_inverse(tam);

  // Sway (Fy) and pitch (My) cannot be produced by this layout at all.
  const auto tau = wrench(0, 25.0, 0, 0, 3.0, 0);
  const ThrustVector forces = pinv * tau;
  EXPECT_LT(forces.norm(), 1e-9) << "an unreachable demand produced thrust";

  // Mixing an unreachable axis into a reachable one must not disturb the
  // reachable part.
  const auto mixed = wrench(20.0, 25.0, 0, 0, 3.0, 0);
  const WrenchVector achieved = tam * (pinv * mixed);
  EXPECT_NEAR(achieved(0), 20.0, 1e-9);  // Fx preserved
  EXPECT_NEAR(achieved(1), 0.0, 1e-9);   // Fy still absent
}

TEST(UnachievableFraction, IsZeroForReachableAndOneForImpossible)
{
  const auto tam = default_matrix();
  const auto pinv = pseudo_inverse(tam);

  EXPECT_NEAR(unachievable_fraction(tam, pinv, wrench(20, 0, 0, 0, 0, 0)), 0.0, 1e-9);
  EXPECT_NEAR(unachievable_fraction(tam, pinv, wrench(0, 20, 0, 0, 0, 0)), 1.0, 1e-9);
  EXPECT_NEAR(unachievable_fraction(tam, pinv, wrench(0, 0, 0, 0, 0, 0)), 0.0, 1e-9);
}

TEST(Allocate, SurgeDrivesBothHorizontalThrustersTogether)
{
  const auto pinv = pseudo_inverse(default_matrix());
  AllocationConfig config;
  config.max_thrust = 30.0;

  const auto cmd = allocate(pinv, wrench(30.0, 0, 0, 0, 0, 0), config);
  EXPECT_NEAR(cmd[0], cmd[1], 1e-6) << "surge must be symmetric";
  EXPECT_GT(cmd[0], 0.0);
  EXPECT_FLOAT_EQ(cmd[2], 0.0f);
  EXPECT_FLOAT_EQ(cmd[3], 0.0f);
}

TEST(Allocate, YawDrivesHorizontalThrustersInOpposition)
{
  const auto pinv = pseudo_inverse(default_matrix());
  AllocationConfig config;

  const auto cmd = allocate(pinv, wrench(0, 0, 0, 0, 0, 2.0), config);
  EXPECT_NEAR(cmd[0], -cmd[1], 1e-6) << "yaw must be differential";
  EXPECT_LT(cmd[0], 0.0);  // Mz row is [-0.15, +0.15]
  EXPECT_GT(cmd[1], 0.0);
}

TEST(Allocate, HeaveDrivesBothVerticalThrustersTogether)
{
  const auto pinv = pseudo_inverse(default_matrix());
  AllocationConfig config;

  const auto cmd = allocate(pinv, wrench(0, 0, 20.0, 0, 0, 0), config);
  EXPECT_NEAR(cmd[2], cmd[3], 1e-6);
  EXPECT_GT(cmd[2], 0.0);
  EXPECT_FLOAT_EQ(cmd[0], 0.0f);
}

TEST(Allocate, RollDrivesVerticalThrustersInOpposition)
{
  const auto pinv = pseudo_inverse(default_matrix());
  AllocationConfig config;

  const auto cmd = allocate(pinv, wrench(0, 0, 0, 1.0, 0, 0), config);
  EXPECT_NEAR(cmd[2], -cmd[3], 1e-6);
  EXPECT_GT(cmd[2], 0.0);  // Mx row is [+0.12, -0.12]
}

TEST(Allocate, ClampsEveryOutputToUnitRange)
{
  const auto pinv = pseudo_inverse(default_matrix());
  AllocationConfig config;
  config.max_thrust = 30.0;

  const auto cmd = allocate(pinv, wrench(1e6, 0, 1e6, 1e4, 0, 1e4), config);
  for (const float value : cmd) {
    EXPECT_GE(value, -1.0f);
    EXPECT_LE(value, 1.0f);
  }
}

TEST(Allocate, SaturationScalesUniformlyAndKeepsDirection)
{
  const auto pinv = pseudo_inverse(default_matrix());
  AllocationConfig config;
  config.saturation = Saturation::Scale;
  config.max_thrust = 30.0;
  config.deadband = 0.0;

  // Twice the achievable surge: both motors must stay equal and hit the rail
  // together rather than one clipping before the other.
  const auto cmd = allocate(pinv, wrench(120.0, 0, 0, 0, 0, 0), config);
  EXPECT_NEAR(cmd[0], cmd[1], 1e-6);
  EXPECT_NEAR(std::abs(cmd[0]), 1.0f, 1e-6);
}

TEST(Allocate, SaturationPreservesTheRatioBetweenAxes)
{
  const auto pinv = pseudo_inverse(default_matrix());
  AllocationConfig config;
  config.saturation = Saturation::Scale;
  config.max_thrust = 30.0;
  config.deadband = 0.0;

  const auto tau = wrench(200.0, 0, 0, 0, 0, 20.0);
  const auto cmd = allocate(pinv, tau, config);

  // Uniform down-scaling keeps the surge:yaw split intact, so the sum and the
  // difference of the horizontal pair should stay in the same proportion as the
  // unsaturated solution.
  const ThrustVector raw = pinv * tau;
  const double raw_ratio = (raw(0) + raw(1)) / (raw(0) - raw(1));
  const double cmd_ratio =
    (static_cast<double>(cmd[0]) + cmd[1]) / (static_cast<double>(cmd[0]) - cmd[1]);
  EXPECT_NEAR(raw_ratio, cmd_ratio, 1e-4);
}

TEST(Allocate, DeadbandSuppressesNumericalDust)
{
  const auto pinv = pseudo_inverse(default_matrix());
  AllocationConfig config;
  config.max_thrust = 30.0;
  config.deadband = 0.05;

  // 0.3 N of 30 N is 1% - below the 5% deadband.
  const auto cmd = allocate(pinv, wrench(0.6, 0, 0, 0, 0, 0), config);
  EXPECT_FLOAT_EQ(cmd[0], 0.0f);
  EXPECT_FLOAT_EQ(cmd[1], 0.0f);
}

TEST(Allocate, ThrusterDirectionFlipsTheSign)
{
  const auto pinv = pseudo_inverse(default_matrix());
  AllocationConfig config;
  config.max_thrust = 30.0;

  const auto normal = allocate(pinv, wrench(30.0, 0, 0, 0, 0, 0), config);
  config.directions = {{-1.0, 1.0, 1.0, 1.0}};
  const auto flipped = allocate(pinv, wrench(30.0, 0, 0, 0, 0, 0), config);

  EXPECT_NEAR(flipped[0], -normal[0], 1e-6);
  EXPECT_NEAR(flipped[1], normal[1], 1e-6);
}

TEST(Allocate, ZeroWrenchProducesZeroThrust)
{
  const auto pinv = pseudo_inverse(default_matrix());
  AllocationConfig config;

  const auto cmd = allocate(pinv, wrench(0, 0, 0, 0, 0, 0), config);
  for (const float value : cmd) {
    EXPECT_FLOAT_EQ(value, 0.0f);
  }
}

TEST(Allocate, WorksWithACustomVectoredTam)
{
  // A 4-thruster vectored layout that *can* produce sway, to prove nothing is
  // hard-coded around the default arrangement.
  const std::vector<double> vectored = {
    0.707, 0.707, 0.707, 0.707,
    -0.707, 0.707, 0.707, -0.707,
    0.0, 0.0, 0.0, 0.0,
    0.0, 0.0, 0.0, 0.0,
    0.0, 0.0, 0.0, 0.0,
    -0.2, 0.2, -0.2, 0.2,
  };
  TamMatrix tam;
  ASSERT_TRUE(tam_from_flat(vectored, tam));
  const auto pinv = pseudo_inverse(tam);

  EXPECT_NEAR(unachievable_fraction(tam, pinv, wrench(0, 20, 0, 0, 0, 0)), 0.0, 1e-9);

  AllocationConfig config;
  config.max_thrust = 30.0;
  const auto cmd = allocate(pinv, wrench(0, 20.0, 0, 0, 0, 0), config);
  EXPECT_LT(cmd[0], 0.0);
  EXPECT_GT(cmd[1], 0.0);
}

// ---------------------------------------------------------------------------
// The mixer
// ---------------------------------------------------------------------------

TEST(Mixer, SumsContributionsAndClampsToUnitRange)
{
  // The worked example from the vehicle spec:
  //   pilot      M0 = +0.5   M1 = +0.5
  //   pitch PID  M0 = -0.2   M1 = +0.2
  //   final      M0 =  0.3   M1 =  0.7
  ThrustVector pilot;
  pilot << 0.5, 0.5, 0.0, 0.0;
  ThrustVector stabilisation;
  stabilisation << -0.2, 0.2, 0.0, 0.0;

  AllocationConfig config;
  config.deadband = 0.0;

  const auto commands = mix(pilot + stabilisation, config);
  EXPECT_NEAR(commands[0], 0.3f, 1e-6);
  EXPECT_NEAR(commands[1], 0.7f, 1e-6);
  EXPECT_NEAR(commands[2], 0.0f, 1e-6);
  EXPECT_NEAR(commands[3], 0.0f, 1e-6);
}

TEST(Mixer, ClampsEachMotorIndependently)
{
  ThrustVector demand;
  demand << 1.6, 0.4, -2.5, -0.1;

  AllocationConfig config;
  config.saturation = Saturation::Clamp;
  config.deadband = 0.0;

  const auto commands = mix(demand, config);
  EXPECT_FLOAT_EQ(commands[0], 1.0f);
  // An unsaturated motor must keep its full value under the clamp policy.
  EXPECT_NEAR(commands[1], 0.4f, 1e-6);
  EXPECT_FLOAT_EQ(commands[2], -1.0f);
  EXPECT_NEAR(commands[3], -0.1f, 1e-6);
}

TEST(Mixer, ScalePolicyShrinksEveryMotorTogether)
{
  ThrustVector demand;
  demand << 1.6, 0.4, 0.0, 0.0;

  AllocationConfig config;
  config.saturation = Saturation::Scale;
  config.deadband = 0.0;

  const auto commands = mix(demand, config);
  EXPECT_NEAR(commands[0], 1.0f, 1e-6);
  EXPECT_NEAR(commands[1], 0.4f / 1.6f, 1e-6);
}

TEST(Mixer, NeverExceedsTheStm32Contract)
{
  AllocationConfig config;
  config.deadband = 0.0;
  for (const double magnitude : {-1e6, -3.0, -1.0, 0.0, 1.0, 3.0, 1e6}) {
    ThrustVector demand;
    demand << magnitude, magnitude, magnitude, magnitude;
    for (const auto policy : {Saturation::Clamp, Saturation::Scale}) {
      config.saturation = policy;
      for (const float value : mix(demand, config)) {
        EXPECT_GE(value, -1.0f);
        EXPECT_LE(value, 1.0f);
      }
    }
  }
}

TEST(Mixer, DirectionIsAppliedBeforeSaturation)
{
  ThrustVector demand;
  demand << 2.0, 0.5, 0.0, 0.0;

  AllocationConfig config;
  config.saturation = Saturation::Clamp;
  config.deadband = 0.0;
  config.directions = {{-1.0, 1.0, 1.0, 1.0}};

  const auto commands = mix(demand, config);
  EXPECT_FLOAT_EQ(commands[0], -1.0f);
  EXPECT_NEAR(commands[1], 0.5f, 1e-6);
}

TEST(Mixer, WrenchSpaceMixingEqualsPerMotorMixing)
{
  // This is the identity that lets the pilot and PID contributions be summed as
  // wrenches upstream instead of as per-motor values: the mapping is linear, so
  //     pinv * (a + b)  ==  pinv * a  +  pinv * b
  // If this ever fails, the wrench-space pipeline is no longer the mixer the
  // vehicle spec describes.
  const auto pinv = pseudo_inverse(default_matrix());
  const double max_thrust = 30.0;

  const auto pilot = wrench(18.0, 0, 6.0, 0, 0, 0);
  const auto stabilisation = wrench(0, 0, 0, 0.4, 0, 1.5);

  const ThrustVector summed_first =
    normalised_demand(pinv, pilot + stabilisation, max_thrust);
  const ThrustVector allocated_separately =
    normalised_demand(pinv, pilot, max_thrust) +
    normalised_demand(pinv, stabilisation, max_thrust);

  EXPECT_LT((summed_first - allocated_separately).norm(), 1e-12);
}

TEST(Mixer, TrimIsSummedIntoTheWrenchPath)
{
  const auto pinv = pseudo_inverse(default_matrix());
  AllocationConfig config;
  config.max_thrust = 30.0;
  config.deadband = 0.0;

  const auto tau = wrench(30.0, 0, 0, 0, 0, 0);   // -> 0.5 on M0 and M1
  ThrustVector trim;
  trim << -0.2, 0.2, 0.0, 0.0;

  const auto commands = allocate(pinv, tau, config, trim);
  EXPECT_NEAR(commands[0], 0.3f, 1e-6);
  EXPECT_NEAR(commands[1], 0.7f, 1e-6);
}

TEST(Mixer, DeadbandStillAppliesToTheSummedResult)
{
  ThrustVector demand;
  demand << 0.4, -0.4, 0.01, 0.0;

  AllocationConfig config;
  config.deadband = 0.05;

  const auto commands = mix(demand, config);
  EXPECT_NEAR(commands[0], 0.4f, 1e-6);
  EXPECT_FLOAT_EQ(commands[2], 0.0f);
}

TEST(Mixer, ZeroMaxThrustCannotDivideByZero)
{
  const auto pinv = pseudo_inverse(default_matrix());
  const auto demand = normalised_demand(pinv, wrench(30, 0, 0, 0, 0, 0), 0.0);
  EXPECT_EQ(demand.norm(), 0.0);
}

TEST(Mixer, SaturationPolicyParsesFromString)
{
  bool ok = false;
  EXPECT_EQ(saturation_from_string("clamp", ok), Saturation::Clamp);
  EXPECT_TRUE(ok);
  EXPECT_EQ(saturation_from_string("scale", ok), Saturation::Scale);
  EXPECT_TRUE(ok);
  saturation_from_string("nonsense", ok);
  EXPECT_FALSE(ok);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
