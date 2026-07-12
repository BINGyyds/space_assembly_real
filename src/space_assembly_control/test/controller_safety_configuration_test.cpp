#include <array>
#include <string>

#include <gtest/gtest.h>
#include <xmlrpcpp/XmlRpcValue.h>

#include "space_assembly_control/controller_safety_configuration.h"

namespace control = space_assembly_control;
namespace common = space_assembly_common;

namespace {

using XmlValue = XmlRpc::XmlRpcValue;

XmlValue array7(const std::array<double, 7> &values) {
  XmlValue output;
  output.setSize(7);
  for (int index = 0; index < 7; ++index) {
    output[index] = values[static_cast<std::size_t>(index)];
  }
  return output;
}

XmlValue canonicalRobot() {
  XmlValue root;
  root["software_torque_limits"]["absolute_torque_limit"] =
      array7({60.0, 60.0, 60.0, 60.0, 10.0, 10.0, 10.0});
  root["software_torque_limits"]["max_torque_rate"] =
      array7({800.0, 800.0, 800.0, 800.0, 800.0, 800.0, 800.0});
  return root;
}

control::ResolvedControllerSafetyConfiguration sentinel() {
  control::ResolvedControllerSafetyConfiguration output;
  output.limits.absolute.setConstant(77.0);
  output.limits.rate.setConstant(78.0);
  output.absolute_torque_limit = {
      "sentinel_absolute", "sentinel.absolute", common::ConfigSource::kLegacy};
  output.max_torque_rate = {
      "sentinel_rate", "sentinel.rate", common::ConfigSource::kLegacy};
  return output;
}

void expectSentinel(
    const control::ResolvedControllerSafetyConfiguration &output) {
  EXPECT_DOUBLE_EQ(77.0, output.limits.absolute[0]);
  EXPECT_DOUBLE_EQ(78.0, output.limits.rate[0]);
  EXPECT_EQ("sentinel_absolute", output.absolute_torque_limit.name);
  EXPECT_EQ("sentinel_rate", output.max_torque_rate.name);
}

void expectFailure(const XmlValue &robot, const XmlValue *legacy_controller,
                   const XmlValue *legacy_impedance,
                   const XmlValue *overrides) {
  auto output = sentinel();
  std::string warning = "sentinel_warning";
  std::string detail;
  EXPECT_FALSE(control::resolveControllerSafetyConfiguration(
      robot, legacy_controller, legacy_impedance, overrides, &output,
      &warning, &detail));
  EXPECT_FALSE(detail.empty());
  EXPECT_EQ("sentinel_warning", warning);
  expectSentinel(output);
}

}  // namespace

TEST(ControllerSafetyConfiguration, UsesCanonicalRobotLimitsByDefault) {
  control::ResolvedControllerSafetyConfiguration output;
  std::string warning = "sentinel";
  std::string detail;
  ASSERT_TRUE(control::resolveControllerSafetyConfiguration(
      canonicalRobot(), nullptr, nullptr, nullptr, &output, &warning,
      &detail)) << detail;
  EXPECT_TRUE(warning.empty());
  EXPECT_TRUE(detail.empty());
  EXPECT_DOUBLE_EQ(60.0, output.limits.absolute[0]);
  EXPECT_DOUBLE_EQ(10.0, output.limits.absolute[6]);
  EXPECT_DOUBLE_EQ(800.0, output.limits.rate[3]);
  EXPECT_EQ(common::ConfigSource::kCanonical,
            output.absolute_torque_limit.source);
  EXPECT_EQ(common::ConfigSource::kCanonical,
            output.max_torque_rate.source);
}

TEST(ControllerSafetyConfiguration, LegacyArraysOverrideCanonicalWithWarning) {
  XmlValue legacy;
  legacy["safety"]["absolute_torque_limit"] =
      array7({50.0, 50.0, 50.0, 50.0, 9.0, 9.0, 9.0});
  legacy["safety"]["max_torque_rate"] =
      array7({700.0, 700.0, 700.0, 700.0, 700.0, 700.0, 700.0});
  control::ResolvedControllerSafetyConfiguration output;
  std::string warning;
  std::string detail;
  ASSERT_TRUE(control::resolveControllerSafetyConfiguration(
      canonicalRobot(), &legacy, nullptr, nullptr, &output, &warning,
      &detail)) << detail;
  EXPECT_DOUBLE_EQ(50.0, output.limits.absolute[0]);
  EXPECT_DOUBLE_EQ(700.0, output.limits.rate[0]);
  EXPECT_EQ(common::ConfigSource::kLegacy,
            output.absolute_torque_limit.source);
  EXPECT_FALSE(warning.empty());
}

TEST(ControllerSafetyConfiguration, SafeLegacyScalarsConvertFromOneMillisecond) {
  XmlValue legacy;
  legacy["safety"]["absolute_torque_limit"] = 10.0;
  legacy["safety"]["max_delta_torque"] = 0.5;
  control::ResolvedControllerSafetyConfiguration output;
  std::string warning;
  std::string detail;
  ASSERT_TRUE(control::resolveControllerSafetyConfiguration(
      canonicalRobot(), &legacy, nullptr, nullptr, &output, &warning,
      &detail)) << detail;
  EXPECT_DOUBLE_EQ(10.0, output.limits.absolute[6]);
  EXPECT_DOUBLE_EQ(500.0, output.limits.rate[6]);
}

TEST(ControllerSafetyConfiguration, ShippedUnsafeLegacyScalarsFailClosed) {
  XmlValue legacy;
  legacy["safety"]["absolute_torque_limit"] = 60.0;
  legacy["safety"]["max_delta_torque"] = 10.0;
  expectFailure(canonicalRobot(), &legacy, nullptr, nullptr);
}

TEST(ControllerSafetyConfiguration, ExplicitArraysOverrideLegacy) {
  XmlValue legacy;
  legacy["safety"]["absolute_torque_limit"] =
      array7({50.0, 50.0, 50.0, 50.0, 9.0, 9.0, 9.0});
  legacy["safety"]["max_torque_rate"] =
      array7({700.0, 700.0, 700.0, 700.0, 700.0, 700.0, 700.0});
  XmlValue overrides;
  overrides["safety"]["absolute_torque_limit"] =
      array7({40.0, 40.0, 40.0, 40.0, 8.0, 8.0, 8.0});
  overrides["safety"]["max_torque_rate"] =
      array7({600.0, 600.0, 600.0, 600.0, 600.0, 600.0, 600.0});
  control::ResolvedControllerSafetyConfiguration output;
  std::string warning;
  std::string detail;
  ASSERT_TRUE(control::resolveControllerSafetyConfiguration(
      canonicalRobot(), &legacy, nullptr, &overrides, &output, &warning,
      &detail)) << detail;
  EXPECT_DOUBLE_EQ(40.0, output.limits.absolute[0]);
  EXPECT_DOUBLE_EQ(600.0, output.limits.rate[0]);
  EXPECT_EQ(common::ConfigSource::kExplicitScalar,
            output.absolute_torque_limit.source);
}

TEST(ControllerSafetyConfiguration,
     RuntimeOnlySafetyOverridesKeepCanonicalTorqueLimits) {
  XmlValue overrides;
  overrides["safety"]["max_position_error"] = 0.02;
  overrides["safety"]["max_orientation_error"] = 0.10;
  control::ResolvedControllerSafetyConfiguration output;
  std::string warning = "sentinel";
  std::string detail;
  ASSERT_TRUE(control::resolveControllerSafetyConfiguration(
      canonicalRobot(), nullptr, nullptr, &overrides, &output, &warning,
      &detail)) << detail;
  EXPECT_TRUE(warning.empty());
  EXPECT_DOUBLE_EQ(60.0, output.limits.absolute[0]);
  EXPECT_DOUBLE_EQ(800.0, output.limits.rate[0]);
  EXPECT_EQ(common::ConfigSource::kCanonical,
            output.absolute_torque_limit.source);
}

TEST(ControllerSafetyConfiguration, AnySourceAboveHardCapIsRejectedNotClipped) {
  XmlValue robot = canonicalRobot();
  robot["software_torque_limits"]["absolute_torque_limit"][6] = 12.1;
  expectFailure(robot, nullptr, nullptr, nullptr);

  XmlValue overrides;
  overrides["safety"]["absolute_torque_limit"] =
      array7({40.0, 40.0, 40.0, 40.0, 8.0, 8.0, 13.0});
  overrides["safety"]["max_torque_rate"] =
      array7({600.0, 600.0, 600.0, 600.0, 600.0, 600.0, 600.0});
  expectFailure(canonicalRobot(), nullptr, nullptr, &overrides);
}

TEST(ControllerSafetyConfiguration, RejectsMeasuredWrenchFeedbackEnabled) {
  XmlValue legacy;
  legacy["external_wrench_feedback"]["enabled"] = true;
  expectFailure(canonicalRobot(), &legacy, nullptr, nullptr);

  XmlValue overrides;
  overrides["external_wrench_feedback"]["enabled"] = true;
  expectFailure(canonicalRobot(), nullptr, nullptr, &overrides);
}

TEST(ControllerSafetyConfiguration, RejectsNonUnitLegacyWrenchScale) {
  XmlValue impedance;
  impedance["algorithm"]["impedance"]["parameters"]
           ["wrench_feedforward_scale"] = 0.5;
  expectFailure(canonicalRobot(), nullptr, &impedance, nullptr);
}

TEST(ControllerSafetyConfiguration, IgnoresLegacyCollisionScalars) {
  XmlValue legacy;
  legacy["collision_behavior"]["configure"] = true;
  legacy["collision_behavior"]["torque_threshold"] = 80.0;
  legacy["collision_behavior"]["force_threshold"] = 80.0;
  control::ResolvedControllerSafetyConfiguration output;
  std::string warning;
  std::string detail;
  ASSERT_TRUE(control::resolveControllerSafetyConfiguration(
      canonicalRobot(), &legacy, nullptr, nullptr, &output, &warning,
      &detail)) << detail;
  EXPECT_DOUBLE_EQ(60.0, output.limits.absolute[0]);
  EXPECT_EQ(common::ConfigSource::kCanonical,
            output.absolute_torque_limit.source);
}

TEST(ControllerSafetyConfiguration, MalformedSourcesAreTransactional) {
  XmlValue robot = canonicalRobot();
  robot["software_torque_limits"]["max_torque_rate"] = true;
  expectFailure(robot, nullptr, nullptr, nullptr);

  std::string detail;
  EXPECT_FALSE(control::resolveControllerSafetyConfiguration(
      canonicalRobot(), nullptr, nullptr, nullptr, nullptr, nullptr,
      &detail));
  EXPECT_FALSE(detail.empty());
}
