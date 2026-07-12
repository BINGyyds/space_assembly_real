#include <string>

#include <gtest/gtest.h>
#include <xmlrpcpp/XmlRpcValue.h>

#include "space_assembly_control/controller_runtime_configuration.h"

namespace control = space_assembly_control;
namespace common = space_assembly_common;

namespace {

using XmlValue = XmlRpc::XmlRpcValue;

XmlValue legacyController() {
  XmlValue root;
  root["type"] = "space_assembly_control/Controller";
  root["controller"]["command_timeout"] = 0.20;
  root["controller"]["status_publish_rate"] = 40.0;
  root["controller"]["no_reference_joint_stiffness"] = 18.0;
  root["controller"]["no_reference_joint_damping"] = 4.0;
  root["diagnostics"]["enabled"] = true;
  root["diagnostics"]["publish_rate"] = 80.0;
  root["safety"]["max_position_error"] = 0.04;
  root["safety"]["max_orientation_error"] = 0.30;
  root["external_wrench_feedback"]["enabled"] = false;
  return root;
}

XmlValue legacyImpedance() {
  XmlValue root;
  root["algorithm"]["impedance"]["parameters"]
      ["translational_error_clip"] = 0.03;
  root["algorithm"]["impedance"]["parameters"]
      ["rotational_error_clip"] = 0.25;
  return root;
}

}  // namespace

TEST(ControllerRuntimeConfiguration, UsesCodeDefaultsWithProvenance) {
  control::ResolvedControllerRuntimeConfiguration output;
  std::string warning = "sentinel";
  std::string detail;
  ASSERT_TRUE(control::resolveControllerRuntimeConfiguration(
      nullptr, nullptr, nullptr, &output, &warning, &detail)) << detail;
  EXPECT_TRUE(warning.empty());
  EXPECT_TRUE(detail.empty());
  EXPECT_DOUBLE_EQ(0.25, output.command_timeout);
  EXPECT_DOUBLE_EQ(0.05, output.max_position_error);
  ASSERT_EQ(8U, output.parameters.size());
  for (const auto &parameter : output.parameters) {
    EXPECT_EQ(common::ConfigSource::kCodeDefault, parameter.source);
  }
}

TEST(ControllerRuntimeConfiguration,
     ExplicitOverridesWinLegacyAndLegacyImpedanceWinsController) {
  XmlValue controller = legacyController();
  XmlValue impedance = legacyImpedance();
  XmlValue overrides;
  overrides["controller"]["command_timeout"] = 0.10;
  overrides["safety"]["max_position_error"] = 0.02;
  control::ResolvedControllerRuntimeConfiguration output;
  std::string warning;
  std::string detail;
  ASSERT_TRUE(control::resolveControllerRuntimeConfiguration(
      &controller, &impedance, &overrides, &output, &warning, &detail))
      << detail;
  EXPECT_DOUBLE_EQ(0.10, output.command_timeout);
  EXPECT_DOUBLE_EQ(0.02, output.max_position_error);
  EXPECT_DOUBLE_EQ(0.25, output.max_orientation_error);
  EXPECT_TRUE(output.diagnostics_enabled);
  EXPECT_FALSE(warning.empty());
}

TEST(ControllerRuntimeConfiguration, RejectsWrongTypesAndUnknownKeys) {
  XmlValue overrides;
  overrides["safety"]["max_position_error"] = "0.01";
  control::ResolvedControllerRuntimeConfiguration output;
  std::string detail;
  EXPECT_FALSE(control::resolveControllerRuntimeConfiguration(
      nullptr, nullptr, &overrides, &output, nullptr, &detail));
  EXPECT_FALSE(detail.empty());

  overrides = XmlValue{};
  overrides["diagnostics"]["publsih_rate"] = 10.0;
  EXPECT_FALSE(control::resolveControllerRuntimeConfiguration(
      nullptr, nullptr, &overrides, &output, nullptr, &detail));
}

TEST(ControllerRuntimeConfiguration, RejectsAnySourceAboveErrorHardCaps) {
  XmlValue controller = legacyController();
  controller["safety"]["max_position_error"] = 0.051;
  XmlValue overrides;
  overrides["safety"]["max_position_error"] = 0.01;
  control::ResolvedControllerRuntimeConfiguration output;
  std::string detail;
  EXPECT_FALSE(control::resolveControllerRuntimeConfiguration(
      &controller, nullptr, &overrides, &output, nullptr, &detail));
  EXPECT_NE(std::string::npos, detail.find("hard cap"));

  XmlValue impedance = legacyImpedance();
  impedance["algorithm"]["impedance"]["parameters"]
           ["rotational_error_clip"] = 0.351;
  EXPECT_FALSE(control::resolveControllerRuntimeConfiguration(
      nullptr, &impedance, nullptr, &output, nullptr, &detail));
}

TEST(ControllerRuntimeConfiguration, RejectsMalformedInputTransactionally) {
  XmlValue controller = legacyController();
  controller["external_wrench_feedback"]["enabled"] = true;
  control::ResolvedControllerRuntimeConfiguration output;
  output.command_timeout = 99.0;
  output.parameters.push_back(
      {"sentinel", "sentinel", common::ConfigSource::kLegacy});
  std::string warning = "sentinel";
  std::string detail;
  EXPECT_FALSE(control::resolveControllerRuntimeConfiguration(
      &controller, nullptr, nullptr, &output, &warning, &detail));
  EXPECT_DOUBLE_EQ(99.0, output.command_timeout);
  ASSERT_EQ(1U, output.parameters.size());
  EXPECT_EQ("sentinel", output.parameters.front().name);
  EXPECT_EQ("sentinel", warning);

  EXPECT_FALSE(control::resolveControllerRuntimeConfiguration(
      nullptr, nullptr, nullptr, nullptr, nullptr, &detail));
}
