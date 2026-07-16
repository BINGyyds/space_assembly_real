#include <gtest/gtest.h>

#include "space_assembly_control/admittance_controller_configuration.h"

namespace space_assembly_control {
namespace {

XmlRpc::XmlRpcValue vectorValue(std::initializer_list<double> values) {
  XmlRpc::XmlRpcValue result;
  result.setSize(static_cast<int>(values.size()));
  int index = 0;
  for (const double value : values) {
    result[index++] = value;
  }
  return result;
}

XmlRpc::XmlRpcValue validConfiguration() {
  XmlRpc::XmlRpcValue root;
  root["algorithm"] = "admittance_position";

  auto &dynamics = root["dynamics"];
  dynamics["mode"] = "simplified";
  dynamics["virtual_inertia"] = vectorValue({8, 8, 8, 0.25, 0.25, 0.25});
  dynamics["damping"] = vectorValue({113, 113, 80, 4.5, 4.5, 4.5});
  dynamics["stiffness"] = vectorValue({400, 400, 200, 20, 20, 20});
  dynamics["select"] = vectorValue({0, 0, 1, 0, 0, 0});
  dynamics["position_limit"] =
      vectorValue({0.05, 0.05, 0.05, 0.35, 0.35, 0.35});
  dynamics["velocity_limit"] = vectorValue({0.1, 0.1, 0.05, 0.4, 0.4, 0.4});
  dynamics["acceleration_limit"] = vectorValue({1, 1, 1, 2, 2, 2});
  dynamics["integration_max_step"] = 0.001;
  dynamics["freeze_period"] = 0.02;

  auto &wrench = root["wrench"];
  wrench["sign"] = vectorValue({1, 1, 1, 1, 1, 1});
  wrench["reference"] = vectorValue({0, 0, 0, 0, 0, 0});
  wrench["deadzone"] = vectorValue({1, 1, 1, 0.1, 0.1, 0.1});
  wrench["limit"] = vectorValue({20, 20, 20, 4, 4, 4});
  wrench["fresh_timeout"] = 0.2;
  wrench["freeze_timeout"] = 1.0;

  auto &ik = root["differential_ik"];
  ik["pose_error_gain"] = vectorValue({3, 3, 3, 3, 3, 3});
  ik["task_velocity_limit"] = vectorValue({0.2, 0.2, 0.1, 0.5, 0.5, 0.5});
  ik["nullspace_gain"] = 0.2;
  ik["damping_min"] = 0.0001;
  ik["damping_max"] = 0.05;
  ik["singular_value_threshold"] = 0.08;
  ik["minimum_task_scale"] = 0.1;

  auto &joint = root["joint_reference"];
  joint["position_lower"] =
      vectorValue({-2.85, -1.70, -2.85, -3.00, -2.85, -0.01, -2.85});
  joint["position_upper"] =
      vectorValue({2.85, 1.70, 2.85, -0.10, 2.85, 3.70, 2.85});
  joint["velocity_limit"] = vectorValue({0.5, 0.5, 0.5, 0.5, 0.6, 0.6, 0.6});
  joint["acceleration_limit"] = vectorValue({1, 1, 1, 1, 1.5, 1.5, 1.5});
  joint["jerk_limit"] = vectorValue({10, 10, 10, 10, 15, 15, 15});
  joint["position_step_limit"] =
      vectorValue({0.001, 0.001, 0.001, 0.001, 0.001, 0.001, 0.001});
  joint["tracking_error_slowdown_start"] =
      vectorValue({0.05, 0.05, 0.05, 0.05, 0.05, 0.05, 0.05});
  joint["tracking_error_limit"] =
      vectorValue({0.10, 0.10, 0.10, 0.10, 0.10, 0.10, 0.10});
  joint["freeze_period"] = 0.02;

  auto &runtime = root["runtime"];
  runtime["command_timeout"] = 0.25;
  runtime["status_publish_rate"] = 50.0;
  runtime["diagnostics_enabled"] = true;
  runtime["diagnostics_publish_rate"] = 100.0;
  return root;
}

TEST(AdmittanceControllerConfigurationTest, ParsesCompleteConfiguration) {
  const XmlRpc::XmlRpcValue root = validConfiguration();
  AdmittanceControllerConfiguration configuration;
  std::string detail;

  ASSERT_TRUE(
      parseAdmittanceControllerConfiguration(root, &configuration, &detail))
      << detail;
  EXPECT_EQ(configuration.dynamics.mode, AdmittanceMode::kSimplified);
  EXPECT_DOUBLE_EQ(configuration.dynamics.virtual_inertia(0, 0), 8.0);
  EXPECT_DOUBLE_EQ(configuration.dynamics.select[2], 1.0);
  EXPECT_DOUBLE_EQ(configuration.wrench_fresh_timeout, 0.2);
  EXPECT_DOUBLE_EQ(configuration.ik.damping_max, 0.05);
  EXPECT_DOUBLE_EQ(configuration.joint_reference.position_upper[5], 3.70);
  EXPECT_TRUE(configuration.diagnostics_enabled);
}

TEST(AdmittanceControllerConfigurationTest, RejectsUnknownKey) {
  XmlRpc::XmlRpcValue root = validConfiguration();
  root["unexpected"] = 1;
  AdmittanceControllerConfiguration configuration;
  std::string detail;

  EXPECT_FALSE(
      parseAdmittanceControllerConfiguration(root, &configuration, &detail));
  EXPECT_NE(detail.find("unknown key"), std::string::npos);
}

TEST(AdmittanceControllerConfigurationTest, RejectsInvalidWrenchTimeoutOrder) {
  XmlRpc::XmlRpcValue root = validConfiguration();
  root["wrench"]["fresh_timeout"] = 1.0;
  root["wrench"]["freeze_timeout"] = 0.2;
  AdmittanceControllerConfiguration configuration;
  std::string detail;

  EXPECT_FALSE(
      parseAdmittanceControllerConfiguration(root, &configuration, &detail));
  EXPECT_NE(detail.find("freeze_timeout"), std::string::npos);
}

} // namespace
} // namespace space_assembly_control

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
