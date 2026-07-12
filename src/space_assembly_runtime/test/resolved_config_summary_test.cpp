#include <algorithm>
#include <array>
#include <limits>
#include <string>

#include <gtest/gtest.h>

#include <space_assembly_runtime/resolved_config_summary.h>

namespace runtime = space_assembly_runtime;

namespace {

runtime::ResolvedConfigSummaryInput canonicalInput() {
  runtime::ResolvedConfigSummaryInput input;
  input.robot_profile_id = "panda_default";
  input.robot_config_namespace =
      "/space_assembly/config/robots/panda_default";
  input.controller_profile_id = "force_se3_tool";
  input.controller_config_namespace =
      "/space_assembly/config/controllers/force_se3_tool";
  input.controller_algorithm = "se3";
  input.compliance_frame = "tool";
  input.collision_profile_id = "panda_conservative";
  input.collision_profile_version = 1;
  input.collision_profile_approved = true;
  input.collision_config_namespace =
      "/space_assembly/config/collision/panda_conservative_v1";
  input.tcp_frame_id = "assembly_tcp";
  input.tcp_transform = {
      1.0, 0.0, 0.0, 0.0,
      0.0, 1.0, 0.0, 0.0,
      0.0, 0.0, 1.0, 0.107,
      0.0, 0.0, 0.0, 1.0,
  };
  input.soft_absolute_torque_limits = {
      60.0, 60.0, 60.0, 60.0, 10.0, 10.0, 10.0};
  input.hard_absolute_torque_limits = {
      87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0};
  input.soft_torque_rate_limits = {
      800.0, 800.0, 800.0, 800.0, 800.0, 800.0, 800.0};
  input.hard_torque_rate_limits = {
      1000.0, 1000.0, 1000.0, 1000.0, 1000.0, 1000.0, 1000.0};
  input.trajectory_profile_id = "benchmark";
  input.trajectory_catalog_id = "default_profiles";
  input.trajectory_config_namespace =
      "/space_assembly/config/trajectories/default_profiles";
  input.ft_calibration_id = "ati_gamma_v3";
  input.ft_calibration_valid = true;
  input.ft_calibration_approved = true;
  input.ft_calibration_sample_count = 2048;
  input.ft_force_rmse = 0.125;
  input.ft_torque_rmse = 0.006;
  input.ft_condition_number = 42.5;
  input.interface_namespace = "/space_assembly";
  return input;
}

void expectFailure(const runtime::ResolvedConfigSummaryInput &input) {
  std::string output = "sentinel output";
  std::string detail;
  EXPECT_FALSE(runtime::buildResolvedConfigSummary(input, &output, &detail));
  EXPECT_EQ("sentinel output", output);
  EXPECT_FALSE(detail.empty());
}

TEST(ResolvedConfigSummary, FormatsCanonicalInputWithAStableContract) {
  std::string output = "sentinel";
  std::string detail = "sentinel";

  ASSERT_TRUE(runtime::buildResolvedConfigSummary(canonicalInput(), &output,
                                                  &detail))
      << detail;
  EXPECT_TRUE(detail.empty());
  EXPECT_EQ(
      "resolved_config.schema_version=1\n"
      "robot.profile_id=panda_default\n"
      "robot.config_namespace=/space_assembly/config/robots/panda_default\n"
      "controller.profile_id=force_se3_tool\n"
      "controller.config_namespace=/space_assembly/config/controllers/force_se3_tool\n"
      "controller.algorithm=se3\n"
      "controller.compliance_frame=tool\n"
      "collision.profile_id=panda_conservative\n"
      "collision.profile_version=1\n"
      "collision.approved=true\n"
      "collision.config_namespace=/space_assembly/config/collision/panda_conservative_v1\n"
      "tcp.frame_id=assembly_tcp\n"
      "tcp.transform_checksum=fnv1a64:3a264a8061ac96de\n"
      "torque.soft_absolute_nm=[60,60,60,60,10,10,10]\n"
      "torque.hard_absolute_nm=[87,87,87,87,12,12,12]\n"
      "torque.soft_rate_nm_per_s=[800,800,800,800,800,800,800]\n"
      "torque.hard_rate_nm_per_s=[1000,1000,1000,1000,1000,1000,1000]\n"
      "trajectory.profile_id=benchmark\n"
      "trajectory.catalog_id=default_profiles\n"
      "trajectory.config_namespace=/space_assembly/config/trajectories/default_profiles\n"
      "ft.calibration_id=ati_gamma_v3\n"
      "ft.calibration.valid=true\n"
      "ft.calibration.approved=true\n"
      "ft.calibration.sample_count=2048\n"
      "ft.calibration.force_rmse=0.125\n"
      "ft.calibration.torque_rmse=0.006\n"
      "ft.calibration.condition_number=42.5\n"
      "interface.namespace=/space_assembly\n",
      output);
}

TEST(ResolvedConfigSummary, RejectsNullOutputAndPermitsNullDetail) {
  std::string detail;
  EXPECT_FALSE(runtime::buildResolvedConfigSummary(canonicalInput(), nullptr,
                                                   &detail));
  EXPECT_FALSE(detail.empty());
  EXPECT_FALSE(runtime::buildResolvedConfigSummary(canonicalInput(), nullptr,
                                                   nullptr));

  std::string output;
  EXPECT_TRUE(runtime::buildResolvedConfigSummary(canonicalInput(), &output,
                                                  nullptr));
  runtime::ResolvedConfigSummaryInput invalid = canonicalInput();
  invalid.controller_algorithm = "legacy";
  output = "sentinel output";
  EXPECT_FALSE(
      runtime::buildResolvedConfigSummary(invalid, &output, nullptr));
  EXPECT_EQ("sentinel output", output);
}

TEST(ResolvedConfigSummary, RequiresCanonicalIdentifiersAndNamespaces) {
  for (const std::string &invalid : {"", "_profile", "1profile",
                                     "bad-profile", "bad profile",
                                     "bad/profile"}) {
    runtime::ResolvedConfigSummaryInput input = canonicalInput();
    input.robot_profile_id = invalid;
    expectFailure(input);
  }

  for (const std::string &invalid : {"", "/", "relative/path",
                                     "/trailing/", "/double//slash",
                                     "/bad-segment"}) {
    runtime::ResolvedConfigSummaryInput input = canonicalInput();
    input.interface_namespace = invalid;
    expectFailure(input);
  }
}

TEST(ResolvedConfigSummary, RequiresProfileNamespaceLeafConsistency) {
  runtime::ResolvedConfigSummaryInput input = canonicalInput();
  input.robot_config_namespace =
      "/space_assembly/config/robots/a_different_robot";
  expectFailure(input);

  input = canonicalInput();
  input.controller_config_namespace =
      "/space_assembly/config/controllers/classical_default";
  expectFailure(input);

  input = canonicalInput();
  input.collision_config_namespace =
      "/space_assembly/config/collision/panda_conservative_v2";
  expectFailure(input);

  input = canonicalInput();
  input.trajectory_config_namespace =
      "/space_assembly/config/trajectories/experimental_profiles";
  expectFailure(input);
}

TEST(ResolvedConfigSummary, RequiresSupportedControllerMode) {
  for (const std::string &algorithm : {"", "SE3", "legacy"}) {
    runtime::ResolvedConfigSummaryInput input = canonicalInput();
    input.controller_algorithm = algorithm;
    expectFailure(input);
  }
  for (const std::string &frame : {"", "world", "Tool"}) {
    runtime::ResolvedConfigSummaryInput input = canonicalInput();
    input.compliance_frame = frame;
    expectFailure(input);
  }

  for (const std::string &algorithm : {"classical", "se3"}) {
    for (const std::string &frame : {"base", "tool"}) {
      runtime::ResolvedConfigSummaryInput input = canonicalInput();
      input.controller_algorithm = algorithm;
      input.compliance_frame = frame;
      std::string output;
      std::string detail;
      EXPECT_TRUE(runtime::buildResolvedConfigSummary(input, &output, &detail))
          << detail;
    }
  }
}

TEST(ResolvedConfigSummary, RequiresPositiveVersionAndFiniteTransform) {
  for (const int version : {0, -1}) {
    runtime::ResolvedConfigSummaryInput input = canonicalInput();
    input.collision_profile_version = version;
    expectFailure(input);
  }

  for (const double invalid : {std::numeric_limits<double>::infinity(),
                               -std::numeric_limits<double>::infinity(),
                               std::numeric_limits<double>::quiet_NaN()}) {
    runtime::ResolvedConfigSummaryInput input = canonicalInput();
    input.tcp_transform[5] = invalid;
    expectFailure(input);
  }
}

TEST(ResolvedConfigSummary, RequiresPositiveOrderedTorqueLimits) {
  runtime::ResolvedConfigSummaryInput input = canonicalInput();
  input.soft_absolute_torque_limits[0] = 0.0;
  expectFailure(input);

  input = canonicalInput();
  input.hard_torque_rate_limits[6] =
      std::numeric_limits<double>::quiet_NaN();
  expectFailure(input);

  input = canonicalInput();
  input.soft_absolute_torque_limits[4] =
      input.hard_absolute_torque_limits[4] + 0.1;
  expectFailure(input);

  input = canonicalInput();
  input.soft_torque_rate_limits[2] = input.hard_torque_rate_limits[2] + 0.1;
  expectFailure(input);
}

TEST(ResolvedConfigSummary, AcceptsExplicitUnverifiedLegacyCalibration) {
  runtime::ResolvedConfigSummaryInput input = canonicalInput();
  input.ft_calibration_id = "ft_sensor_v0";
  input.ft_calibration_valid = false;
  input.ft_calibration_approved = false;
  input.ft_calibration_sample_count = 0;
  input.ft_force_rmse = 0.0;
  input.ft_torque_rmse = 0.0;
  input.ft_condition_number = 0.0;

  std::string output;
  std::string detail;
  ASSERT_TRUE(runtime::buildResolvedConfigSummary(input, &output, &detail))
      << detail;
  EXPECT_NE(std::string::npos,
            output.find("ft.calibration_id=ft_sensor_v0\n"));
  EXPECT_NE(std::string::npos,
            output.find("ft.calibration.valid=false\n"));
  EXPECT_NE(std::string::npos,
            output.find("ft.calibration.approved=false\n"));
}

TEST(ResolvedConfigSummary, RequiresCoherentFiniteCalibrationQuality) {
  for (const double invalid : {-0.1,
                               std::numeric_limits<double>::infinity(),
                               std::numeric_limits<double>::quiet_NaN()}) {
    runtime::ResolvedConfigSummaryInput input = canonicalInput();
    input.ft_force_rmse = invalid;
    expectFailure(input);
  }

  runtime::ResolvedConfigSummaryInput input = canonicalInput();
  input.ft_calibration_sample_count = 0;
  expectFailure(input);

  input = canonicalInput();
  input.ft_condition_number = 0.0;
  expectFailure(input);
}

TEST(ResolvedConfigSummary, EmitsOnlyTheFixedLowFrequencyAllowlist) {
  std::string output;
  std::string detail;
  ASSERT_TRUE(runtime::buildResolvedConfigSummary(canonicalInput(), &output,
                                                  &detail))
      << detail;
  EXPECT_EQ(28, std::count(output.begin(), output.end(), '\n'));
  for (const std::string &forbidden : {
           "password", "secret", "token", "tcp.transform=[",
           "wrench", "force_bias", "torque_bias", "center_of_mass",
           "trajectory.waypoints", "calibration.source",
           "calibration.detail"}) {
    EXPECT_EQ(std::string::npos, output.find(forbidden)) << forbidden;
  }
}

}  // namespace
