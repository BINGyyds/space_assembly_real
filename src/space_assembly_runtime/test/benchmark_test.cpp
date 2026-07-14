#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include <Eigen/Geometry>

#include "space_assembly_runtime/benchmark.h"

namespace benchmark = space_assembly_runtime::benchmark;

namespace {

XmlRpc::XmlRpcValue xmlArray(std::initializer_list<double> values) {
  XmlRpc::XmlRpcValue output;
  output.setSize(static_cast<int>(values.size()));
  int index = 0;
  for (const double value : values) {
    output[index++] = value;
  }
  return output;
}

XmlRpc::XmlRpcValue validConfiguration() {
  XmlRpc::XmlRpcValue root;
  root["true_target"]["frame_id"] = "panda_link0";
  root["true_target"]["approved"] = true;
  root["true_target"]["position"] = xmlArray({0.4, -0.1, 0.3});
  root["true_target"]["orientation_xyzw"] = xmlArray({0.0, 0.0, 0.0, 1.0});

  root["virtual_camera"]["parent_frame_id"] = "attachment";
  root["virtual_camera"]["position"] = xmlArray({-0.08, 0.0, 0.10});
  root["virtual_camera"]["rpy_deg"] = xmlArray({0.0, 0.0, 0.0});

  root["nominal_accuracy"]["translation_camera_m"] =
      xmlArray({0.002, 0.002, 0.005});
  root["nominal_accuracy"]["rpy_camera_deg"] = xmlArray({0.5, 0.5, 1.0});
  root["home_check"]["joint_tolerance"] = 0.03;
  root["trajectory"]["approach_distance"] = 0.10;
  root["trajectory"]["approach_duration"] = 20.0;
  root["trajectory"]["insertion_duration"] = 11.0;
  root["success"]["axial_tolerance"] = 0.001;
  root["success"]["stable_duration"] = 2.0;
  root["success"]["success_force_limit"] = 15.0;
  root["success"]["abort_force_limit"] = 30.0;
  root["success"]["post_trajectory_timeout"] = 5.0;
  root["runtime"]["wait_timeout"] = 30.0;
  root["runtime"]["state_timeout"] = 0.10;
  root["runtime"]["wrench_timeout"] = 0.10;
  root["runtime"]["controller_status_timeout"] = 0.20;
  root["runtime"]["planner_status_timeout"] = 1.50;
  root["runtime"]["status_publish_rate"] = 20.0;
  root["runtime"]["terminal_publish_duration"] = 1.0;

  root["bias_profiles"]["B00"]["translation_camera"] =
      xmlArray({0.0, 0.0, 0.0});
  root["bias_profiles"]["B00"]["rpy_camera_deg"] = xmlArray({0.0, 0.0, 0.0});
  root["bias_profiles"]["B01"]["translation_camera"] =
      xmlArray({0.004, 0.0, 0.0});
  root["bias_profiles"]["B01"]["rpy_camera_deg"] = xmlArray({0.0, 0.0, 1.0});
  return root;
}

space_assembly_common::RobotKinematicsProfile validRobotProfile() {
  space_assembly_common::RobotKinematicsProfile profile;
  profile.base_frame_id = "panda_link0";
  profile.tcp.frame_id = "attachment";
  return profile;
}

benchmark::BenchmarkCriteria criteria() {
  benchmark::BenchmarkCriteria output;
  output.axial_tolerance = 0.001;
  output.stable_duration = 2.0;
  output.success_force_limit = 15.0;
  output.abort_force_limit = 30.0;
  output.post_trajectory_timeout = 5.0;
  return output;
}

benchmark::TrialObservation observation(double time, double axial_error,
                                        double force_norm) {
  benchmark::TrialObservation output;
  output.steady_time = time;
  output.state_valid = true;
  output.wrench_valid = true;
  output.controller_valid = true;
  output.planner_valid = true;
  output.axial_error = axial_error;
  output.force_norm = force_norm;
  return output;
}

} // namespace

TEST(BenchmarkConfiguration, ParsesUnapprovedConfigurationButRejectsExecution) {
  XmlRpc::XmlRpcValue root = validConfiguration();
  root["true_target"]["approved"] = false;
  benchmark::BenchmarkConfiguration configuration;
  std::string detail;

  ASSERT_TRUE(
      benchmark::parseBenchmarkConfiguration(root, &configuration, &detail))
      << detail;
  EXPECT_FALSE(configuration.true_target_approved);
  EXPECT_FALSE(benchmark::validateBenchmarkExecutionConfiguration(
      configuration, validRobotProfile(), &detail));
  EXPECT_NE(std::string::npos, detail.find("approved"));
}

TEST(BenchmarkConfiguration, RejectsUnknownRootKeyTransactionally) {
  XmlRpc::XmlRpcValue root = validConfiguration();
  root["unknown"] = 1;
  benchmark::BenchmarkConfiguration output;
  output.approach_distance = 9.0;
  std::string detail;

  EXPECT_FALSE(benchmark::parseBenchmarkConfiguration(root, &output, &detail));
  EXPECT_DOUBLE_EQ(9.0, output.approach_distance);
}

TEST(BenchmarkConfiguration, RejectsInvalidQuaternionAndForceOrdering) {
  XmlRpc::XmlRpcValue root = validConfiguration();
  root["true_target"]["orientation_xyzw"] = xmlArray({0.0, 0.0, 0.0, 0.0});
  benchmark::BenchmarkConfiguration output;
  std::string detail;
  EXPECT_FALSE(benchmark::parseBenchmarkConfiguration(root, &output, &detail));

  root = validConfiguration();
  root["success"]["success_force_limit"] = 30.0;
  EXPECT_FALSE(benchmark::parseBenchmarkConfiguration(root, &output, &detail));
}

TEST(BenchmarkConfiguration, FindsKnownBiasAndRejectsUnknownBias) {
  benchmark::BenchmarkConfiguration configuration;
  std::string detail;
  ASSERT_TRUE(benchmark::parseBenchmarkConfiguration(validConfiguration(),
                                                     &configuration, &detail))
      << detail;
  ASSERT_NE(nullptr, benchmark::findBias(configuration, "B01"));
  EXPECT_EQ(nullptr, benchmark::findBias(configuration, "missing"));
}

TEST(BenchmarkTransform, AppliesCameraBiasByLeftMultiplication) {
  benchmark::BenchmarkBias bias;
  bias.translation_camera = Eigen::Vector3d(0.004, 0.0, 0.0);
  bias.rpy_camera_deg = Eigen::Vector3d(0.0, 0.0, 90.0);
  const Eigen::Matrix4d transform_base_camera = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d transform_base_true = Eigen::Matrix4d::Identity();
  transform_base_true.block<3, 1>(0, 3) = Eigen::Vector3d(1.0, 0.0, 1.0);

  const benchmark::BenchmarkTargets result = benchmark::computeBenchmarkTargets(
      transform_base_camera, transform_base_true, bias, 0.1);

  EXPECT_NEAR(result.transform_base_estimated_target(0, 3), 0.004, 1e-12);
  EXPECT_NEAR(result.transform_base_estimated_target(1, 3), 1.0, 1e-12);
  EXPECT_NEAR(result.transform_base_estimated_target(2, 3), 1.0, 1e-12);
  EXPECT_NEAR(result.transform_base_approach(2, 3), 1.1, 1e-12);
}

TEST(BenchmarkTransform, ComputesAbsoluteTrueTargetAxialError) {
  Eigen::Matrix4d transform_base_true = Eigen::Matrix4d::Identity();
  transform_base_true.block<3, 3>(0, 0) =
      Eigen::AngleAxisd(0.5, Eigen::Vector3d::UnitY()).toRotationMatrix();
  Eigen::Matrix4d transform_base_actual = transform_base_true;
  Eigen::Matrix4d transform_true_actual = Eigen::Matrix4d::Identity();
  transform_true_actual.block<3, 1>(0, 3) = Eigen::Vector3d(0.1, -0.2, -0.003);
  transform_base_actual = transform_base_true * transform_true_actual;
  EXPECT_NEAR(
      0.003,
      benchmark::computeAxialError(transform_base_true, transform_base_actual),
      1e-12);
}

TEST(BenchmarkHomeCheck, AcceptsExactToleranceAndRejectsAboveTolerance) {
  Eigen::Matrix<double, 7, 1> home = Eigen::Matrix<double, 7, 1>::Zero();
  Eigen::Matrix<double, 7, 1> actual = home;
  actual[4] = 0.03;
  EXPECT_TRUE(benchmark::homeJointPositionMatches(actual, home, 0.03));
  actual[4] = std::nextafter(0.03, 1.0);
  EXPECT_FALSE(benchmark::homeJointPositionMatches(actual, home, 0.03));
}

TEST(BenchmarkPoseAccumulator, RequiresStableSamplesAndAveragesRotation) {
  benchmark::StableTcpPoseAccumulator accumulator(2, 0.01);
  Eigen::Matrix<double, 7, 1> dq = Eigen::Matrix<double, 7, 1>::Constant(0.02);
  EXPECT_FALSE(accumulator.add(dq, Eigen::Matrix4d::Identity()));

  dq.setZero();
  Eigen::Matrix4d first = Eigen::Matrix4d::Identity();
  first(0, 3) = 1.0;
  Eigen::Matrix4d second = first;
  const Eigen::Quaterniond quaternion(
      Eigen::AngleAxisd(0.2, Eigen::Vector3d::UnitZ()));
  first.block<3, 3>(0, 0) = quaternion.toRotationMatrix();
  second.block<3, 3>(0, 0) =
      Eigen::Quaterniond(-quaternion.coeffs()).toRotationMatrix();
  EXPECT_TRUE(accumulator.add(dq, first));
  EXPECT_TRUE(accumulator.add(dq, second));
  ASSERT_TRUE(accumulator.ready());
  const Eigen::Matrix4d mean = accumulator.meanTransform();
  EXPECT_NEAR(1.0, mean(0, 3), 1e-12);
  EXPECT_TRUE(
      (mean.block<3, 3>(0, 0).isApprox(quaternion.toRotationMatrix(), 1e-12)));
}

TEST(BenchmarkEvaluation, RequiresContinuousTwoSecondStableWindow) {
  benchmark::BenchmarkTrialEvaluator evaluator(criteria());
  ASSERT_TRUE(evaluator.startExecution(10.0));
  EXPECT_EQ(benchmark::TrialState::kExecuting,
            evaluator.update(observation(9.9, 0.0005, 10.0)).state);
  EXPECT_EQ(benchmark::TrialState::kStabilizing,
            evaluator.update(observation(10.0, 0.0005, 10.0)).state);
  evaluator.update(observation(11.0, 0.0020, 10.0));
  evaluator.update(observation(11.5, 0.0005, 10.0));
  const benchmark::TrialDecision result =
      evaluator.update(observation(13.5, 0.0005, 10.0));
  EXPECT_TRUE(result.terminal);
  EXPECT_TRUE(result.success);
  EXPECT_EQ(benchmark::TrialState::kSuccess, result.state);
  EXPECT_TRUE(result.request_cancel);
}

TEST(BenchmarkEvaluation, AbortsImmediatelyAboveForceLimit) {
  benchmark::BenchmarkTrialEvaluator evaluator(criteria());
  ASSERT_TRUE(evaluator.startExecution(10.0));
  const benchmark::TrialDecision result =
      evaluator.update(observation(2.0, 0.1, 30.001));
  EXPECT_EQ(benchmark::TrialState::kAborted, result.state);
  EXPECT_EQ("force_limit_exceeded", result.failure_reason);
  EXPECT_TRUE(result.request_cancel);
}

TEST(BenchmarkEvaluation, FailsClosedOnInvalidInputAndTimeout) {
  benchmark::BenchmarkTrialEvaluator evaluator(criteria());
  ASSERT_TRUE(evaluator.startExecution(10.0));
  benchmark::TrialObservation invalid = observation(1.0, 0.0, 0.0);
  invalid.wrench_valid = false;
  const benchmark::TrialDecision unavailable = evaluator.update(invalid);
  EXPECT_TRUE(unavailable.terminal);
  EXPECT_EQ("wrench_unavailable", unavailable.failure_reason);

  evaluator.reset();
  ASSERT_TRUE(evaluator.startExecution(10.0));
  const benchmark::TrialDecision timeout =
      evaluator.update(observation(15.001, 0.01, 10.0));
  EXPECT_TRUE(timeout.terminal);
  EXPECT_EQ("stability_timeout", timeout.failure_reason);
}

TEST(BenchmarkEvaluation, PreservesFirstTerminalReason) {
  benchmark::BenchmarkTrialEvaluator evaluator(criteria());
  ASSERT_TRUE(evaluator.startExecution(10.0));
  const benchmark::TrialDecision aborted = evaluator.abort("manual_abort");
  EXPECT_TRUE(aborted.terminal);
  EXPECT_EQ("manual_abort", aborted.failure_reason);
  EXPECT_EQ("manual_abort", evaluator.abort("different_reason").failure_reason);
  EXPECT_EQ("manual_abort",
            evaluator.update(observation(20.0, 0.0, 0.0)).failure_reason);
}

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
