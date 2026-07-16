#include <gtest/gtest.h>

#include "space_assembly_common/geometry.h"
#include "space_assembly_control/differential_ik.h"
#include "space_assembly_control/joint_reference_limiter.h"

namespace space_assembly_control {
namespace {

TEST(WrenchTransformTest, RotatesForceAndShiftsMomentToTargetOrigin) {
  Eigen::Matrix4d transform_target_source = Eigen::Matrix4d::Identity();
  transform_target_source.block<3, 3>(0, 0) =
      Eigen::AngleAxisd(0.5 * 3.14159265358979323846, Eigen::Vector3d::UnitZ())
          .toRotationMatrix();
  transform_target_source.block<3, 1>(0, 3) = Eigen::Vector3d(1.0, 0.0, 0.0);
  math::Vector6d wrench_source = math::Vector6d::Zero();
  wrench_source[0] = 1.0;

  const math::Vector6d wrench_target =
      space_assembly_common::transformations::wrenchInTargetFrame(
          transform_target_source, wrench_source);

  math::Vector6d expected = math::Vector6d::Zero();
  expected[1] = 1.0;
  expected[5] = 1.0;
  EXPECT_TRUE(wrench_target.isApprox(expected, 1.0e-12));
}

DifferentialIkConfig ikConfig() {
  DifferentialIkConfig config;
  config.pose_error_gain = math::Vector6d::Constant(2.0);
  config.task_velocity_limit = math::Vector6d::Constant(2.0);
  config.nullspace_gain = 0.5;
  config.damping = 0.02;
  return config;
}

DifferentialIkInput ikInput() {
  DifferentialIkInput input;
  input.current_transform.setIdentity();
  input.desired_transform.setIdentity();
  input.desired_body_twist.setZero();
  input.body_jacobian.setZero();
  input.body_jacobian.leftCols<6>().setIdentity();
  input.q.setZero();
  input.q_nominal.setZero();
  return input;
}

TEST(DifferentialIkTest, FullRowRankJacobianMapsBodyTwist) {
  DifferentialIk solver(ikConfig());
  ASSERT_TRUE(solver.valid());
  DifferentialIkInput input = ikInput();
  input.desired_body_twist << 0.1, -0.2, 0.3, 0.4, -0.5, 0.6;

  DifferentialIkOutput output;
  ASSERT_TRUE(solver.solve(input, &output));

  const math::Vector6d expected =
      input.desired_body_twist / (1.0 + 0.02 * 0.02);
  EXPECT_TRUE(output.joint_velocity.head<6>().isApprox(expected, 1.0e-12));
  EXPECT_NEAR(output.joint_velocity[6], 0.0, 1.0e-12);
  EXPECT_DOUBLE_EQ(output.minimum_singular_value, -1.0);
  EXPECT_DOUBLE_EQ(output.damping, 0.02);
  EXPECT_FALSE(output.near_singularity);
}

TEST(DifferentialIkTest, FixedDampingRemainsFiniteNearSingularity) {
  DifferentialIk solver(ikConfig());
  ASSERT_TRUE(solver.valid());
  DifferentialIkInput input = ikInput();
  input.body_jacobian(5, 5) = 0.09;
  input.desired_body_twist.setOnes();
  DifferentialIkOutput output;
  ASSERT_TRUE(solver.solve(input, &output));

  EXPECT_TRUE(output.joint_velocity.allFinite());
  EXPECT_DOUBLE_EQ(output.damping, 0.02);
  EXPECT_DOUBLE_EQ(output.task_scale, 1.0);
  EXPECT_FALSE(output.near_singularity);
}

TEST(DifferentialIkTest, NullspaceMovesRedundantJointOnly) {
  DifferentialIk solver(ikConfig());
  ASSERT_TRUE(solver.valid());
  DifferentialIkInput input = ikInput();
  input.q_nominal[6] = 1.0;

  DifferentialIkOutput output;
  ASSERT_TRUE(solver.solve(input, &output));

  EXPECT_TRUE(output.joint_velocity.head<6>().isZero(1.0e-12));
  EXPECT_NEAR(output.joint_velocity[6], 0.5, 1.0e-12);
}

JointReferenceLimiterConfig limiterConfig() {
  JointReferenceLimiterConfig config;
  config.position_lower = math::Vector7d::Constant(-2.0);
  config.position_upper = math::Vector7d::Constant(2.0);
  config.velocity_limit = math::Vector7d::Constant(1.0);
  config.acceleration_limit = math::Vector7d::Constant(2.0);
  config.position_step_limit = math::Vector7d::Constant(0.01);
  config.tracking_error_limit = math::Vector7d::Constant(0.2);
  config.freeze_period = 0.02;
  return config;
}

TEST(JointReferenceLimiterTest, ResetPreservesPositionCommandHandoff) {
  JointReferenceLimiter limiter(limiterConfig());
  ASSERT_TRUE(limiter.valid());
  math::Vector7d commanded;
  commanded << 0.1, -0.2, 0.3, -0.4, 0.5, -0.6, 0.7;
  ASSERT_TRUE(limiter.reset(commanded));

  JointReferenceLimiterInput input;
  input.measured_position = commanded;
  input.desired_velocity.setZero();
  input.dt = 0.001;
  JointReferenceLimiterOutput output;
  ASSERT_TRUE(limiter.update(input, &output));

  EXPECT_TRUE(output.position.isApprox(commanded, 1.0e-12));
  EXPECT_TRUE(output.velocity.isZero(1.0e-12));
}

TEST(JointReferenceLimiterTest, EnforcesVelocityAndAcceleration) {
  JointReferenceLimiter limiter(limiterConfig());
  ASSERT_TRUE(limiter.reset(math::Vector7d::Zero()));
  JointReferenceLimiterInput input;
  input.measured_position.setZero();
  input.desired_velocity = math::Vector7d::Constant(10.0);
  input.dt = 0.01;

  JointReferenceLimiterOutput output;
  ASSERT_TRUE(limiter.update(input, &output));

  EXPECT_LE(output.velocity.cwiseAbs().maxCoeff(), 1.0 + 1.0e-12);
  EXPECT_LE(output.acceleration.cwiseAbs().maxCoeff(), 2.0 + 1.0e-12);
  EXPECT_TRUE(output.velocity_saturated);
}

TEST(JointReferenceLimiterTest, ClampsReferenceAtSoftPositionLimit) {
  JointReferenceLimiterConfig config = limiterConfig();
  config.position_upper = math::Vector7d::Constant(0.005);
  config.velocity_limit = math::Vector7d::Constant(10.0);
  config.acceleration_limit = math::Vector7d::Constant(1000.0);
  JointReferenceLimiter limiter(config);
  ASSERT_TRUE(limiter.reset(math::Vector7d::Zero()));

  JointReferenceLimiterInput input;
  input.measured_position.setZero();
  input.desired_velocity = math::Vector7d::Ones();
  input.dt = 0.01;
  JointReferenceLimiterOutput output;
  ASSERT_TRUE(limiter.update(input, &output));

  EXPECT_LE(output.position.maxCoeff(), 0.005 + 1.0e-12);
  EXPECT_TRUE(output.position_saturated);
}

TEST(JointReferenceLimiterTest, TrackingErrorIsDiagnosticOnly) {
  JointReferenceLimiter limiter(limiterConfig());
  ASSERT_TRUE(limiter.reset(math::Vector7d::Zero()));

  JointReferenceLimiterInput input;
  input.measured_position = math::Vector7d::Constant(-0.21);
  input.desired_velocity = math::Vector7d::Ones();
  input.dt = 0.001;
  JointReferenceLimiterOutput output;
  ASSERT_TRUE(limiter.update(input, &output));

  EXPECT_GT(output.velocity.norm(), 0.0);
  EXPECT_TRUE(output.tracking_error_limited);
}

TEST(JointReferenceLimiterTest, IntegratesFromPreviousReference) {
  JointReferenceLimiterConfig config = limiterConfig();
  config.acceleration_limit = math::Vector7d::Constant(1000.0);
  JointReferenceLimiter limiter(config);
  ASSERT_TRUE(limiter.reset(math::Vector7d::Zero()));

  JointReferenceLimiterInput input;
  input.measured_position.setZero();
  input.desired_velocity = math::Vector7d::Ones();
  input.dt = 0.01;
  JointReferenceLimiterOutput first_output;
  JointReferenceLimiterOutput second_output;
  ASSERT_TRUE(limiter.update(input, &first_output));
  ASSERT_TRUE(limiter.update(input, &second_output));

  EXPECT_TRUE(first_output.position.isApprox(
      math::Vector7d::Constant(0.01), 1.0e-12));
  EXPECT_TRUE(second_output.position.isApprox(
      math::Vector7d::Constant(0.02), 1.0e-12));
}

} // namespace
} // namespace space_assembly_control

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
