#include <gtest/gtest.h>

#include "space_assembly_control/differential_ik.h"
#include "space_assembly_control/joint_reference_limiter.h"

namespace space_assembly_control {
namespace {

DifferentialIkConfig ikConfig() {
  DifferentialIkConfig config;
  config.pose_error_gain = math::Vector6d::Constant(2.0);
  config.task_velocity_limit = math::Vector6d::Constant(2.0);
  config.nullspace_gain = 0.5;
  config.damping_min = 0.0;
  config.damping_max = 0.05;
  config.singular_value_threshold = 0.1;
  config.minimum_task_scale = 0.1;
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

  EXPECT_TRUE(output.joint_velocity.head<6>().isApprox(input.desired_body_twist,
                                                       1.0e-12));
  EXPECT_NEAR(output.joint_velocity[6], 0.0, 1.0e-12);
  EXPECT_NEAR(output.minimum_singular_value, 1.0, 1.0e-12);
}

TEST(DifferentialIkTest, AdaptiveDampingIncreasesNearSingularity) {
  DifferentialIk solver(ikConfig());
  ASSERT_TRUE(solver.valid());
  DifferentialIkInput input = ikInput();
  input.body_jacobian(5, 5) = 0.09;
  DifferentialIkOutput far_output;
  ASSERT_TRUE(solver.solve(input, &far_output));

  input.body_jacobian(5, 5) = 0.01;
  DifferentialIkOutput near_output;
  ASSERT_TRUE(solver.solve(input, &near_output));

  EXPECT_GT(near_output.damping, far_output.damping);
  EXPECT_LT(near_output.task_scale, far_output.task_scale);
  EXPECT_TRUE(near_output.near_singularity);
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
  config.jerk_limit = math::Vector7d::Constant(10.0);
  config.position_step_limit = math::Vector7d::Constant(0.01);
  config.tracking_error_slowdown_start = math::Vector7d::Constant(0.1);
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

TEST(JointReferenceLimiterTest, EnforcesVelocityAccelerationAndJerk) {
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
  EXPECT_LE(output.jerk.cwiseAbs().maxCoeff(), 10.0 + 1.0e-12);
  EXPECT_TRUE(output.velocity_saturated);
}

TEST(JointReferenceLimiterTest, ClampsReferenceAtSoftPositionLimit) {
  JointReferenceLimiterConfig config = limiterConfig();
  config.position_upper = math::Vector7d::Constant(0.005);
  config.velocity_limit = math::Vector7d::Constant(10.0);
  config.acceleration_limit = math::Vector7d::Constant(1000.0);
  config.jerk_limit = math::Vector7d::Constant(1.0e6);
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

TEST(JointReferenceLimiterTest, TrackingErrorReducesMotionToZero) {
  JointReferenceLimiter limiter(limiterConfig());
  ASSERT_TRUE(limiter.reset(math::Vector7d::Zero()));

  JointReferenceLimiterInput input;
  input.measured_position = math::Vector7d::Constant(-0.2);
  input.desired_velocity = math::Vector7d::Ones();
  input.dt = 0.001;
  JointReferenceLimiterOutput output;
  ASSERT_TRUE(limiter.update(input, &output));

  EXPECT_TRUE(output.velocity.isZero(1.0e-12));
  EXPECT_TRUE(output.tracking_error_limited);
}

} // namespace
} // namespace space_assembly_control

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
