#include <gtest/gtest.h>

#include "space_assembly_control/se3_admittance_dynamics.h"

namespace space_assembly_control {
namespace {

AdmittanceDynamicsConfig testConfig() {
  AdmittanceDynamicsConfig config;
  config.mode = AdmittanceMode::kSimplified;
  config.virtual_inertia.setIdentity();
  config.virtual_inertia.diagonal() << 10.0, 10.0, 10.0, 0.5, 0.5, 0.5;
  config.damping.setZero();
  config.damping.diagonal() << 30.0, 30.0, 30.0, 2.0, 2.0, 2.0;
  config.stiffness.setZero();
  config.stiffness.diagonal() << 100.0, 100.0, 100.0, 5.0, 5.0, 5.0;
  config.select = math::Vector6d::Ones();
  config.wrench_sign = math::Vector6d::Ones();
  config.wrench_reference.setZero();
  config.wrench_deadzone.setZero();
  config.wrench_limit =
      (math::Vector6d() << 50.0, 50.0, 50.0, 5.0, 5.0, 5.0).finished();
  config.position_limit =
      (math::Vector6d() << 0.1, 0.1, 0.1, 0.5, 0.5, 0.5).finished();
  config.velocity_limit =
      (math::Vector6d() << 0.2, 0.2, 0.2, 1.0, 1.0, 1.0).finished();
  config.acceleration_limit =
      (math::Vector6d() << 2.0, 2.0, 2.0, 10.0, 10.0, 10.0).finished();
  config.integration_max_step = 0.001;
  config.freeze_period = 0.02;
  return config;
}

AdmittanceDynamicsInput input(double dt = 0.001) {
  AdmittanceDynamicsInput value;
  value.nominal_transform.setIdentity();
  value.nominal_body_twist.setZero();
  value.measured_wrench_desired_frame.setZero();
  value.trajectory_wrench_reference_desired_frame.setZero();
  value.dt = dt;
  value.integrate = true;
  return value;
}

TEST(Se3AdmittanceDynamicsTest, ZeroWrenchKeepsNominalPose) {
  Se3AdmittanceDynamics dynamics(testConfig());
  ASSERT_TRUE(dynamics.valid());
  dynamics.reset();

  AdmittanceDynamicsOutput output;
  for (int index = 0; index < 1000; ++index) {
    ASSERT_TRUE(dynamics.update(input(), &output));
  }

  EXPECT_TRUE(output.lambda.isZero(1.0e-12));
  EXPECT_TRUE(output.lambda_dot.isZero(1.0e-12));
  EXPECT_TRUE(
      output.admitted_transform.isApprox(Eigen::Matrix4d::Identity(), 1.0e-12));
}

TEST(Se3AdmittanceDynamicsTest, PositiveForceCreatesPositiveDisplacement) {
  Se3AdmittanceDynamics dynamics(testConfig());
  ASSERT_TRUE(dynamics.valid());
  dynamics.reset();

  AdmittanceDynamicsInput current = input();
  current.measured_wrench_desired_frame.z() = 10.0;
  AdmittanceDynamicsOutput output;
  for (int index = 0; index < 1000; ++index) {
    ASSERT_TRUE(dynamics.update(current, &output));
  }

  EXPECT_GT(output.lambda.z(), 0.0);
  EXPECT_NEAR(output.lambda.z(), 0.1, 2.0e-2);
  EXPECT_GT(output.processed_wrench.z(), 0.0);
}

TEST(Se3AdmittanceDynamicsTest, RemovingForceReturnsTowardZero) {
  Se3AdmittanceDynamics dynamics(testConfig());
  ASSERT_TRUE(dynamics.valid());
  dynamics.reset();

  AdmittanceDynamicsInput current = input();
  current.measured_wrench_desired_frame.z() = 8.0;
  AdmittanceDynamicsOutput output;
  for (int index = 0; index < 1000; ++index) {
    ASSERT_TRUE(dynamics.update(current, &output));
  }
  const double displaced = output.lambda.z();

  current.measured_wrench_desired_frame.setZero();
  for (int index = 0; index < 2000; ++index) {
    ASSERT_TRUE(dynamics.update(current, &output));
  }

  EXPECT_GT(displaced, 0.02);
  EXPECT_LT(std::abs(output.lambda.z()), std::abs(displaced));
  EXPECT_NEAR(output.lambda.z(), 0.0, 2.0e-3);
}

TEST(Se3AdmittanceDynamicsTest, PositionLimitStopsOutwardVelocity) {
  AdmittanceDynamicsConfig config = testConfig();
  config.position_limit.z() = 0.01;
  Se3AdmittanceDynamics dynamics(config);
  ASSERT_TRUE(dynamics.valid());
  dynamics.reset();

  AdmittanceDynamicsInput current = input();
  current.measured_wrench_desired_frame.z() = 30.0;
  AdmittanceDynamicsOutput output;
  for (int index = 0; index < 3000; ++index) {
    ASSERT_TRUE(dynamics.update(current, &output));
  }

  EXPECT_NEAR(output.lambda.z(), 0.01, 1.0e-12);
  EXPECT_LE(output.lambda_dot.z(), 1.0e-12);
  EXPECT_TRUE(output.position_saturated);
}

TEST(Se3AdmittanceDynamicsTest, CommutativeModeRemainsFinite) {
  AdmittanceDynamicsConfig config = testConfig();
  config.mode = AdmittanceMode::kCommutative;
  Se3AdmittanceDynamics dynamics(config);
  ASSERT_TRUE(dynamics.valid());
  dynamics.reset();

  AdmittanceDynamicsInput current = input();
  current.measured_wrench_desired_frame << 3.0, -2.0, 5.0, 0.2, -0.1, 0.3;
  AdmittanceDynamicsOutput output;
  for (int index = 0; index < 500; ++index) {
    ASSERT_TRUE(dynamics.update(current, &output));
  }

  EXPECT_TRUE(output.lambda.allFinite());
  EXPECT_TRUE(output.lambda_dot.allFinite());
  EXPECT_TRUE(output.lambda_ddot.allFinite());
  EXPECT_TRUE(output.admitted_transform.allFinite());
  EXPECT_TRUE(output.admitted_body_twist.allFinite());
}

TEST(Se3AdmittanceDynamicsTest, LongPeriodFreezesWithoutLatchingFailure) {
  Se3AdmittanceDynamics dynamics(testConfig());
  ASSERT_TRUE(dynamics.valid());
  dynamics.reset();

  AdmittanceDynamicsInput current = input(0.1);
  current.measured_wrench_desired_frame.z() = 10.0;
  AdmittanceDynamicsOutput output;
  ASSERT_TRUE(dynamics.update(current, &output));

  EXPECT_TRUE(output.period_frozen);
  EXPECT_TRUE(output.lambda.isZero(1.0e-12));
  EXPECT_TRUE(output.lambda_dot.isZero(1.0e-12));
}

TEST(Se3AdmittanceDynamicsTest,
     AppliesMeasurementSignBeforeSubtractingWrenchReferences) {
  AdmittanceDynamicsConfig config = testConfig();
  config.wrench_sign.x() = -1.0;
  config.wrench_reference.x() = 2.0;
  Se3AdmittanceDynamics dynamics(config);
  ASSERT_TRUE(dynamics.valid());

  AdmittanceDynamicsInput current = input();
  current.measured_wrench_desired_frame.x() = -10.0;
  current.trajectory_wrench_reference_desired_frame.x() = 3.0;
  current.wrench_scale = 0.5;
  current.integrate = false;
  AdmittanceDynamicsOutput output;
  ASSERT_TRUE(dynamics.update(current, &output));

  // 0.5 * ((-1) * (-10) - 2 - 3) = 2.5 N。
  EXPECT_NEAR(output.processed_wrench.x(), 2.5, 1.0e-12);
}

} // namespace
} // namespace space_assembly_control

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
