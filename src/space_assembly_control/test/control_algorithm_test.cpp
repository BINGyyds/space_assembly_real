#include <gtest/gtest.h>

#include <space_assembly_control/classical_impedance_algorithm.h>
#include <space_assembly_control/franka_model.h>
#include <space_assembly_control/se3_impedance_algorithm.h>

namespace control = space_assembly_control;

TEST(ClassicalImpedanceAlgorithm,
     PureAngularTargetDoesNotCreatePositionDependentLinearVelocity) {
  control::ClassicalImpedanceInput input;
  input.model.transform = Eigen::Matrix4d::Identity();
  input.model.transform.block<3, 1>(0, 3) = Eigen::Vector3d(0.4, -0.3, 0.6);
  input.desired_transform = input.model.transform;
  input.desired_body_twist.tail<3>() = Eigen::Vector3d(0.0, 0.0, 1.0);
  input.model.mass.setIdentity();
  input.model.jacobian.leftCols<6>().setIdentity();
  input.parameters.stiffness.setZero();
  input.parameters.damping.setIdentity();
  input.parameters.nullspace_stiffness = 0.0;
  input.parameters.nullspace_damping = 0.0;

  control::ClassicalImpedanceAlgorithm algorithm;
  control::ClassicalImpedanceOutput output;
  ASSERT_TRUE(algorithm.update(input, output));

  EXPECT_TRUE(output.error_dot.head<3>().isZero(1.0e-12));
  EXPECT_TRUE(
      output.error_dot.tail<3>().isApprox(Eigen::Vector3d::UnitZ(), 1.0e-12));
}

TEST(ClassicalImpedanceAlgorithm,
     DesiredAccelerationProducesOperationalSpaceFeedforward) {
  control::ClassicalImpedanceInput input;
  input.model.mass.setIdentity();
  input.model.jacobian.leftCols<6>().setIdentity();
  input.model.coriolis << 0.1, -0.2, 0.3, -0.4, 0.5, -0.6, 0.7;
  input.desired_transform = input.model.transform;
  input.desired_body_acceleration << 0.5, -0.4, 0.3, -0.2, 0.1, 0.6;
  input.parameters.stiffness.setZero();
  input.parameters.damping.setZero();
  input.parameters.nullspace_stiffness = 0.0;
  input.parameters.nullspace_damping = 0.0;
  input.parameters.pseudoinverse_damping = 0.0;

  control::ClassicalImpedanceAlgorithm algorithm;
  control::ClassicalImpedanceOutput output;
  ASSERT_TRUE(algorithm.update(input, output));

  control::math::Vector7d expected_task = control::math::Vector7d::Zero();
  expected_task.head<6>() = input.desired_body_acceleration;
  EXPECT_TRUE(output.tau_task.isApprox(expected_task, 1.0e-12));
  EXPECT_TRUE(
      output.torque.isApprox(expected_task + input.model.coriolis, 1.0e-12));
  EXPECT_TRUE(output.jacobian_dot_q_dot.isZero(1.0e-12));
}

TEST(ClassicalImpedanceAlgorithm,
     JacobianDerivativeCompensatesTcpAcceleration) {
  control::ClassicalImpedanceInput input;
  input.model.mass.setIdentity();
  input.model.jacobian.leftCols<6>().setIdentity();
  input.desired_transform = input.model.transform;
  input.parameters.stiffness.setZero();
  input.parameters.damping.setZero();
  input.parameters.nullspace_stiffness = 0.0;
  input.parameters.nullspace_damping = 0.0;
  input.parameters.pseudoinverse_damping = 0.0;
  input.parameters.jacobian_dot_filter_cutoff_hz = 1.0e6;
  input.dt = 1.0;

  control::ClassicalImpedanceAlgorithm algorithm;
  control::ClassicalImpedanceOutput output;
  ASSERT_TRUE(algorithm.update(input, output));

  input.model.jacobian(0, 0) = 2.0;
  input.model.dq[0] = 1.0;
  ASSERT_TRUE(algorithm.update(input, output));

  EXPECT_NEAR(output.jacobian_dot_q_dot[0], 1.0, 1.0e-12);
  EXPECT_TRUE(output.jacobian_dot_q_dot.tail<5>().isZero(1.0e-12));
  EXPECT_NEAR(output.tau_task[0], -0.5, 1.0e-12);
  EXPECT_TRUE(output.tau_task.tail<6>().isZero(1.0e-12));
}

TEST(FrankaModel, TorqueLimitsAreAppliedPerJoint) {
  control::math::Vector7d desired;
  desired << 10.0, -10.0, 3.0, -3.0, 1.0, -1.0, 0.0;

  const control::math::Vector7d absolute_limited =
      control::math::clampAbs(desired, 4.0);
  EXPECT_DOUBLE_EQ(absolute_limited[0], 4.0);
  EXPECT_DOUBLE_EQ(absolute_limited[1], -4.0);
  EXPECT_DOUBLE_EQ(absolute_limited[2], 3.0);

  const control::math::Vector7d rate_limited =
      control::math::saturateTorqueRate(absolute_limited,
                                        control::math::Vector7d::Zero(), 0.5);
  EXPECT_LE(rate_limited.cwiseAbs().maxCoeff(), 0.5);
}

TEST(ImpedanceAlgorithms, ZeroErrorEquilibriumReturnsCoriolis) {
  control::math::ModelData model;
  model.mass.setIdentity();
  model.jacobian.leftCols<6>().setIdentity();
  model.body_jacobian.leftCols<6>().setIdentity();
  model.coriolis << 0.1, -0.2, 0.3, -0.4, 0.5, -0.6, 0.7;

  control::ClassicalImpedanceInput classical_input;
  classical_input.model = model;
  classical_input.desired_transform = model.transform;
  classical_input.q_nominal = model.q;
  control::ClassicalImpedanceAlgorithm classical_algorithm;
  control::ClassicalImpedanceOutput classical_output;
  ASSERT_TRUE(classical_algorithm.update(classical_input, classical_output));
  EXPECT_TRUE(classical_output.torque.isApprox(model.coriolis, 1.0e-12));

  control::Se3ImpedanceInput se3_input;
  se3_input.model = model;
  se3_input.desired_transform = model.transform;
  se3_input.q_nominal = model.q;
  control::Se3ImpedanceAlgorithm se3_algorithm;
  control::Se3ImpedanceOutput se3_output;
  ASSERT_TRUE(se3_algorithm.update(se3_input, se3_output));
  EXPECT_TRUE(se3_output.torque.isApprox(model.coriolis, 1.0e-12));
}

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
