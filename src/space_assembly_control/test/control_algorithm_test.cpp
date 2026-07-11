#include <gtest/gtest.h>

#include <limits>

#include <space_assembly_control/classical_impedance_algorithm.h>
#include <space_assembly_control/franka_model.h>
#include <space_assembly_control/se3_impedance_algorithm.h>

namespace control = space_assembly_control;

namespace {

control::ClassicalImpedanceInput validClassicalInput() {
  control::ClassicalImpedanceInput input;
  input.model.mass.setIdentity();
  input.model.jacobian.leftCols<6>().setIdentity();
  input.desired_transform = input.model.transform;
  input.q_nominal = input.model.q;
  input.dt = 0.001;
  return input;
}

control::Se3ImpedanceInput validSe3Input() {
  control::Se3ImpedanceInput input;
  input.model.mass.setIdentity();
  input.model.body_jacobian.leftCols<6>().setIdentity();
  input.desired_transform = input.model.transform;
  input.q_nominal = input.model.q;
  input.dt = 0.001;
  return input;
}

void expectClassicalRejected(control::ClassicalImpedanceInput input) {
  control::ClassicalImpedanceAlgorithm algorithm;
  control::ClassicalImpedanceOutput output;
  EXPECT_FALSE(algorithm.update(input, output));
  EXPECT_TRUE(control::allFinite(output));
}

void expectSe3Rejected(control::Se3ImpedanceInput input) {
  control::Se3ImpedanceAlgorithm algorithm;
  control::Se3ImpedanceOutput output;
  EXPECT_FALSE(algorithm.update(input, output));
  EXPECT_TRUE(control::allFinite(output));
}

} // namespace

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
  input.dt = 0.001;

  control::ClassicalImpedanceAlgorithm algorithm;
  control::ClassicalImpedanceOutput output;
  ASSERT_TRUE(algorithm.update(input, output));

  input.model.jacobian(0, 0) = 1.001;
  input.model.dq[0] = 1.0;
  ASSERT_TRUE(algorithm.update(input, output));

  EXPECT_NEAR(output.jacobian_dot_q_dot[0], 1.0, 1.0e-12);
  EXPECT_TRUE(output.jacobian_dot_q_dot.tail<5>().isZero(1.0e-12));
  EXPECT_NEAR(output.tau_task[0], -1.0 / 1.001, 1.0e-12);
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

TEST(ImpedanceAlgorithms, RejectInvalidControlPeriods) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (const double invalid_dt : {0.0, -0.001, 0.005001, nan}) {
    auto classical = validClassicalInput();
    classical.dt = invalid_dt;
    expectClassicalRejected(classical);

    auto se3 = validSe3Input();
    se3.dt = invalid_dt;
    expectSe3Rejected(se3);
  }
}

TEST(ImpedanceAlgorithms, RejectNonFiniteDesiredAndModelInputs) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double infinity = std::numeric_limits<double>::infinity();

  auto classical = validClassicalInput();
  classical.model.tau_ext[0] = nan;
  expectClassicalRejected(classical);
  classical = validClassicalInput();
  classical.desired_transform(0, 0) = infinity;
  expectClassicalRejected(classical);
  classical = validClassicalInput();
  classical.desired_body_twist[0] = nan;
  expectClassicalRejected(classical);
  classical = validClassicalInput();
  classical.desired_body_acceleration[0] = infinity;
  expectClassicalRejected(classical);
  classical = validClassicalInput();
  classical.desired_external_wrench[0] = nan;
  expectClassicalRejected(classical);
  classical = validClassicalInput();
  classical.q_nominal[0] = infinity;
  expectClassicalRejected(classical);

  auto se3 = validSe3Input();
  se3.model.tau_commanded[0] = nan;
  expectSe3Rejected(se3);
  se3 = validSe3Input();
  se3.desired_transform(0, 0) = infinity;
  expectSe3Rejected(se3);
  se3 = validSe3Input();
  se3.desired_body_twist[0] = nan;
  expectSe3Rejected(se3);
  se3 = validSe3Input();
  se3.desired_body_acceleration[0] = infinity;
  expectSe3Rejected(se3);
  se3 = validSe3Input();
  se3.desired_external_wrench[0] = nan;
  expectSe3Rejected(se3);
  se3 = validSe3Input();
  se3.q_nominal[0] = infinity;
  expectSe3Rejected(se3);
}

TEST(ClassicalImpedanceAlgorithm, RejectsEveryNonFiniteParameter) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  auto input = validClassicalInput();
  input.parameters.stiffness(0, 0) = nan;
  expectClassicalRejected(input);
  input = validClassicalInput();
  input.parameters.damping(0, 0) = nan;
  expectClassicalRejected(input);

  double control::ClassicalImpedanceParameters::*const scalar_parameters[] = {
      &control::ClassicalImpedanceParameters::nullspace_stiffness,
      &control::ClassicalImpedanceParameters::nullspace_damping,
      &control::ClassicalImpedanceParameters::pseudoinverse_damping,
      &control::ClassicalImpedanceParameters::jacobian_dot_filter_cutoff_hz,
      &control::ClassicalImpedanceParameters::wrench_feedforward_scale,
      &control::ClassicalImpedanceParameters::translational_error_clip,
      &control::ClassicalImpedanceParameters::rotational_error_clip};
  for (const auto member : scalar_parameters) {
    input = validClassicalInput();
    input.parameters.*member = nan;
    expectClassicalRejected(input);
  }
}

TEST(Se3ImpedanceAlgorithm, RejectsEveryNonFiniteParameter) {
  const double infinity = std::numeric_limits<double>::infinity();
  auto input = validSe3Input();
  input.parameters.apparent_inertia(0, 0) = infinity;
  expectSe3Rejected(input);
  input = validSe3Input();
  input.parameters.stiffness(0, 0) = infinity;
  expectSe3Rejected(input);
  input = validSe3Input();
  input.parameters.damping(0, 0) = infinity;
  expectSe3Rejected(input);

  double control::Se3ImpedanceParameters::*const scalar_parameters[] = {
      &control::Se3ImpedanceParameters::nullspace_stiffness,
      &control::Se3ImpedanceParameters::nullspace_damping,
      &control::Se3ImpedanceParameters::pseudoinverse_damping,
      &control::Se3ImpedanceParameters::operational_space_damping,
      &control::Se3ImpedanceParameters::jacobian_dot_filter_cutoff_hz,
      &control::Se3ImpedanceParameters::wrench_feedforward_scale,
      &control::Se3ImpedanceParameters::translational_error_clip,
      &control::Se3ImpedanceParameters::rotational_error_clip};
  for (const auto member : scalar_parameters) {
    input = validSe3Input();
    input.parameters.*member = infinity;
    expectSe3Rejected(input);
  }
}

TEST(ImpedanceAlgorithms, RejectNonPositiveAndIllConditionedMassSolves) {
  auto classical = validClassicalInput();
  classical.model.mass(6, 6) = -1.0;
  expectClassicalRejected(classical);
  classical = validClassicalInput();
  classical.model.mass(6, 6) = 1.0e-12;
  expectClassicalRejected(classical);

  auto se3 = validSe3Input();
  se3.model.mass(6, 6) = -1.0;
  expectSe3Rejected(se3);
  se3 = validSe3Input();
  se3.model.mass(6, 6) = 1.0e-12;
  expectSe3Rejected(se3);
}

TEST(ImpedanceAlgorithms, RejectIllConditionedTaskSpaceSolves) {
  auto classical = validClassicalInput();
  classical.model.jacobian(5, 5) = 1.0e-6;
  classical.parameters.pseudoinverse_damping = 0.0;
  expectClassicalRejected(classical);

  auto se3 = validSe3Input();
  se3.model.body_jacobian(5, 5) = 1.0e-6;
  se3.parameters.operational_space_damping = 0.0;
  expectSe3Rejected(se3);
}

TEST(Se3ImpedanceAlgorithm, RejectsIllConditionedApparentInertiaSolve) {
  auto input = validSe3Input();
  input.parameters.apparent_inertia(5, 5) = 1.0e-12;
  expectSe3Rejected(input);
}

TEST(ImpedanceAlgorithmOutputs, FiniteHelperChecksEveryField) {
  control::ClassicalImpedanceOutput classical;
  EXPECT_TRUE(control::allFinite(classical));
  classical.jacobian_dot_q_dot[0] =
      std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(control::allFinite(classical));

  control::Se3ImpedanceOutput se3;
  EXPECT_TRUE(control::allFinite(se3));
  se3.tau_task[0] = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(control::allFinite(se3));
}

TEST(ImpedanceAlgorithms, TenThousandCyclesDoNotAllocateEigenHeap) {
  auto classical_input = validClassicalInput();
  auto se3_input = validSe3Input();
  control::ClassicalImpedanceAlgorithm classical_algorithm;
  control::Se3ImpedanceAlgorithm se3_algorithm;
  control::ClassicalImpedanceOutput classical_output;
  control::Se3ImpedanceOutput se3_output;
  bool all_updates_succeeded = true;

  Eigen::internal::set_is_malloc_allowed(false);
  for (int cycle = 0; cycle < 10000; ++cycle) {
    all_updates_succeeded =
        classical_algorithm.update(classical_input, classical_output) &&
        se3_algorithm.update(se3_input, se3_output) && all_updates_succeeded;
  }
  Eigen::internal::set_is_malloc_allowed(true);

  EXPECT_TRUE(all_updates_succeeded);
  EXPECT_TRUE(control::allFinite(classical_output));
  EXPECT_TRUE(control::allFinite(se3_output));
}

TEST(ImpedanceAlgorithms, JacobianDerivativeUsesStrictOneNanosecondBoundary) {
  auto classical_input = validClassicalInput();
  classical_input.model.dq[0] = 1.0;
  classical_input.parameters.jacobian_dot_filter_cutoff_hz = 1.0e12;
  control::ClassicalImpedanceAlgorithm classical_algorithm;
  control::ClassicalImpedanceOutput classical_output;
  ASSERT_TRUE(classical_algorithm.update(classical_input, classical_output));

  classical_input.dt = 1.0e-9;
  classical_input.model.jacobian(0, 0) = 1.1;
  ASSERT_TRUE(classical_algorithm.update(classical_input, classical_output));
  EXPECT_TRUE(classical_output.jacobian_dot_q_dot.isZero(1.0e-12));

  classical_input.dt = 1.001e-9;
  classical_input.model.jacobian(0, 0) += 2.0 * classical_input.dt;
  ASSERT_TRUE(classical_algorithm.update(classical_input, classical_output));
  EXPECT_NEAR(classical_output.jacobian_dot_q_dot[0], 2.0, 1.0e-6);

  auto se3_input = validSe3Input();
  se3_input.model.dq[0] = 1.0;
  se3_input.parameters.jacobian_dot_filter_cutoff_hz = 1.0e12;
  control::Se3ImpedanceAlgorithm se3_algorithm;
  control::Se3ImpedanceOutput se3_output;
  ASSERT_TRUE(se3_algorithm.update(se3_input, se3_output));

  se3_input.dt = 1.0e-9;
  se3_input.model.body_jacobian(0, 0) = 1.1;
  ASSERT_TRUE(se3_algorithm.update(se3_input, se3_output));
  EXPECT_TRUE(se3_output.jacobian_dot_q_dot.isZero(1.0e-12));

  se3_input.dt = 1.001e-9;
  se3_input.model.body_jacobian(0, 0) += 2.0 * se3_input.dt;
  ASSERT_TRUE(se3_algorithm.update(se3_input, se3_output));
  EXPECT_NEAR(se3_output.jacobian_dot_q_dot[0], 2.0, 1.0e-6);
}

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
