#include <gtest/gtest.h>

#include <limits>

#include <Eigen/Geometry>

#include <space_assembly_control/classical_impedance_algorithm.h>
#include <space_assembly_control/franka_model.h>
#include <space_assembly_control/impedance_controller.h>
#include <space_assembly_control/se3_impedance_algorithm.h>

namespace control = space_assembly_control;

namespace {

control::ImpedanceInput validInput() {
  control::ImpedanceInput input;
  input.model.mass.setIdentity();
  input.model.jacobian.leftCols<6>().setIdentity();
  input.model.body_jacobian.leftCols<6>().setIdentity();
  input.desired_transform = input.model.transform;
  input.q_nominal = input.model.q;
  input.dt = 0.001;
  return input;
}

bool allFinite(const control::ImpedanceOutput &output) {
  return output.torque.allFinite() && output.error.allFinite() &&
         output.error_dot.allFinite() && output.task_torque.allFinite() &&
         output.nullspace_torque.allFinite() &&
         output.jacobian_dot_q_dot.allFinite();
}

void expectClassicalRejected(
    const control::ImpedanceInput &input,
    const control::ClassicalAlgorithmConfig &config = {}) {
  control::ClassicalImpedanceAlgorithm algorithm(config);
  control::ImpedanceOutput output;
  EXPECT_FALSE(algorithm.update(input, &output));
  EXPECT_TRUE(allFinite(output));
}

void expectSe3Rejected(const control::ImpedanceInput &input,
                       const control::Se3AlgorithmConfig &config = {}) {
  control::Se3ImpedanceAlgorithm algorithm(config);
  control::ImpedanceOutput output;
  EXPECT_FALSE(algorithm.update(input, &output));
  EXPECT_TRUE(allFinite(output));
}

} // namespace

TEST(ImpedanceInputBuilder, ClassicalRotatesDesiredTcpAxesIntoBase) {
  auto model = validInput().model;
  model.transform.topLeftCorner<3, 3>().setIdentity();

  control::ImpedanceReference reference;
  reference.desired_transform.setIdentity();
  constexpr double kHalfPi = 1.57079632679489661923;
  reference.desired_transform.topLeftCorner<3, 3>() =
      Eigen::AngleAxisd(kHalfPi, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  reference.feedforward_wrench_desired_tcp << 1.0, 2.0, 3.0, 4.0, 5.0,
      6.0;

  control::math::Matrix6d stiffness = control::math::Matrix6d::Zero();
  stiffness.diagonal() << 10.0, 20.0, 30.0, 40.0, 50.0, 60.0;
  control::ImpedanceInput output;
  ASSERT_TRUE(control::buildImpedanceInput(
      model, reference, stiffness, stiffness,
      control::ControllerType::kClassicalImpedance, 0.001, &output));

  EXPECT_NEAR(output.native_stiffness(0, 0), 20.0, 1.0e-12);
  EXPECT_NEAR(output.native_stiffness(1, 1), 10.0, 1.0e-12);
  EXPECT_NEAR(output.native_stiffness(2, 2), 30.0, 1.0e-12);
  EXPECT_TRUE(output.native_feedforward_wrench.isApprox(
      (control::math::Vector6d() << -2.0, 1.0, 3.0, -5.0, 4.0, 6.0)
          .finished(),
      1.0e-12));
}

TEST(ImpedanceInputBuilder, Se3RotatesDesiredTcpAxesIntoCurrentBody) {
  auto model = validInput().model;
  constexpr double kHalfPi = 1.57079632679489661923;
  model.transform.topLeftCorner<3, 3>() =
      Eigen::AngleAxisd(kHalfPi, Eigen::Vector3d::UnitZ()).toRotationMatrix();

  control::ImpedanceReference reference;
  reference.desired_transform.setIdentity();
  reference.feedforward_wrench_desired_tcp << 1.0, 2.0, 3.0, 4.0, 5.0,
      6.0;

  control::math::Matrix6d stiffness = control::math::Matrix6d::Zero();
  stiffness.diagonal() << 10.0, 20.0, 30.0, 40.0, 50.0, 60.0;
  control::ImpedanceInput output;
  ASSERT_TRUE(control::buildImpedanceInput(
      model, reference, stiffness, stiffness,
      control::ControllerType::kSe3Impedance, 0.001, &output));

  EXPECT_NEAR(output.native_stiffness(0, 0), 20.0, 1.0e-12);
  EXPECT_NEAR(output.native_stiffness(1, 1), 10.0, 1.0e-12);
  EXPECT_NEAR(output.native_stiffness(2, 2), 30.0, 1.0e-12);
  EXPECT_TRUE(output.native_feedforward_wrench.isApprox(
      (control::math::Vector6d() << 2.0, -1.0, 3.0, 5.0, -4.0, 6.0)
          .finished(),
      1.0e-12));
}

TEST(ClassicalImpedanceAlgorithm,
     PureAngularTargetDoesNotCreatePositionDependentLinearVelocity) {
  auto input = validInput();
  input.model.transform.block<3, 1>(0, 3) = Eigen::Vector3d(0.4, -0.3, 0.6);
  input.desired_transform = input.model.transform;
  input.desired_body_twist.tail<3>() = Eigen::Vector3d(0.0, 0.0, 1.0);
  input.native_stiffness.setZero();
  input.native_damping.setIdentity();
  control::ClassicalAlgorithmConfig config;
  config.nullspace.stiffness = 0.0;
  config.nullspace.damping = 0.0;

  control::ClassicalImpedanceAlgorithm algorithm(config);
  control::ImpedanceOutput output;
  ASSERT_TRUE(algorithm.update(input, &output));

  EXPECT_TRUE(output.error_dot.head<3>().isZero(1.0e-12));
  EXPECT_TRUE(
      output.error_dot.tail<3>().isApprox(Eigen::Vector3d::UnitZ(), 1.0e-12));
}

TEST(ClassicalImpedanceAlgorithm,
     DesiredAccelerationProducesOperationalSpaceFeedforward) {
  auto input = validInput();
  input.model.coriolis << 0.1, -0.2, 0.3, -0.4, 0.5, -0.6, 0.7;
  input.desired_body_acceleration << 0.5, -0.4, 0.3, -0.2, 0.1, 0.6;
  input.native_stiffness.setZero();
  input.native_damping.setZero();
  control::ClassicalAlgorithmConfig config;
  config.nullspace.stiffness = 0.0;
  config.nullspace.damping = 0.0;
  config.pseudoinverse_damping = 0.0;

  control::ClassicalImpedanceAlgorithm algorithm(config);
  control::ImpedanceOutput output;
  ASSERT_TRUE(algorithm.update(input, &output));

  control::math::Vector7d expected_task = control::math::Vector7d::Zero();
  expected_task.head<6>() = input.desired_body_acceleration;
  EXPECT_TRUE(output.task_torque.isApprox(expected_task, 1.0e-12));
  EXPECT_TRUE(
      output.torque.isApprox(expected_task + input.model.coriolis, 1.0e-12));
  EXPECT_TRUE(output.jacobian_dot_q_dot.isZero(1.0e-12));
}

TEST(ClassicalImpedanceAlgorithm,
     JacobianDerivativeCompensatesTcpAcceleration) {
  auto input = validInput();
  input.native_stiffness.setZero();
  input.native_damping.setZero();
  control::ClassicalAlgorithmConfig config;
  config.nullspace.stiffness = 0.0;
  config.nullspace.damping = 0.0;
  config.pseudoinverse_damping = 0.0;
  config.jacobian_dot_cutoff_hz = 1.0e6;

  control::ClassicalImpedanceAlgorithm algorithm(config);
  control::ImpedanceOutput output;
  ASSERT_TRUE(algorithm.update(input, &output));

  input.model.jacobian(0, 0) = 1.001;
  input.model.dq[0] = 1.0;
  ASSERT_TRUE(algorithm.update(input, &output));

  EXPECT_NEAR(output.jacobian_dot_q_dot[0], 1.0, 1.0e-12);
  EXPECT_TRUE(output.jacobian_dot_q_dot.tail<5>().isZero(1.0e-12));
  EXPECT_NEAR(output.task_torque[0], -1.0 / 1.001, 1.0e-12);
  EXPECT_TRUE(output.task_torque.tail<6>().isZero(1.0e-12));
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
  auto input = validInput();
  input.model.coriolis << 0.1, -0.2, 0.3, -0.4, 0.5, -0.6, 0.7;

  control::ClassicalImpedanceAlgorithm classical_algorithm(
      control::ClassicalAlgorithmConfig{});
  control::ImpedanceOutput classical_output;
  ASSERT_TRUE(classical_algorithm.update(input, &classical_output));
  EXPECT_TRUE(classical_output.task_torque.isZero(1.0e-12));
  EXPECT_TRUE(classical_output.torque.isApprox(input.model.coriolis, 1.0e-12));

  control::Se3ImpedanceAlgorithm se3_algorithm(control::Se3AlgorithmConfig{});
  control::ImpedanceOutput se3_output;
  ASSERT_TRUE(se3_algorithm.update(input, &se3_output));
  EXPECT_TRUE(se3_output.task_torque.isZero(1.0e-12));
  EXPECT_TRUE(se3_output.torque.isApprox(input.model.coriolis, 1.0e-12));
}

TEST(ImpedanceAlgorithms, RejectInvalidControlPeriods) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (const double invalid_dt : {0.0, -0.001, 0.005001, nan}) {
    auto input = validInput();
    input.dt = invalid_dt;
    expectClassicalRejected(input);
    expectSe3Rejected(input);
  }
}

TEST(ImpedanceAlgorithms, RejectNonFiniteDesiredAndModelInputs) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double infinity = std::numeric_limits<double>::infinity();

  auto input = validInput();
  input.model.tau_ext[0] = nan;
  expectClassicalRejected(input);
  input = validInput();
  input.desired_transform(0, 0) = infinity;
  expectClassicalRejected(input);
  input = validInput();
  input.desired_body_twist[0] = nan;
  expectClassicalRejected(input);
  input = validInput();
  input.desired_body_acceleration[0] = infinity;
  expectClassicalRejected(input);
  input = validInput();
  input.native_feedforward_wrench[0] = nan;
  expectClassicalRejected(input);
  input = validInput();
  input.q_nominal[0] = infinity;
  expectClassicalRejected(input);

  input = validInput();
  input.model.tau_commanded[0] = nan;
  expectSe3Rejected(input);
  input = validInput();
  input.desired_transform(0, 0) = infinity;
  expectSe3Rejected(input);
  input = validInput();
  input.desired_body_twist[0] = nan;
  expectSe3Rejected(input);
  input = validInput();
  input.desired_body_acceleration[0] = infinity;
  expectSe3Rejected(input);
  input = validInput();
  input.native_feedforward_wrench[0] = nan;
  expectSe3Rejected(input);
  input = validInput();
  input.q_nominal[0] = infinity;
  expectSe3Rejected(input);
}

TEST(ClassicalImpedanceAlgorithm, RejectsEveryNonFiniteParameter) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  auto input = validInput();
  input.native_stiffness(0, 0) = nan;
  expectClassicalRejected(input);
  input = validInput();
  input.native_damping(0, 0) = nan;
  expectClassicalRejected(input);

  control::ClassicalAlgorithmConfig config;
  config.nullspace.stiffness = nan;
  expectClassicalRejected(validInput(), config);
  config = {};
  config.nullspace.damping = nan;
  expectClassicalRejected(validInput(), config);
  config = {};
  config.pseudoinverse_damping = nan;
  expectClassicalRejected(validInput(), config);
  config = {};
  config.jacobian_dot_cutoff_hz = nan;
  expectClassicalRejected(validInput(), config);
}

TEST(Se3ImpedanceAlgorithm, RejectsEveryNonFiniteParameter) {
  const double infinity = std::numeric_limits<double>::infinity();
  auto input = validInput();
  input.native_stiffness(0, 0) = infinity;
  expectSe3Rejected(input);
  input = validInput();
  input.native_damping(0, 0) = infinity;
  expectSe3Rejected(input);

  control::Se3AlgorithmConfig config;
  config.native_apparent_inertia(0, 0) = infinity;
  expectSe3Rejected(validInput(), config);
  config = {};
  config.nullspace.stiffness = infinity;
  expectSe3Rejected(validInput(), config);
  config = {};
  config.nullspace.damping = infinity;
  expectSe3Rejected(validInput(), config);
  config = {};
  config.pseudoinverse_damping = infinity;
  expectSe3Rejected(validInput(), config);
  config = {};
  config.operational_space_damping = infinity;
  expectSe3Rejected(validInput(), config);
  config = {};
  config.jacobian_dot_cutoff_hz = infinity;
  expectSe3Rejected(validInput(), config);
}

TEST(ImpedanceAlgorithms, RejectNonPositiveAndIllConditionedMassSolves) {
  auto input = validInput();
  input.model.mass(6, 6) = -1.0;
  expectClassicalRejected(input);
  expectSe3Rejected(input);
  input = validInput();
  input.model.mass(6, 6) = 1.0e-12;
  expectClassicalRejected(input);
  expectSe3Rejected(input);
}

TEST(ImpedanceAlgorithms, RejectIllConditionedTaskSpaceSolves) {
  auto input = validInput();
  input.model.jacobian(5, 5) = 1.0e-6;
  control::ClassicalAlgorithmConfig classical_config;
  classical_config.pseudoinverse_damping = 0.0;
  expectClassicalRejected(input, classical_config);

  input = validInput();
  input.model.body_jacobian(5, 5) = 1.0e-6;
  control::Se3AlgorithmConfig se3_config;
  se3_config.pseudoinverse_damping = 0.0;
  se3_config.operational_space_damping = 0.0;
  expectSe3Rejected(input, se3_config);
}

TEST(Se3ImpedanceAlgorithm, RejectsIllConditionedApparentInertiaSolve) {
  control::Se3AlgorithmConfig config;
  config.native_apparent_inertia(5, 5) = 1.0e-12;
  expectSe3Rejected(validInput(), config);
}

TEST(ImpedanceAlgorithmOutputs, FiniteContractChecksEveryField) {
  control::ImpedanceOutput output;
  EXPECT_TRUE(allFinite(output));
  output.jacobian_dot_q_dot[0] =
      std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(allFinite(output));
  output = {};
  output.task_torque[0] = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(allFinite(output));
}

TEST(ImpedanceAlgorithms, TenThousandCyclesDoNotAllocateEigenHeap) {
  const auto input = validInput();
  control::ClassicalImpedanceAlgorithm classical_algorithm(
      control::ClassicalAlgorithmConfig{});
  control::Se3ImpedanceAlgorithm se3_algorithm(control::Se3AlgorithmConfig{});
  control::ImpedanceOutput classical_output;
  control::ImpedanceOutput se3_output;
  bool all_updates_succeeded = true;

  Eigen::internal::set_is_malloc_allowed(false);
  for (int cycle = 0; cycle < 10000; ++cycle) {
    all_updates_succeeded =
        classical_algorithm.update(input, &classical_output) &&
        se3_algorithm.update(input, &se3_output) && all_updates_succeeded;
  }
  Eigen::internal::set_is_malloc_allowed(true);

  EXPECT_TRUE(all_updates_succeeded);
  EXPECT_TRUE(allFinite(classical_output));
  EXPECT_TRUE(allFinite(se3_output));
}

TEST(ImpedanceAlgorithms, JacobianDerivativeUsesStrictOneNanosecondBoundary) {
  control::ClassicalAlgorithmConfig classical_config;
  classical_config.jacobian_dot_cutoff_hz = 1.0e12;
  control::ClassicalImpedanceAlgorithm classical_algorithm(classical_config);
  auto classical_input = validInput();
  classical_input.model.dq[0] = 1.0;
  control::ImpedanceOutput classical_output;
  ASSERT_TRUE(classical_algorithm.update(classical_input, &classical_output));

  classical_input.dt = 1.0e-9;
  classical_input.model.jacobian(0, 0) = 1.1;
  ASSERT_TRUE(classical_algorithm.update(classical_input, &classical_output));
  EXPECT_TRUE(classical_output.jacobian_dot_q_dot.isZero(1.0e-12));

  classical_input.dt = 1.001e-9;
  classical_input.model.jacobian(0, 0) += 2.0 * classical_input.dt;
  ASSERT_TRUE(classical_algorithm.update(classical_input, &classical_output));
  EXPECT_NEAR(classical_output.jacobian_dot_q_dot[0], 2.0, 1.0e-6);

  control::Se3AlgorithmConfig se3_config;
  se3_config.jacobian_dot_cutoff_hz = 1.0e12;
  control::Se3ImpedanceAlgorithm se3_algorithm(se3_config);
  auto se3_input = validInput();
  se3_input.model.dq[0] = 1.0;
  control::ImpedanceOutput se3_output;
  ASSERT_TRUE(se3_algorithm.update(se3_input, &se3_output));

  se3_input.dt = 1.0e-9;
  se3_input.model.body_jacobian(0, 0) = 1.1;
  ASSERT_TRUE(se3_algorithm.update(se3_input, &se3_output));
  EXPECT_TRUE(se3_output.jacobian_dot_q_dot.isZero(1.0e-12));

  se3_input.dt = 1.001e-9;
  se3_input.model.body_jacobian(0, 0) += 2.0 * se3_input.dt;
  ASSERT_TRUE(se3_algorithm.update(se3_input, &se3_output));
  EXPECT_NEAR(se3_output.jacobian_dot_q_dot[0], 2.0, 1.0e-6);
}

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
