#include <gtest/gtest.h>

#include <limits>
#include <type_traits>
#include <utility>

#include <space_assembly_control/classical_impedance_algorithm.h>
#include <space_assembly_control/impedance_algorithm.h>
#include <space_assembly_control/se3_impedance_algorithm.h>

namespace control = space_assembly_control;

namespace {

control::ImpedanceInput wellConditionedInput() {
  control::ImpedanceInput input;
  input.model.mass.setIdentity();
  input.model.jacobian.leftCols<6>().setIdentity();
  input.model.body_jacobian.leftCols<6>().setIdentity();
  input.desired_transform = input.model.transform;
  input.q_nominal = input.model.q;
  input.dt = 0.001;
  return input;
}

void expectFinite(const control::ImpedanceOutput &output) {
  EXPECT_TRUE(output.torque.allFinite());
  EXPECT_TRUE(output.error.allFinite());
  EXPECT_TRUE(output.error_dot.allFinite());
  EXPECT_TRUE(output.task_torque.allFinite());
  EXPECT_TRUE(output.nullspace_torque.allFinite());
  EXPECT_TRUE(output.jacobian_dot_q_dot.allFinite());
}

control::ImpedanceOutput sentinelOutput() {
  control::ImpedanceOutput output;
  output.torque.setConstant(1.0);
  output.error.setConstant(2.0);
  output.error_dot.setConstant(3.0);
  output.task_torque.setConstant(4.0);
  output.nullspace_torque.setConstant(5.0);
  output.jacobian_dot_q_dot.setConstant(6.0);
  return output;
}

void expectUnchanged(const control::ImpedanceOutput &actual,
                     const control::ImpedanceOutput &expected) {
  EXPECT_EQ(actual.torque, expected.torque);
  EXPECT_EQ(actual.error, expected.error);
  EXPECT_EQ(actual.error_dot, expected.error_dot);
  EXPECT_EQ(actual.task_torque, expected.task_torque);
  EXPECT_EQ(actual.nullspace_torque, expected.nullspace_torque);
  EXPECT_EQ(actual.jacobian_dot_q_dot, expected.jacobian_dot_q_dot);
}

template <typename Algorithm>
void expectRejectedWithoutMutation(Algorithm *algorithm,
                                   const control::ImpedanceInput &input) {
  ASSERT_NE(algorithm, nullptr);
  const auto sentinel = sentinelOutput();
  auto output = sentinel;
  EXPECT_FALSE(algorithm->update(input, &output));
  expectUnchanged(output, sentinel);
}

template <typename Algorithm>
void expectResetClearsJacobianDerivative(Algorithm *algorithm) {
  ASSERT_NE(algorithm, nullptr);
  auto input = wellConditionedInput();
  control::ImpedanceOutput output;
  ASSERT_TRUE(algorithm->update(input, &output));

  input.model.jacobian(0, 0) = 1.001;
  input.model.body_jacobian(0, 0) = 1.001;
  input.model.dq[0] = 1.0;
  algorithm->reset();

  ASSERT_TRUE(algorithm->update(input, &output));
  EXPECT_TRUE(output.jacobian_dot_q_dot.isZero(0.0));
}

static_assert(std::is_base_of_v<control::ImpedanceAlgorithm,
                                control::ClassicalImpedanceAlgorithm>);
static_assert(std::is_base_of_v<control::ImpedanceAlgorithm,
                                control::Se3ImpedanceAlgorithm>);
static_assert(std::is_final_v<control::ClassicalImpedanceAlgorithm>);
static_assert(std::is_final_v<control::Se3ImpedanceAlgorithm>);
static_assert(std::is_constructible_v<control::ClassicalImpedanceAlgorithm,
                                      control::ClassicalAlgorithmConfig>);
static_assert(std::is_constructible_v<control::Se3ImpedanceAlgorithm,
                                      control::Se3AlgorithmConfig>);
static_assert(!std::is_convertible_v<control::ClassicalAlgorithmConfig,
                                     control::ClassicalImpedanceAlgorithm>);
static_assert(!std::is_convertible_v<control::Se3AlgorithmConfig,
                                     control::Se3ImpedanceAlgorithm>);
static_assert(noexcept(std::declval<control::ImpedanceAlgorithm &>().reset()));
static_assert(noexcept(std::declval<control::ImpedanceAlgorithm &>().update(
    std::declval<const control::ImpedanceInput &>(), nullptr)));

} // namespace

TEST(ImpedanceAlgorithmInterface, ConcreteTypesAreReported) {
  const control::ClassicalImpedanceAlgorithm classical(
      control::ClassicalAlgorithmConfig{});
  const control::Se3ImpedanceAlgorithm se3(control::Se3AlgorithmConfig{});

  EXPECT_EQ(classical.type(), control::ControllerType::kClassicalImpedance);
  EXPECT_EQ(se3.type(), control::ControllerType::kSe3Impedance);
}

TEST(ImpedanceAlgorithmInterface, NullOutputIsRejected) {
  control::ClassicalImpedanceAlgorithm classical(
      control::ClassicalAlgorithmConfig{});
  control::Se3ImpedanceAlgorithm se3(control::Se3AlgorithmConfig{});
  const auto input = wellConditionedInput();

  EXPECT_FALSE(classical.update(input, nullptr));
  EXPECT_FALSE(se3.update(input, nullptr));
}

TEST(ImpedanceAlgorithmInterface, NullOutputDoesNotAdvanceAlgorithmState) {
  control::ClassicalAlgorithmConfig classical_config;
  classical_config.jacobian_dot_cutoff_hz = 1.0e12;
  control::ClassicalImpedanceAlgorithm classical(classical_config);
  control::Se3AlgorithmConfig se3_config;
  se3_config.jacobian_dot_cutoff_hz = 1.0e12;
  control::Se3ImpedanceAlgorithm se3(se3_config);
  auto input = wellConditionedInput();
  input.model.dq[0] = 1.0;
  control::ImpedanceOutput output;
  ASSERT_TRUE(classical.update(input, &output));
  ASSERT_TRUE(se3.update(input, &output));

  input.model.jacobian(0, 0) = 1.1;
  input.model.body_jacobian(0, 0) = 1.1;
  EXPECT_FALSE(classical.update(input, nullptr));
  EXPECT_FALSE(se3.update(input, nullptr));

  ASSERT_TRUE(classical.update(input, &output));
  EXPECT_NEAR(output.jacobian_dot_q_dot[0], 100.0, 1.0e-9);
  ASSERT_TRUE(se3.update(input, &output));
  EXPECT_NEAR(output.jacobian_dot_q_dot[0], 100.0, 1.0e-9);
}

TEST(ImpedanceAlgorithmInterface, SolverFailureDoesNotAdvanceAlgorithmState) {
  control::ClassicalAlgorithmConfig classical_config;
  classical_config.jacobian_dot_cutoff_hz = 1.0e12;
  control::ClassicalImpedanceAlgorithm classical(classical_config);
  control::Se3AlgorithmConfig se3_config;
  se3_config.jacobian_dot_cutoff_hz = 1.0e12;
  control::Se3ImpedanceAlgorithm se3(se3_config);
  auto input = wellConditionedInput();
  input.model.dq[0] = 1.0;
  control::ImpedanceOutput output;
  ASSERT_TRUE(classical.update(input, &output));
  ASSERT_TRUE(se3.update(input, &output));

  input.model.jacobian(0, 0) = 1.05;
  input.model.body_jacobian(0, 0) = 1.05;
  input.model.mass(6, 6) = -1.0;
  expectRejectedWithoutMutation(&classical, input);
  expectRejectedWithoutMutation(&se3, input);

  input.model.mass.setIdentity();
  ASSERT_TRUE(classical.update(input, &output));
  EXPECT_NEAR(output.jacobian_dot_q_dot[0], 50.0, 1.0e-9);
  ASSERT_TRUE(se3.update(input, &output));
  EXPECT_NEAR(output.jacobian_dot_q_dot[0], 50.0, 1.0e-9);
}

TEST(ImpedanceAlgorithmInterface, ResetMakesNextClassicalCycleTheFirstCycle) {
  control::ClassicalImpedanceAlgorithm algorithm(
      control::ClassicalAlgorithmConfig{});
  expectResetClearsJacobianDerivative(&algorithm);
}

TEST(ImpedanceAlgorithmInterface, ResetMakesNextSe3CycleTheFirstCycle) {
  control::Se3ImpedanceAlgorithm algorithm(control::Se3AlgorithmConfig{});
  expectResetClearsJacobianDerivative(&algorithm);
}

TEST(ImpedanceAlgorithmInterface,
     WellConditionedInputProducesFiniteClassicalOutput) {
  control::ClassicalImpedanceAlgorithm algorithm(
      control::ClassicalAlgorithmConfig{});
  control::ImpedanceOutput output;

  ASSERT_TRUE(algorithm.update(wellConditionedInput(), &output));
  expectFinite(output);
}

TEST(ImpedanceAlgorithmInterface, WellConditionedInputProducesFiniteSe3Output) {
  control::Se3ImpedanceAlgorithm algorithm(control::Se3AlgorithmConfig{});
  control::ImpedanceOutput output;

  ASSERT_TRUE(algorithm.update(wellConditionedInput(), &output));
  expectFinite(output);
}

TEST(ImpedanceAlgorithmInterface, RejectsEveryNonFiniteCommonInputField) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  control::ClassicalImpedanceAlgorithm classical(
      control::ClassicalAlgorithmConfig{});
  control::Se3ImpedanceAlgorithm se3(control::Se3AlgorithmConfig{});

  auto expect_both_reject = [&](const control::ImpedanceInput &input) {
    expectRejectedWithoutMutation(&classical, input);
    expectRejectedWithoutMutation(&se3, input);
  };
  auto input = wellConditionedInput();
  input.model.tau_ext[0] = nan;
  expect_both_reject(input);
  input = wellConditionedInput();
  input.desired_transform(0, 0) = nan;
  expect_both_reject(input);
  input = wellConditionedInput();
  input.desired_body_twist[0] = nan;
  expect_both_reject(input);
  input = wellConditionedInput();
  input.desired_body_acceleration[0] = nan;
  expect_both_reject(input);
  input = wellConditionedInput();
  input.native_stiffness(0, 0) = nan;
  expect_both_reject(input);
  input = wellConditionedInput();
  input.native_damping(0, 0) = nan;
  expect_both_reject(input);
  input = wellConditionedInput();
  input.native_feedforward_wrench[0] = nan;
  expect_both_reject(input);
  input = wellConditionedInput();
  input.q_nominal[0] = nan;
  expect_both_reject(input);
  input = wellConditionedInput();
  input.dt = nan;
  expect_both_reject(input);
}

TEST(ImpedanceAlgorithmInterface, RejectsInvalidClassicalConfig) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  auto expect_invalid = [&](const control::ClassicalAlgorithmConfig &config) {
    control::ClassicalImpedanceAlgorithm algorithm(config);
    expectRejectedWithoutMutation(&algorithm, wellConditionedInput());
  };

  control::ClassicalAlgorithmConfig config;
  config.nullspace.stiffness = nan;
  expect_invalid(config);
  config = {};
  config.nullspace.damping = -1.0;
  expect_invalid(config);
  config = {};
  config.pseudoinverse_damping = -1.0;
  expect_invalid(config);
  config = {};
  config.jacobian_dot_cutoff_hz = nan;
  expect_invalid(config);
}

TEST(ImpedanceAlgorithmInterface, RejectsInvalidSe3Config) {
  const double infinity = std::numeric_limits<double>::infinity();
  auto expect_invalid = [&](const control::Se3AlgorithmConfig &config) {
    control::Se3ImpedanceAlgorithm algorithm(config);
    expectRejectedWithoutMutation(&algorithm, wellConditionedInput());
  };

  control::Se3AlgorithmConfig config;
  config.native_apparent_inertia(0, 0) = infinity;
  expect_invalid(config);
  config = {};
  config.native_apparent_inertia(5, 5) = 1.0e-12;
  expect_invalid(config);
  config = {};
  config.native_apparent_inertia(0, 1) = 0.1;
  expect_invalid(config);
  config = {};
  config.native_apparent_inertia(0, 0) = -1.0;
  expect_invalid(config);
  config = {};
  config.nullspace.stiffness = -1.0;
  expect_invalid(config);
  config = {};
  config.pseudoinverse_damping = infinity;
  expect_invalid(config);
  config = {};
  config.operational_space_damping = -1.0;
  expect_invalid(config);
  config = {};
  config.jacobian_dot_cutoff_hz = -1.0;
  expect_invalid(config);
}

template <typename Algorithm>
void expectExactTorqueDecomposition(Algorithm *algorithm) {
  ASSERT_NE(algorithm, nullptr);
  auto input = wellConditionedInput();
  input.model.coriolis << 0.1, -0.2, 0.3, -0.4, 0.5, -0.6, 0.7;
  input.q_nominal.setConstant(0.2);
  input.native_feedforward_wrench << 0.3, -0.1, 0.2, 0.4, -0.2, 0.1;
  control::ImpedanceOutput output;

  ASSERT_TRUE(algorithm->update(input, &output));
  EXPECT_TRUE(output.torque.isApprox(output.task_torque +
                                         output.nullspace_torque +
                                         input.model.coriolis,
                                     1.0e-12));
}

TEST(ImpedanceAlgorithmInterface, BothAlgorithmsUseExactTorqueDecomposition) {
  control::ClassicalImpedanceAlgorithm classical(
      control::ClassicalAlgorithmConfig{});
  control::Se3ImpedanceAlgorithm se3(control::Se3AlgorithmConfig{});
  expectExactTorqueDecomposition(&classical);
  expectExactTorqueDecomposition(&se3);
}

struct FeedforwardDelta {
  control::math::Vector7d torque = control::math::Vector7d::Zero();
  control::math::Vector7d task_torque = control::math::Vector7d::Zero();
};

template <typename Algorithm>
FeedforwardDelta feedforwardDelta(
    const Algorithm &prototype, const control::math::Vector6d &wrench) {
  Algorithm without_wrench = prototype;
  Algorithm with_wrench = prototype;
  auto input = wellConditionedInput();
  input.native_stiffness.setZero();
  input.native_damping.setZero();
  control::ImpedanceOutput baseline;
  EXPECT_TRUE(without_wrench.update(input, &baseline));
  input.native_feedforward_wrench = wrench;
  control::ImpedanceOutput fed_forward;
  EXPECT_TRUE(with_wrench.update(input, &fed_forward));
  FeedforwardDelta delta;
  delta.torque = fed_forward.torque - baseline.torque;
  delta.task_torque = fed_forward.task_torque - baseline.task_torque;
  return delta;
}

TEST(ImpedanceAlgorithmInterface, ClassicalFeedforwardDeltaIsPositiveJTransposeF) {
  const control::ClassicalImpedanceAlgorithm algorithm(
      control::ClassicalAlgorithmConfig{});
  control::math::Vector6d wrench;
  wrench << 0.3, -0.2, 0.1, 0.6, -0.5, 0.4;

  const auto delta = feedforwardDelta(algorithm, wrench);
  const control::math::Vector7d expected =
      wellConditionedInput().model.jacobian.transpose() * wrench;
  EXPECT_TRUE(delta.task_torque.isApprox(expected, 1.0e-12));
  EXPECT_TRUE(delta.torque.isApprox(expected, 1.0e-12));
}

TEST(ImpedanceAlgorithmInterface, Se3FeedforwardDeltaIsPositiveJTransposeF) {
  const control::Se3ImpedanceAlgorithm algorithm(control::Se3AlgorithmConfig{});
  control::math::Vector6d wrench;
  wrench << 0.3, -0.2, 0.1, 0.6, -0.5, 0.4;

  const auto delta = feedforwardDelta(algorithm, wrench);
  const control::math::Vector7d expected =
      wellConditionedInput().model.body_jacobian.transpose() * wrench;
  EXPECT_TRUE(delta.task_torque.isApprox(expected, 1.0e-12));
  EXPECT_TRUE(delta.torque.isApprox(expected, 1.0e-12));
}

TEST(ImpedanceAlgorithmInterface,
     Se3FeedforwardDeltaIsIndependentOfApparentInertia) {
  control::Se3AlgorithmConfig identity_config;
  control::Se3AlgorithmConfig scaled_config;
  scaled_config.native_apparent_inertia.diagonal() << 2.0, 3.0, 4.0, 0.5,
      0.75, 1.25;
  scaled_config.operational_space_damping = 0.02;
  const control::Se3ImpedanceAlgorithm identity(identity_config);
  const control::Se3ImpedanceAlgorithm scaled(scaled_config);
  control::math::Vector6d wrench;
  wrench << 0.3, -0.2, 0.1, 0.6, -0.5, 0.4;

  const auto identity_delta = feedforwardDelta(identity, wrench);
  const auto scaled_delta = feedforwardDelta(scaled, wrench);
  EXPECT_TRUE(identity_delta.task_torque.isApprox(scaled_delta.task_torque,
                                                  1.0e-12));
  EXPECT_TRUE(identity_delta.torque.isApprox(scaled_delta.torque, 1.0e-12));
}

TEST(ImpedanceAlgorithmInterface,
     Se3PseudoinverseDampingChangesOnlyNullspaceProjection) {
  control::Se3AlgorithmConfig undamped_config;
  undamped_config.pseudoinverse_damping = 0.0;
  control::Se3AlgorithmConfig damped_config;
  damped_config.pseudoinverse_damping = 0.1;
  control::Se3ImpedanceAlgorithm undamped(undamped_config);
  control::Se3ImpedanceAlgorithm damped(damped_config);
  auto input = wellConditionedInput();
  input.q_nominal.setOnes();
  control::ImpedanceOutput undamped_output;
  control::ImpedanceOutput damped_output;

  ASSERT_TRUE(undamped.update(input, &undamped_output));
  ASSERT_TRUE(damped.update(input, &damped_output));
  EXPECT_TRUE(
      undamped_output.task_torque.isApprox(damped_output.task_torque, 1.0e-12));
  EXPECT_FALSE(undamped_output.nullspace_torque.isApprox(
      damped_output.nullspace_torque, 1.0e-12));
}
