#include <space_assembly_control/torque_safety_guard.h>

#include <gtest/gtest.h>

#include <limits>

#include <space_assembly_common/math_utils.h>

namespace control = space_assembly_control;
namespace common_math = space_assembly_common::math_utils;

namespace {

control::TorqueSafetyLimits testLimits() {
  control::TorqueSafetyLimits limits;
  limits.rate = control::math::Vector7d::Constant(800.0);
  limits.max_period = 0.005;
  limits.rate_period_cap = 0.002;
  return limits;
}

TEST(TorqueSafetyHardLimits, ExposesApprovedImmutableValues) {
  const auto &hard = control::approvedTorqueSafetyHardLimits();

  control::math::Vector7d expected_absolute;
  expected_absolute << 87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0;
  EXPECT_TRUE(hard.absolute.isApprox(expected_absolute));
  EXPECT_TRUE(hard.rate.isApprox(control::math::Vector7d::Constant(1000.0)));
}

TEST(TorqueSafetyGuard, RejectsNonFiniteDesiredTorque) {
  control::TorqueSafetyGuard guard(testLimits());
  ASSERT_TRUE(guard.valid());
  ASSERT_TRUE(guard.initialize(control::math::Vector7d::Zero()));
  control::math::Vector7d desired = control::math::Vector7d::Zero();
  desired[2] = std::numeric_limits<double>::quiet_NaN();

  const auto result = guard.applyNormal(desired, 0.001);

  EXPECT_EQ(result.status, control::TorqueSafetyStatus::kInvalidInput);
  EXPECT_TRUE(result.command.isZero());
}

TEST(TorqueSafetyGuard, ChecksDesiredTorqueBeforePeriod) {
  control::TorqueSafetyGuard guard(testLimits());
  ASSERT_TRUE(guard.initialize(control::math::Vector7d::Zero()));
  control::math::Vector7d desired = control::math::Vector7d::Zero();
  desired[1] = std::numeric_limits<double>::infinity();

  const auto result = guard.applyNormal(desired, 0.0);

  EXPECT_EQ(result.status, control::TorqueSafetyStatus::kInvalidInput);
  EXPECT_TRUE(result.command.isZero());
}

TEST(TorqueSafetyGuard, ProjectsIntoAbsoluteAndSlewIntersection) {
  control::TorqueSafetyGuard guard(testLimits());
  ASSERT_TRUE(guard.initialize(control::math::Vector7d::Zero()));

  const auto result =
      guard.applyNormal(control::math::Vector7d::Constant(100.0), 0.001);

  EXPECT_EQ(result.status, control::TorqueSafetyStatus::kOk);
  EXPECT_TRUE(
      result.command.isApprox(control::math::Vector7d::Constant(0.8)));
  EXPECT_TRUE(result.absolute_saturated);
  EXPECT_TRUE(result.rate_saturated);
}

TEST(TorqueSafetyGuard, DiscardedPreviewDoesNotAdvanceTrustedCommand) {
  control::TorqueSafetyLimits limits = testLimits();
  limits.rate = control::math::Vector7d::Constant(10.0);
  control::TorqueSafetyGuard guard(limits);
  ASSERT_TRUE(guard.initialize(control::math::Vector7d::Zero()));

  control::math::Vector7d positive = control::math::Vector7d::Zero();
  positive[0] = 10.0;
  const auto preview = guard.previewNormal(positive, 0.001);
  ASSERT_TRUE(preview.status == control::TorqueSafetyStatus::kOk);
  EXPECT_DOUBLE_EQ(preview.command[0], 0.01);
  guard.discardNormalPreview();

  control::math::Vector7d negative = control::math::Vector7d::Zero();
  negative[0] = -10.0;
  const auto applied = guard.applyNormal(negative, 0.001);
  ASSERT_TRUE(applied.status == control::TorqueSafetyStatus::kOk);
  EXPECT_DOUBLE_EQ(applied.command[0], -0.01);
}

TEST(TorqueSafetyGuard, ExplicitPreviewCommitAdvancesTrustedCommandOnce) {
  control::TorqueSafetyLimits limits = testLimits();
  limits.rate = control::math::Vector7d::Constant(10.0);
  control::TorqueSafetyGuard guard(limits);
  ASSERT_TRUE(guard.initialize(control::math::Vector7d::Zero()));

  control::math::Vector7d desired = control::math::Vector7d::Zero();
  desired[0] = 10.0;
  const auto first = guard.previewNormal(desired, 0.001);
  ASSERT_TRUE(first.status == control::TorqueSafetyStatus::kOk);
  ASSERT_TRUE(guard.commitNormalPreview());

  const auto second = guard.previewNormal(desired, 0.001);
  ASSERT_TRUE(second.status == control::TorqueSafetyStatus::kOk);
  EXPECT_DOUBLE_EQ(second.command[0], 0.02);
  EXPECT_TRUE(guard.commitNormalPreview());
  EXPECT_FALSE(guard.commitNormalPreview());
}

TEST(TorqueSafetyGuard, FailedPreviewClearsPendingTransaction) {
  control::TorqueSafetyGuard guard(testLimits());
  ASSERT_TRUE(guard.initialize(control::math::Vector7d::Zero()));
  ASSERT_EQ(guard.previewNormal(control::math::Vector7d::Constant(1.0), 0.001)
                .status,
            control::TorqueSafetyStatus::kOk);

  control::math::Vector7d invalid = control::math::Vector7d::Zero();
  invalid[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(guard.previewNormal(invalid, 0.001).status,
            control::TorqueSafetyStatus::kInvalidInput);
  EXPECT_FALSE(guard.commitNormalPreview());

  const auto next =
      guard.applyNormal(control::math::Vector7d::Constant(-1.0), 0.001);
  ASSERT_EQ(next.status, control::TorqueSafetyStatus::kOk);
  EXPECT_TRUE(next.command.isApprox(
      control::math::Vector7d::Constant(-0.8)));
}

TEST(TorqueSafetyGuard, EmergencyPathClearsPendingTransaction) {
  control::TorqueSafetyGuard guard(testLimits());
  ASSERT_TRUE(guard.initialize(control::math::Vector7d::Constant(1.0)));
  ASSERT_EQ(guard.previewNormal(control::math::Vector7d::Constant(2.0), 0.001)
                .status,
            control::TorqueSafetyStatus::kOk);

  const auto emergency = guard.applyEmergencyZero(0.001);
  ASSERT_EQ(emergency.status, control::TorqueSafetyStatus::kOk);
  EXPECT_TRUE(emergency.command.isZero());
  EXPECT_FALSE(guard.commitNormalPreview());
}

TEST(TorqueSafetyGuard, PreviewTransactionApiIsNoexcept) {
  control::TorqueSafetyGuard guard(testLimits());
  const control::math::Vector7d desired = control::math::Vector7d::Zero();

  EXPECT_TRUE(noexcept(guard.previewNormal(desired, 0.001)));
  EXPECT_TRUE(noexcept(guard.commitNormalPreview()));
  EXPECT_TRUE(noexcept(guard.discardNormalPreview()));
}

TEST(TorqueSafetyGuard, AttributesSaturationInAbsoluteThenRateOrder) {
  control::TorqueSafetyGuard guard(testLimits());
  control::math::Vector7d handoff = control::math::Vector7d::Zero();
  handoff[0] = 60.0;
  ASSERT_TRUE(guard.initialize(handoff));
  control::math::Vector7d desired = control::math::Vector7d::Zero();
  desired[0] = 100.0;

  const auto result = guard.applyNormal(desired, 0.001);

  EXPECT_EQ(result.status, control::TorqueSafetyStatus::kOk);
  EXPECT_DOUBLE_EQ(result.command[0], 60.0);
  EXPECT_TRUE(result.absolute_saturated);
  EXPECT_FALSE(result.rate_saturated);
}

TEST(TorqueSafetyGuard, CapsNormalSlewPeriodAtTwoMilliseconds) {
  control::TorqueSafetyGuard guard(testLimits());
  ASSERT_TRUE(guard.initialize(control::math::Vector7d::Zero()));

  const auto result =
      guard.applyNormal(control::math::Vector7d::Constant(100.0), 0.005);

  EXPECT_EQ(result.status, control::TorqueSafetyStatus::kOk);
  EXPECT_TRUE(
      result.command.isApprox(control::math::Vector7d::Constant(1.6)));
}

TEST(TorqueSafetyGuard, RejectsNonPositiveNormalPeriod) {
  control::TorqueSafetyGuard guard(testLimits());
  ASSERT_TRUE(guard.initialize(control::math::Vector7d::Constant(1.0)));

  const auto zero_result =
      guard.applyNormal(control::math::Vector7d::Zero(), 0.0);
  const auto negative_result =
      guard.applyNormal(control::math::Vector7d::Zero(), -0.001);

  EXPECT_EQ(zero_result.status,
            control::TorqueSafetyStatus::kInvalidPeriod);
  EXPECT_EQ(negative_result.status,
            control::TorqueSafetyStatus::kInvalidPeriod);
  EXPECT_TRUE(
      zero_result.command.isApprox(control::math::Vector7d::Constant(1.0)));
  EXPECT_TRUE(negative_result.command.isApprox(
      control::math::Vector7d::Constant(1.0)));
}

TEST(TorqueSafetyGuard, RejectsNonFiniteNormalPeriod) {
  control::TorqueSafetyGuard guard(testLimits());
  ASSERT_TRUE(guard.initialize(control::math::Vector7d::Constant(1.0)));

  const auto nan_result = guard.applyNormal(
      control::math::Vector7d::Zero(),
      std::numeric_limits<double>::quiet_NaN());
  const auto infinity_result = guard.applyNormal(
      control::math::Vector7d::Zero(),
      std::numeric_limits<double>::infinity());

  EXPECT_EQ(nan_result.status, control::TorqueSafetyStatus::kInvalidPeriod);
  EXPECT_EQ(infinity_result.status,
            control::TorqueSafetyStatus::kInvalidPeriod);
  EXPECT_TRUE(
      nan_result.command.isApprox(control::math::Vector7d::Constant(1.0)));
  EXPECT_TRUE(infinity_result.command.isApprox(
      control::math::Vector7d::Constant(1.0)));
}

TEST(TorqueSafetyGuard, RejectsNormalPeriodAboveMaximum) {
  control::TorqueSafetyGuard guard(testLimits());
  ASSERT_TRUE(guard.initialize(control::math::Vector7d::Constant(1.0)));

  const auto result =
      guard.applyNormal(control::math::Vector7d::Zero(), 0.005001);

  EXPECT_EQ(result.status, control::TorqueSafetyStatus::kInvalidPeriod);
  EXPECT_TRUE(
      result.command.isApprox(control::math::Vector7d::Constant(1.0)));
}

TEST(TorqueSafetyGuard, AcceptsHandoffAtHardAbsoluteLimit) {
  control::TorqueSafetyGuard guard(testLimits());

  EXPECT_TRUE(
      guard.initialize(control::approvedTorqueSafetyHardLimits().absolute));
}

TEST(TorqueSafetyGuard, RejectsHandoffOutsideHardAbsoluteLimit) {
  control::TorqueSafetyGuard guard(testLimits());
  auto handoff = control::approvedTorqueSafetyHardLimits().absolute;
  handoff[6] += 0.001;

  EXPECT_FALSE(guard.initialize(handoff));
  EXPECT_EQ(guard.applyEmergencyZero(0.001).status,
            control::TorqueSafetyStatus::kUninitialized);
}

TEST(TorqueSafetyGuard, RejectsNonFiniteHandoff) {
  control::TorqueSafetyGuard guard(testLimits());
  control::math::Vector7d handoff = control::math::Vector7d::Zero();
  handoff[0] = -std::numeric_limits<double>::infinity();

  EXPECT_FALSE(guard.initialize(handoff));
  EXPECT_EQ(guard.applyEmergencyZero(0.001).status,
            control::TorqueSafetyStatus::kUninitialized);
}

TEST(TorqueSafetyGuard, RejectsSoftAbsoluteLimitAboveHardLimit) {
  auto limits = testLimits();
  limits.absolute[4] = 12.001;
  control::TorqueSafetyGuard guard(limits);

  EXPECT_FALSE(guard.valid());
  EXPECT_FALSE(guard.initialize(control::math::Vector7d::Zero()));
  EXPECT_EQ(guard.applyNormal(control::math::Vector7d::Zero(), 0.001).status,
            control::TorqueSafetyStatus::kInvalidConfiguration);
}

TEST(TorqueSafetyGuard, RejectsSoftRateLimitAboveHardLimit) {
  auto limits = testLimits();
  limits.rate[0] = 1000.001;
  control::TorqueSafetyGuard guard(limits);

  EXPECT_FALSE(guard.valid());
  EXPECT_FALSE(guard.initialize(control::math::Vector7d::Zero()));
}

TEST(TorqueSafetyGuard, RejectsNonPositiveAndNonFiniteSoftLimits) {
  auto zero_absolute = testLimits();
  zero_absolute.absolute[0] = 0.0;
  auto negative_rate = testLimits();
  negative_rate.rate[1] = -1.0;
  auto infinite_absolute = testLimits();
  infinite_absolute.absolute[2] =
      std::numeric_limits<double>::infinity();
  auto nan_rate = testLimits();
  nan_rate.rate[3] = std::numeric_limits<double>::quiet_NaN();

  EXPECT_FALSE(control::TorqueSafetyGuard(zero_absolute).valid());
  EXPECT_FALSE(control::TorqueSafetyGuard(negative_rate).valid());
  EXPECT_FALSE(control::TorqueSafetyGuard(infinite_absolute).valid());
  EXPECT_FALSE(control::TorqueSafetyGuard(nan_rate).valid());
}

TEST(TorqueSafetyGuard, RejectsInvalidPeriodConfiguration) {
  auto zero_max_period = testLimits();
  zero_max_period.max_period = 0.0;
  auto excessive_max_period = testLimits();
  excessive_max_period.max_period = 0.005001;
  auto excessive_rate_cap = testLimits();
  excessive_rate_cap.rate_period_cap = 0.002001;
  auto cap_above_max = testLimits();
  cap_above_max.max_period = 0.001;
  cap_above_max.rate_period_cap = 0.001001;
  auto nan_max_period = testLimits();
  nan_max_period.max_period = std::numeric_limits<double>::quiet_NaN();
  auto infinite_rate_cap = testLimits();
  infinite_rate_cap.rate_period_cap =
      std::numeric_limits<double>::infinity();

  EXPECT_FALSE(control::TorqueSafetyGuard(zero_max_period).valid());
  EXPECT_FALSE(control::TorqueSafetyGuard(excessive_max_period).valid());
  EXPECT_FALSE(control::TorqueSafetyGuard(excessive_rate_cap).valid());
  EXPECT_FALSE(control::TorqueSafetyGuard(cap_above_max).valid());
  EXPECT_FALSE(control::TorqueSafetyGuard(nan_max_period).valid());
  EXPECT_FALSE(control::TorqueSafetyGuard(infinite_rate_cap).valid());
}

TEST(TorqueSafetyGuard, RecoversFromHandoffBetweenSoftAndHardLimit) {
  control::TorqueSafetyGuard guard(testLimits());
  control::math::Vector7d handoff = control::math::Vector7d::Zero();
  handoff[0] = 60.5;
  ASSERT_TRUE(guard.initialize(handoff));

  const auto result =
      guard.applyNormal(control::math::Vector7d::Zero(), 0.001);

  EXPECT_EQ(result.status, control::TorqueSafetyStatus::kOk);
  EXPECT_NEAR(result.command[0], 59.7, 1.0e-12);
  EXPECT_FALSE(result.absolute_saturated);
  EXPECT_TRUE(result.rate_saturated);
}

TEST(TorqueSafetyGuard, ReportsEmptyAbsoluteAndSlewIntersection) {
  control::TorqueSafetyGuard guard(testLimits());
  control::math::Vector7d handoff = control::math::Vector7d::Zero();
  handoff[0] = 61.0;
  ASSERT_TRUE(guard.initialize(handoff));

  const auto result =
      guard.applyNormal(control::math::Vector7d::Zero(), 0.001);

  EXPECT_EQ(result.status, control::TorqueSafetyStatus::kEmptyInterval);
  EXPECT_TRUE(result.command.isApprox(handoff));
}

TEST(TorqueSafetyGuard, EmergencyZeroRequiresTrustedCommand) {
  control::TorqueSafetyGuard guard(testLimits());

  const auto result = guard.applyEmergencyZero(0.001);

  EXPECT_EQ(result.status, control::TorqueSafetyStatus::kUninitialized);
  EXPECT_TRUE(result.command.isZero());
}

TEST(TorqueSafetyGuard, NormalModeRequiresTrustedCommand) {
  control::TorqueSafetyGuard guard(testLimits());

  const auto result =
      guard.applyNormal(control::math::Vector7d::Zero(), 0.001);

  EXPECT_EQ(result.status, control::TorqueSafetyStatus::kUninitialized);
  EXPECT_TRUE(result.command.isZero());
}

TEST(TorqueSafetyGuard, EmergencyZeroMovesMonotonicallyWithoutCrossingZero) {
  control::TorqueSafetyGuard guard(testLimits());
  control::math::Vector7d handoff;
  handoff << 3.0, -0.5, 0.2, -3.0, 1.0, -1.0, 0.0;
  ASSERT_TRUE(guard.initialize(handoff));

  const auto first = guard.applyEmergencyZero(0.001);
  const auto second = guard.applyEmergencyZero(0.002);

  control::math::Vector7d expected_first;
  expected_first << 2.0, 0.0, 0.0, -2.0, 0.0, 0.0, 0.0;
  EXPECT_EQ(first.status, control::TorqueSafetyStatus::kOk);
  EXPECT_TRUE(first.command.isApprox(expected_first));
  EXPECT_EQ(second.status, control::TorqueSafetyStatus::kOk);
  EXPECT_TRUE(second.command.isZero());
}

TEST(TorqueSafetyGuard, EmergencyZeroHoldsForInvalidPeriod) {
  control::TorqueSafetyGuard guard(testLimits());
  const control::math::Vector7d handoff =
      control::math::Vector7d::Constant(3.0);
  ASSERT_TRUE(guard.initialize(handoff));

  const auto zero_result = guard.applyEmergencyZero(0.0);
  const auto negative_result = guard.applyEmergencyZero(-0.001);
  const auto nan_result = guard.applyEmergencyZero(
      std::numeric_limits<double>::quiet_NaN());
  const auto infinity_result =
      guard.applyEmergencyZero(std::numeric_limits<double>::infinity());

  EXPECT_EQ(zero_result.status,
            control::TorqueSafetyStatus::kInvalidPeriod);
  EXPECT_EQ(negative_result.status,
            control::TorqueSafetyStatus::kInvalidPeriod);
  EXPECT_EQ(nan_result.status, control::TorqueSafetyStatus::kInvalidPeriod);
  EXPECT_EQ(infinity_result.status,
            control::TorqueSafetyStatus::kInvalidPeriod);
  EXPECT_TRUE(zero_result.command.isApprox(handoff));
  EXPECT_TRUE(negative_result.command.isApprox(handoff));
  EXPECT_TRUE(nan_result.command.isApprox(handoff));
  EXPECT_TRUE(infinity_result.command.isApprox(handoff));
}

TEST(TorqueSafetyGuard, EmergencyZeroCapsDelayedPeriodAtTwoMilliseconds) {
  control::TorqueSafetyGuard guard(testLimits());
  ASSERT_TRUE(guard.initialize(control::math::Vector7d::Constant(3.0)));

  const auto result = guard.applyEmergencyZero(0.010);

  EXPECT_EQ(result.status, control::TorqueSafetyStatus::kOk);
  EXPECT_TRUE(
      result.command.isApprox(control::math::Vector7d::Constant(1.0)));
}

TEST(TorqueSafetyGuard, EmergencyZeroUsesImmutablePeriodCap) {
  auto limits = testLimits();
  limits.rate_period_cap = 0.001;
  control::TorqueSafetyGuard guard(limits);
  ASSERT_TRUE(guard.initialize(control::math::Vector7d::Constant(3.0)));

  const auto result = guard.applyEmergencyZero(0.0015);

  EXPECT_EQ(result.status, control::TorqueSafetyStatus::kOk);
  EXPECT_TRUE(
      result.command.isApprox(control::math::Vector7d::Constant(1.5)));
}

TEST(MathUtils, ClampAbsFiniteClampsFiniteInput) {
  space_assembly_common::lie_group::Vector6d values;
  values << -4.0, -2.0, 0.0, 1.0, 3.0, 5.0;
  const auto limits =
      space_assembly_common::lie_group::Vector6d::Constant(2.0);
  space_assembly_common::lie_group::Vector6d output;

  ASSERT_TRUE(common_math::clampAbsFinite(values, limits, &output));

  space_assembly_common::lie_group::Vector6d expected;
  expected << -2.0, -2.0, 0.0, 1.0, 2.0, 2.0;
  EXPECT_TRUE(output.isApprox(expected));
}

TEST(MathUtils, ClampAbsFiniteRejectsNonFiniteInput) {
  space_assembly_common::lie_group::Vector6d values =
      space_assembly_common::lie_group::Vector6d::Zero();
  values[3] = std::numeric_limits<double>::quiet_NaN();
  const auto limits =
      space_assembly_common::lie_group::Vector6d::Constant(2.0);
  space_assembly_common::lie_group::Vector6d output =
      space_assembly_common::lie_group::Vector6d::Constant(7.0);

  EXPECT_FALSE(common_math::clampAbsFinite(values, limits, &output));
  EXPECT_TRUE(output.isApprox(
      space_assembly_common::lie_group::Vector6d::Constant(7.0)));
}

TEST(MathUtils, ClampAbsFiniteRejectsNonFiniteLimit) {
  const auto values = space_assembly_common::lie_group::Vector6d::Zero();
  space_assembly_common::lie_group::Vector6d limits =
      space_assembly_common::lie_group::Vector6d::Constant(2.0);
  limits[5] = std::numeric_limits<double>::infinity();
  space_assembly_common::lie_group::Vector6d output =
      space_assembly_common::lie_group::Vector6d::Constant(7.0);

  EXPECT_FALSE(common_math::clampAbsFinite(values, limits, &output));
  EXPECT_TRUE(output.isApprox(
      space_assembly_common::lie_group::Vector6d::Constant(7.0)));
}

TEST(MathUtils, ClampAbsFiniteRejectsNegativeLimit) {
  const auto values =
      space_assembly_common::lie_group::Vector6d::Constant(1.0);
  space_assembly_common::lie_group::Vector6d limits =
      space_assembly_common::lie_group::Vector6d::Constant(2.0);
  limits[1] = -0.1;
  space_assembly_common::lie_group::Vector6d output =
      space_assembly_common::lie_group::Vector6d::Constant(7.0);

  EXPECT_FALSE(common_math::clampAbsFinite(values, limits, &output));
  EXPECT_TRUE(output.isApprox(
      space_assembly_common::lie_group::Vector6d::Constant(7.0)));
}

TEST(MathUtils, ClampAbsFiniteClampsZeroLimitToZero) {
  const auto values =
      space_assembly_common::lie_group::Vector6d::Constant(1.0);
  space_assembly_common::lie_group::Vector6d limits =
      space_assembly_common::lie_group::Vector6d::Constant(2.0);
  limits[1] = 0.0;
  space_assembly_common::lie_group::Vector6d output;

  ASSERT_TRUE(common_math::clampAbsFinite(values, limits, &output));
  EXPECT_DOUBLE_EQ(output[1], 0.0);
}

TEST(MathUtils, ClampAbsFiniteRejectsNullOutput) {
  const auto values =
      space_assembly_common::lie_group::Vector6d::Constant(1.0);
  const auto limits =
      space_assembly_common::lie_group::Vector6d::Constant(2.0);

  EXPECT_FALSE(common_math::clampAbsFinite(values, limits, nullptr));
}

}  // namespace

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
