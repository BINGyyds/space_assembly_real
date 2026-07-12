#include "space_assembly_runtime/joint_pose_calibrator_policy.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <thread>

#include <gtest/gtest.h>

namespace calibration = space_assembly_runtime::calibration;

namespace {

calibration::JointPoseCalibrationParameters validParameters() {
  calibration::JointPoseCalibrationParameters parameters;
  parameters.joint_targets.push_back(
      calibration::JointPoseTarget{{0.0, -0.1, 0.2, -0.3, 0.4, 0.5, -0.6}});
  return parameters;
}

calibration::JointPoseTarget validStart() {
  return calibration::JointPoseTarget{{0.0, 0.0, 0.0, -0.5,
                                       0.0, 0.5, 0.0}};
}

calibration::JointPoseTarget validTarget() {
  return validParameters().joint_targets.front();
}

TEST(JointPoseCalibrationParameters, AcceptsFiniteValidConfiguration) {
  EXPECT_EQ(calibration::JointPoseParameterStatus::kValid,
            calibration::validateJointPoseCalibrationParameters(
                validParameters()));
}

TEST(JointPoseCalibrationParameters, RejectsEveryNonFiniteScalarParameter) {
  const double invalid_values[] = {
      std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity(),
      -std::numeric_limits<double>::infinity(),
  };
  for (const double invalid : invalid_values) {
    {
      auto parameters = validParameters();
      parameters.speed_factor = invalid;
      EXPECT_EQ(calibration::JointPoseParameterStatus::kInvalidSpeedFactor,
                calibration::validateJointPoseCalibrationParameters(
                    parameters));
    }
    {
      auto parameters = validParameters();
      parameters.settle_time_s = invalid;
      EXPECT_EQ(calibration::JointPoseParameterStatus::kInvalidSettleTime,
                calibration::validateJointPoseCalibrationParameters(
                    parameters));
    }
    {
      auto parameters = validParameters();
      parameters.sample_rate_hz = invalid;
      EXPECT_EQ(calibration::JointPoseParameterStatus::kInvalidSampleRate,
                calibration::validateJointPoseCalibrationParameters(
                    parameters));
    }
    {
      auto parameters = validParameters();
      parameters.wait_timeout_s = invalid;
      EXPECT_EQ(calibration::JointPoseParameterStatus::kInvalidWaitTimeout,
                calibration::validateJointPoseCalibrationParameters(
                    parameters));
    }
  }
}

TEST(JointPoseCalibrationParameters, RejectsNonFiniteTargetBeforeMotion) {
  const double invalid_values[] = {
      std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity(),
      -std::numeric_limits<double>::infinity(),
  };
  for (std::size_t joint = 0U;
       joint < calibration::kJointPoseJointCount; ++joint) {
    for (const double invalid : invalid_values) {
      auto parameters = validParameters();
      parameters.joint_targets.front()[joint] = invalid;
      EXPECT_EQ(calibration::JointPoseParameterStatus::kNonFiniteJointTarget,
                calibration::validateJointPoseCalibrationParameters(
                    parameters));
    }
  }
}

TEST(JointPoseCalibrationParameters, RejectsInvalidFiniteRanges) {
  {
    auto parameters = validParameters();
    parameters.speed_factor = 0.0;
    EXPECT_EQ(calibration::JointPoseParameterStatus::kInvalidSpeedFactor,
              calibration::validateJointPoseCalibrationParameters(parameters));
  }
  {
    auto parameters = validParameters();
    parameters.speed_factor = 1.0001;
    EXPECT_EQ(calibration::JointPoseParameterStatus::kInvalidSpeedFactor,
              calibration::validateJointPoseCalibrationParameters(parameters));
  }
  {
    auto parameters = validParameters();
    parameters.settle_time_s = -0.001;
    EXPECT_EQ(calibration::JointPoseParameterStatus::kInvalidSettleTime,
              calibration::validateJointPoseCalibrationParameters(parameters));
  }
  {
    auto parameters = validParameters();
    parameters.sample_count = 0;
    EXPECT_EQ(calibration::JointPoseParameterStatus::kInvalidSampleCount,
              calibration::validateJointPoseCalibrationParameters(parameters));
  }
  {
    auto parameters = validParameters();
    parameters.sample_rate_hz = 0.0;
    EXPECT_EQ(calibration::JointPoseParameterStatus::kInvalidSampleRate,
              calibration::validateJointPoseCalibrationParameters(parameters));
  }
  {
    auto parameters = validParameters();
    parameters.wait_timeout_s = 0.0;
    EXPECT_EQ(calibration::JointPoseParameterStatus::kInvalidWaitTimeout,
              calibration::validateJointPoseCalibrationParameters(parameters));
  }
  {
    auto parameters = validParameters();
    parameters.joint_targets.clear();
    EXPECT_EQ(calibration::JointPoseParameterStatus::kNoJointTargets,
              calibration::validateJointPoseCalibrationParameters(parameters));
  }
}

TEST(JointPoseCalibrationParameters, RejectsExtremeFiniteScalarValues) {
  const double maximum = std::numeric_limits<double>::max();
  const double minimum_positive = std::numeric_limits<double>::denorm_min();
  {
    auto parameters = validParameters();
    parameters.speed_factor = maximum;
    EXPECT_EQ(calibration::JointPoseParameterStatus::kInvalidSpeedFactor,
              calibration::validateJointPoseCalibrationParameters(parameters));
  }
  {
    auto parameters = validParameters();
    parameters.speed_factor = minimum_positive;
    EXPECT_EQ(calibration::JointPoseParameterStatus::kInvalidSpeedFactor,
              calibration::validateJointPoseCalibrationParameters(parameters));
  }
  {
    auto parameters = validParameters();
    parameters.settle_time_s = maximum;
    EXPECT_EQ(calibration::JointPoseParameterStatus::kInvalidSettleTime,
              calibration::validateJointPoseCalibrationParameters(parameters));
  }
  {
    auto parameters = validParameters();
    parameters.sample_count = std::numeric_limits<int>::max();
    EXPECT_EQ(calibration::JointPoseParameterStatus::kInvalidSampleCount,
              calibration::validateJointPoseCalibrationParameters(parameters));
  }
  {
    auto parameters = validParameters();
    parameters.sample_rate_hz = maximum;
    EXPECT_EQ(calibration::JointPoseParameterStatus::kInvalidSampleRate,
              calibration::validateJointPoseCalibrationParameters(parameters));
  }
  {
    auto parameters = validParameters();
    parameters.sample_rate_hz = minimum_positive;
    EXPECT_EQ(calibration::JointPoseParameterStatus::kInvalidSampleRate,
              calibration::validateJointPoseCalibrationParameters(parameters));
  }
  {
    auto parameters = validParameters();
    parameters.wait_timeout_s = maximum;
    EXPECT_EQ(calibration::JointPoseParameterStatus::kInvalidWaitTimeout,
              calibration::validateJointPoseCalibrationParameters(parameters));
  }
  {
    auto parameters = validParameters();
    parameters.wait_timeout_s = minimum_positive;
    EXPECT_EQ(calibration::JointPoseParameterStatus::kInvalidWaitTimeout,
              calibration::validateJointPoseCalibrationParameters(parameters));
  }
  for (std::size_t joint = 0U;
       joint < calibration::kJointPoseJointCount; ++joint) {
    for (const double invalid : {maximum, -maximum}) {
      auto parameters = validParameters();
      parameters.joint_targets.front()[joint] = invalid;
      EXPECT_EQ(calibration::JointPoseParameterStatus::kJointTargetOutOfRange,
                calibration::validateJointPoseCalibrationParameters(
                    parameters));
    }
  }
}

TEST(JointPoseCalibrationParameters, AcceptsDeclaredScalarBoundaries) {
  auto parameters = validParameters();
  parameters.speed_factor = calibration::kMinimumJointPoseSpeedFactor;
  parameters.settle_time_s =
      calibration::kMaximumJointPoseSettleTimeSeconds;
  parameters.sample_count = calibration::kMaximumJointPoseSampleCount;
  parameters.sample_rate_hz = calibration::kMaximumJointPoseSampleRateHz;
  parameters.wait_timeout_s =
      calibration::kMaximumJointPoseWaitTimeoutSeconds;
  EXPECT_EQ(calibration::JointPoseParameterStatus::kValid,
            calibration::validateJointPoseCalibrationParameters(parameters));
}

TEST(JointPoseCalibrationParameters, EnforcesPandaLimitsWithOneMilliradianMargin) {
  for (std::size_t joint = 0U;
       joint < calibration::kJointPoseJointCount; ++joint) {
    {
      auto parameters = validParameters();
      parameters.joint_targets.front()[joint] =
          calibration::kPandaJointPositionLowerLimitsRad[joint];
      EXPECT_EQ(calibration::JointPoseParameterStatus::kJointTargetOutOfRange,
                calibration::validateJointPoseCalibrationParameters(
                    parameters));
    }
    {
      auto parameters = validParameters();
      parameters.joint_targets.front()[joint] =
          calibration::kPandaJointPositionUpperLimitsRad[joint];
      EXPECT_EQ(calibration::JointPoseParameterStatus::kJointTargetOutOfRange,
                calibration::validateJointPoseCalibrationParameters(
                    parameters));
    }
    {
      auto parameters = validParameters();
      parameters.joint_targets.front()[joint] =
          calibration::kPandaJointPositionLowerLimitsRad[joint] +
          calibration::kPandaJointTargetLimitMarginRad;
      EXPECT_EQ(calibration::JointPoseParameterStatus::kValid,
                calibration::validateJointPoseCalibrationParameters(
                    parameters));
    }
    {
      auto parameters = validParameters();
      parameters.joint_targets.front()[joint] =
          calibration::kPandaJointPositionUpperLimitsRad[joint] -
          calibration::kPandaJointTargetLimitMarginRad;
      EXPECT_EQ(calibration::JointPoseParameterStatus::kValid,
                calibration::validateJointPoseCalibrationParameters(
                    parameters));
    }
  }
}

TEST(JointPoseCalibrationParameters, RawFrameMustMatchCanonicalSensorFrame) {
  EXPECT_TRUE(calibration::rawWrenchFrameMatches("ft_sensor", "ft_sensor"));
  EXPECT_FALSE(calibration::rawWrenchFrameMatches("ft_sensor", ""));
  EXPECT_FALSE(calibration::rawWrenchFrameMatches("ft_sensor", "/ft_sensor"));
  EXPECT_FALSE(calibration::rawWrenchFrameMatches("ft_sensor", "attachment"));
  EXPECT_FALSE(calibration::rawWrenchFrameMatches("", ""));
}

TEST(JointMotionPolicy, PlansAndAdvancesFiniteQuinticMotion) {
  calibration::JointMotionPlan plan;
  EXPECT_EQ(calibration::JointMotionStatus::kValid,
            calibration::makeJointMotionPlan(validStart(), validTarget(), 0.1,
                                             &plan));
  EXPECT_TRUE(std::isfinite(plan.max_delta_rad));
  EXPECT_TRUE(std::isfinite(plan.max_velocity_rad_per_second));
  EXPECT_TRUE(std::isfinite(plan.motion_duration_s));
  EXPECT_GT(plan.motion_duration_s, 0.0);
  EXPECT_LE(calibration::kQuinticMaximumSlope * plan.max_delta_rad /
                plan.motion_duration_s,
            plan.max_velocity_rad_per_second);

  calibration::JointMotionStep step;
  EXPECT_EQ(calibration::JointMotionStatus::kValid,
            calibration::advanceJointMotion(plan, 0.0, 0.001, &step));
  EXPECT_DOUBLE_EQ(0.001, step.elapsed_time_s);
  EXPECT_TRUE(std::isfinite(step.phase));
  EXPECT_TRUE(std::isfinite(step.ratio));
  for (const double command : step.command) {
    EXPECT_TRUE(std::isfinite(command));
  }

  EXPECT_EQ(calibration::JointMotionStatus::kValid,
            calibration::advanceJointMotion(
                plan, plan.motion_duration_s, 0.001, &step));
  EXPECT_DOUBLE_EQ(plan.motion_duration_s, step.elapsed_time_s);
  EXPECT_DOUBLE_EQ(1.0, step.phase);
  EXPECT_DOUBLE_EQ(1.0, step.ratio);
  EXPECT_EQ(calibration::JointMotionStatus::kValid,
            calibration::advanceJointMotion(
                plan, step.elapsed_time_s, 0.001, &step));
}

TEST(JointMotionPolicy, RejectsUnsafeRobotStateTargetAndSpeedTransactionally) {
  calibration::JointMotionPlan sentinel;
  sentinel.motion_duration_s = -123.0;
  for (std::size_t joint = 0U;
       joint < calibration::kJointPoseJointCount; ++joint) {
    for (const double invalid : {
             std::numeric_limits<double>::quiet_NaN(),
             std::numeric_limits<double>::infinity(),
             std::numeric_limits<double>::max(),
         }) {
      auto start = validStart();
      start[joint] = invalid;
      EXPECT_EQ(calibration::JointMotionStatus::kInvalidStart,
                calibration::makeJointMotionPlan(start, validTarget(), 0.1,
                                                 &sentinel));
      EXPECT_DOUBLE_EQ(-123.0, sentinel.motion_duration_s);
    }
  }
  {
    auto target = validTarget();
    target[0] = calibration::kPandaJointPositionUpperLimitsRad[0];
    EXPECT_EQ(calibration::JointMotionStatus::kInvalidTarget,
              calibration::makeJointMotionPlan(validStart(), target, 0.1,
                                               &sentinel));
  }
  EXPECT_EQ(calibration::JointMotionStatus::kInvalidSpeedFactor,
            calibration::makeJointMotionPlan(
                validStart(), validTarget(),
                std::numeric_limits<double>::max(), &sentinel));
  EXPECT_EQ(calibration::JointMotionStatus::kNullOutput,
            calibration::makeJointMotionPlan(validStart(), validTarget(), 0.1,
                                             nullptr));
}

TEST(JointMotionPolicy, RejectsExtremeFiniteAndNonFiniteControlStepInputs) {
  calibration::JointMotionPlan plan;
  ASSERT_EQ(calibration::JointMotionStatus::kValid,
            calibration::makeJointMotionPlan(validStart(), validTarget(), 0.1,
                                             &plan));
  calibration::JointMotionStep sentinel;
  sentinel.elapsed_time_s = -321.0;
  const double invalid_periods[] = {
      -0.001,
      std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::max(),
  };
  for (const double period : invalid_periods) {
    EXPECT_EQ(calibration::JointMotionStatus::kInvalidControlPeriod,
              calibration::advanceJointMotion(plan, 0.0, period, &sentinel));
    EXPECT_DOUBLE_EQ(-321.0, sentinel.elapsed_time_s);
  }
  EXPECT_EQ(calibration::JointMotionStatus::kInvalidElapsedTime,
            calibration::advanceJointMotion(
                plan, std::numeric_limits<double>::max(), 0.001, &sentinel));
  EXPECT_EQ(calibration::JointMotionStatus::kNullOutput,
            calibration::advanceJointMotion(plan, 0.0, 0.001, nullptr));
}

TEST(JointMotionPolicy, RejectsCorruptedDerivedPlanValues) {
  calibration::JointMotionPlan plan;
  ASSERT_EQ(calibration::JointMotionStatus::kValid,
            calibration::makeJointMotionPlan(validStart(), validTarget(), 0.1,
                                             &plan));
  calibration::JointMotionStep output;
  {
    auto corrupted = plan;
    corrupted.max_delta_rad = std::numeric_limits<double>::max();
    EXPECT_EQ(calibration::JointMotionStatus::kInvalidMaxDelta,
              calibration::advanceJointMotion(corrupted, 0.0, 0.001,
                                              &output));
  }
  {
    auto corrupted = plan;
    corrupted.max_velocity_rad_per_second =
        std::numeric_limits<double>::max();
    EXPECT_EQ(calibration::JointMotionStatus::kInvalidMaxVelocity,
              calibration::advanceJointMotion(corrupted, 0.0, 0.001,
                                              &output));
  }
  {
    auto corrupted = plan;
    corrupted.motion_duration_s = std::numeric_limits<double>::max();
    EXPECT_EQ(calibration::JointMotionStatus::kInvalidMotionDuration,
              calibration::advanceJointMotion(corrupted, 0.0, 0.001,
                                              &output));
  }
}

TEST(SourceSampleOrderPolicy, AcceptsFullWidthIncreasingIdentityAndStamp) {
  calibration::SourceSampleOrderPolicy policy;
  EXPECT_EQ(calibration::SourceSampleOrderStatus::kAcceptedFirst,
            policy.update(1U, 100U, 1000));
  constexpr std::uint64_t kSameLow32Bits = 0x100000001ULL;
  EXPECT_EQ(calibration::SourceSampleOrderStatus::kAcceptedIncreasing,
            policy.update(kSameLow32Bits, 101U, 1001));
  EXPECT_EQ(1U, policy.epoch());
}

TEST(SourceSampleOrderPolicy, ClassifiesDuplicateWithoutLosingBaseline) {
  calibration::SourceSampleOrderPolicy policy;
  EXPECT_TRUE(
      calibration::sourceSampleAccepted(policy.update(10U, 100U, 1000)));
  EXPECT_EQ(calibration::SourceSampleOrderStatus::kDuplicate,
            policy.update(10U, 100U, 1001));
  EXPECT_TRUE(
      calibration::sourceSampleAccepted(policy.update(11U, 101U, 1002)));
  EXPECT_EQ(1U, policy.epoch());
}

TEST(SourceSampleOrderPolicy, SequenceConflictFailsClosedThenRecovers) {
  calibration::SourceSampleOrderPolicy policy;
  EXPECT_TRUE(
      calibration::sourceSampleAccepted(policy.update(10U, 100U, 1000)));
  EXPECT_EQ(calibration::SourceSampleOrderStatus::kSequenceConflict,
            policy.update(10U, 101U, 1001));
  EXPECT_EQ(2U, policy.epoch());
  EXPECT_EQ(calibration::SourceSampleOrderStatus::kAcceptedFirst,
            policy.update(11U, 102U, 1002));
}

TEST(SourceSampleOrderPolicy, OutOfOrderFailsClosedThenRecovers) {
  calibration::SourceSampleOrderPolicy policy;
  EXPECT_TRUE(
      calibration::sourceSampleAccepted(policy.update(10U, 100U, 1000)));
  EXPECT_EQ(calibration::SourceSampleOrderStatus::kOutOfOrderReset,
            policy.update(9U, 99U, 1001));
  EXPECT_EQ(2U, policy.epoch());
  EXPECT_EQ(calibration::SourceSampleOrderStatus::kAcceptedFirst,
            policy.update(11U, 101U, 1002));
}

TEST(SourceSampleOrderPolicy, FrameRestartAndUint64WrapStartNewEpoch) {
  calibration::SourceSampleOrderPolicy policy;
  const std::uint64_t maximum = std::numeric_limits<std::uint64_t>::max();
  EXPECT_TRUE(
      calibration::sourceSampleAccepted(policy.update(maximum, 100U, 1000)));
  EXPECT_EQ(calibration::SourceSampleOrderStatus::kSourceRestart,
            policy.update(0U, 101U, 1001));
  EXPECT_EQ(2U, policy.epoch());
  EXPECT_TRUE(
      calibration::sourceSampleAccepted(policy.update(1U, 102U, 1002)));
}

TEST(SourceSampleOrderPolicy, RosStampRollbackStartsNewEpochAndRecovers) {
  calibration::SourceSampleOrderPolicy policy;
  EXPECT_TRUE(
      calibration::sourceSampleAccepted(policy.update(10U, 100U, 1000)));
  EXPECT_EQ(calibration::SourceSampleOrderStatus::kRosStampRollback,
            policy.update(11U, 50U, 1001));
  EXPECT_EQ(2U, policy.epoch());
  EXPECT_EQ(calibration::SourceSampleOrderStatus::kAcceptedIncreasing,
            policy.update(12U, 51U, 1002));
}

TEST(SourceSampleOrderPolicy, EqualStampWithDifferentFrameFailsClosed) {
  calibration::SourceSampleOrderPolicy policy;
  EXPECT_TRUE(
      calibration::sourceSampleAccepted(policy.update(10U, 100U, 1000)));
  EXPECT_EQ(calibration::SourceSampleOrderStatus::kOutOfOrderReset,
            policy.update(11U, 100U, 1001));
  EXPECT_EQ(calibration::SourceSampleOrderStatus::kAcceptedFirst,
            policy.update(12U, 101U, 1002));
}

TEST(SourceSampleOrderPolicy, ExactFiftyMillisecondGapsStayContinuous) {
  calibration::SourceSampleOrderPolicy source_gap_policy;
  EXPECT_TRUE(calibration::sourceSampleAccepted(
      source_gap_policy.update(1U, 1000000000ULL, 1000000000LL)));
  EXPECT_EQ(calibration::SourceSampleOrderStatus::kAcceptedIncreasing,
            source_gap_policy.update(
                2U,
                1000000000ULL +
                    calibration::kJointPoseSourceGapLimitNanoseconds,
                1000000001LL));
  EXPECT_EQ(1U, source_gap_policy.epoch());

  calibration::SourceSampleOrderPolicy steady_gap_policy;
  EXPECT_TRUE(calibration::sourceSampleAccepted(
      steady_gap_policy.update(1U, 1000000000ULL, 1000000000LL)));
  EXPECT_EQ(calibration::SourceSampleOrderStatus::kAcceptedIncreasing,
            steady_gap_policy.update(
                2U, 1000000001ULL,
                1000000000LL +
                    calibration::kJointPoseSteadyGapLimitNanoseconds));
  EXPECT_EQ(1U, steady_gap_policy.epoch());
}

TEST(SourceSampleOrderPolicy,
     SameIdentityAndStampRemainDuplicateAfterSourceGapEpoch) {
  calibration::SourceSampleOrderPolicy policy;
  ASSERT_TRUE(calibration::sourceSampleAccepted(
      policy.update(1U, 1000000000ULL, 1000000000LL)));
  const std::uint64_t restarted_stamp =
      1000000000ULL + calibration::kJointPoseSourceGapLimitNanoseconds + 1U;
  ASSERT_EQ(calibration::SourceSampleOrderStatus::kSourceGapReset,
            policy.update(2U, restarted_stamp, 1000000001LL));

  EXPECT_EQ(calibration::SourceSampleOrderStatus::kDuplicate,
            policy.update(2U, restarted_stamp, 1000000002LL));
  EXPECT_EQ(2U, policy.epoch());
}

TEST(SourceSampleOrderPolicy,
     SameIdentityDifferentStampConflictTakesPriorityOverSourceGap) {
  calibration::SourceSampleOrderPolicy policy;
  ASSERT_TRUE(calibration::sourceSampleAccepted(
      policy.update(7U, 1000000000ULL, 1000000000LL)));

  EXPECT_EQ(
      calibration::SourceSampleOrderStatus::kSequenceConflict,
      policy.update(
          7U,
          1000000000ULL +
              calibration::kJointPoseSourceGapLimitNanoseconds + 1U,
          1000000001LL));
  EXPECT_EQ(2U, policy.epoch());
}

TEST(SourceSampleOrderPolicy,
     DifferentIdentitySameStampRemainsOutOfOrderAfterSourceGapEpoch) {
  calibration::SourceSampleOrderPolicy policy;
  ASSERT_TRUE(calibration::sourceSampleAccepted(
      policy.update(1U, 1000000000ULL, 1000000000LL)));
  const std::uint64_t restarted_stamp =
      1000000000ULL + calibration::kJointPoseSourceGapLimitNanoseconds + 1U;
  ASSERT_EQ(calibration::SourceSampleOrderStatus::kSourceGapReset,
            policy.update(2U, restarted_stamp, 1000000001LL));

  EXPECT_EQ(calibration::SourceSampleOrderStatus::kOutOfOrderReset,
            policy.update(3U, restarted_stamp, 1000000002LL));
  EXPECT_EQ(3U, policy.epoch());
}

TEST(SourceSampleOrderPolicy,
     SameIdentityAndStampDuplicateTakesPriorityOverSteadyGap) {
  calibration::SourceSampleOrderPolicy policy;
  ASSERT_TRUE(calibration::sourceSampleAccepted(
      policy.update(7U, 1000000000ULL, 1000000000LL)));

  EXPECT_EQ(
      calibration::SourceSampleOrderStatus::kDuplicate,
      policy.update(
          7U, 1000000000ULL,
          1000000000LL +
              calibration::kJointPoseSteadyGapLimitNanoseconds + 1LL));
  EXPECT_EQ(1U, policy.epoch());
}

TEST(SourceSampleOrderPolicy,
     SameIdentityDifferentStampConflictTakesPriorityOverSteadyGap) {
  calibration::SourceSampleOrderPolicy policy;
  ASSERT_TRUE(calibration::sourceSampleAccepted(
      policy.update(7U, 1000000000ULL, 1000000000LL)));

  EXPECT_EQ(
      calibration::SourceSampleOrderStatus::kSequenceConflict,
      policy.update(
          7U, 1000000001ULL,
          1000000000LL +
              calibration::kJointPoseSteadyGapLimitNanoseconds + 1LL));
  EXPECT_EQ(2U, policy.epoch());
}

TEST(SourceSampleOrderPolicy,
     DifferentIdentitySameStampOutOfOrderTakesPriorityOverSteadyGap) {
  calibration::SourceSampleOrderPolicy policy;
  ASSERT_TRUE(calibration::sourceSampleAccepted(
      policy.update(7U, 1000000000ULL, 1000000000LL)));

  EXPECT_EQ(
      calibration::SourceSampleOrderStatus::kOutOfOrderReset,
      policy.update(
          8U, 1000000000ULL,
          1000000000LL +
              calibration::kJointPoseSteadyGapLimitNanoseconds + 1LL));
  EXPECT_EQ(2U, policy.epoch());
}

TEST(SourceSampleOrderPolicy, SourceGapAboveLimitAcceptsCurrentInNewEpoch) {
  calibration::SourceSampleOrderPolicy policy;
  EXPECT_TRUE(calibration::sourceSampleAccepted(
      policy.update(1U, 1000000000ULL, 1000000000LL)));
  EXPECT_EQ(calibration::SourceSampleOrderStatus::kSourceGapReset,
            policy.update(
                2U,
                1000000000ULL +
                    calibration::kJointPoseSourceGapLimitNanoseconds + 1U,
                1000000001LL));
  EXPECT_EQ(2U, policy.epoch());
  EXPECT_EQ(calibration::SourceSampleOrderStatus::kAcceptedIncreasing,
            policy.update(
                3U,
                1000000000ULL +
                    calibration::kJointPoseSourceGapLimitNanoseconds + 2U,
                1000000002LL));
}

TEST(SourceSampleOrderPolicy, SteadyGapAboveLimitAcceptsCurrentInNewEpoch) {
  calibration::SourceSampleOrderPolicy policy;
  EXPECT_TRUE(calibration::sourceSampleAccepted(
      policy.update(1U, 1000000000ULL, 1000000000LL)));
  EXPECT_EQ(calibration::SourceSampleOrderStatus::kSteadyGapReset,
            policy.update(
                2U, 1000000001ULL,
                1000000000LL +
                    calibration::kJointPoseSteadyGapLimitNanoseconds + 1LL));
  EXPECT_EQ(2U, policy.epoch());
  EXPECT_EQ(calibration::SourceSampleOrderStatus::kAcceptedIncreasing,
            policy.update(
                3U, 1000000002ULL,
                1000000000LL +
                    calibration::kJointPoseSteadyGapLimitNanoseconds + 2LL));
}

TEST(SourceSampleOrderPolicy, SteadyRollbackAcceptsCurrentInNewEpoch) {
  calibration::SourceSampleOrderPolicy policy;
  EXPECT_TRUE(calibration::sourceSampleAccepted(
      policy.update(1U, 1000000000ULL, 1000000000LL)));
  EXPECT_EQ(calibration::SourceSampleOrderStatus::kSteadyClockRollbackReset,
            policy.update(2U, 1000000001ULL, 999999999LL));
  EXPECT_EQ(2U, policy.epoch());
  EXPECT_EQ(calibration::SourceSampleOrderStatus::kAcceptedIncreasing,
            policy.update(3U, 1000000002ULL, 1000000000LL));
}

TEST(ControlThreadGuard, NormalPathRequestsFinishAndJoins) {
  std::atomic_bool finish{false};
  std::atomic_bool observed_finish{false};
  std::thread control_thread([&]() {
    while (!finish.load(std::memory_order_acquire)) {
      std::this_thread::yield();
    }
    observed_finish.store(true, std::memory_order_release);
  });
  {
    calibration::ControlThreadGuard guard(finish, control_thread);
    guard.finishAndJoin();
    EXPECT_FALSE(control_thread.joinable());
  }
  EXPECT_TRUE(observed_finish.load(std::memory_order_acquire));
}

TEST(ControlThreadGuard, ExceptionPathRequestsFinishAndJoinsDuringUnwind) {
  std::atomic_bool finish{false};
  std::atomic_bool observed_finish{false};
  std::thread control_thread([&]() {
    while (!finish.load(std::memory_order_acquire)) {
      std::this_thread::yield();
    }
    observed_finish.store(true, std::memory_order_release);
  });

  EXPECT_THROW(
      [&]() {
        calibration::ControlThreadGuard guard(finish, control_thread);
        throw std::runtime_error("synthetic early exit");
      }(),
      std::runtime_error);
  EXPECT_FALSE(control_thread.joinable());
  EXPECT_TRUE(observed_finish.load(std::memory_order_acquire));
}

}  // namespace

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
