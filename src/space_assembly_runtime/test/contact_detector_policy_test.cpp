#include "space_assembly_runtime/contact_detector_policy.h"

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>

#include <gtest/gtest.h>

namespace runtime = space_assembly_runtime;

namespace {

std::uint64_t secondsToNanoseconds(double seconds) {
  return static_cast<std::uint64_t>(std::llround(seconds * 1.0e9));
}

std::int64_t steadySecondsToNanoseconds(double seconds) {
  return static_cast<std::int64_t>(std::llround(seconds * 1.0e9));
}

runtime::ContactDetectorInput makeInput(
    std::uint64_t source_frame_number, double source_time_s,
    double receipt_steady_time_s, double force_x = 0.0,
    double ros_now_s = std::numeric_limits<double>::quiet_NaN()) {
  runtime::ContactDetectorInput input;
  input.source_frame_number = source_frame_number;
  input.source_time_ns = secondsToNanoseconds(source_time_s);
  input.ros_now_ns = secondsToNanoseconds(
      std::isnan(ros_now_s) ? source_time_s : ros_now_s);
  input.receipt_steady_time_ns =
      steadySecondsToNanoseconds(receipt_steady_time_s);
  input.wrench = {force_x, 0.0, 0.0, 0.0, 0.0, 0.0};
  return input;
}

runtime::ContactDetectorOutput sentinelOutput() {
  runtime::ContactDetectorOutput output;
  output.source_frame_number = std::numeric_limits<std::uint64_t>::max();
  output.source_time_ns = std::numeric_limits<std::uint64_t>::max() - 1U;
  output.in_contact = true;
  output.rising_edge = true;
  output.falling_edge = true;
  output.force_norm = -12.0;
  output.on_threshold = -13.0;
  output.off_threshold = -14.0;
  return output;
}

void expectSentinel(const runtime::ContactDetectorOutput &output) {
  EXPECT_EQ(std::numeric_limits<std::uint64_t>::max(),
            output.source_frame_number);
  EXPECT_EQ(std::numeric_limits<std::uint64_t>::max() - 1U,
            output.source_time_ns);
  EXPECT_TRUE(output.in_contact);
  EXPECT_TRUE(output.rising_edge);
  EXPECT_TRUE(output.falling_edge);
  EXPECT_DOUBLE_EQ(-12.0, output.force_norm);
  EXPECT_DOUBLE_EQ(-13.0, output.on_threshold);
  EXPECT_DOUBLE_EQ(-14.0, output.off_threshold);
}

runtime::ContactDetectorOutput updateReady(
    runtime::ContactDetectorPolicy *policy,
    const runtime::ContactDetectorInput &input,
    runtime::ContactDetectorStatus expected_status =
        runtime::ContactDetectorStatus::kAccepted) {
  runtime::ContactDetectorOutput output = sentinelOutput();
  const runtime::ContactDetectorStatus status = policy->update(input, &output);
  EXPECT_EQ(expected_status, status);
  EXPECT_TRUE(runtime::contactDetectorOutputReady(status));
  return output;
}

void establishContact(runtime::ContactDetectorPolicy *policy,
                      std::uint64_t first_frame = 1U,
                      double first_source_time_s = 10.0,
                      double first_receipt_time_s = 100.0) {
  const auto first = updateReady(
      policy, makeInput(first_frame, first_source_time_s,
                        first_receipt_time_s, 6.0));
  ASSERT_FALSE(first.in_contact);
  const auto second = updateReady(
      policy, makeInput(first_frame + 1U, first_source_time_s + 0.020,
                        first_receipt_time_s + 0.020, 6.0));
  ASSERT_TRUE(second.in_contact);
  ASSERT_TRUE(second.rising_edge);
}

TEST(ContactDetectorPolicy, RejectsInvalidConfigurationTransactionally) {
  const std::array<runtime::ContactDetectorConfig, 15> invalid = {{
      {-1.0, 0.0, 0.02, 0.05},
      {5.0, -1.0, 0.02, 0.05},
      {5.0, 6.0, 0.02, 0.05},
      {5.0, 3.0, -0.01, 0.05},
      {5.0, 3.0, 0.02, -0.01},
      {std::numeric_limits<double>::quiet_NaN(), 3.0, 0.02, 0.05},
      {std::numeric_limits<double>::infinity(), 3.0, 0.02, 0.05},
      {5.0, std::numeric_limits<double>::quiet_NaN(), 0.02, 0.05},
      {5.0, std::numeric_limits<double>::infinity(), 0.02, 0.05},
      {5.0, 3.0, std::numeric_limits<double>::quiet_NaN(), 0.05},
      {5.0, 3.0, std::numeric_limits<double>::infinity(), 0.05},
      {5.0, 3.0, std::numeric_limits<double>::max(), 0.05},
      {5.0, 3.0, 0.02, std::numeric_limits<double>::quiet_NaN()},
      {5.0, 3.0, 0.02, std::numeric_limits<double>::infinity()},
      {5.0, 3.0, 0.02, std::numeric_limits<double>::max()},
  }};

  for (const auto &config : invalid) {
    runtime::ContactDetectorPolicy policy(config);
    EXPECT_FALSE(policy.valid());
    runtime::ContactDetectorOutput output = sentinelOutput();
    EXPECT_EQ(runtime::ContactDetectorStatus::kInvalidPolicy,
              policy.update(makeInput(1U, 1.0, 1.0), &output));
    expectSentinel(output);
  }
}

TEST(ContactDetectorPolicy, ContinuousSamplesDebounceOnAndOff) {
  runtime::ContactDetectorPolicy policy;
  ASSERT_TRUE(policy.valid());

  auto output = updateReady(&policy, makeInput(1U, 10.000, 100.000, 6.0));
  EXPECT_FALSE(output.in_contact);
  EXPECT_FALSE(output.rising_edge);
  EXPECT_FALSE(output.falling_edge);

  output = updateReady(&policy, makeInput(2U, 10.010, 100.010, 6.0));
  EXPECT_FALSE(output.in_contact);
  EXPECT_FALSE(output.rising_edge);

  output = updateReady(&policy, makeInput(3U, 10.020, 100.020, 6.0));
  EXPECT_TRUE(output.in_contact);
  EXPECT_TRUE(output.rising_edge);
  EXPECT_FALSE(output.falling_edge);

  output = updateReady(&policy, makeInput(4U, 10.030, 100.030, 2.0));
  EXPECT_TRUE(output.in_contact);
  EXPECT_FALSE(output.falling_edge);

  output = updateReady(&policy, makeInput(5U, 10.079, 100.079, 2.0));
  EXPECT_TRUE(output.in_contact);
  EXPECT_FALSE(output.falling_edge);

  output = updateReady(&policy, makeInput(6U, 10.080, 100.080, 2.0));
  EXPECT_FALSE(output.in_contact);
  EXPECT_FALSE(output.rising_edge);
  EXPECT_TRUE(output.falling_edge);
}

TEST(ContactDetectorPolicy, ExactSourceGapLimitPreservesCandidate) {
  runtime::ContactDetectorPolicy policy;
  updateReady(&policy, makeInput(1U, 1.0, 10.0, 6.0));

  const auto output =
      updateReady(&policy, makeInput(2U, 1.050, 10.050, 6.0));
  EXPECT_TRUE(output.in_contact);
  EXPECT_TRUE(output.rising_edge);
}

TEST(ContactDetectorPolicy, SourceGapAboveLimitResetsCandidate) {
  runtime::ContactDetectorPolicy policy;
  updateReady(&policy, makeInput(1U, 1.0, 10.0, 6.0));

  auto output = updateReady(
      &policy, makeInput(2U, 1.050000001, 10.050000001, 6.0),
      runtime::ContactDetectorStatus::kSourceGapReset);
  EXPECT_FALSE(output.in_contact);
  EXPECT_FALSE(output.rising_edge);
  EXPECT_FALSE(output.falling_edge);

  output = updateReady(
      &policy, makeInput(3U, 1.070000001, 10.070000001, 6.0));
  EXPECT_TRUE(output.in_contact);
  EXPECT_TRUE(output.rising_edge);
}

TEST(ContactDetectorPolicy, ExactSteadyGapLimitPreservesCandidate) {
  runtime::ContactDetectorConfig config;
  config.on_duration_s = 0.010;
  runtime::ContactDetectorPolicy policy(config);
  updateReady(&policy, makeInput(1U, 1.0, 10.0, 6.0));

  const auto output =
      updateReady(&policy, makeInput(2U, 1.010, 10.050, 6.0));
  EXPECT_TRUE(output.in_contact);
  EXPECT_TRUE(output.rising_edge);
}

TEST(ContactDetectorPolicy, SteadyGapAboveLimitResetsCandidate) {
  runtime::ContactDetectorPolicy policy;
  updateReady(&policy, makeInput(1U, 1.0, 10.0, 6.0));

  const auto output = updateReady(
      &policy, makeInput(2U, 1.010, 10.050000001, 6.0),
      runtime::ContactDetectorStatus::kSteadyGapReset);
  EXPECT_FALSE(output.in_contact);
  EXPECT_FALSE(output.rising_edge);
  EXPECT_FALSE(output.falling_edge);
}

TEST(ContactDetectorPolicy, SourceGapFailsClosedFromEstablishedContact) {
  runtime::ContactDetectorPolicy policy;
  establishContact(&policy);

  const auto output = updateReady(
      &policy, makeInput(3U, 10.070000001, 100.070000001, 6.0),
      runtime::ContactDetectorStatus::kSourceGapReset);
  EXPECT_FALSE(output.in_contact);
  EXPECT_FALSE(output.rising_edge);
  EXPECT_FALSE(output.falling_edge);
}

TEST(ContactDetectorPolicy, SourceFrameRestartFailsClosedWithoutFalseEdge) {
  runtime::ContactDetectorPolicy policy;
  establishContact(&policy, 100U);

  const auto output = updateReady(
      &policy, makeInput(1U, 10.030, 100.030, 6.0),
      runtime::ContactDetectorStatus::kSourceRestartReset);
  EXPECT_FALSE(output.in_contact);
  EXPECT_FALSE(output.rising_edge);
  EXPECT_FALSE(output.falling_edge);
}

TEST(ContactDetectorPolicy, SourceFrameUint64WrapFailsClosed) {
  runtime::ContactDetectorPolicy policy;
  const std::uint64_t maximum = std::numeric_limits<std::uint64_t>::max();
  updateReady(&policy, makeInput(maximum - 1U, 1.000, 10.000, 6.0));
  auto output = updateReady(
      &policy, makeInput(maximum, 1.020, 10.020, 6.0));
  ASSERT_TRUE(output.in_contact);

  output = updateReady(
      &policy, makeInput(0U, 1.030, 10.030, 6.0),
      runtime::ContactDetectorStatus::kSourceRestartReset);
  EXPECT_FALSE(output.in_contact);
  EXPECT_FALSE(output.rising_edge);
  EXPECT_FALSE(output.falling_edge);
}

TEST(ContactDetectorPolicy, RosSourceClockRollbackFailsClosed) {
  runtime::ContactDetectorPolicy policy;
  establishContact(&policy);

  const auto output = updateReady(
      &policy, makeInput(3U, 9.000, 100.030, 6.0),
      runtime::ContactDetectorStatus::kRosClockRollbackReset);
  EXPECT_FALSE(output.in_contact);
  EXPECT_FALSE(output.rising_edge);
  EXPECT_FALSE(output.falling_edge);
}

TEST(ContactDetectorPolicy, SteadyClockRollbackFailsClosed) {
  runtime::ContactDetectorPolicy policy;
  establishContact(&policy);

  const auto output = updateReady(
      &policy, makeInput(3U, 10.030, 99.000, 6.0),
      runtime::ContactDetectorStatus::kSteadyClockRollbackReset);
  EXPECT_FALSE(output.in_contact);
  EXPECT_FALSE(output.rising_edge);
  EXPECT_FALSE(output.falling_edge);
}

TEST(ContactDetectorPolicy, DuplicateIsDroppedAndClearsCandidate) {
  runtime::ContactDetectorPolicy policy;
  const auto first = makeInput(1U, 1.0, 10.0, 6.0);
  updateReady(&policy, first);

  runtime::ContactDetectorOutput output = sentinelOutput();
  EXPECT_EQ(runtime::ContactDetectorStatus::kDuplicate,
            policy.update(first, &output));
  EXPECT_FALSE(runtime::contactDetectorOutputReady(
      runtime::ContactDetectorStatus::kDuplicate));
  expectSentinel(output);

  output = updateReady(&policy, makeInput(2U, 1.030, 10.030, 6.0));
  EXPECT_FALSE(output.in_contact);
  EXPECT_FALSE(output.rising_edge);
}

TEST(ContactDetectorPolicy,
     RepeatedDuplicateCannotReenterAsAValidFirstSample) {
  runtime::ContactDetectorPolicy policy;
  auto duplicate = makeInput(42U, 1.0, 10.0, 6.0);
  updateReady(&policy, duplicate);

  runtime::ContactDetectorOutput output = sentinelOutput();
  duplicate.ros_now_ns += 1000000ULL;
  duplicate.receipt_steady_time_ns += 1000000LL;
  EXPECT_EQ(runtime::ContactDetectorStatus::kDuplicate,
            policy.update(duplicate, &output));
  expectSentinel(output);

  output = sentinelOutput();
  duplicate.ros_now_ns += 1000000ULL;
  duplicate.receipt_steady_time_ns += 1000000LL;
  EXPECT_EQ(runtime::ContactDetectorStatus::kDuplicate,
            policy.update(duplicate, &output));
  expectSentinel(output);
}

TEST(ContactDetectorPolicy,
     RepeatedSequenceConflictCannotReenterAsAValidFirstSample) {
  runtime::ContactDetectorPolicy policy;
  updateReady(&policy, makeInput(42U, 1.0, 10.0, 6.0));
  auto conflict = makeInput(42U, 1.001, 10.001, 6.0);

  runtime::ContactDetectorOutput output = sentinelOutput();
  EXPECT_EQ(runtime::ContactDetectorStatus::kSequenceConflict,
            policy.update(conflict, &output));
  expectSentinel(output);
  policy.invalidate();

  output = sentinelOutput();
  conflict.ros_now_ns += 1000000ULL;
  conflict.receipt_steady_time_ns += 1000000LL;
  EXPECT_EQ(runtime::ContactDetectorStatus::kSequenceConflict,
            policy.update(conflict, &output));
  expectSentinel(output);
}

TEST(ContactDetectorPolicy,
     RepeatedOutOfOrderSampleCannotReenterAsAValidFirstSample) {
  runtime::ContactDetectorPolicy policy;
  updateReady(&policy, makeInput(42U, 2.0, 10.0, 6.0));
  auto out_of_order = makeInput(41U, 1.999, 10.001, 6.0, 2.001);

  runtime::ContactDetectorOutput output = sentinelOutput();
  EXPECT_EQ(runtime::ContactDetectorStatus::kOutOfOrder,
            policy.update(out_of_order, &output));
  expectSentinel(output);
  policy.invalidate();

  output = sentinelOutput();
  out_of_order.ros_now_ns += 1000000ULL;
  out_of_order.receipt_steady_time_ns += 1000000LL;
  EXPECT_EQ(runtime::ContactDetectorStatus::kOutOfOrder,
            policy.update(out_of_order, &output));
  expectSentinel(output);
}

TEST(ContactDetectorPolicy, SequenceConflictAndOutOfOrderAreDropped) {
  {
    runtime::ContactDetectorPolicy policy;
    updateReady(&policy, makeInput(4U, 1.0, 10.0, 6.0));
    runtime::ContactDetectorOutput output = sentinelOutput();
    EXPECT_EQ(runtime::ContactDetectorStatus::kSequenceConflict,
              policy.update(makeInput(4U, 1.001, 10.001, 6.0), &output));
    expectSentinel(output);
  }
  {
    runtime::ContactDetectorPolicy policy;
    updateReady(&policy, makeInput(4U, 1.0, 10.0, 6.0));
    runtime::ContactDetectorOutput output = sentinelOutput();
    EXPECT_EQ(runtime::ContactDetectorStatus::kOutOfOrder,
              policy.update(makeInput(5U, 1.0, 10.001, 6.0), &output));
    expectSentinel(output);
  }
  {
    runtime::ContactDetectorPolicy policy;
    updateReady(&policy, makeInput(10U, 10.0, 100.0, 6.0));
    runtime::ContactDetectorOutput output = sentinelOutput();
    EXPECT_EQ(runtime::ContactDetectorStatus::kOutOfOrder,
              policy.update(makeInput(9U, 9.0, 100.001, 6.0), &output));
    expectSentinel(output);
  }
}

TEST(ContactDetectorPolicy, ZeroSourceStampIsDroppedAndClearsCandidate) {
  runtime::ContactDetectorPolicy policy;
  updateReady(&policy, makeInput(1U, 1.0, 10.0, 6.0));

  runtime::ContactDetectorOutput output = sentinelOutput();
  EXPECT_EQ(runtime::ContactDetectorStatus::kInvalidStamp,
            policy.update(makeInput(2U, 0.0, 10.010, 6.0, 1.010), &output));
  expectSentinel(output);

  output = updateReady(&policy, makeInput(3U, 1.030, 10.030, 6.0));
  EXPECT_FALSE(output.in_contact);
  EXPECT_FALSE(output.rising_edge);
}

TEST(ContactDetectorPolicy, EveryNonFiniteWrenchComponentIsDropped) {
  const std::array<double, 3> invalid_values = {
      std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity(),
      -std::numeric_limits<double>::infinity(),
  };
  for (std::size_t axis = 0U; axis < 6U; ++axis) {
    for (const double invalid_value : invalid_values) {
      SCOPED_TRACE(axis);
      runtime::ContactDetectorPolicy policy;
      auto input = makeInput(1U, 1.0, 10.0, 6.0);
      input.wrench[axis] = invalid_value;
      runtime::ContactDetectorOutput output = sentinelOutput();
      EXPECT_EQ(runtime::ContactDetectorStatus::kNonFiniteInput,
                policy.update(input, &output));
      expectSentinel(output);
    }
  }
}

TEST(ContactDetectorPolicy, DerivedForceNormOverflowIsDroppedAndFailsClosed) {
  runtime::ContactDetectorPolicy policy;
  establishContact(&policy);

  auto input = makeInput(3U, 10.030, 100.030);
  input.wrench[0] = std::numeric_limits<double>::max();
  input.wrench[1] = std::numeric_limits<double>::max();
  runtime::ContactDetectorOutput output = sentinelOutput();
  EXPECT_EQ(runtime::ContactDetectorStatus::kForceNormOverflow,
            policy.update(input, &output));
  expectSentinel(output);

  output = updateReady(&policy, makeInput(4U, 10.040, 100.040, 6.0));
  EXPECT_FALSE(output.in_contact);
  EXPECT_FALSE(output.rising_edge);
  EXPECT_FALSE(output.falling_edge);
}

TEST(ContactDetectorPolicy, HypotAvoidsIntermediateSquareOverflow) {
  runtime::ContactDetectorPolicy policy;
  const double large_finite_force = std::sqrt(std::numeric_limits<double>::max());
  const auto output =
      updateReady(&policy, makeInput(1U, 1.0, 10.0, large_finite_force));
  EXPECT_TRUE(std::isfinite(output.force_norm));
  EXPECT_DOUBLE_EQ(large_finite_force, output.force_norm);
}

TEST(ContactDetectorPolicy, ExactPastAndFutureFreshnessLimitsAreAccepted) {
  {
    runtime::ContactDetectorPolicy policy;
    const auto output =
        updateReady(&policy, makeInput(1U, 10.0, 1.0, 0.0, 10.050));
    EXPECT_FALSE(output.in_contact);
  }
  {
    runtime::ContactDetectorPolicy policy;
    const auto output =
        updateReady(&policy, makeInput(1U, 10.005, 1.0, 0.0, 10.0));
    EXPECT_FALSE(output.in_contact);
  }
}

TEST(ContactDetectorPolicy, StaleAndFutureSamplesAreDropped) {
  {
    runtime::ContactDetectorPolicy policy;
    runtime::ContactDetectorOutput output = sentinelOutput();
    EXPECT_EQ(runtime::ContactDetectorStatus::kStale,
              policy.update(
                  makeInput(1U, 10.0, 1.0, 0.0, 10.050000001), &output));
    expectSentinel(output);
  }
  {
    runtime::ContactDetectorPolicy policy;
    runtime::ContactDetectorOutput output = sentinelOutput();
    EXPECT_EQ(runtime::ContactDetectorStatus::kFuture,
              policy.update(
                  makeInput(1U, 10.005000001, 1.0, 0.0, 10.0), &output));
    expectSentinel(output);
  }
}

TEST(ContactDetectorPolicy, FullWidthSourceIdentityIsPreserved) {
  runtime::ContactDetectorPolicy policy;
  constexpr std::uint64_t kIdentity = 0x100000001ULL;
  const auto output =
      updateReady(&policy, makeInput(kIdentity, 42.0, 100.0, 1.0));
  EXPECT_EQ(kIdentity, output.source_frame_number);
  EXPECT_EQ(secondsToNanoseconds(42.0), output.source_time_ns);
}

TEST(ContactDetectorPolicy, IdentitiesWithSameLow32BitsRemainOrdered) {
  runtime::ContactDetectorPolicy policy;
  updateReady(&policy, makeInput(1U, 1.000, 10.000, 6.0));

  constexpr std::uint64_t kNextIdentity = 0x100000001ULL;
  const auto output =
      updateReady(&policy, makeInput(kNextIdentity, 1.020, 10.020, 6.0));
  EXPECT_EQ(kNextIdentity, output.source_frame_number);
  EXPECT_TRUE(output.in_contact);
  EXPECT_TRUE(output.rising_edge);
}

TEST(ContactDetectorPolicy, NullOutputDoesNotMutatePolicyState) {
  runtime::ContactDetectorPolicy policy;
  const auto first = makeInput(1U, 1.0, 10.0, 6.0);
  EXPECT_EQ(runtime::ContactDetectorStatus::kNullOutput,
            policy.update(first, nullptr));

  const auto output = updateReady(&policy, first);
  EXPECT_FALSE(output.in_contact);
  EXPECT_FALSE(output.rising_edge);
}

TEST(ContactDetectorPolicy, ExplicitInvalidationClearsEstablishedContact) {
  runtime::ContactDetectorPolicy policy;
  establishContact(&policy);

  policy.invalidate();

  const auto output =
      updateReady(&policy, makeInput(3U, 10.030, 100.030, 6.0));
  EXPECT_FALSE(output.in_contact);
  EXPECT_FALSE(output.rising_edge);
  EXPECT_FALSE(output.falling_edge);
}

TEST(ContactDetectorPolicy,
     InvalidationPreservesSourceOrderCursorAgainstReplay) {
  runtime::ContactDetectorPolicy policy;
  const auto sample = makeInput(42U, 10.0, 100.0, 6.0);
  updateReady(&policy, sample);

  policy.invalidate();

  runtime::ContactDetectorOutput output = sentinelOutput();
  EXPECT_EQ(runtime::ContactDetectorStatus::kDuplicate,
            policy.update(sample, &output));
  expectSentinel(output);

  const auto next =
      updateReady(&policy, makeInput(43U, 10.001, 100.001, 6.0));
  EXPECT_FALSE(next.in_contact);
  EXPECT_FALSE(next.rising_edge);
}

TEST(ContactDetectorPolicy,
     PublishInvalidSequenceCannotEraseRejectedIdentityCursor) {
  runtime::ContactDetectorPolicy policy;
  auto sample = makeInput(42U, 10.0, 100.0, 6.0);
  updateReady(&policy, sample);

  runtime::ContactDetectorOutput output = sentinelOutput();
  sample.ros_now_ns += 1000000ULL;
  sample.receipt_steady_time_ns += 1000000LL;
  ASSERT_EQ(runtime::ContactDetectorStatus::kDuplicate,
            policy.update(sample, &output));
  policy.invalidate();

  output = sentinelOutput();
  sample.ros_now_ns += 1000000ULL;
  sample.receipt_steady_time_ns += 1000000LL;
  EXPECT_EQ(runtime::ContactDetectorStatus::kDuplicate,
            policy.update(sample, &output));
  expectSentinel(output);
}

TEST(ContactDetectorPolicy, ExplicitSourceEpochResetClearsOrderCursor) {
  runtime::ContactDetectorPolicy policy;
  const auto sample = makeInput(42U, 10.0, 100.0, 6.0);
  updateReady(&policy, sample);

  policy.resetSourceEpoch();

  const auto output = updateReady(&policy, sample);
  EXPECT_FALSE(output.in_contact);
  EXPECT_FALSE(output.rising_edge);
}

TEST(ContactDetectorPolicy,
     InvalidationStillAllowsRecognizedSourceEpochTransitions) {
  {
    runtime::ContactDetectorPolicy policy;
    updateReady(&policy, makeInput(42U, 10.0, 100.0, 6.0));
    policy.invalidate();
    const auto output = updateReady(
        &policy, makeInput(1U, 10.001, 100.001, 6.0),
        runtime::ContactDetectorStatus::kSourceRestartReset);
    EXPECT_FALSE(output.in_contact);
  }
  {
    runtime::ContactDetectorPolicy policy;
    updateReady(&policy, makeInput(42U, 10.0, 100.0, 6.0));
    policy.invalidate();
    const auto output = updateReady(
        &policy, makeInput(43U, 9.999, 100.001, 6.0, 10.001),
        runtime::ContactDetectorStatus::kRosClockRollbackReset);
    EXPECT_FALSE(output.in_contact);
  }
  {
    runtime::ContactDetectorPolicy policy;
    updateReady(&policy, makeInput(42U, 10.0, 100.0, 6.0));
    policy.invalidate();
    const auto output = updateReady(
        &policy, makeInput(43U, 10.001, 99.999, 6.0),
        runtime::ContactDetectorStatus::kSteadyClockRollbackReset);
    EXPECT_FALSE(output.in_contact);
  }
}

TEST(ContactDetectorPolicy, EpochScaleNanosecondsKeepExactFreshnessBoundary) {
  runtime::ContactDetectorPolicy policy;
  runtime::ContactDetectorInput input;
  input.source_frame_number = 1U;
  input.source_time_ns = 1783872000123456789ULL;
  input.ros_now_ns = input.source_time_ns + 50000000ULL;
  input.receipt_steady_time_ns = 1000000000LL;
  input.wrench = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

  runtime::ContactDetectorOutput output = sentinelOutput();
  EXPECT_EQ(runtime::ContactDetectorStatus::kAccepted,
            policy.update(input, &output));

  runtime::ContactDetectorPolicy stale_policy;
  ++input.ros_now_ns;
  output = sentinelOutput();
  EXPECT_EQ(runtime::ContactDetectorStatus::kStale,
            stale_policy.update(input, &output));
  expectSentinel(output);
}

TEST(ContactStateWatchdog, ExactBoundaryStaysValidAndJustOverExpiresOnce) {
  runtime::ContactStateWatchdog watchdog;
  ASSERT_TRUE(watchdog.observe(1000000000LL));
  EXPECT_FALSE(watchdog.takeExpired(1050000000LL));
  EXPECT_TRUE(watchdog.takeExpired(1050000001LL));
  EXPECT_FALSE(watchdog.takeExpired(2000000000LL));
}

TEST(ContactStateWatchdog, SteadyRollbackExpiresAndRearmStartsANewEpoch) {
  runtime::ContactStateWatchdog watchdog;
  ASSERT_TRUE(watchdog.observe(1000000000LL));
  EXPECT_TRUE(watchdog.takeExpired(999999999LL));

  EXPECT_FALSE(watchdog.observe(-1LL));
  ASSERT_TRUE(watchdog.observe(10LL));
  EXPECT_FALSE(watchdog.takeExpired(50000010LL));
  EXPECT_TRUE(watchdog.takeExpired(50000011LL));
}

}  // namespace

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
