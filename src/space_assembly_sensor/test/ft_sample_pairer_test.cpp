#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

#include "space_assembly_sensor/ft_sample_pairer.h"

namespace {

namespace sensor = space_assembly_sensor;

using Clock = std::chrono::steady_clock;
using Nanoseconds = std::chrono::nanoseconds;

constexpr std::uint64_t kNsecPerSecond = 1000000000ULL;

ros::Time stampNs(std::uint64_t nanoseconds) {
  ros::Time stamp;
  stamp.sec = static_cast<std::uint32_t>(nanoseconds / kNsecPerSecond);
  stamp.nsec = static_cast<std::uint32_t>(nanoseconds % kNsecPerSecond);
  return stamp;
}

Clock::time_point receiptNs(std::int64_t nanoseconds) {
  return Clock::time_point(Nanoseconds(nanoseconds));
}

space_assembly_msgs::FtWrenchStamped
rawSample(std::uint64_t source_frame_number,
          std::uint64_t stamp_nanoseconds) {
  space_assembly_msgs::FtWrenchStamped sample;
  sample.header.seq = static_cast<std::uint32_t>(source_frame_number);
  sample.header.stamp = stampNs(stamp_nanoseconds);
  sample.header.frame_id = "ft_sensor";
  sample.source_frame_number = source_frame_number;
  sample.wrench.force.x = 1.0;
  sample.wrench.force.y = 2.0;
  sample.wrench.force.z = 3.0;
  sample.wrench.torque.x = 4.0;
  sample.wrench.torque.y = 5.0;
  sample.wrench.torque.z = 6.0;
  return sample;
}

franka_msgs::FrankaState stateSample(std::uint32_t sequence,
                                    std::uint64_t stamp_nanoseconds) {
  franka_msgs::FrankaState sample;
  sample.header.seq = sequence;
  sample.header.stamp = stampNs(stamp_nanoseconds);
  std::fill(sample.O_T_EE.begin(), sample.O_T_EE.end(), 0.0);
  sample.O_T_EE[0] = 1.0;
  sample.O_T_EE[5] = 1.0;
  sample.O_T_EE[10] = 1.0;
  sample.O_T_EE[15] = 1.0;
  return sample;
}

sensor::FtSamplePair sentinelPair() {
  sensor::FtSamplePair pair;
  pair.raw = rawSample(777U, 777U);
  pair.state = stateSample(778U, 778U);
  pair.source_epoch = 779U;
  pair.reset_filter = false;
  pair.source_skew_s = 780.0;
  return pair;
}

void expectSentinel(const sensor::FtSamplePair &pair) {
  EXPECT_EQ(777U, pair.raw.source_frame_number);
  EXPECT_EQ(stampNs(777U), pair.raw.header.stamp);
  EXPECT_EQ(778U, pair.state.header.seq);
  EXPECT_EQ(stampNs(778U), pair.state.header.stamp);
  EXPECT_EQ(779U, pair.source_epoch);
  EXPECT_FALSE(pair.reset_filter);
  EXPECT_DOUBLE_EQ(780.0, pair.source_skew_s);
}

TEST(FtSamplePairerLimits, AcceptsImmutableDefaultsAndExactMaximumQueue) {
  sensor::FtSamplePairer defaults;
  EXPECT_TRUE(defaults.valid());

  sensor::FtPairingLimits maximum_queue;
  maximum_queue.max_state_samples = 256U;
  sensor::FtSamplePairer maximum(maximum_queue);
  EXPECT_TRUE(maximum.valid());
}

TEST(FtSamplePairerLimits, RejectsEveryInvalidLimitTransactionally) {
  std::vector<sensor::FtPairingLimits> invalid;
  sensor::FtPairingLimits limits;

  limits.max_source_skew_s = 0.0;
  invalid.push_back(limits);
  limits = {};
  limits.max_source_skew_s = -0.001;
  invalid.push_back(limits);
  limits = {};
  limits.max_source_skew_s = std::numeric_limits<double>::infinity();
  invalid.push_back(limits);
  limits = {};
  limits.receipt_ttl_s = 0.0;
  invalid.push_back(limits);
  limits = {};
  limits.receipt_ttl_s = -0.001;
  invalid.push_back(limits);
  limits = {};
  limits.receipt_ttl_s = std::numeric_limits<double>::quiet_NaN();
  invalid.push_back(limits);
  limits = {};
  limits.max_future_offset_s = 0.0;
  invalid.push_back(limits);
  limits = {};
  limits.max_future_offset_s = -0.001;
  invalid.push_back(limits);
  limits = {};
  limits.max_future_offset_s = std::numeric_limits<double>::infinity();
  invalid.push_back(limits);
  limits = {};
  limits.max_state_samples = 0U;
  invalid.push_back(limits);
  limits = {};
  limits.max_state_samples = 257U;
  invalid.push_back(limits);

  for (const auto &candidate : invalid) {
    sensor::FtSamplePairer pairer(candidate);
    EXPECT_FALSE(pairer.valid());
    EXPECT_EQ(sensor::FtIngressStatus::kInvalidPairer,
              pairer.addRaw(rawSample(1U, 1U), receiptNs(0)));
    EXPECT_EQ(sensor::FtIngressStatus::kInvalidPairer,
              pairer.addState(stateSample(1U, 1U), receiptNs(0)));
    auto output = sentinelPair();
    EXPECT_EQ(sensor::FtPairStatus::kInvalidPairer,
              pairer.takeNext(stampNs(1U), receiptNs(0), &output));
    expectSentinel(output);
  }
}

TEST(FtSamplePairerTransaction, RejectsNullOutputWithoutConsumingReadyPair) {
  sensor::FtSamplePairer pairer;
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(1U, 100000000U), receiptNs(0)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(1U, 100000000U), receiptNs(0)));

  EXPECT_EQ(sensor::FtPairStatus::kNullOutput,
            pairer.takeNext(stampNs(100000000U), receiptNs(0), nullptr));

  sensor::FtSamplePair output;
  EXPECT_EQ(sensor::FtPairStatus::kReady,
            pairer.takeNext(stampNs(100000000U), receiptNs(0), &output));
  EXPECT_EQ(1U, output.raw.source_frame_number);
}

TEST(FtSamplePairerTransaction, LeavesSentinelUntouchedForNoRawAndWaiting) {
  sensor::FtSamplePairer pairer;
  auto output = sentinelPair();
  EXPECT_EQ(sensor::FtPairStatus::kNoPendingRaw,
            pairer.takeNext(stampNs(100000000U), receiptNs(0), &output));
  expectSentinel(output);

  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(1U, 100000000U), receiptNs(0)));
  EXPECT_EQ(sensor::FtPairStatus::kWaitingForState,
            pairer.takeNext(stampNs(100000000U), receiptNs(0), &output));
  expectSentinel(output);
}

TEST(FtSamplePairerReady, PreservesRawHeaderAndConsumesIdentityOnce) {
  sensor::FtSamplePairer pairer;
  auto raw = rawSample(42U, 100000000U);
  raw.header.seq = 900U;
  raw.header.frame_id = "canonical_sensor";
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(raw, receiptNs(1000000)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(7U, 103000000U), receiptNs(2000000)));

  sensor::FtSamplePair output;
  ASSERT_EQ(sensor::FtPairStatus::kReady,
            pairer.takeNext(stampNs(103000000U), receiptNs(2000000),
                            &output));
  EXPECT_EQ(42U, output.raw.source_frame_number);
  EXPECT_EQ(900U, output.raw.header.seq);
  EXPECT_EQ(stampNs(100000000U), output.raw.header.stamp);
  EXPECT_EQ("canonical_sensor", output.raw.header.frame_id);
  EXPECT_EQ(7U, output.state.header.seq);
  EXPECT_DOUBLE_EQ(0.003, output.source_skew_s);
  EXPECT_GT(output.source_epoch, 0U);
  EXPECT_TRUE(output.reset_filter);

  output = sentinelPair();
  EXPECT_EQ(sensor::FtPairStatus::kNoPendingRaw,
            pairer.takeNext(stampNs(103000000U), receiptNs(2000000),
                            &output));
  expectSentinel(output);
  EXPECT_EQ(sensor::FtIngressStatus::kDuplicate,
            pairer.addRaw(raw, receiptNs(3000000)));
}

TEST(FtSamplePairerReady, ReusesStateForMultipleIncreasingRawSamples) {
  sensor::FtSamplePairer pairer;
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(1U, 100000000U), receiptNs(0)));

  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(1U, 99000000U), receiptNs(1000000)));
  sensor::FtSamplePair first;
  ASSERT_EQ(sensor::FtPairStatus::kReady,
            pairer.takeNext(stampNs(101000000U), receiptNs(1000000), &first));

  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(2U, 101000000U), receiptNs(2000000)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(2U, 120000000U),
                            receiptNs(2000000)));
  sensor::FtSamplePair second;
  ASSERT_EQ(sensor::FtPairStatus::kReady,
            pairer.takeNext(stampNs(120000000U), receiptNs(2000000),
                            &second));
  EXPECT_EQ(1U, first.state.header.seq);
  EXPECT_EQ(1U, second.state.header.seq);
  EXPECT_FALSE(second.reset_filter);
}

TEST(FtSamplePairerNearest, ChoosesMinimumSkewAndNewerStateOnExactTie) {
  sensor::FtSamplePairer pairer;
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(1U, 90000000U), receiptNs(0)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(2U, 110000000U), receiptNs(1000000)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(1U, 100000000U), receiptNs(2000000)));

  sensor::FtSamplePair output;
  ASSERT_EQ(sensor::FtPairStatus::kReady,
            pairer.takeNext(stampNs(110000000U), receiptNs(2000000),
                            &output));
  EXPECT_EQ(2U, output.state.header.seq);
  EXPECT_DOUBLE_EQ(0.01, output.source_skew_s);
}

TEST(FtSamplePairerNearest, InvalidFutureStateDoesNotHideEligibleState) {
  sensor::FtSamplePairer pairer;
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(1U, 90000000U), receiptNs(0)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(2U, 106000000U), receiptNs(1000000)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(1U, 100000000U), receiptNs(2000000)));

  auto output = sentinelPair();
  ASSERT_EQ(sensor::FtPairStatus::kWaitingForState,
            pairer.takeNext(stampNs(100000000U), receiptNs(2000000),
                            &output));
  expectSentinel(output);

  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(3U, 101000000U),
                            receiptNs(3000000)));
  ASSERT_EQ(sensor::FtPairStatus::kReady,
            pairer.takeNext(stampNs(101000000U), receiptNs(3000000),
                            &output));
  EXPECT_EQ(3U, output.state.header.seq);
  EXPECT_DOUBLE_EQ(0.001, output.source_skew_s);
}

TEST(FtSamplePairerWaiting, RawBeforeStateBecomesReadyOnLaterCallback) {
  sensor::FtSamplePairer pairer;
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(1U, 100000000U), receiptNs(0)));
  auto output = sentinelPair();
  EXPECT_EQ(sensor::FtPairStatus::kWaitingForState,
            pairer.takeNext(stampNs(100000000U), receiptNs(1000000),
                            &output));
  expectSentinel(output);

  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(1U, 110000000U), receiptNs(2000000)));
  EXPECT_EQ(sensor::FtPairStatus::kReady,
            pairer.takeNext(stampNs(110000000U), receiptNs(2000000),
                            &output));
}

TEST(FtSamplePairerWaiting,
     OlderCandidateWaitsForWatermarkThenNewerCloserStateWins) {
  sensor::FtSamplePairer pairer;
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(1U, 90000000U), receiptNs(0)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(1U, 100000000U), receiptNs(1000000)));

  auto output = sentinelPair();
  EXPECT_EQ(sensor::FtPairStatus::kWaitingForState,
            pairer.takeNext(stampNs(100000000U), receiptNs(1000000),
                            &output));
  expectSentinel(output);

  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(2U, 101000000U),
                            receiptNs(2000000)));
  ASSERT_EQ(sensor::FtPairStatus::kReady,
            pairer.takeNext(stampNs(101000000U), receiptNs(2000000),
                            &output));
  EXPECT_EQ(2U, output.state.header.seq);
  EXPECT_DOUBLE_EQ(0.001, output.source_skew_s);
}

TEST(FtSamplePairerWaiting,
     WatermarkBeyondRawStillAllowsCloserOlderState) {
  sensor::FtSamplePairer pairer;
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(1U, 99000000U), receiptNs(0)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(1U, 100000000U), receiptNs(1000000)));

  auto output = sentinelPair();
  EXPECT_EQ(sensor::FtPairStatus::kWaitingForState,
            pairer.takeNext(stampNs(100000000U), receiptNs(1000000),
                            &output));
  expectSentinel(output);

  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(2U, 110000000U),
                            receiptNs(2000000)));
  ASSERT_EQ(sensor::FtPairStatus::kReady,
            pairer.takeNext(stampNs(110000000U), receiptNs(2000000),
                            &output));
  EXPECT_EQ(1U, output.state.header.seq);
  EXPECT_DOUBLE_EQ(-0.001, output.source_skew_s);
}

TEST(FtSamplePairerWaiting,
     MissingWatermarkFailsClosedWhenRawReceiptTtlExpires) {
  sensor::FtSamplePairer pairer;
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(1U, 99000000U), receiptNs(0)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(1U, 100000000U), receiptNs(0)));

  auto output = sentinelPair();
  EXPECT_EQ(sensor::FtPairStatus::kWaitingForState,
            pairer.takeNext(stampNs(149000000U), receiptNs(50000000),
                            &output));
  expectSentinel(output);

  EXPECT_EQ(sensor::FtPairStatus::kRawStale,
            pairer.takeNext(stampNs(150000001U), receiptNs(50000001),
                            &output));
  expectSentinel(output);
  EXPECT_EQ(sensor::FtPairStatus::kNoPendingRaw,
            pairer.takeNext(stampNs(150000001U), receiptNs(50000001),
                            &output));
}

TEST(FtSamplePairerWaiting, RetainsRawUntilStateWatermarkExceedsWindow) {
  sensor::FtSamplePairer pairer;
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(1U, 100000000U), receiptNs(0)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(1U, 79000000U), receiptNs(1000000)));
  auto output = sentinelPair();
  EXPECT_EQ(sensor::FtPairStatus::kWaitingForState,
            pairer.takeNext(stampNs(100000000U), receiptNs(1000000),
                            &output));
  expectSentinel(output);

  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(2U, 121000000U), receiptNs(2000000)));
  EXPECT_EQ(sensor::FtPairStatus::kSourceSkewExceeded,
            pairer.takeNext(stampNs(121000000U), receiptNs(2000000),
                            &output));
  expectSentinel(output);
  EXPECT_EQ(sensor::FtPairStatus::kNoPendingRaw,
            pairer.takeNext(stampNs(121000000U), receiptNs(2000000),
                            &output));
}

TEST(FtSamplePairerBoundaries, AcceptsExactTtlSkewAndFutureLimits) {
  sensor::FtSamplePairer pairer;
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(1U, 100000000U), receiptNs(0)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(1U, 120000000U), receiptNs(0)));

  sensor::FtSamplePair output;
  ASSERT_EQ(sensor::FtPairStatus::kReady,
            pairer.takeNext(stampNs(115000000U), receiptNs(50000000),
                            &output));
  EXPECT_EQ(stampNs(120000000U), output.state.header.stamp);
  EXPECT_DOUBLE_EQ(0.02, output.source_skew_s);
}

TEST(FtSamplePairerBoundaries, RejectsRawJustBeyondReceiptTtl) {
  sensor::FtSamplePairer pairer;
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(1U, 100000000U), receiptNs(0)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(1U, 100000000U), receiptNs(50000000)));
  auto output = sentinelPair();
  EXPECT_EQ(sensor::FtPairStatus::kRawStale,
            pairer.takeNext(stampNs(100000000U), receiptNs(50000001),
                            &output));
  expectSentinel(output);
}

TEST(FtSamplePairerBoundaries, RejectsStateJustBeyondReceiptTtl) {
  sensor::FtSamplePairer pairer;
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(1U, 100000000U), receiptNs(0)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(2U, 121000000U), receiptNs(0)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(1U, 100000000U), receiptNs(40000000)));
  auto output = sentinelPair();
  EXPECT_EQ(sensor::FtPairStatus::kStateStale,
            pairer.takeNext(stampNs(121000000U), receiptNs(50000001),
                            &output));
  expectSentinel(output);
}

TEST(FtSamplePairerSourceAge,
     RejectsBackloggedRawDespiteFreshCallbackReceipt) {
  sensor::FtSamplePairer pairer;
  constexpr std::uint64_t kNow = 1000000000U;
  constexpr std::uint64_t kJustStale = kNow - 50000001U;
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(1U, kJustStale), receiptNs(1000000)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(1U, kJustStale), receiptNs(1000000)));

  auto output = sentinelPair();
  EXPECT_EQ(sensor::FtPairStatus::kRawStale,
            pairer.takeNext(stampNs(kNow), receiptNs(1000000), &output));
  expectSentinel(output);
}

TEST(FtSamplePairerSourceAge,
     RejectsBackloggedStateDespiteFreshCallbackReceipt) {
  sensor::FtSamplePairer pairer;
  constexpr std::uint64_t kNow = 1000000000U;
  constexpr std::uint64_t kRawAtBoundary = kNow - 50000000U;
  constexpr std::uint64_t kStateJustStale = kNow - 50000001U;
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(1U, kRawAtBoundary),
                          receiptNs(1000000)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(1U, kStateJustStale),
                            receiptNs(1000000)));

  auto output = sentinelPair();
  EXPECT_EQ(sensor::FtPairStatus::kStateStale,
            pairer.takeNext(stampNs(kNow), receiptNs(1000000), &output));
  expectSentinel(output);
}

TEST(FtSamplePairerSourceAge, AcceptsExactSourceAgeBoundary) {
  sensor::FtSamplePairer pairer;
  constexpr std::uint64_t kNow = 1000000000U;
  constexpr std::uint64_t kAtBoundary = kNow - 50000000U;
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(1U, kAtBoundary), receiptNs(1000000)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(1U, kAtBoundary),
                            receiptNs(1000000)));

  sensor::FtSamplePair output;
  EXPECT_EQ(sensor::FtPairStatus::kReady,
            pairer.takeNext(stampNs(kNow), receiptNs(1000000), &output));
}

TEST(FtSamplePairerSourceAge,
     RejectedRawDoesNotPolluteOrderOrAdvanceEpoch) {
  sensor::FtSamplePairer pairer;
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(1U, 900000000U), receiptNs(0)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(1U, 900000000U), receiptNs(0)));
  sensor::FtSamplePair first;
  ASSERT_EQ(sensor::FtPairStatus::kReady,
            pairer.takeNext(stampNs(900000000U), receiptNs(0), &first));

  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(2U, 949999999U),
                          receiptNs(1000000000)));
  auto output = sentinelPair();
  ASSERT_EQ(sensor::FtPairStatus::kRawStale,
            pairer.takeNext(stampNs(1000000000U), receiptNs(1000000000),
                            &output));
  expectSentinel(output);

  EXPECT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(2U, 1000000000U),
                          receiptNs(1000000001)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(2U, 1000000000U),
                            receiptNs(1000000001)));
  ASSERT_EQ(sensor::FtPairStatus::kReady,
            pairer.takeNext(stampNs(1000000000U), receiptNs(1000000001),
                            &output));
  EXPECT_EQ(first.source_epoch, output.source_epoch);
  EXPECT_TRUE(output.reset_filter);
}

TEST(FtSamplePairerSourceAge,
     RejectedStateDoesNotPolluteOrderOrAdvanceEpoch) {
  sensor::FtSamplePairer pairer;
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(1U, 900000000U), receiptNs(0)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(1U, 900000000U), receiptNs(0)));
  sensor::FtSamplePair first;
  ASSERT_EQ(sensor::FtPairStatus::kReady,
            pairer.takeNext(stampNs(900000000U), receiptNs(0), &first));

  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(2U, 950000000U),
                          receiptNs(1000000000)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(2U, 949999999U),
                            receiptNs(1000000000)));
  auto output = sentinelPair();
  ASSERT_EQ(sensor::FtPairStatus::kStateStale,
            pairer.takeNext(stampNs(1000000000U), receiptNs(1000000000),
                            &output));
  expectSentinel(output);

  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(2U, 950000000U),
                            receiptNs(1000000001)));
  ASSERT_EQ(sensor::FtPairStatus::kReady,
            pairer.takeNext(stampNs(1000000000U), receiptNs(1000000001),
                            &output));
  EXPECT_EQ(first.source_epoch, output.source_epoch);
  EXPECT_TRUE(output.reset_filter);
}

TEST(FtSamplePairerSourceAge, RosRollbackTakesPrecedenceAndClearsEpoch) {
  sensor::FtSamplePairer pairer;
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(1U, 100000000U), receiptNs(0)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(1U, 100000000U), receiptNs(0)));
  sensor::FtSamplePair first;
  ASSERT_EQ(sensor::FtPairStatus::kReady,
            pairer.takeNext(stampNs(100000000U), receiptNs(0), &first));

  auto output = sentinelPair();
  ASSERT_EQ(sensor::FtPairStatus::kNoPendingRaw,
            pairer.takeNext(stampNs(2000000000U), receiptNs(1000000),
                            &output));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(2U, 1000000000U), receiptNs(2000000)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(2U, 1000000000U),
                            receiptNs(2000000)));

  EXPECT_EQ(sensor::FtPairStatus::kRosClockRollback,
            pairer.takeNext(stampNs(1051000000U), receiptNs(2000000),
                            &output));
  expectSentinel(output);
  EXPECT_EQ(sensor::FtPairStatus::kNoPendingRaw,
            pairer.takeNext(stampNs(1051000000U), receiptNs(2000000),
                            &output));

  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(1U, 1051000000U), receiptNs(3000000)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(1U, 1051000000U),
                            receiptNs(3000000)));
  ASSERT_EQ(sensor::FtPairStatus::kReady,
            pairer.takeNext(stampNs(1051000000U), receiptNs(3000000),
                            &output));
  EXPECT_GT(output.source_epoch, first.source_epoch);
  EXPECT_TRUE(output.reset_filter);
}

TEST(FtSamplePairerBoundaries, RejectsSkewJustBeyondLimitAfterWatermark) {
  sensor::FtSamplePairer pairer;
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(1U, 100000000U), receiptNs(0)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(1U, 120000001U), receiptNs(0)));
  auto output = sentinelPair();
  EXPECT_EQ(sensor::FtPairStatus::kSourceSkewExceeded,
            pairer.takeNext(stampNs(120000001U), receiptNs(0), &output));
  expectSentinel(output);
}

TEST(FtSamplePairerBoundaries, AcceptsAndRejectsExactRawFutureBoundary) {
  sensor::FtSamplePairer exact;
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            exact.addRaw(rawSample(1U, 105000000U), receiptNs(0)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            exact.addState(stateSample(1U, 105000000U), receiptNs(0)));
  sensor::FtSamplePair output;
  EXPECT_EQ(sensor::FtPairStatus::kReady,
            exact.takeNext(stampNs(100000000U), receiptNs(0), &output));

  sensor::FtSamplePairer beyond;
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            beyond.addRaw(rawSample(1U, 105000001U), receiptNs(0)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            beyond.addState(stateSample(1U, 105000001U), receiptNs(0)));
  output = sentinelPair();
  EXPECT_EQ(sensor::FtPairStatus::kRawFuture,
            beyond.takeNext(stampNs(100000000U), receiptNs(0), &output));
  expectSentinel(output);
}

TEST(FtSamplePairerBoundaries, RejectsStateJustBeyondFutureBoundary) {
  sensor::FtSamplePairer pairer;
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(1U, 100000000U), receiptNs(0)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(1U, 105000001U), receiptNs(0)));
  auto output = sentinelPair();
  EXPECT_EQ(sensor::FtPairStatus::kStateFuture,
            pairer.takeNext(stampNs(100000000U), receiptNs(0), &output));
  expectSentinel(output);
}

TEST(FtSamplePairerFutureRecovery, RawFutureCannotPoisonNormalSourceOrder) {
  sensor::FtSamplePairer pairer;
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(1U, 105000001U), receiptNs(0)));
  auto output = sentinelPair();
  ASSERT_EQ(sensor::FtPairStatus::kRawFuture,
            pairer.takeNext(stampNs(100000000U), receiptNs(0), &output));
  expectSentinel(output);

  EXPECT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(1U, 101000000U), receiptNs(1000000)));
  EXPECT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(1U, 101000000U), receiptNs(1000000)));
  ASSERT_EQ(sensor::FtPairStatus::kReady,
            pairer.takeNext(stampNs(101000000U), receiptNs(1000000),
                            &output));
  EXPECT_TRUE(output.reset_filter);
}

TEST(FtSamplePairerFutureRecovery,
     IgnoredFutureStateDoesNotPoisonLaterNormalState) {
  sensor::FtSamplePairer pairer;
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(1U, 90000000U), receiptNs(0)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(2U, 106000000U), receiptNs(1000000)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(1U, 100000000U), receiptNs(2000000)));
  auto output = sentinelPair();
  ASSERT_EQ(sensor::FtPairStatus::kWaitingForState,
            pairer.takeNext(stampNs(100000000U), receiptNs(2000000),
                            &output));
  expectSentinel(output);

  EXPECT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(3U, 101000000U), receiptNs(3000000)));
  ASSERT_EQ(sensor::FtPairStatus::kReady,
            pairer.takeNext(stampNs(101000000U), receiptNs(3000000),
                            &output));
  EXPECT_EQ(3U, output.state.header.seq);

  EXPECT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(2U, 101000000U), receiptNs(3000000)));
  ASSERT_EQ(sensor::FtPairStatus::kReady,
            pairer.takeNext(stampNs(101000000U), receiptNs(3000000),
                            &output));
  EXPECT_EQ(3U, output.state.header.seq);
}

TEST(FtSamplePairerFutureRecovery,
     FutureOnlyStateRejectionStartsRecoverableEpoch) {
  sensor::FtSamplePairer pairer;
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(1U, 100000000U), receiptNs(0)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(1U, 105000001U), receiptNs(0)));
  auto output = sentinelPair();
  ASSERT_EQ(sensor::FtPairStatus::kStateFuture,
            pairer.takeNext(stampNs(100000000U), receiptNs(0), &output));
  expectSentinel(output);

  EXPECT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(1U, 101000000U), receiptNs(1000000)));
  EXPECT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(1U, 101000000U), receiptNs(1000000)));
  ASSERT_EQ(sensor::FtPairStatus::kReady,
            pairer.takeNext(stampNs(101000000U), receiptNs(1000000),
                            &output));
  EXPECT_TRUE(output.reset_filter);
}

TEST(FtSamplePairerIngress, LatestValidRawExplicitlyReplacesPendingRaw) {
  sensor::FtSamplePairer pairer;
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(1U, 100000000U), receiptNs(0)));
  EXPECT_EQ(sensor::FtIngressStatus::kReplacedPendingRaw,
            pairer.addRaw(rawSample(2U, 110000000U), receiptNs(1000000)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(1U, 110000000U), receiptNs(1000000)));

  sensor::FtSamplePair output;
  ASSERT_EQ(sensor::FtPairStatus::kReady,
            pairer.takeNext(stampNs(110000000U), receiptNs(1000000),
                            &output));
  EXPECT_EQ(2U, output.raw.source_frame_number);
}

TEST(FtSamplePairerIngress, RejectsDuplicateAndSequenceConflictTransactionally) {
  sensor::FtSamplePairer pairer;
  const auto original = rawSample(7U, 100000000U);
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(original, receiptNs(0)));
  EXPECT_EQ(sensor::FtIngressStatus::kDuplicate,
            pairer.addRaw(original, receiptNs(1000000)));
  EXPECT_EQ(sensor::FtIngressStatus::kSequenceConflict,
            pairer.addRaw(rawSample(7U, 101000000U), receiptNs(2000000)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(1U, 100000000U), receiptNs(2000000)));

  sensor::FtSamplePair output;
  ASSERT_EQ(sensor::FtPairStatus::kReady,
            pairer.takeNext(stampNs(101000000U), receiptNs(2000000),
                            &output));
  EXPECT_EQ(original.header.stamp, output.raw.header.stamp);
}

TEST(FtSamplePairerIngress,
     UsesFullWidthHardwareIdentityAndIgnoresRosHeaderSequence) {
  sensor::FtSamplePairer pairer;
  constexpr std::uint64_t kFirstIdentity = 1U;
  constexpr std::uint64_t kSecondIdentity =
      static_cast<std::uint64_t>(std::numeric_limits<std::uint32_t>::max()) +
      2U;
  auto first = rawSample(kFirstIdentity, 100000000U);
  first.header.seq = 77U;
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(first, receiptNs(0)));

  auto duplicate = first;
  duplicate.header.seq = 3U;
  EXPECT_EQ(sensor::FtIngressStatus::kDuplicate,
            pairer.addRaw(duplicate, receiptNs(1000000)));

  auto conflict = first;
  conflict.header.seq = 88U;
  conflict.header.stamp = stampNs(101000000U);
  EXPECT_EQ(sensor::FtIngressStatus::kSequenceConflict,
            pairer.addRaw(conflict, receiptNs(2000000)));

  // kFirstIdentity and kSecondIdentity have the same low 32 bits. A truncated
  // order key would reject this valid increasing hardware identity.
  auto second = rawSample(kSecondIdentity, 110000000U);
  second.header.seq = 0U;
  EXPECT_EQ(sensor::FtIngressStatus::kReplacedPendingRaw,
            pairer.addRaw(second, receiptNs(3000000)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(1U, 110000000U), receiptNs(3000000)));

  sensor::FtSamplePair output;
  ASSERT_EQ(sensor::FtPairStatus::kReady,
            pairer.takeNext(stampNs(110000000U), receiptNs(3000000),
                            &output));
  EXPECT_EQ(kSecondIdentity, output.raw.source_frame_number);
  EXPECT_EQ(0U, output.raw.header.seq);
}

TEST(FtSamplePairerIngress, RejectsEveryOtherRawOrderingRegression) {
  sensor::FtSamplePairer pairer;
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(10U, 100000000U), receiptNs(0)));
  EXPECT_EQ(sensor::FtIngressStatus::kOutOfOrder,
            pairer.addRaw(rawSample(11U, 99999999U), receiptNs(1000000)));
  EXPECT_EQ(sensor::FtIngressStatus::kOutOfOrder,
            pairer.addRaw(rawSample(9U, 99999999U), receiptNs(2000000)));
  EXPECT_EQ(sensor::FtIngressStatus::kOutOfOrder,
            pairer.addRaw(rawSample(9U, 100000000U), receiptNs(3000000)));
}

TEST(FtSamplePairerIngress, AppliesSameDuplicateAndOrderRulesToState) {
  sensor::FtSamplePairer pairer;
  const auto original = stateSample(10U, 100000000U);
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(original, receiptNs(0)));
  EXPECT_EQ(sensor::FtIngressStatus::kDuplicate,
            pairer.addState(original, receiptNs(1000000)));
  EXPECT_EQ(sensor::FtIngressStatus::kSequenceConflict,
            pairer.addState(stateSample(10U, 101000000U), receiptNs(2000000)));
  EXPECT_EQ(sensor::FtIngressStatus::kOutOfOrder,
            pairer.addState(stateSample(11U, 99999999U), receiptNs(3000000)));
  EXPECT_EQ(sensor::FtIngressStatus::kOutOfOrder,
            pairer.addState(stateSample(9U, 99999999U), receiptNs(4000000)));
}

TEST(FtSamplePairerIngress, RejectsReceiptRegressionWithoutReplacingRaw) {
  sensor::FtSamplePairer pairer;
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(1U, 100000000U), receiptNs(10000000)));
  EXPECT_EQ(sensor::FtIngressStatus::kReceiptRegression,
            pairer.addRaw(rawSample(2U, 110000000U), receiptNs(9999999)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(1U, 100000000U), receiptNs(10000000)));
  EXPECT_EQ(sensor::FtIngressStatus::kReceiptRegression,
            pairer.addState(stateSample(2U, 110000000U), receiptNs(9999999)));

  sensor::FtSamplePair output;
  ASSERT_EQ(sensor::FtPairStatus::kReady,
            pairer.takeNext(stampNs(100000000U), receiptNs(10000000),
                            &output));
  EXPECT_EQ(1U, output.raw.source_frame_number);
  EXPECT_EQ(1U, output.state.header.seq);
}

TEST(FtSamplePairerRestart,
     RawHardwareFrameRollbackWithIncreasingStampStartsEpoch) {
  sensor::FtSamplePairer pairer;
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(10U, 100000000U), receiptNs(0)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(10U, 100000000U), receiptNs(0)));
  sensor::FtSamplePair first;
  ASSERT_EQ(sensor::FtPairStatus::kReady,
            pairer.takeNext(stampNs(100000000U), receiptNs(0), &first));

  EXPECT_EQ(sensor::FtIngressStatus::kSourceRestart,
            pairer.addRaw(rawSample(9U, 110000000U), receiptNs(1000000)));
  auto output = sentinelPair();
  EXPECT_EQ(sensor::FtPairStatus::kWaitingForState,
            pairer.takeNext(stampNs(110000000U), receiptNs(1000000),
                            &output));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(1U, 110000000U), receiptNs(1000000)));
  ASSERT_EQ(sensor::FtPairStatus::kReady,
            pairer.takeNext(stampNs(110000000U), receiptNs(1000000),
                            &output));
  EXPECT_GT(output.source_epoch, first.source_epoch);
  EXPECT_TRUE(output.reset_filter);
}

TEST(FtSamplePairerRestart, StateSequenceRollbackAlsoClearsPendingRaw) {
  sensor::FtSamplePairer pairer;
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(10U, 100000000U), receiptNs(0)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(10U, 100000000U), receiptNs(0)));
  EXPECT_EQ(sensor::FtIngressStatus::kSourceRestart,
            pairer.addState(stateSample(9U, 110000000U), receiptNs(1000000)));

  auto output = sentinelPair();
  EXPECT_EQ(sensor::FtPairStatus::kNoPendingRaw,
            pairer.takeNext(stampNs(110000000U), receiptNs(1000000),
                            &output));
  expectSentinel(output);
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(1U, 110000000U), receiptNs(1000000)));
  ASSERT_EQ(sensor::FtPairStatus::kReady,
            pairer.takeNext(stampNs(110000000U), receiptNs(1000000),
                            &output));
  EXPECT_TRUE(output.reset_filter);
}

TEST(FtSamplePairerRestart, TreatsUint64HardwareWrapAsSafeSourceRestart) {
  sensor::FtSamplePairer pairer;
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(std::numeric_limits<std::uint64_t>::max(),
                                    100000000U),
                          receiptNs(0)));
  EXPECT_EQ(sensor::FtIngressStatus::kSourceRestart,
            pairer.addRaw(rawSample(0U, 110000000U), receiptNs(1000000)));
}

TEST(FtSamplePairerValidation, RejectsZeroAndMalformedStampsTransactionally) {
  sensor::FtSamplePairer pairer;
  auto zero_raw = rawSample(1U, 0U);
  auto zero_state = stateSample(1U, 0U);
  EXPECT_EQ(sensor::FtIngressStatus::kInvalidStamp,
            pairer.addRaw(zero_raw, receiptNs(0)));
  EXPECT_EQ(sensor::FtIngressStatus::kInvalidStamp,
            pairer.addState(zero_state, receiptNs(0)));

  auto malformed_raw = rawSample(1U, 1U);
  malformed_raw.header.stamp.sec = 1U;
  malformed_raw.header.stamp.nsec = 1000000000U;
  auto malformed_state = stateSample(1U, 1U);
  malformed_state.header.stamp.sec = 1U;
  malformed_state.header.stamp.nsec = 1000000000U;
  EXPECT_EQ(sensor::FtIngressStatus::kInvalidStamp,
            pairer.addRaw(malformed_raw, receiptNs(0)));
  EXPECT_EQ(sensor::FtIngressStatus::kInvalidStamp,
            pairer.addState(malformed_state, receiptNs(0)));
}

TEST(FtSamplePairerValidation, RejectsEveryRawAxisNonFinite) {
  for (std::size_t axis = 0; axis < 6U; ++axis) {
    for (double invalid : {std::numeric_limits<double>::quiet_NaN(),
                           std::numeric_limits<double>::infinity(),
                           -std::numeric_limits<double>::infinity()}) {
      sensor::FtSamplePairer pairer;
      auto sample = rawSample(1U, 1U);
      std::array<double *, 6> values{
          &sample.wrench.force.x,  &sample.wrench.force.y,
          &sample.wrench.force.z,  &sample.wrench.torque.x,
          &sample.wrench.torque.y, &sample.wrench.torque.z};
      *values[axis] = invalid;
      EXPECT_EQ(sensor::FtIngressStatus::kNonFinite,
                pairer.addRaw(sample, receiptNs(0)))
          << "axis=" << axis;
    }
  }
}

TEST(FtSamplePairerValidation, RejectsEveryStateTransformElementNonFinite) {
  for (std::size_t element = 0; element < 16U; ++element) {
    for (double invalid : {std::numeric_limits<double>::quiet_NaN(),
                           std::numeric_limits<double>::infinity(),
                           -std::numeric_limits<double>::infinity()}) {
      sensor::FtSamplePairer pairer;
      auto sample = stateSample(1U, 1U);
      sample.O_T_EE[element] = invalid;
      EXPECT_EQ(sensor::FtIngressStatus::kNonFinite,
                pairer.addState(sample, receiptNs(0)))
          << "element=" << element;
    }
  }
}

TEST(FtSamplePairerQueue, EvictsOldestStateAtConfiguredBound) {
  sensor::FtPairingLimits limits;
  limits.max_source_skew_s = 0.005;
  limits.max_state_samples = 2U;
  sensor::FtSamplePairer pairer(limits);
  ASSERT_TRUE(pairer.valid());
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(1U, 80000000U), receiptNs(0)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(2U, 90000000U), receiptNs(0)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(3U, 100000000U), receiptNs(0)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(1U, 80000000U), receiptNs(0)));

  auto output = sentinelPair();
  EXPECT_EQ(sensor::FtPairStatus::kSourceSkewExceeded,
            pairer.takeNext(stampNs(100000000U), receiptNs(0), &output));
  expectSentinel(output);
}

TEST(FtSamplePairerClock, RosRollbackClearsOldDataAndStartsNewEpoch) {
  sensor::FtSamplePairer pairer;
  auto output = sentinelPair();
  EXPECT_EQ(sensor::FtPairStatus::kNoPendingRaw,
            pairer.takeNext(stampNs(200000000U), receiptNs(0), &output));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(1U, 200000000U), receiptNs(1000000)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(1U, 200000000U), receiptNs(1000000)));
  EXPECT_EQ(sensor::FtPairStatus::kRosClockRollback,
            pairer.takeNext(stampNs(100000000U), receiptNs(1000000),
                            &output));
  expectSentinel(output);
  EXPECT_EQ(sensor::FtPairStatus::kNoPendingRaw,
            pairer.takeNext(stampNs(100000000U), receiptNs(1000000),
                            &output));

  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(1U, 100000000U), receiptNs(2000000)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(1U, 100000000U), receiptNs(2000000)));
  ASSERT_EQ(sensor::FtPairStatus::kReady,
            pairer.takeNext(stampNs(100000000U), receiptNs(2000000),
                            &output));
  EXPECT_TRUE(output.reset_filter);
}

TEST(FtSamplePairerClock, EqualRosNowIsNotRollback) {
  sensor::FtSamplePairer pairer;
  auto output = sentinelPair();
  EXPECT_EQ(sensor::FtPairStatus::kNoPendingRaw,
            pairer.takeNext(stampNs(100000000U), receiptNs(0), &output));
  EXPECT_EQ(sensor::FtPairStatus::kNoPendingRaw,
            pairer.takeNext(stampNs(100000000U), receiptNs(0), &output));
}

TEST(FtSamplePairerClock, SteadyRollbackClearsOldData) {
  sensor::FtSamplePairer pairer;
  auto output = sentinelPair();
  EXPECT_EQ(sensor::FtPairStatus::kNoPendingRaw,
            pairer.takeNext(stampNs(100000000U), receiptNs(10000000),
                            &output));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(1U, 100000000U), receiptNs(11000000)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(1U, 100000000U), receiptNs(11000000)));
  EXPECT_EQ(sensor::FtPairStatus::kSteadyClockRegression,
            pairer.takeNext(stampNs(100000000U), receiptNs(9999999),
                            &output));
  expectSentinel(output);
  EXPECT_EQ(sensor::FtPairStatus::kNoPendingRaw,
            pairer.takeNext(stampNs(100000000U), receiptNs(9999999),
                            &output));
}

TEST(FtSamplePairerFilterReset, TracksSuccessfulDeliveryGapNotRawIngress) {
  sensor::FtSamplePairer pairer;
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(1U, 100000000U), receiptNs(0)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(1U, 100000000U), receiptNs(0)));
  sensor::FtSamplePair first;
  ASSERT_EQ(sensor::FtPairStatus::kReady,
            pairer.takeNext(stampNs(100000000U), receiptNs(0), &first));
  EXPECT_TRUE(first.reset_filter);

  for (std::uint32_t sequence = 2U; sequence <= 6U; ++sequence) {
    const auto offset = static_cast<std::uint64_t>(sequence - 1U) * 10000000U;
    const auto status = pairer.addRaw(
        rawSample(sequence, 100000000U + offset),
        receiptNs(static_cast<std::int64_t>(offset)));
    EXPECT_TRUE(status == sensor::FtIngressStatus::kAccepted ||
                status == sensor::FtIngressStatus::kReplacedPendingRaw);
  }
  ASSERT_EQ(sensor::FtIngressStatus::kReplacedPendingRaw,
            pairer.addRaw(rawSample(7U, 160000001U), receiptNs(60000001)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(2U, 160000001U),
                            receiptNs(60000001)));
  sensor::FtSamplePair after_gap;
  ASSERT_EQ(sensor::FtPairStatus::kReady,
            pairer.takeNext(stampNs(160000001U), receiptNs(60000001),
                            &after_gap));
  EXPECT_TRUE(after_gap.reset_filter);
}

TEST(FtSamplePairerFilterReset, ExactDeliveryTtlRemainsContinuous) {
  sensor::FtSamplePairer pairer;
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(1U, 100000000U), receiptNs(0)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(1U, 100000000U), receiptNs(0)));
  sensor::FtSamplePair output;
  ASSERT_EQ(sensor::FtPairStatus::kReady,
            pairer.takeNext(stampNs(100000000U), receiptNs(0), &output));

  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(2U, 150000000U), receiptNs(50000000)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(2U, 150000000U), receiptNs(50000000)));
  ASSERT_EQ(sensor::FtPairStatus::kReady,
            pairer.takeNext(stampNs(150000000U), receiptNs(50000000),
                            &output));
  EXPECT_FALSE(output.reset_filter);
}

TEST(FtSamplePairerFilterReset, ExplicitResetClearsHistoryAndIncrementsEpoch) {
  sensor::FtSamplePairer pairer;
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(8U, 100000000U), receiptNs(0)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(8U, 100000000U), receiptNs(0)));
  sensor::FtSamplePair first;
  ASSERT_EQ(sensor::FtPairStatus::kReady,
            pairer.takeNext(stampNs(100000000U), receiptNs(0), &first));

  pairer.reset();
  ASSERT_TRUE(pairer.valid());
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addState(stateSample(1U, 100000000U), receiptNs(0)));
  ASSERT_EQ(sensor::FtIngressStatus::kAccepted,
            pairer.addRaw(rawSample(1U, 100000000U), receiptNs(0)));
  sensor::FtSamplePair second;
  ASSERT_EQ(sensor::FtPairStatus::kReady,
            pairer.takeNext(stampNs(100000000U), receiptNs(0), &second));
  EXPECT_GT(second.source_epoch, first.source_epoch);
  EXPECT_TRUE(second.reset_filter);
}

}  // namespace

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
