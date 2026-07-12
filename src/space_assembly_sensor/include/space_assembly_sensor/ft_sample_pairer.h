#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>

#include <franka_msgs/FrankaState.h>
#include <ros/time.h>
#include <space_assembly_msgs/FtWrenchStamped.h>

namespace space_assembly_sensor {

struct FtPairingLimits {
  double max_source_skew_s = 0.020;
  double receipt_ttl_s = 0.050;
  double max_future_offset_s = 0.005;
  std::size_t max_state_samples = 256U;
};

enum class FtIngressStatus : std::uint8_t {
  kAccepted = 0,
  kReplacedPendingRaw,
  kSourceRestart,
  kInvalidPairer,
  kInvalidStamp,
  kNonFinite,
  kDuplicate,
  kSequenceConflict,
  kOutOfOrder,
  kReceiptRegression,
  kGenerationOverflow,
};

enum class FtPairStatus : std::uint8_t {
  kReady = 0,
  kNoPendingRaw,
  kWaitingForState,
  kInvalidPairer,
  kNullOutput,
  kRawStale,
  kStateStale,
  kSourceSkewExceeded,
  kRawFuture,
  kStateFuture,
  kRosClockRollback,
  kSteadyClockRegression,
  kGenerationOverflow,
};

struct FtSamplePair {
  space_assembly_msgs::FtWrenchStamped raw;
  franka_msgs::FrankaState state;
  std::uint64_t source_epoch = 0U;
  bool reset_filter = true;
  double source_skew_s = 0.0;
};

class FtSamplePairer {
 public:
  explicit FtSamplePairer(FtPairingLimits limits = {});

  bool valid() const noexcept;

  FtIngressStatus addRaw(
      const space_assembly_msgs::FtWrenchStamped &sample,
      std::chrono::steady_clock::time_point receipt);

  FtIngressStatus addState(
      const franka_msgs::FrankaState &sample,
      std::chrono::steady_clock::time_point receipt);

  // Delivers only after the accepted state-source watermark reaches the raw
  // stamp, so the nearest state on both sides is known.  An older provisional
  // candidate remains pending and expires fail closed under receipt_ttl_s.
  FtPairStatus takeNext(
      const ros::Time &ros_now,
      std::chrono::steady_clock::time_point steady_now,
      FtSamplePair *output);

  void reset() noexcept;

 private:
  using SteadyTime = std::chrono::steady_clock::time_point;

  struct SourceOrder {
    std::uint64_t sequence = 0U;
    ros::Time stamp;
    SteadyTime receipt;
  };

  struct RawEntry {
    space_assembly_msgs::FtWrenchStamped sample;
    SteadyTime receipt;
    std::uint64_t receipt_id = 0U;
    std::uint64_t source_epoch = 0U;
    std::optional<SourceOrder> previous_order;
  };

  struct StateEntry {
    franka_msgs::FrankaState sample;
    SteadyTime receipt;
    std::uint64_t receipt_id = 0U;
    std::uint64_t source_epoch = 0U;
  };

  enum class SourceOrderStatus : std::uint8_t {
    kFirst = 0,
    kIncreasing,
    kDuplicate,
    kSequenceConflict,
    kOutOfOrder,
    kRestart,
    kReceiptRegression,
  };

  static bool validLimits(const FtPairingLimits &limits) noexcept;
  static bool validStamp(const ros::Time &stamp) noexcept;
  static bool finiteRaw(
      const space_assembly_msgs::FtWrenchStamped &sample) noexcept;
  static bool finiteState(const franka_msgs::FrankaState &sample) noexcept;
  static SourceOrderStatus classifySourceOrder(
      std::uint64_t sequence, const ros::Time &stamp, SteadyTime receipt,
      const std::optional<SourceOrder> &last) noexcept;

  bool reserveReceiptId(std::uint64_t *receipt_id) noexcept;
  bool advanceSourceEpoch(bool clear_clock_history) noexcept;
  void clearSourceData() noexcept;
  void discardPendingRawAsStale() noexcept;
  FtIngressStatus orderStatusToIngress(SourceOrderStatus status) const noexcept;

  FtPairingLimits limits_;
  bool limits_valid_ = false;
  bool generation_exhausted_ = false;
  std::uint64_t source_epoch_ = 1U;
  std::uint64_t next_receipt_id_ = 0U;
  bool reset_filter_pending_ = true;

  std::optional<SourceOrder> last_raw_order_;
  std::optional<SourceOrder> last_state_order_;
  std::optional<RawEntry> pending_raw_;
  std::deque<StateEntry> states_;

  std::optional<SteadyTime> last_delivery_receipt_;
  std::optional<ros::Time> last_ros_now_;
  std::optional<SteadyTime> last_steady_now_;
};

}  // namespace space_assembly_sensor
