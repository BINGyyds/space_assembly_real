#include "space_assembly_sensor/ft_sample_pairer.h"

#include <cmath>
#include <limits>
#include <utility>

namespace space_assembly_sensor {
namespace {

constexpr std::uint64_t kNanosecondsPerSecond = 1000000000ULL;
constexpr std::size_t kMaximumStateSamples = 256U;

std::uint64_t stampNanoseconds(const ros::Time &stamp) noexcept {
  return static_cast<std::uint64_t>(stamp.sec) * kNanosecondsPerSecond +
         static_cast<std::uint64_t>(stamp.nsec);
}

double nanosecondsToSeconds(std::uint64_t nanoseconds) noexcept {
  return static_cast<double>(nanoseconds) * 1.0e-9;
}

double absoluteStampDifferenceSeconds(const ros::Time &left,
                                      const ros::Time &right) noexcept {
  const std::uint64_t left_ns = stampNanoseconds(left);
  const std::uint64_t right_ns = stampNanoseconds(right);
  return nanosecondsToSeconds(left_ns >= right_ns ? left_ns - right_ns
                                                   : right_ns - left_ns);
}

double signedStampDifferenceSeconds(const ros::Time &left,
                                    const ros::Time &right) noexcept {
  const std::uint64_t left_ns = stampNanoseconds(left);
  const std::uint64_t right_ns = stampNanoseconds(right);
  if (left_ns >= right_ns) {
    return nanosecondsToSeconds(left_ns - right_ns);
  }
  return -nanosecondsToSeconds(right_ns - left_ns);
}

double steadyDifferenceSeconds(
    std::chrono::steady_clock::time_point later,
    std::chrono::steady_clock::time_point earlier) noexcept {
  return std::chrono::duration<double>(later - earlier).count();
}

bool exceedsFutureLimit(const ros::Time &stamp, const ros::Time &ros_now,
                        double limit_seconds) noexcept {
  const std::uint64_t stamp_ns = stampNanoseconds(stamp);
  const std::uint64_t now_ns = stampNanoseconds(ros_now);
  return stamp_ns > now_ns &&
         nanosecondsToSeconds(stamp_ns - now_ns) > limit_seconds;
}

bool exceedsPastLimit(const ros::Time &stamp, const ros::Time &ros_now,
                      double limit_seconds) noexcept {
  const std::uint64_t stamp_ns = stampNanoseconds(stamp);
  const std::uint64_t now_ns = stampNanoseconds(ros_now);
  return now_ns > stamp_ns &&
         nanosecondsToSeconds(now_ns - stamp_ns) > limit_seconds;
}

}  // namespace

FtSamplePairer::FtSamplePairer(FtPairingLimits limits)
    : limits_(limits), limits_valid_(validLimits(limits)) {}

bool FtSamplePairer::valid() const noexcept {
  return limits_valid_ && !generation_exhausted_;
}

bool FtSamplePairer::validLimits(const FtPairingLimits &limits) noexcept {
  return std::isfinite(limits.max_source_skew_s) &&
         limits.max_source_skew_s > 0.0 &&
         std::isfinite(limits.receipt_ttl_s) && limits.receipt_ttl_s > 0.0 &&
         std::isfinite(limits.max_future_offset_s) &&
         limits.max_future_offset_s > 0.0 && limits.max_state_samples >= 1U &&
         limits.max_state_samples <= kMaximumStateSamples;
}

bool FtSamplePairer::validStamp(const ros::Time &stamp) noexcept {
  return (stamp.sec != 0U || stamp.nsec != 0U) &&
         stamp.nsec < kNanosecondsPerSecond;
}

bool FtSamplePairer::finiteRaw(
    const space_assembly_msgs::FtWrenchStamped &sample) noexcept {
  const double values[] = {
      sample.wrench.force.x,  sample.wrench.force.y,
      sample.wrench.force.z,  sample.wrench.torque.x,
      sample.wrench.torque.y, sample.wrench.torque.z,
  };
  for (const double value : values) {
    if (!std::isfinite(value)) {
      return false;
    }
  }
  return true;
}

bool FtSamplePairer::finiteState(
    const franka_msgs::FrankaState &sample) noexcept {
  for (const double value : sample.O_T_EE) {
    if (!std::isfinite(value)) {
      return false;
    }
  }
  return true;
}

FtSamplePairer::SourceOrderStatus FtSamplePairer::classifySourceOrder(
    std::uint64_t sequence, const ros::Time &stamp, SteadyTime receipt,
    const std::optional<SourceOrder> &last) noexcept {
  if (!last.has_value()) {
    return SourceOrderStatus::kFirst;
  }

  const std::uint64_t stamp_ns = stampNanoseconds(stamp);
  const std::uint64_t last_stamp_ns = stampNanoseconds(last->stamp);
  if (sequence == last->sequence) {
    return stamp_ns == last_stamp_ns ? SourceOrderStatus::kDuplicate
                                     : SourceOrderStatus::kSequenceConflict;
  }
  if (receipt < last->receipt) {
    return SourceOrderStatus::kReceiptRegression;
  }
  if (sequence > last->sequence) {
    return stamp_ns > last_stamp_ns ? SourceOrderStatus::kIncreasing
                                    : SourceOrderStatus::kOutOfOrder;
  }
  return stamp_ns > last_stamp_ns ? SourceOrderStatus::kRestart
                                  : SourceOrderStatus::kOutOfOrder;
}

FtIngressStatus FtSamplePairer::orderStatusToIngress(
    SourceOrderStatus status) const noexcept {
  switch (status) {
    case SourceOrderStatus::kDuplicate:
      return FtIngressStatus::kDuplicate;
    case SourceOrderStatus::kSequenceConflict:
      return FtIngressStatus::kSequenceConflict;
    case SourceOrderStatus::kOutOfOrder:
      return FtIngressStatus::kOutOfOrder;
    case SourceOrderStatus::kReceiptRegression:
      return FtIngressStatus::kReceiptRegression;
    case SourceOrderStatus::kFirst:
    case SourceOrderStatus::kIncreasing:
    case SourceOrderStatus::kRestart:
      return FtIngressStatus::kAccepted;
  }
  return FtIngressStatus::kOutOfOrder;
}

bool FtSamplePairer::reserveReceiptId(std::uint64_t *receipt_id) noexcept {
  if (receipt_id == nullptr ||
      next_receipt_id_ == std::numeric_limits<std::uint64_t>::max()) {
    generation_exhausted_ = true;
    clearSourceData();
    return false;
  }
  ++next_receipt_id_;
  *receipt_id = next_receipt_id_;
  return true;
}

void FtSamplePairer::clearSourceData() noexcept {
  last_raw_order_.reset();
  last_state_order_.reset();
  pending_raw_.reset();
  states_.clear();
  last_delivery_receipt_.reset();
  reset_filter_pending_ = true;
}

void FtSamplePairer::discardPendingRawAsStale() noexcept {
  if (pending_raw_.has_value()) {
    last_raw_order_ = pending_raw_->previous_order;
    pending_raw_.reset();
  }
  reset_filter_pending_ = true;
}

bool FtSamplePairer::advanceSourceEpoch(bool clear_clock_history) noexcept {
  clearSourceData();
  if (source_epoch_ == std::numeric_limits<std::uint64_t>::max()) {
    generation_exhausted_ = true;
    return false;
  }
  ++source_epoch_;
  if (clear_clock_history) {
    last_ros_now_.reset();
    last_steady_now_.reset();
  }
  return true;
}

FtIngressStatus FtSamplePairer::addRaw(
    const space_assembly_msgs::FtWrenchStamped &sample, SteadyTime receipt) {
  if (!valid()) {
    return FtIngressStatus::kInvalidPairer;
  }
  if (!validStamp(sample.header.stamp)) {
    return FtIngressStatus::kInvalidStamp;
  }
  if (!finiteRaw(sample)) {
    return FtIngressStatus::kNonFinite;
  }

  const SourceOrderStatus order = classifySourceOrder(
      sample.source_frame_number, sample.header.stamp, receipt,
      last_raw_order_);
  if (order != SourceOrderStatus::kFirst &&
      order != SourceOrderStatus::kIncreasing &&
      order != SourceOrderStatus::kRestart) {
    return orderStatusToIngress(order);
  }

  const bool restarted = order == SourceOrderStatus::kRestart;
  if (restarted && !advanceSourceEpoch(false)) {
    return FtIngressStatus::kGenerationOverflow;
  }

  std::uint64_t receipt_id = 0U;
  if (!reserveReceiptId(&receipt_id)) {
    return FtIngressStatus::kGenerationOverflow;
  }
  const bool replaced = pending_raw_.has_value();
  pending_raw_ =
      RawEntry{sample, receipt, receipt_id, source_epoch_, last_raw_order_};
  last_raw_order_ =
      SourceOrder{sample.source_frame_number, sample.header.stamp, receipt};

  if (restarted) {
    return FtIngressStatus::kSourceRestart;
  }
  return replaced ? FtIngressStatus::kReplacedPendingRaw
                  : FtIngressStatus::kAccepted;
}

FtIngressStatus FtSamplePairer::addState(
    const franka_msgs::FrankaState &sample, SteadyTime receipt) {
  if (!valid()) {
    return FtIngressStatus::kInvalidPairer;
  }
  if (!validStamp(sample.header.stamp)) {
    return FtIngressStatus::kInvalidStamp;
  }
  if (!finiteState(sample)) {
    return FtIngressStatus::kNonFinite;
  }

  const SourceOrderStatus order = classifySourceOrder(
      sample.header.seq, sample.header.stamp, receipt, last_state_order_);
  if (order != SourceOrderStatus::kFirst &&
      order != SourceOrderStatus::kIncreasing &&
      order != SourceOrderStatus::kRestart) {
    return orderStatusToIngress(order);
  }

  const bool restarted = order == SourceOrderStatus::kRestart;
  if (restarted && !advanceSourceEpoch(false)) {
    return FtIngressStatus::kGenerationOverflow;
  }

  std::uint64_t receipt_id = 0U;
  if (!reserveReceiptId(&receipt_id)) {
    return FtIngressStatus::kGenerationOverflow;
  }
  states_.push_back(StateEntry{sample, receipt, receipt_id, source_epoch_});
  while (states_.size() > limits_.max_state_samples) {
    states_.pop_front();
  }
  last_state_order_ =
      SourceOrder{sample.header.seq, sample.header.stamp, receipt};
  return restarted ? FtIngressStatus::kSourceRestart
                   : FtIngressStatus::kAccepted;
}

FtPairStatus FtSamplePairer::takeNext(const ros::Time &ros_now,
                                      SteadyTime steady_now,
                                      FtSamplePair *output) {
  if (!valid()) {
    return generation_exhausted_ ? FtPairStatus::kGenerationOverflow
                                 : FtPairStatus::kInvalidPairer;
  }
  if (output == nullptr) {
    return FtPairStatus::kNullOutput;
  }

  bool steady_regression =
      last_steady_now_.has_value() && steady_now < *last_steady_now_;
  steady_regression =
      steady_regression ||
      (pending_raw_.has_value() && steady_now < pending_raw_->receipt);
  for (const StateEntry &state : states_) {
    steady_regression = steady_regression || steady_now < state.receipt;
  }
  if (steady_regression) {
    if (!advanceSourceEpoch(false)) {
      return FtPairStatus::kGenerationOverflow;
    }
    last_ros_now_ = ros_now;
    last_steady_now_ = steady_now;
    return FtPairStatus::kSteadyClockRegression;
  }

  if (last_ros_now_.has_value() &&
      stampNanoseconds(ros_now) < stampNanoseconds(*last_ros_now_)) {
    if (!advanceSourceEpoch(false)) {
      return FtPairStatus::kGenerationOverflow;
    }
    last_ros_now_ = ros_now;
    last_steady_now_ = steady_now;
    return FtPairStatus::kRosClockRollback;
  }
  last_ros_now_ = ros_now;
  last_steady_now_ = steady_now;

  if (!pending_raw_.has_value()) {
    return FtPairStatus::kNoPendingRaw;
  }

  const RawEntry &raw = *pending_raw_;
  if (exceedsFutureLimit(raw.sample.header.stamp, ros_now,
                         limits_.max_future_offset_s)) {
    if (!advanceSourceEpoch(false)) {
      return FtPairStatus::kGenerationOverflow;
    }
    return FtPairStatus::kRawFuture;
  }
  if (exceedsPastLimit(raw.sample.header.stamp, ros_now,
                       limits_.receipt_ttl_s) ||
      steadyDifferenceSeconds(steady_now, raw.receipt) >
          limits_.receipt_ttl_s) {
    discardPendingRawAsStale();
    return FtPairStatus::kRawStale;
  }

  bool saw_stale_in_window = false;
  bool removed_future_state = false;
  bool removed_stale_state = false;
  std::optional<SourceOrder> newest_eligible_state_order;
  for (auto state = states_.begin(); state != states_.end();) {
    const double skew = absoluteStampDifferenceSeconds(
        state->sample.header.stamp, raw.sample.header.stamp);
    const bool in_window = skew <= limits_.max_source_skew_s;
    if (exceedsFutureLimit(state->sample.header.stamp, ros_now,
                           limits_.max_future_offset_s)) {
      removed_future_state = true;
      state = states_.erase(state);
      continue;
    }
    if (state->source_epoch != source_epoch_ ||
        exceedsPastLimit(state->sample.header.stamp, ros_now,
                         limits_.receipt_ttl_s) ||
        steadyDifferenceSeconds(steady_now, state->receipt) >
            limits_.receipt_ttl_s) {
      saw_stale_in_window = saw_stale_in_window || in_window;
      removed_stale_state = true;
      state = states_.erase(state);
      continue;
    }
    newest_eligible_state_order = SourceOrder{state->sample.header.seq,
                                              state->sample.header.stamp,
                                              state->receipt};
    ++state;
  }
  if (removed_future_state || removed_stale_state) {
    last_state_order_ = newest_eligible_state_order;
    reset_filter_pending_ = true;
  }

  // State stamps are strictly increasing within one source epoch.  Only the
  // eligible watermark rebuilt after stale/future pruning proves that no
  // later valid callback can introduce a state on the missing side of raw.
  // Until it reaches raw time, an older in-window state is provisional.
  const bool state_watermark_reached =
      last_state_order_.has_value() &&
      stampNanoseconds(last_state_order_->stamp) >=
          stampNanoseconds(raw.sample.header.stamp);

  const StateEntry *best_state = nullptr;
  double best_absolute_skew = std::numeric_limits<double>::infinity();
  for (const StateEntry &state : states_) {
    const double absolute_skew = absoluteStampDifferenceSeconds(
        state.sample.header.stamp, raw.sample.header.stamp);
    if (absolute_skew > limits_.max_source_skew_s) {
      continue;
    }
    if (best_state == nullptr || absolute_skew < best_absolute_skew ||
        (absolute_skew == best_absolute_skew &&
         stampNanoseconds(state.sample.header.stamp) >
             stampNanoseconds(best_state->sample.header.stamp))) {
      best_state = &state;
      best_absolute_skew = absolute_skew;
    }
  }

  if (best_state == nullptr) {
    if (removed_future_state) {
      if (!advanceSourceEpoch(false)) {
        return FtPairStatus::kGenerationOverflow;
      }
      return FtPairStatus::kStateFuture;
    }

    if (saw_stale_in_window) {
      return FtPairStatus::kStateStale;
    }

    const bool watermark_exceeded =
        last_state_order_.has_value() &&
        stampNanoseconds(last_state_order_->stamp) >
            stampNanoseconds(raw.sample.header.stamp) &&
        absoluteStampDifferenceSeconds(last_state_order_->stamp,
                                       raw.sample.header.stamp) >
            limits_.max_source_skew_s;
    if (!watermark_exceeded) {
      return FtPairStatus::kWaitingForState;
    }

    pending_raw_.reset();
    return saw_stale_in_window ? FtPairStatus::kStateStale
                               : FtPairStatus::kSourceSkewExceeded;
  }

  if (!state_watermark_reached) {
    return FtPairStatus::kWaitingForState;
  }

  FtSamplePair candidate;
  candidate.raw = raw.sample;
  candidate.state = best_state->sample;
  candidate.source_epoch = source_epoch_;
  candidate.source_skew_s = signedStampDifferenceSeconds(
      best_state->sample.header.stamp, raw.sample.header.stamp);
  candidate.reset_filter = reset_filter_pending_;
  if (last_delivery_receipt_.has_value() &&
      steadyDifferenceSeconds(raw.receipt, *last_delivery_receipt_) >
          limits_.receipt_ttl_s) {
    candidate.reset_filter = true;
  }

  last_delivery_receipt_ = raw.receipt;
  reset_filter_pending_ = false;
  pending_raw_.reset();
  *output = std::move(candidate);
  return FtPairStatus::kReady;
}

void FtSamplePairer::reset() noexcept {
  if (generation_exhausted_) {
    return;
  }
  static_cast<void>(advanceSourceEpoch(true));
}

}  // namespace space_assembly_sensor
