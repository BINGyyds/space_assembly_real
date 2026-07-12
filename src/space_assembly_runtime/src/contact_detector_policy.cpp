#include "space_assembly_runtime/contact_detector_policy.h"

#include <cmath>
#include <limits>

namespace space_assembly_runtime {
namespace {

bool finiteWrench(const std::array<double, 6> &wrench) noexcept {
  for (const double value : wrench) {
    if (!std::isfinite(value)) {
      return false;
    }
  }
  return true;
}

bool secondsToNanoseconds(double seconds, std::uint64_t *output) noexcept {
  if (output == nullptr || !std::isfinite(seconds) || seconds < 0.0) {
    return false;
  }
  const long double scaled =
      static_cast<long double>(seconds) * 1000000000.0L;
  const long double maximum = static_cast<long double>(
      std::numeric_limits<std::uint64_t>::max());
  if (scaled > maximum - 0.5L) {
    return false;
  }
  std::uint64_t rounded = static_cast<std::uint64_t>(scaled + 0.5L);
  if (seconds > 0.0 && rounded == 0U) {
    rounded = 1U;
  }
  *output = rounded;
  return true;
}

}  // namespace

bool contactDetectorOutputReady(ContactDetectorStatus status) noexcept {
  switch (status) {
    case ContactDetectorStatus::kAccepted:
    case ContactDetectorStatus::kSourceGapReset:
    case ContactDetectorStatus::kSteadyGapReset:
    case ContactDetectorStatus::kSourceRestartReset:
    case ContactDetectorStatus::kRosClockRollbackReset:
    case ContactDetectorStatus::kSteadyClockRollbackReset:
      return true;
    case ContactDetectorStatus::kInvalidPolicy:
    case ContactDetectorStatus::kNullOutput:
    case ContactDetectorStatus::kInvalidStamp:
    case ContactDetectorStatus::kNonFiniteInput:
    case ContactDetectorStatus::kForceNormOverflow:
    case ContactDetectorStatus::kStale:
    case ContactDetectorStatus::kFuture:
    case ContactDetectorStatus::kDuplicate:
    case ContactDetectorStatus::kSequenceConflict:
    case ContactDetectorStatus::kOutOfOrder:
      return false;
  }
  return false;
}

bool ContactStateWatchdog::observe(
    std::int64_t receipt_steady_time_ns) noexcept {
  if (receipt_steady_time_ns < 0) {
    return false;
  }
  last_receipt_steady_time_ns_ = receipt_steady_time_ns;
  armed_ = true;
  return true;
}

bool ContactStateWatchdog::takeExpired(std::int64_t steady_now_ns) noexcept {
  if (!armed_) {
    return false;
  }
  if (steady_now_ns < 0 || steady_now_ns < last_receipt_steady_time_ns_ ||
      steady_now_ns - last_receipt_steady_time_ns_ >
          kContactSteadyGapLimitNanoseconds) {
    disarm();
    return true;
  }
  return false;
}

void ContactStateWatchdog::disarm() noexcept {
  armed_ = false;
  last_receipt_steady_time_ns_ = 0;
}

ContactDetectorPolicy::ContactDetectorPolicy(ContactDetectorConfig config)
    : config_(config), valid_(validConfig(config)) {
  if (valid_) {
    static_cast<void>(
        secondsToNanoseconds(config_.on_duration_s, &on_duration_ns_));
    static_cast<void>(
        secondsToNanoseconds(config_.off_duration_s, &off_duration_ns_));
  }
}

bool ContactDetectorPolicy::valid() const noexcept { return valid_; }

bool ContactDetectorPolicy::validConfig(
    const ContactDetectorConfig &config) noexcept {
  std::uint64_t on_duration_ns = 0U;
  std::uint64_t off_duration_ns = 0U;
  return std::isfinite(config.on_threshold) && config.on_threshold >= 0.0 &&
         std::isfinite(config.off_threshold) && config.off_threshold >= 0.0 &&
         config.off_threshold <= config.on_threshold &&
         std::isfinite(config.on_duration_s) && config.on_duration_s >= 0.0 &&
         std::isfinite(config.off_duration_s) && config.off_duration_s >= 0.0 &&
         secondsToNanoseconds(config.on_duration_s, &on_duration_ns) &&
         secondsToNanoseconds(config.off_duration_s, &off_duration_ns);
}

void ContactDetectorPolicy::resetDetection() noexcept {
  in_contact_ = false;
  on_candidate_active_ = false;
  off_candidate_active_ = false;
  on_candidate_start_ns_ = 0U;
  off_candidate_start_ns_ = 0U;
}

void ContactDetectorPolicy::resetAll() noexcept {
  resetDetection();
  has_last_sample_ = false;
  last_source_frame_number_ = 0U;
  last_source_time_ns_ = 0U;
  last_receipt_steady_time_ns_ = 0;
}

void ContactDetectorPolicy::invalidate() noexcept { resetDetection(); }

void ContactDetectorPolicy::resetSourceEpoch() noexcept { resetAll(); }

ContactDetectorStatus ContactDetectorPolicy::update(
    const ContactDetectorInput &input, ContactDetectorOutput *output) {
  if (!valid_) {
    return ContactDetectorStatus::kInvalidPolicy;
  }
  if (output == nullptr) {
    return ContactDetectorStatus::kNullOutput;
  }
  if (!finiteWrench(input.wrench)) {
    resetDetection();
    return ContactDetectorStatus::kNonFiniteInput;
  }
  if (input.source_time_ns == 0U || input.ros_now_ns == 0U ||
      input.receipt_steady_time_ns < 0) {
    resetDetection();
    return ContactDetectorStatus::kInvalidStamp;
  }

  const double force_norm =
      std::hypot(std::hypot(input.wrench[0], input.wrench[1]),
                 input.wrench[2]);
  if (!std::isfinite(force_norm)) {
    resetDetection();
    return ContactDetectorStatus::kForceNormOverflow;
  }

  if (input.ros_now_ns >= input.source_time_ns &&
      input.ros_now_ns - input.source_time_ns >
          kContactSourcePastTtlNanoseconds) {
    resetDetection();
    return ContactDetectorStatus::kStale;
  }
  if (input.source_time_ns > input.ros_now_ns &&
      input.source_time_ns - input.ros_now_ns >
          kContactFutureToleranceNanoseconds) {
    resetDetection();
    return ContactDetectorStatus::kFuture;
  }

  ContactDetectorStatus status = ContactDetectorStatus::kAccepted;
  if (has_last_sample_) {
    if (input.source_frame_number == last_source_frame_number_) {
      const ContactDetectorStatus rejected_status =
          input.source_time_ns == last_source_time_ns_
              ? ContactDetectorStatus::kDuplicate
              : ContactDetectorStatus::kSequenceConflict;
      resetDetection();
      return rejected_status;
    }

    if (input.source_time_ns == last_source_time_ns_) {
      resetDetection();
      return ContactDetectorStatus::kOutOfOrder;
    }

    if (input.source_frame_number < last_source_frame_number_) {
      if (input.source_time_ns < last_source_time_ns_) {
        resetDetection();
        return ContactDetectorStatus::kOutOfOrder;
      }
      resetDetection();
      status = ContactDetectorStatus::kSourceRestartReset;
    } else if (input.source_time_ns < last_source_time_ns_) {
      resetDetection();
      status = ContactDetectorStatus::kRosClockRollbackReset;
    } else if (input.receipt_steady_time_ns <
               last_receipt_steady_time_ns_) {
      resetDetection();
      status = ContactDetectorStatus::kSteadyClockRollbackReset;
    } else {
      const std::uint64_t source_gap_ns =
          input.source_time_ns - last_source_time_ns_;
      const std::int64_t steady_gap_ns =
          input.receipt_steady_time_ns - last_receipt_steady_time_ns_;
      if (source_gap_ns > kContactSourceGapLimitNanoseconds) {
        resetDetection();
        status = ContactDetectorStatus::kSourceGapReset;
      } else if (steady_gap_ns > kContactSteadyGapLimitNanoseconds) {
        resetDetection();
        status = ContactDetectorStatus::kSteadyGapReset;
      }
    }
  }

  last_source_frame_number_ = input.source_frame_number;
  last_source_time_ns_ = input.source_time_ns;
  last_receipt_steady_time_ns_ = input.receipt_steady_time_ns;
  has_last_sample_ = true;

  bool rising_edge = false;
  bool falling_edge = false;
  if (!in_contact_) {
    if (force_norm >= config_.on_threshold) {
      if (!on_candidate_active_) {
        on_candidate_active_ = true;
        on_candidate_start_ns_ = input.source_time_ns;
      }
      const std::uint64_t on_elapsed_ns =
          input.source_time_ns - on_candidate_start_ns_;
      if (on_elapsed_ns >= on_duration_ns_) {
        in_contact_ = true;
        rising_edge = true;
        on_candidate_active_ = false;
        off_candidate_active_ = false;
      }
    } else {
      on_candidate_active_ = false;
    }
  } else {
    if (force_norm <= config_.off_threshold) {
      if (!off_candidate_active_) {
        off_candidate_active_ = true;
        off_candidate_start_ns_ = input.source_time_ns;
      }
      const std::uint64_t off_elapsed_ns =
          input.source_time_ns - off_candidate_start_ns_;
      if (off_elapsed_ns >= off_duration_ns_) {
        in_contact_ = false;
        falling_edge = true;
        on_candidate_active_ = false;
        off_candidate_active_ = false;
      }
    } else {
      off_candidate_active_ = false;
    }
  }

  ContactDetectorOutput candidate;
  candidate.source_frame_number = input.source_frame_number;
  candidate.source_time_ns = input.source_time_ns;
  candidate.in_contact = in_contact_;
  candidate.rising_edge = rising_edge;
  candidate.falling_edge = falling_edge;
  candidate.force_norm = force_norm;
  candidate.on_threshold = config_.on_threshold;
  candidate.off_threshold = config_.off_threshold;
  *output = candidate;
  return status;
}

}  // namespace space_assembly_runtime
