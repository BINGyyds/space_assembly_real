#include "space_assembly_runtime/policies.h"

// 接触检测策略实现

#include <cmath>
#include <limits>

namespace space_assembly_runtime {
namespace contact_detector_policy_detail {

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

}  // namespace contact_detector_policy_detail
using namespace contact_detector_policy_detail;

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
// 控制器看门狗策略实现

namespace space_assembly_runtime {

ControllerWatchdogPolicy::ControllerWatchdogPolicy(
    Duration retry_period) noexcept
    : retry_period_(retry_period < Duration::zero() ? Duration::zero()
                                                    : retry_period) {}

void ControllerWatchdogPolicy::observeStatus(
    const ControllerWatchdogStatus &status) noexcept {
  if (!status.hard_fault && !status.stop_requested) {
    stop_pending_ = false;
    has_attempted_ = false;
    stop_succeeded_ = false;
    last_attempt_ = TimePoint{};
    return;
  }
  if (status.hard_fault && status.stop_requested) {
    stop_pending_ = true;
  }
}

bool ControllerWatchdogPolicy::shouldAttemptStop(TimePoint now) const noexcept {
  if (!stop_pending_ || stop_succeeded_) {
    return false;
  }
  return !has_attempted_ || now - last_attempt_ >= retry_period_;
}

void ControllerWatchdogPolicy::recordStopAttempt(TimePoint now,
                                                 bool success) noexcept {
  has_attempted_ = true;
  last_attempt_ = now;
  stop_succeeded_ = stop_succeeded_ || success;
}

bool ControllerWatchdogPolicy::stopSucceeded() const noexcept {
  return stop_succeeded_;
}

} // namespace space_assembly_runtime
// 关节姿态标定策略实现

#include <algorithm>
#include <cmath>
#include <limits>

namespace space_assembly_runtime {
namespace calibration {

namespace joint_pose_calibrator_policy_detail {

constexpr double kMaximumJointDeltaRad = 7.0;

bool pandaJointTargetIsSafeImpl(const JointPoseTarget &target) noexcept {
  for (std::size_t joint = 0U; joint < kJointPoseJointCount; ++joint) {
    if (!std::isfinite(target[joint]) ||
        target[joint] < kPandaJointPositionLowerLimitsRad[joint] +
                            kPandaJointTargetLimitMarginRad ||
        target[joint] > kPandaJointPositionUpperLimitsRad[joint] -
                            kPandaJointTargetLimitMarginRad) {
      return false;
    }
  }
  return true;
}

bool steadyGapExceedsLimit(std::int64_t current,
                           std::int64_t previous) noexcept {
  if (current <= previous) {
    return false;
  }
  constexpr std::uint64_t kSignBit = 1ULL << 63U;
  const std::uint64_t ordered_current =
      static_cast<std::uint64_t>(current) ^ kSignBit;
  const std::uint64_t ordered_previous =
      static_cast<std::uint64_t>(previous) ^ kSignBit;
  return ordered_current - ordered_previous >
         static_cast<std::uint64_t>(kJointPoseSteadyGapLimitNanoseconds);
}

}  // namespace joint_pose_calibrator_policy_detail
using namespace joint_pose_calibrator_policy_detail;

bool pandaJointTargetIsSafe(const JointPoseTarget &target) noexcept {
  return pandaJointTargetIsSafeImpl(target);
}

JointPoseParameterStatus validateJointPoseCalibrationParameters(
    const JointPoseCalibrationParameters &parameters) noexcept {
  if (!std::isfinite(parameters.speed_factor) ||
      parameters.speed_factor < kMinimumJointPoseSpeedFactor ||
      parameters.speed_factor > kMaximumJointPoseSpeedFactor) {
    return JointPoseParameterStatus::kInvalidSpeedFactor;
  }
  if (!std::isfinite(parameters.settle_time_s) ||
      parameters.settle_time_s < 0.0 ||
      parameters.settle_time_s > kMaximumJointPoseSettleTimeSeconds) {
    return JointPoseParameterStatus::kInvalidSettleTime;
  }
  if (parameters.sample_count <= 0 ||
      parameters.sample_count > kMaximumJointPoseSampleCount) {
    return JointPoseParameterStatus::kInvalidSampleCount;
  }
  if (!std::isfinite(parameters.sample_rate_hz) ||
      parameters.sample_rate_hz < kMinimumJointPoseSampleRateHz ||
      parameters.sample_rate_hz > kMaximumJointPoseSampleRateHz) {
    return JointPoseParameterStatus::kInvalidSampleRate;
  }
  if (!std::isfinite(parameters.wait_timeout_s) ||
      parameters.wait_timeout_s < kMinimumJointPoseWaitTimeoutSeconds ||
      parameters.wait_timeout_s > kMaximumJointPoseWaitTimeoutSeconds) {
    return JointPoseParameterStatus::kInvalidWaitTimeout;
  }
  if (parameters.joint_targets.empty()) {
    return JointPoseParameterStatus::kNoJointTargets;
  }
  for (const JointPoseTarget &target : parameters.joint_targets) {
    for (const double joint : target) {
      if (!std::isfinite(joint)) {
        return JointPoseParameterStatus::kNonFiniteJointTarget;
      }
    }
    if (!pandaJointTargetIsSafe(target)) {
      return JointPoseParameterStatus::kJointTargetOutOfRange;
    }
  }
  return JointPoseParameterStatus::kValid;
}

const char *jointPoseParameterStatusName(
    JointPoseParameterStatus status) noexcept {
  switch (status) {
    case JointPoseParameterStatus::kValid:
      return "valid";
    case JointPoseParameterStatus::kInvalidSpeedFactor:
      return "speed_factor is outside the finite safety range";
    case JointPoseParameterStatus::kInvalidSettleTime:
      return "settle_time is outside the finite safety range";
    case JointPoseParameterStatus::kInvalidSampleCount:
      return "sample_count is outside the bounded safety range";
    case JointPoseParameterStatus::kInvalidSampleRate:
      return "sample_rate is outside the finite safety range";
    case JointPoseParameterStatus::kInvalidWaitTimeout:
      return "wait_timeout is outside the finite safety range";
    case JointPoseParameterStatus::kNoJointTargets:
      return "joint_targets must not be empty";
    case JointPoseParameterStatus::kNonFiniteJointTarget:
      return "every joint target must be finite";
    case JointPoseParameterStatus::kJointTargetOutOfRange:
      return "every joint target must stay inside the Panda limits with the "
             "configured safety margin";
  }
  return "unknown calibration parameter status";
}

bool rawWrenchFrameMatches(
    const std::string &canonical_sensor_frame_id,
    const std::string &raw_frame_id) noexcept {
  return !canonical_sensor_frame_id.empty() &&
         raw_frame_id == canonical_sensor_frame_id;
}

bool pandaJointStateIsSafe(const JointPoseTarget &positions) noexcept {
  for (std::size_t joint = 0U; joint < kJointPoseJointCount; ++joint) {
    if (!std::isfinite(positions[joint]) ||
        positions[joint] <= kPandaJointPositionLowerLimitsRad[joint] ||
        positions[joint] >= kPandaJointPositionUpperLimitsRad[joint]) {
      return false;
    }
  }
  return true;
}

JointMotionStatus makeJointMotionPlan(const JointPoseTarget &start,
                                      const JointPoseTarget &target,
                                      double speed_factor,
                                      JointMotionPlan *output) noexcept {
  if (output == nullptr) {
    return JointMotionStatus::kNullOutput;
  }
  if (!pandaJointStateIsSafe(start)) {
    return JointMotionStatus::kInvalidStart;
  }
  if (!pandaJointTargetIsSafe(target)) {
    return JointMotionStatus::kInvalidTarget;
  }
  if (!std::isfinite(speed_factor) ||
      speed_factor < kMinimumJointPoseSpeedFactor ||
      speed_factor > kMaximumJointPoseSpeedFactor) {
    return JointMotionStatus::kInvalidSpeedFactor;
  }

  JointMotionPlan candidate;
  candidate.start = start;
  candidate.target = target;
  for (std::size_t joint = 0U; joint < kJointPoseJointCount; ++joint) {
    const double delta = std::abs(target[joint] - start[joint]);
    if (!std::isfinite(delta)) {
      return JointMotionStatus::kInvalidMaxDelta;
    }
    candidate.max_delta_rad = std::max(candidate.max_delta_rad, delta);
  }
  if (!std::isfinite(candidate.max_delta_rad) ||
      candidate.max_delta_rad < 0.0 ||
      candidate.max_delta_rad > kMaximumJointDeltaRad) {
    return JointMotionStatus::kInvalidMaxDelta;
  }

  candidate.max_velocity_rad_per_second =
      kNominalMaximumJointVelocityRadPerSecond * speed_factor;
  if (!std::isfinite(candidate.max_velocity_rad_per_second) ||
      candidate.max_velocity_rad_per_second <= 0.0 ||
      candidate.max_velocity_rad_per_second >
          kNominalMaximumJointVelocityRadPerSecond) {
    return JointMotionStatus::kInvalidMaxVelocity;
  }

  candidate.motion_duration_s =
      std::max(kMinimumJointMotionDurationSeconds,
               kQuinticMaximumSlope * candidate.max_delta_rad /
                   candidate.max_velocity_rad_per_second);
  if (!std::isfinite(candidate.motion_duration_s) ||
      candidate.motion_duration_s < kMinimumJointMotionDurationSeconds ||
      candidate.motion_duration_s > kMaximumJointMotionDurationSeconds) {
    return JointMotionStatus::kInvalidMotionDuration;
  }

  *output = candidate;
  return JointMotionStatus::kValid;
}

JointMotionStatus advanceJointMotion(const JointMotionPlan &plan,
                                     double elapsed_time_s,
                                     double control_period_s,
                                     JointMotionStep *output) noexcept {
  if (output == nullptr) {
    return JointMotionStatus::kNullOutput;
  }
  if (!pandaJointStateIsSafe(plan.start)) {
    return JointMotionStatus::kInvalidStart;
  }
  if (!pandaJointTargetIsSafe(plan.target)) {
    return JointMotionStatus::kInvalidTarget;
  }
  if (!std::isfinite(plan.max_delta_rad) || plan.max_delta_rad < 0.0 ||
      plan.max_delta_rad > kMaximumJointDeltaRad) {
    return JointMotionStatus::kInvalidMaxDelta;
  }
  if (!std::isfinite(plan.max_velocity_rad_per_second) ||
      plan.max_velocity_rad_per_second <= 0.0 ||
      plan.max_velocity_rad_per_second >
          kNominalMaximumJointVelocityRadPerSecond) {
    return JointMotionStatus::kInvalidMaxVelocity;
  }
  if (!std::isfinite(plan.motion_duration_s) ||
      plan.motion_duration_s < kMinimumJointMotionDurationSeconds ||
      plan.motion_duration_s > kMaximumJointMotionDurationSeconds) {
    return JointMotionStatus::kInvalidMotionDuration;
  }
  if (!std::isfinite(elapsed_time_s) || elapsed_time_s < 0.0 ||
      elapsed_time_s > plan.motion_duration_s) {
    return JointMotionStatus::kInvalidElapsedTime;
  }
  if (!std::isfinite(control_period_s) || control_period_s < 0.0 ||
      control_period_s > kMaximumControlPeriodSeconds) {
    return JointMotionStatus::kInvalidControlPeriod;
  }

  JointMotionStep candidate;
  const double next_elapsed_time_s = elapsed_time_s + control_period_s;
  if (!std::isfinite(next_elapsed_time_s)) {
    return JointMotionStatus::kInvalidElapsedTime;
  }
  candidate.elapsed_time_s =
      std::min(next_elapsed_time_s, plan.motion_duration_s);
  candidate.phase = std::max(
      0.0, std::min(candidate.elapsed_time_s / plan.motion_duration_s, 1.0));
  if (!std::isfinite(candidate.phase) || candidate.phase < 0.0 ||
      candidate.phase > 1.0) {
    return JointMotionStatus::kNonFinitePhase;
  }
  const double raw_ratio =
      candidate.phase * candidate.phase * candidate.phase *
      (10.0 + candidate.phase * (-15.0 + 6.0 * candidate.phase));
  constexpr double kQuinticRatioTolerance = 1.0e-12;
  if (!std::isfinite(raw_ratio) || raw_ratio < -kQuinticRatioTolerance ||
      raw_ratio > 1.0 + kQuinticRatioTolerance) {
    return JointMotionStatus::kNonFiniteRatio;
  }
  candidate.ratio = std::max(0.0, std::min(raw_ratio, 1.0));
  for (std::size_t joint = 0U; joint < kJointPoseJointCount; ++joint) {
    candidate.command[joint] =
        plan.start[joint] +
        candidate.ratio * (plan.target[joint] - plan.start[joint]);
    if (!std::isfinite(candidate.command[joint]) ||
        candidate.command[joint] <=
            kPandaJointPositionLowerLimitsRad[joint] ||
        candidate.command[joint] >=
            kPandaJointPositionUpperLimitsRad[joint]) {
      return JointMotionStatus::kInvalidCommand;
    }
  }

  *output = candidate;
  return JointMotionStatus::kValid;
}

const char *jointMotionStatusName(JointMotionStatus status) noexcept {
  switch (status) {
    case JointMotionStatus::kValid:
      return "valid";
    case JointMotionStatus::kNullOutput:
      return "null output";
    case JointMotionStatus::kInvalidStart:
      return "invalid Panda q_d";
    case JointMotionStatus::kInvalidTarget:
      return "invalid Panda joint target";
    case JointMotionStatus::kInvalidSpeedFactor:
      return "invalid speed factor";
    case JointMotionStatus::kInvalidMaxDelta:
      return "invalid maximum joint delta";
    case JointMotionStatus::kInvalidMaxVelocity:
      return "invalid maximum joint velocity";
    case JointMotionStatus::kInvalidMotionDuration:
      return "invalid motion duration";
    case JointMotionStatus::kInvalidElapsedTime:
      return "invalid elapsed time";
    case JointMotionStatus::kInvalidControlPeriod:
      return "invalid control period";
    case JointMotionStatus::kNonFinitePhase:
      return "non-finite trajectory phase";
    case JointMotionStatus::kNonFiniteRatio:
      return "non-finite quintic ratio";
    case JointMotionStatus::kInvalidCommand:
      return "invalid joint command";
  }
  return "unknown joint motion status";
}

bool sourceSampleAccepted(SourceSampleOrderStatus status) noexcept {
  return status == SourceSampleOrderStatus::kAcceptedFirst ||
         status == SourceSampleOrderStatus::kAcceptedIncreasing ||
         status == SourceSampleOrderStatus::kSourceRestart ||
         status == SourceSampleOrderStatus::kRosStampRollback ||
         status == SourceSampleOrderStatus::kSourceGapReset ||
         status == SourceSampleOrderStatus::kSteadyGapReset ||
         status == SourceSampleOrderStatus::kSteadyClockRollbackReset;
}

SourceSampleOrderStatus SourceSampleOrderPolicy::update(
    std::uint64_t source_frame_number,
    std::uint64_t source_stamp_ns,
    std::int64_t receipt_steady_ns) noexcept {
  if (!has_last_) {
    has_last_ = true;
    last_source_frame_number_ = source_frame_number;
    last_source_stamp_ns_ = source_stamp_ns;
    last_receipt_steady_ns_ = receipt_steady_ns;
    return SourceSampleOrderStatus::kAcceptedFirst;
  }

  // 时间间隔本身不能让重复或矛盾的源身份变为有效。必须先判定身份与时间戳
  // 的精确关系，避免发布者在停顿后仅刷新接收时间便复活同一硬件帧。
  if (source_frame_number == last_source_frame_number_) {
    if (source_stamp_ns == last_source_stamp_ns_) {
      return SourceSampleOrderStatus::kDuplicate;
    }
    advanceEpoch();
    has_last_ = false;
    return SourceSampleOrderStatus::kSequenceConflict;
  }

  if (source_stamp_ns == last_source_stamp_ns_) {
    advanceEpoch();
    has_last_ = false;
    return SourceSampleOrderStatus::kOutOfOrderReset;
  }

  if (receipt_steady_ns < last_receipt_steady_ns_) {
    advanceEpoch();
    last_source_frame_number_ = source_frame_number;
    last_source_stamp_ns_ = source_stamp_ns;
    last_receipt_steady_ns_ = receipt_steady_ns;
    return SourceSampleOrderStatus::kSteadyClockRollbackReset;
  }
  if (source_stamp_ns > last_source_stamp_ns_ &&
      source_stamp_ns - last_source_stamp_ns_ >
          kJointPoseSourceGapLimitNanoseconds) {
    advanceEpoch();
    last_source_frame_number_ = source_frame_number;
    last_source_stamp_ns_ = source_stamp_ns;
    last_receipt_steady_ns_ = receipt_steady_ns;
    return SourceSampleOrderStatus::kSourceGapReset;
  }
  if (steadyGapExceedsLimit(receipt_steady_ns, last_receipt_steady_ns_)) {
    advanceEpoch();
    last_source_frame_number_ = source_frame_number;
    last_source_stamp_ns_ = source_stamp_ns;
    last_receipt_steady_ns_ = receipt_steady_ns;
    return SourceSampleOrderStatus::kSteadyGapReset;
  }

  const std::uint64_t previous_frame = last_source_frame_number_;
  const std::uint64_t previous_stamp = last_source_stamp_ns_;
  if (source_frame_number > previous_frame &&
      source_stamp_ns > previous_stamp) {
    last_source_frame_number_ = source_frame_number;
    last_source_stamp_ns_ = source_stamp_ns;
    last_receipt_steady_ns_ = receipt_steady_ns;
    return SourceSampleOrderStatus::kAcceptedIncreasing;
  }
  if (source_frame_number < previous_frame &&
      source_stamp_ns > previous_stamp) {
    advanceEpoch();
    last_source_frame_number_ = source_frame_number;
    last_source_stamp_ns_ = source_stamp_ns;
    last_receipt_steady_ns_ = receipt_steady_ns;
    return SourceSampleOrderStatus::kSourceRestart;
  }
  if (source_frame_number > previous_frame &&
      source_stamp_ns < previous_stamp) {
    advanceEpoch();
    last_source_frame_number_ = source_frame_number;
    last_source_stamp_ns_ = source_stamp_ns;
    last_receipt_steady_ns_ = receipt_steady_ns;
    return SourceSampleOrderStatus::kRosStampRollback;
  }

  advanceEpoch();
  has_last_ = false;
  return SourceSampleOrderStatus::kOutOfOrderReset;
}

void SourceSampleOrderPolicy::reset() noexcept {
  advanceEpoch();
  has_last_ = false;
}

void SourceSampleOrderPolicy::advanceEpoch() noexcept {
  epoch_ = epoch_ == std::numeric_limits<std::uint64_t>::max() ? 1U
                                                               : epoch_ + 1U;
}

ControlThreadGuard::ControlThreadGuard(
    std::atomic_bool &finish, std::thread &control_thread) noexcept
    : finish_(finish), control_thread_(control_thread) {}

ControlThreadGuard::~ControlThreadGuard() noexcept { finishAndJoin(); }

void ControlThreadGuard::finishAndJoin() noexcept {
  finish_.store(true, std::memory_order_release);
  if (control_thread_.joinable()) {
    control_thread_.join();
  }
}

}  // namespace calibration
}  // namespace space_assembly_runtime
