#include "space_assembly_runtime/joint_pose_calibrator_policy.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace space_assembly_runtime {
namespace calibration {

namespace {

constexpr double kMaximumJointDeltaRad = 7.0;

bool pandaJointTargetIsSafe(const JointPoseTarget &target) noexcept {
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

}  // namespace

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
  candidate.ratio =
      candidate.phase * candidate.phase * candidate.phase *
      (10.0 + candidate.phase * (-15.0 + 6.0 * candidate.phase));
  if (!std::isfinite(candidate.ratio) || candidate.ratio < 0.0 ||
      candidate.ratio > 1.0) {
    return JointMotionStatus::kNonFiniteRatio;
  }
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

  // An elapsed gap cannot make a repeated or internally contradictory source
  // identity valid.  Classify the exact identity/stamp relationship first so
  // a publisher cannot revive one hardware frame merely by refreshing its
  // receipt stamp after a stall.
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
