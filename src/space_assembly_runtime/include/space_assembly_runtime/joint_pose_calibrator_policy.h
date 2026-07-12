#pragma once

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <string>
#include <thread>
#include <vector>

namespace space_assembly_runtime {
namespace calibration {

constexpr std::size_t kJointPoseJointCount = 7U;
using JointPoseTarget = std::array<double, kJointPoseJointCount>;

constexpr JointPoseTarget kPandaJointPositionLowerLimitsRad = {
    -2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973};
constexpr JointPoseTarget kPandaJointPositionUpperLimitsRad = {
    2.8973, 1.7628, 2.8973, -0.0698, 2.8973, 3.7525, 2.8973};
constexpr double kPandaJointTargetLimitMarginRad = 1.0e-3;

constexpr double kMinimumJointPoseSpeedFactor = 0.01;
constexpr double kMaximumJointPoseSpeedFactor = 1.0;
constexpr double kMaximumJointPoseSettleTimeSeconds = 60.0;
constexpr int kMaximumJointPoseSampleCount = 100000;
constexpr double kMinimumJointPoseSampleRateHz = 1.0;
constexpr double kMaximumJointPoseSampleRateHz = 1000.0;
constexpr double kMinimumJointPoseWaitTimeoutSeconds = 0.1;
constexpr double kMaximumJointPoseWaitTimeoutSeconds = 600.0;

constexpr double kNominalMaximumJointVelocityRadPerSecond = 0.5;
constexpr double kQuinticMaximumSlope = 1.875;
constexpr double kMinimumJointMotionDurationSeconds = 5.0;
constexpr double kMaximumJointMotionDurationSeconds = 1800.0;
constexpr double kMaximumControlPeriodSeconds = 1.0;

struct JointPoseCalibrationParameters {
  double speed_factor = 0.10;
  double settle_time_s = 1.0;
  int sample_count = 100;
  double sample_rate_hz = 100.0;
  double wait_timeout_s = 30.0;
  std::vector<JointPoseTarget> joint_targets;
};

enum class JointPoseParameterStatus : std::uint8_t {
  kValid = 0,
  kInvalidSpeedFactor,
  kInvalidSettleTime,
  kInvalidSampleCount,
  kInvalidSampleRate,
  kInvalidWaitTimeout,
  kNoJointTargets,
  kNonFiniteJointTarget,
  kJointTargetOutOfRange,
};

JointPoseParameterStatus validateJointPoseCalibrationParameters(
    const JointPoseCalibrationParameters &parameters) noexcept;
const char *jointPoseParameterStatusName(
    JointPoseParameterStatus status) noexcept;
bool rawWrenchFrameMatches(const std::string &canonical_sensor_frame_id,
                           const std::string &raw_frame_id) noexcept;
bool pandaJointStateIsSafe(const JointPoseTarget &positions) noexcept;

enum class JointMotionStatus : std::uint8_t {
  kValid = 0,
  kNullOutput,
  kInvalidStart,
  kInvalidTarget,
  kInvalidSpeedFactor,
  kInvalidMaxDelta,
  kInvalidMaxVelocity,
  kInvalidMotionDuration,
  kInvalidElapsedTime,
  kInvalidControlPeriod,
  kNonFinitePhase,
  kNonFiniteRatio,
  kInvalidCommand,
};

struct JointMotionPlan {
  JointPoseTarget start{};
  JointPoseTarget target{};
  double max_delta_rad = 0.0;
  double max_velocity_rad_per_second = 0.0;
  double motion_duration_s = 0.0;
};

struct JointMotionStep {
  JointPoseTarget command{};
  double elapsed_time_s = 0.0;
  double phase = 0.0;
  double ratio = 0.0;
};

JointMotionStatus makeJointMotionPlan(const JointPoseTarget &start,
                                      const JointPoseTarget &target,
                                      double speed_factor,
                                      JointMotionPlan *output) noexcept;
JointMotionStatus advanceJointMotion(const JointMotionPlan &plan,
                                     double elapsed_time_s,
                                     double control_period_s,
                                     JointMotionStep *output) noexcept;
const char *jointMotionStatusName(JointMotionStatus status) noexcept;

constexpr std::uint64_t kJointPoseSourceGapLimitNanoseconds =
    50000000ULL;
constexpr std::int64_t kJointPoseSteadyGapLimitNanoseconds =
    50000000LL;

enum class SourceSampleOrderStatus : std::uint8_t {
  kAcceptedFirst = 0,
  kAcceptedIncreasing,
  kDuplicate,
  kSequenceConflict,
  kOutOfOrderReset,
  kSourceRestart,
  kRosStampRollback,
  kSourceGapReset,
  kSteadyGapReset,
  kSteadyClockRollbackReset,
};

bool sourceSampleAccepted(SourceSampleOrderStatus status) noexcept;

class SourceSampleOrderPolicy {
 public:
  SourceSampleOrderStatus update(std::uint64_t source_frame_number,
                                 std::uint64_t source_stamp_ns,
                                 std::int64_t receipt_steady_ns) noexcept;
  void reset() noexcept;
  std::uint64_t epoch() const noexcept { return epoch_; }

 private:
  void advanceEpoch() noexcept;

  bool has_last_ = false;
  std::uint64_t last_source_frame_number_ = 0U;
  std::uint64_t last_source_stamp_ns_ = 0U;
  std::int64_t last_receipt_steady_ns_ = 0;
  std::uint64_t epoch_ = 1U;
};

class ControlThreadGuard {
 public:
  ControlThreadGuard(std::atomic_bool &finish,
                     std::thread &control_thread) noexcept;
  ~ControlThreadGuard() noexcept;

  ControlThreadGuard(const ControlThreadGuard &) = delete;
  ControlThreadGuard &operator=(const ControlThreadGuard &) = delete;

  void finishAndJoin() noexcept;

 private:
  std::atomic_bool &finish_;
  std::thread &control_thread_;
};

}  // namespace calibration
}  // namespace space_assembly_runtime
