#pragma once

// 接触检测策略

#include <array>
#include <cstdint>

namespace space_assembly_runtime {

constexpr std::uint64_t kContactSourcePastTtlNanoseconds = 50000000ULL;
constexpr std::uint64_t kContactSourceGapLimitNanoseconds = 50000000ULL;
constexpr std::int64_t kContactSteadyGapLimitNanoseconds = 50000000LL;
constexpr std::uint64_t kContactFutureToleranceNanoseconds = 5000000ULL;
constexpr double kContactSourcePastTtlSeconds =
    static_cast<double>(kContactSourcePastTtlNanoseconds) * 1.0e-9;
constexpr double kContactSourceGapLimitSeconds =
    static_cast<double>(kContactSourceGapLimitNanoseconds) * 1.0e-9;
constexpr double kContactSteadyGapLimitSeconds =
    static_cast<double>(kContactSteadyGapLimitNanoseconds) * 1.0e-9;
constexpr double kContactFutureToleranceSeconds =
    static_cast<double>(kContactFutureToleranceNanoseconds) * 1.0e-9;

struct ContactDetectorConfig {
  double on_threshold = 5.0;
  double off_threshold = 3.0;
  double on_duration_s = 0.020;
  double off_duration_s = 0.050;
};

struct ContactDetectorInput {
  std::uint64_t source_frame_number = 0U;
  std::uint64_t source_time_ns = 0U;
  std::uint64_t ros_now_ns = 0U;
  std::int64_t receipt_steady_time_ns = 0;
  std::array<double, 6> wrench{};
};

struct ContactDetectorOutput {
  std::uint64_t source_frame_number = 0U;
  std::uint64_t source_time_ns = 0U;
  bool in_contact = false;
  bool rising_edge = false;
  bool falling_edge = false;
  double force_norm = 0.0;
  double on_threshold = 0.0;
  double off_threshold = 0.0;
};

enum class ContactDetectorStatus : std::uint8_t {
  kAccepted = 0,
  kSourceGapReset,
  kSteadyGapReset,
  kSourceRestartReset,
  kRosClockRollbackReset,
  kSteadyClockRollbackReset,
  kInvalidPolicy,
  kNullOutput,
  kInvalidStamp,
  kNonFiniteInput,
  kForceNormOverflow,
  kStale,
  kFuture,
  kDuplicate,
  kSequenceConflict,
  kOutOfOrder,
};

bool contactDetectorOutputReady(ContactDetectorStatus status) noexcept;

class ContactStateWatchdog {
 public:
  bool observe(std::int64_t receipt_steady_time_ns) noexcept;
  bool takeExpired(std::int64_t steady_now_ns) noexcept;
  void disarm() noexcept;

 private:
  bool armed_ = false;
  std::int64_t last_receipt_steady_time_ns_ = 0;
};

class ContactDetectorPolicy {
 public:
  explicit ContactDetectorPolicy(ContactDetectorConfig config = {});

  bool valid() const noexcept;
  // 失效时保留最后一次已接受的源顺序游标，避免 watchdog 或非法输入使重放
  // 的旧身份重新被当成首个有效样本。
  void invalidate() noexcept;
  // 仅当调用者确认新源 epoch 已开始时，才同时清除检测状态和源顺序。
  void resetSourceEpoch() noexcept;
  ContactDetectorStatus update(const ContactDetectorInput &input,
                               ContactDetectorOutput *output);

 private:
  static bool validConfig(const ContactDetectorConfig &config) noexcept;
  void resetDetection() noexcept;
  void resetAll() noexcept;

  ContactDetectorConfig config_;
  bool valid_ = false;
  std::uint64_t on_duration_ns_ = 0U;
  std::uint64_t off_duration_ns_ = 0U;

  bool has_last_sample_ = false;
  std::uint64_t last_source_frame_number_ = 0U;
  std::uint64_t last_source_time_ns_ = 0U;
  std::int64_t last_receipt_steady_time_ns_ = 0;

  bool in_contact_ = false;
  bool on_candidate_active_ = false;
  bool off_candidate_active_ = false;
  std::uint64_t on_candidate_start_ns_ = 0U;
  std::uint64_t off_candidate_start_ns_ = 0U;
};

}  // namespace space_assembly_runtime
// 控制器看门狗策略

#include <chrono>

namespace space_assembly_runtime {

struct ControllerWatchdogStatus {
  bool hard_fault = false;
  bool stop_requested = false;
};

class ControllerWatchdogPolicy {
public:
  using Clock = std::chrono::steady_clock;
  using Duration = Clock::duration;
  using TimePoint = Clock::time_point;

  explicit ControllerWatchdogPolicy(Duration retry_period) noexcept;

  void observeStatus(const ControllerWatchdogStatus &status) noexcept;
  bool shouldAttemptStop(TimePoint now) const noexcept;
  void recordStopAttempt(TimePoint now, bool success) noexcept;

  bool stopSucceeded() const noexcept;

private:
  Duration retry_period_;
  TimePoint last_attempt_{};
  bool stop_pending_{false};
  bool has_attempted_{false};
  bool stop_succeeded_{false};
};

} // namespace space_assembly_runtime
// 关节姿态标定策略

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
// 标定与复位共用同一套 Panda 固定限位和 1 mrad 目标安全余量。
bool pandaJointTargetIsSafe(const JointPoseTarget &target) noexcept;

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
