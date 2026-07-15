#pragma once

#include <cstdint>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace space_assembly_control {

enum class ControllerState : std::uint8_t {
  kHold = 0,
  kTracking = 1,
  kTrackingHold = 2,
  kFaultHold = 3,
  kHardFault = 4
};

enum class ReferenceEvent : std::uint8_t {
  kNone,
  kFreshTrajectory,
  kPreempt,
  kCompleted,
  kHoldRequested,
  kLeaseExpired,
  kCancelled,
  kReferenceFault
};

enum class ControllerFaultCode : std::uint16_t {
  kNone = 0,
  kInvalidHandoff = 1,
  kInvalidPeriod = 2,
  kInvalidModel = 3,
  kRobotError = 4,
  kLowCommandSuccessRate = 5,
  kInvalidReference = 6,
  kAlgorithmFailure = 7,
  kTorqueSafetyFailure = 8,
  kPersistentSaturation = 9
};

struct ReferenceDesiredState {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
  Eigen::Matrix<double, 6, 1> body_twist = Eigen::Matrix<double, 6, 1>::Zero();
  Eigen::Matrix<double, 6, 1> body_acceleration =
      Eigen::Matrix<double, 6, 1>::Zero();
  // 前馈 wrench 表达在当前期望 TCP 坐标系中。
  Eigen::Matrix<double, 6, 1> feedforward_wrench_desired_tcp =
      Eigen::Matrix<double, 6, 1>::Zero();
  Eigen::Matrix<double, 7, 1> q_nominal = Eigen::Matrix<double, 7, 1>::Zero();
  double trajectory_elapsed_time = 0.0;
};

struct ReferenceSelectionResult {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  ReferenceDesiredState desired;
  ReferenceEvent event = ReferenceEvent::kNone;
  std::uint64_t generation = 0;
  double command_age = 0.0;
  ControllerFaultCode fault = ControllerFaultCode::kNone;
};

void forceTrackingHoldEndpoint(ReferenceDesiredState *desired) noexcept;
bool allFinite(const ReferenceDesiredState &desired) noexcept;

struct ControllerTransitionDecision {
  ControllerState state = ControllerState::kHold;
  ControllerFaultCode fault = ControllerFaultCode::kNone;
  bool capture_hold_target = false;
  bool reset_algorithm = false;
  bool clear_active_reference = false;
};

class ControllerStateMachine {
public:
  static constexpr double kTrackingHoldLeaseSeconds = 30.0;

  ControllerStateMachine() = default;

  void reset() noexcept;
  ControllerTransitionDecision transition(ReferenceEvent event,
                                          bool model_healthy,
                                          double steady_dt) noexcept;
  ControllerTransitionDecision latchFault(ControllerFaultCode fault,
                                          bool model_healthy) noexcept;
  ControllerTransitionDecision
  latchHardFault(ControllerFaultCode fault) noexcept;

  ControllerState state() const noexcept;
  ControllerFaultCode fault() const noexcept;

private:
  ControllerTransitionDecision decision() const noexcept;
  ControllerTransitionDecision enterHold() noexcept;

  ControllerState state_{ControllerState::kHold};
  ControllerFaultCode fault_{ControllerFaultCode::kNone};
  double tracking_hold_elapsed_{0.0};
};

} // namespace space_assembly_control

#include <space_assembly_control/franka_model.h>

namespace space_assembly_control {

struct TorqueSafetyLimits {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  math::Vector7d absolute =
      (math::Vector7d() << 60.0, 60.0, 60.0, 60.0, 10.0, 10.0, 10.0).finished();
  math::Vector7d rate = math::Vector7d::Constant(800.0);
  double max_period = 0.005;
  double rate_period_cap = 0.002;
};

struct TorqueSafetyHardLimits {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  math::Vector7d absolute;
  math::Vector7d rate;
};

const TorqueSafetyHardLimits &approvedTorqueSafetyHardLimits() noexcept;

enum class TorqueSafetyStatus {
  kOk,
  kInvalidInput,
  kInvalidPeriod,
  kEmptyInterval,
  kInvalidConfiguration,
  kUninitialized
};

struct TorqueSafetyResult {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  math::Vector7d command = math::Vector7d::Zero();
  TorqueSafetyStatus status = TorqueSafetyStatus::kInvalidInput;
  bool absolute_saturated = false;
  bool rate_saturated = false;
};

class TorqueSafetyGuard {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  explicit TorqueSafetyGuard(const TorqueSafetyLimits &limits);

  bool valid() const noexcept;
  bool initialize(const math::Vector7d &handoff_torque);
  TorqueSafetyResult previewNormal(const math::Vector7d &desired_torque,
                                   double steady_dt) noexcept;
  TorqueSafetyResult holdTrustedCommand() noexcept;
  bool commitNormalPreview() noexcept;
  void discardNormalPreview() noexcept;
  TorqueSafetyResult applyEmergencyZero(double steady_dt) noexcept;

private:
  TorqueSafetyResult resultWithStatus(TorqueSafetyStatus status) const noexcept;

  TorqueSafetyLimits limits_;
  math::Vector7d trusted_command_ = math::Vector7d::Zero();
  math::Vector7d pending_command_ = math::Vector7d::Zero();
  bool configuration_valid_ = false;
  bool trusted_ = false;
  bool pending_preview_ = false;
};

} // namespace space_assembly_control

namespace space_assembly_control {

enum class ControllerCandidate : std::uint8_t {
  kHold,
  kTracking,
  kPeriodOverrunHold,
  kEmergencyZero
};

struct ControllerCoreDecision {
  ControllerState state = ControllerState::kHold;
  ControllerFaultCode fault = ControllerFaultCode::kNone;
  ControllerCandidate candidate = ControllerCandidate::kHold;
  bool capture_hold_target = false;
  bool reset_algorithm = false;
  bool clear_active_reference = false;
  bool stop_requested = false;
};

struct ControllerCoreOutput {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  bool write_command = false;
  math::Vector7d command = math::Vector7d::Zero();
  ControllerState state = ControllerState::kHold;
  ControllerFaultCode fault = ControllerFaultCode::kNone;
  bool capture_hold_target = false;
  bool reset_algorithm = false;
  bool clear_active_reference = false;
  bool reapply_hold_candidate = false;
  bool stop_requested = false;
  bool absolute_saturated = false;
  bool rate_saturated = false;
  double absolute_saturation_duration = 0.0;
  double rate_saturation_duration = 0.0;
};

class ControllerCore {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  static constexpr std::uint32_t kConsecutivePeriodOverrunFaultCount = 5U;

  explicit ControllerCore(const TorqueSafetyLimits &limits);

  bool valid() const noexcept;
  bool restart(const math::Vector7d &handoff_torque);
  ControllerCoreDecision decide(ReferenceEvent event,
                                ControllerFaultCode reference_fault,
                                bool model_healthy, double steady_dt) noexcept;
  ControllerCoreDecision latchAlgorithmFailure(bool model_healthy) noexcept;
  ControllerCoreDecision latchHardFault(ControllerFaultCode fault) noexcept;
  ControllerCoreOutput apply(const ControllerCoreDecision &decision,
                             const math::Vector7d *candidate, double steady_dt);
  ControllerCoreOutput
  applyFaultHoldCandidate(const math::Vector7d &hold_candidate,
                          double steady_dt);
  ControllerCoreOutput
  finalizeCommand(const ControllerCoreOutput &proposed) noexcept;

  ControllerState state() const noexcept;
  ControllerFaultCode fault() const noexcept;

private:
  ControllerCoreDecision
  makeDecision(const ControllerTransitionDecision &transition) const noexcept;
  ControllerCoreDecision currentDecision() const noexcept;
  ControllerCoreOutput
  makeOutput(const ControllerCoreDecision &decision) const noexcept;
  ControllerCoreOutput applyEmergency(const ControllerCoreDecision &decision,
                                      double steady_dt);

  ControllerStateMachine state_machine_;
  TorqueSafetyGuard safety_guard_;
  double max_period_{0.0};
  std::uint32_t consecutive_period_overruns_{0U};
  double absolute_saturation_duration_{0.0};
  double rate_saturation_duration_{0.0};
};

} // namespace space_assembly_control

#include <cstdint>

namespace space_assembly_control {

enum class RobotHealthFault : std::uint8_t {
  kNone = 0,
  kInvalidPeriod,
  kInvalidData,
  kRobotError,
  kLowCommandSuccessRate
};

struct RobotHealthData {
  bool robot_mode_move = false;
  bool has_robot_error = false;
  double control_command_success_rate = 1.0;
};

class RobotHealthGate {
public:
  static constexpr double kMinimumCommandSuccessRate = 0.95;
  static constexpr double kLowSuccessFaultSeconds = 0.100;

  void reset() noexcept;
  RobotHealthFault update(const RobotHealthData &data,
                          double steady_dt) noexcept;
  RobotHealthFault fault() const noexcept;

private:
  RobotHealthFault fault_{RobotHealthFault::kNone};
  double low_success_duration_{0.0};
};

} // namespace space_assembly_control
