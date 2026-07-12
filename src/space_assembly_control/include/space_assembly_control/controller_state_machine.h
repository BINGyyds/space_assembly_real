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
  Eigen::Matrix<double, 6, 1> body_twist =
      Eigen::Matrix<double, 6, 1>::Zero();
  Eigen::Matrix<double, 6, 1> body_acceleration =
      Eigen::Matrix<double, 6, 1>::Zero();
  Eigen::Matrix<double, 6, 1> feedforward_wrench_desired_tool =
      Eigen::Matrix<double, 6, 1>::Zero();
  Eigen::Matrix<double, 7, 1> q_nominal =
      Eigen::Matrix<double, 7, 1>::Zero();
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

  bool onFreshTrajectory() noexcept;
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
