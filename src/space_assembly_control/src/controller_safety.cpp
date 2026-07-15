#include "space_assembly_control/controller_safety.h"

#include <cmath>

namespace space_assembly_control {

void forceTrackingHoldEndpoint(ReferenceDesiredState *desired) noexcept {
  if (desired == nullptr) {
    return;
  }
  desired->body_twist.setZero();
  desired->body_acceleration.setZero();
  desired->feedforward_wrench_desired_tcp.setZero();
}

bool allFinite(const ReferenceDesiredState &desired) noexcept {
  return desired.transform.allFinite() && desired.body_twist.allFinite() &&
         desired.body_acceleration.allFinite() &&
         desired.feedforward_wrench_desired_tcp.allFinite() &&
         desired.q_nominal.allFinite() &&
         std::isfinite(desired.trajectory_elapsed_time);
}

void ControllerStateMachine::reset() noexcept {
  state_ = ControllerState::kHold;
  fault_ = ControllerFaultCode::kNone;
  tracking_hold_elapsed_ = 0.0;
}

ControllerTransitionDecision
ControllerStateMachine::transition(ReferenceEvent event, bool model_healthy,
                                   double steady_dt) noexcept {
  if (state_ == ControllerState::kHardFault) {
    return decision();
  }
  if (!model_healthy) {
    return latchHardFault(ControllerFaultCode::kInvalidModel);
  }
  if (!std::isfinite(steady_dt) || steady_dt <= 0.0) {
    return latchHardFault(ControllerFaultCode::kInvalidPeriod);
  }
  if (state_ == ControllerState::kFaultHold) {
    return decision();
  }
  if (event == ReferenceEvent::kReferenceFault) {
    return latchFault(ControllerFaultCode::kInvalidReference, true);
  }
  if (event == ReferenceEvent::kCancelled) {
    if (state_ == ControllerState::kTracking ||
        state_ == ControllerState::kTrackingHold) {
      return enterHold();
    }
    auto result = decision();
    result.clear_active_reference = true;
    return result;
  }

  ControllerTransitionDecision result;
  switch (state_) {
  case ControllerState::kHold:
    if (event == ReferenceEvent::kFreshTrajectory) {
      state_ = ControllerState::kTracking;
      result.reset_algorithm = true;
    } else if (event == ReferenceEvent::kPreempt) {
      return latchFault(ControllerFaultCode::kInvalidHandoff, true);
    }
    break;
  case ControllerState::kTracking:
    if (event == ReferenceEvent::kCompleted ||
        event == ReferenceEvent::kLeaseExpired) {
      return enterHold();
    }
    if (event == ReferenceEvent::kHoldRequested) {
      state_ = ControllerState::kTrackingHold;
      tracking_hold_elapsed_ = 0.0;
    }
    break;
  case ControllerState::kTrackingHold:
    if (event == ReferenceEvent::kFreshTrajectory ||
        event == ReferenceEvent::kPreempt) {
      state_ = ControllerState::kTracking;
      tracking_hold_elapsed_ = 0.0;
    } else if (event == ReferenceEvent::kCompleted ||
               event == ReferenceEvent::kLeaseExpired) {
      return enterHold();
    }
    break;
  case ControllerState::kFaultHold:
  case ControllerState::kHardFault:
    break;
  }

  if (state_ == ControllerState::kTrackingHold) {
    tracking_hold_elapsed_ += steady_dt;
    if (tracking_hold_elapsed_ >= kTrackingHoldLeaseSeconds) {
      return enterHold();
    }
  }

  const bool reset_algorithm = result.reset_algorithm;
  result = decision();
  result.reset_algorithm = reset_algorithm;
  return result;
}

ControllerTransitionDecision
ControllerStateMachine::latchFault(ControllerFaultCode fault,
                                   bool model_healthy) noexcept {
  if (state_ == ControllerState::kHardFault ||
      state_ == ControllerState::kFaultHold) {
    return decision();
  }
  if (!model_healthy) {
    return latchHardFault(ControllerFaultCode::kInvalidModel);
  }
  state_ = ControllerState::kFaultHold;
  fault_ = fault == ControllerFaultCode::kNone
               ? ControllerFaultCode::kTorqueSafetyFailure
               : fault;
  tracking_hold_elapsed_ = 0.0;
  auto result = decision();
  result.capture_hold_target = true;
  result.clear_active_reference = true;
  return result;
}

ControllerTransitionDecision
ControllerStateMachine::latchHardFault(ControllerFaultCode fault) noexcept {
  if (state_ != ControllerState::kHardFault) {
    state_ = ControllerState::kHardFault;
    fault_ = fault == ControllerFaultCode::kNone
                 ? ControllerFaultCode::kTorqueSafetyFailure
                 : fault;
    tracking_hold_elapsed_ = 0.0;
  }
  auto result = decision();
  result.clear_active_reference = true;
  return result;
}

ControllerState ControllerStateMachine::state() const noexcept {
  return state_;
}

ControllerFaultCode ControllerStateMachine::fault() const noexcept {
  return fault_;
}

ControllerTransitionDecision ControllerStateMachine::decision() const noexcept {
  ControllerTransitionDecision result;
  result.state = state_;
  result.fault = fault_;
  return result;
}

ControllerTransitionDecision ControllerStateMachine::enterHold() noexcept {
  state_ = ControllerState::kHold;
  fault_ = ControllerFaultCode::kNone;
  tracking_hold_elapsed_ = 0.0;
  auto result = decision();
  result.capture_hold_target = true;
  result.clear_active_reference = true;
  return result;
}

} // namespace space_assembly_control

#include <algorithm>
#include <cmath>

namespace space_assembly_control {

const TorqueSafetyHardLimits &approvedTorqueSafetyHardLimits() noexcept {
  static const TorqueSafetyHardLimits limits{
      (math::Vector7d() << 60.0, 60.0, 60.0, 60.0, 10.0, 10.0, 10.0).finished(),
      math::Vector7d::Constant(800.0)};
  return limits;
}

namespace {
namespace torque_safety_guard_detail {

constexpr double kApprovedMaxPeriod = 0.005;
constexpr double kApprovedRatePeriodCap = 0.002;

bool vectorAllFinite(const math::Vector7d &values) {
  for (Eigen::Index index = 0; index < values.size(); ++index) {
    if (!std::isfinite(values[index])) {
      return false;
    }
  }
  return true;
}

bool limitsAreValid(const TorqueSafetyLimits &limits) {
  const auto &hard = approvedTorqueSafetyHardLimits();
  for (Eigen::Index index = 0; index < limits.absolute.size(); ++index) {
    if (!std::isfinite(limits.absolute[index]) ||
        limits.absolute[index] <= 0.0 ||
        limits.absolute[index] > hard.absolute[index] ||
        !std::isfinite(limits.rate[index]) || limits.rate[index] <= 0.0 ||
        limits.rate[index] > hard.rate[index]) {
      return false;
    }
  }
  if (!std::isfinite(limits.max_period) || limits.max_period <= 0.0 ||
      limits.max_period > kApprovedMaxPeriod) {
    return false;
  }
  return std::isfinite(limits.rate_period_cap) &&
         limits.rate_period_cap > 0.0 &&
         limits.rate_period_cap <= limits.max_period &&
         limits.rate_period_cap <= kApprovedRatePeriodCap;
}

} // namespace torque_safety_guard_detail
} // namespace
using namespace torque_safety_guard_detail;
TorqueSafetyGuard::TorqueSafetyGuard(const TorqueSafetyLimits &limits)
    : limits_(limits), configuration_valid_(limitsAreValid(limits_)) {}

bool TorqueSafetyGuard::valid() const noexcept { return configuration_valid_; }

bool TorqueSafetyGuard::initialize(const math::Vector7d &handoff_torque) {
  trusted_ = false;
  trusted_command_.setZero();
  discardNormalPreview();
  if (!configuration_valid_ || !vectorAllFinite(handoff_torque)) {
    return false;
  }

  const auto &hard = approvedTorqueSafetyHardLimits();
  for (Eigen::Index index = 0; index < handoff_torque.size(); ++index) {
    if (std::abs(handoff_torque[index]) > hard.absolute[index]) {
      return false;
    }
  }

  trusted_command_ = handoff_torque;
  trusted_ = true;
  return true;
}

TorqueSafetyResult
TorqueSafetyGuard::previewNormal(const math::Vector7d &desired_torque,
                                 double steady_dt) noexcept {
  discardNormalPreview();
  if (!configuration_valid_) {
    return resultWithStatus(TorqueSafetyStatus::kInvalidConfiguration);
  }
  if (!vectorAllFinite(desired_torque)) {
    return resultWithStatus(TorqueSafetyStatus::kInvalidInput);
  }
  if (!trusted_) {
    return resultWithStatus(TorqueSafetyStatus::kUninitialized);
  }
  if (!std::isfinite(steady_dt) || steady_dt <= 0.0 ||
      steady_dt > limits_.max_period) {
    return resultWithStatus(TorqueSafetyStatus::kInvalidPeriod);
  }

  const auto &hard = approvedTorqueSafetyHardLimits();
  const double rate_period = std::min(steady_dt, limits_.rate_period_cap);
  math::Vector7d lower;
  math::Vector7d upper;
  math::Vector7d absolute_lower;
  math::Vector7d absolute_upper;
  math::Vector7d slew_lower;
  math::Vector7d slew_upper;
  for (Eigen::Index index = 0; index < desired_torque.size(); ++index) {
    absolute_lower[index] =
        std::max(-limits_.absolute[index], -hard.absolute[index]);
    absolute_upper[index] =
        std::min(limits_.absolute[index], hard.absolute[index]);
    const double max_delta = limits_.rate[index] * rate_period;
    slew_lower[index] = trusted_command_[index] - max_delta;
    slew_upper[index] = trusted_command_[index] + max_delta;
    lower[index] = std::max(absolute_lower[index], slew_lower[index]);
    upper[index] = std::min(absolute_upper[index], slew_upper[index]);
    if (lower[index] > upper[index]) {
      return resultWithStatus(TorqueSafetyStatus::kEmptyInterval);
    }
  }

  TorqueSafetyResult result;
  result.status = TorqueSafetyStatus::kOk;
  for (Eigen::Index index = 0; index < desired_torque.size(); ++index) {
    const double absolute_limited =
        std::max(absolute_lower[index],
                 std::min(absolute_upper[index], desired_torque[index]));
    if (absolute_limited != desired_torque[index]) {
      result.absolute_saturated = true;
    }
    if (absolute_limited < slew_lower[index] ||
        absolute_limited > slew_upper[index]) {
      result.rate_saturated = true;
    }
    result.command[index] =
        std::max(lower[index], std::min(upper[index], absolute_limited));
  }
  pending_command_ = result.command;
  pending_preview_ = true;
  return result;
}

TorqueSafetyResult TorqueSafetyGuard::holdTrustedCommand() noexcept {
  discardNormalPreview();
  if (!configuration_valid_) {
    return resultWithStatus(TorqueSafetyStatus::kInvalidConfiguration);
  }
  if (!trusted_) {
    return resultWithStatus(TorqueSafetyStatus::kUninitialized);
  }
  TorqueSafetyResult result;
  result.command = trusted_command_;
  result.status = TorqueSafetyStatus::kOk;
  return result;
}

bool TorqueSafetyGuard::commitNormalPreview() noexcept {
  if (!pending_preview_) {
    return false;
  }
  trusted_command_ = pending_command_;
  pending_preview_ = false;
  pending_command_.setZero();
  return true;
}

void TorqueSafetyGuard::discardNormalPreview() noexcept {
  pending_preview_ = false;
  pending_command_.setZero();
}

TorqueSafetyResult
TorqueSafetyGuard::applyEmergencyZero(double steady_dt) noexcept {
  discardNormalPreview();
  if (!configuration_valid_) {
    return resultWithStatus(TorqueSafetyStatus::kInvalidConfiguration);
  }
  if (!trusted_) {
    return resultWithStatus(TorqueSafetyStatus::kUninitialized);
  }
  if (!std::isfinite(steady_dt) || steady_dt <= 0.0) {
    return resultWithStatus(TorqueSafetyStatus::kInvalidPeriod);
  }

  const auto &hard = approvedTorqueSafetyHardLimits();
  const double rate_period = std::min(steady_dt, kApprovedRatePeriodCap);
  TorqueSafetyResult result;
  result.status = TorqueSafetyStatus::kOk;
  for (Eigen::Index index = 0; index < trusted_command_.size(); ++index) {
    const double previous = trusted_command_[index];
    const double max_delta = hard.rate[index] * rate_period;
    double next = previous;
    if (previous > 0.0) {
      next = std::max(0.0, previous - max_delta);
    } else if (previous < 0.0) {
      next = std::min(0.0, previous + max_delta);
    }
    result.command[index] =
        std::max(-hard.absolute[index], std::min(hard.absolute[index], next));
    if (result.command[index] != 0.0) {
      result.rate_saturated = true;
    }
  }
  trusted_command_ = result.command;
  return result;
}

TorqueSafetyResult
TorqueSafetyGuard::resultWithStatus(TorqueSafetyStatus status) const noexcept {
  TorqueSafetyResult result;
  result.status = status;
  if (trusted_) {
    result.command = trusted_command_;
  }
  return result;
}

} // namespace space_assembly_control

#include <cmath>

namespace space_assembly_control {
namespace {
namespace controller_core_detail {

constexpr double kAbsoluteSaturationFaultSeconds = 0.100;
constexpr double kRateSaturationFaultSeconds = 0.500;

ControllerFaultCode faultForSafetyStatus(TorqueSafetyStatus status) {
  return status == TorqueSafetyStatus::kInvalidPeriod
             ? ControllerFaultCode::kInvalidPeriod
             : ControllerFaultCode::kTorqueSafetyFailure;
}

} // namespace controller_core_detail
} // namespace
using namespace controller_core_detail;
ControllerCore::ControllerCore(const TorqueSafetyLimits &limits)
    : safety_guard_(limits), max_period_(limits.max_period) {}

bool ControllerCore::valid() const noexcept { return safety_guard_.valid(); }

bool ControllerCore::restart(const math::Vector7d &handoff_torque) {
  state_machine_.reset();
  consecutive_period_overruns_ = 0U;
  absolute_saturation_duration_ = 0.0;
  rate_saturation_duration_ = 0.0;
  if (!safety_guard_.valid()) {
    state_machine_.latchHardFault(ControllerFaultCode::kTorqueSafetyFailure);
    return false;
  }
  if (!safety_guard_.initialize(handoff_torque)) {
    state_machine_.latchHardFault(ControllerFaultCode::kInvalidHandoff);
    return false;
  }
  return true;
}

ControllerCoreDecision
ControllerCore::decide(ReferenceEvent event,
                       ControllerFaultCode reference_fault, bool model_healthy,
                       double steady_dt) noexcept {
  ControllerTransitionDecision transition;
  if (!std::isfinite(steady_dt) || steady_dt <= 0.0) {
    transition =
        state_machine_.latchHardFault(ControllerFaultCode::kInvalidPeriod);
  } else if (!model_healthy) {
    transition =
        state_machine_.latchHardFault(ControllerFaultCode::kInvalidModel);
  } else {
    const bool period_overrun = steady_dt > max_period_;
    if (period_overrun) {
      ++consecutive_period_overruns_;
      if (consecutive_period_overruns_ >= kConsecutivePeriodOverrunFaultCount) {
        transition =
            state_machine_.latchHardFault(ControllerFaultCode::kInvalidPeriod);
        return makeDecision(transition);
      }
    } else {
      consecutive_period_overruns_ = 0U;
    }

    if (event == ReferenceEvent::kReferenceFault &&
        reference_fault != ControllerFaultCode::kNone &&
        reference_fault != ControllerFaultCode::kInvalidReference) {
      transition = state_machine_.latchFault(reference_fault, true);
    } else {
      transition = state_machine_.transition(
          event, true, period_overrun ? max_period_ : steady_dt);
    }
    ControllerCoreDecision decision = makeDecision(transition);
    if (period_overrun && decision.state != ControllerState::kHardFault) {
      decision.candidate = ControllerCandidate::kPeriodOverrunHold;
      decision.reset_algorithm = true;
    }
    return decision;
  }
  return makeDecision(transition);
}

ControllerCoreDecision
ControllerCore::latchAlgorithmFailure(bool model_healthy) noexcept {
  return makeDecision(state_machine_.latchFault(
      ControllerFaultCode::kAlgorithmFailure, model_healthy));
}

ControllerCoreDecision
ControllerCore::latchHardFault(ControllerFaultCode fault) noexcept {
  return makeDecision(state_machine_.latchHardFault(fault));
}

ControllerCoreOutput
ControllerCore::apply(const ControllerCoreDecision &decision,
                      const math::Vector7d *candidate, double steady_dt) {
  if (state_machine_.state() == ControllerState::kHardFault) {
    return applyEmergency(decision, steady_dt);
  }
  if (decision.candidate == ControllerCandidate::kPeriodOverrunHold) {
    const TorqueSafetyResult safety = safety_guard_.holdTrustedCommand();
    if (safety.status != TorqueSafetyStatus::kOk) {
      const auto hard = makeDecision(
          state_machine_.latchHardFault(faultForSafetyStatus(safety.status)));
      return applyEmergency(hard, steady_dt);
    }
    ControllerCoreOutput output = makeOutput(decision);
    output.write_command = true;
    output.command = safety.command;
    return output;
  }
  if (candidate == nullptr) {
    const auto hard = makeDecision(state_machine_.latchHardFault(
        ControllerFaultCode::kTorqueSafetyFailure));
    return applyEmergency(hard, steady_dt);
  }

  const TorqueSafetyResult safety =
      safety_guard_.previewNormal(*candidate, steady_dt);
  if (safety.status != TorqueSafetyStatus::kOk) {
    const auto hard = makeDecision(
        state_machine_.latchHardFault(faultForSafetyStatus(safety.status)));
    return applyEmergency(hard, steady_dt);
  }

  absolute_saturation_duration_ =
      safety.absolute_saturated ? absolute_saturation_duration_ + steady_dt
                                : 0.0;
  rate_saturation_duration_ =
      safety.rate_saturated ? rate_saturation_duration_ + steady_dt : 0.0;

  ControllerCoreDecision effective_decision = decision;
  if (state_machine_.state() != ControllerState::kFaultHold &&
      (absolute_saturation_duration_ >= kAbsoluteSaturationFaultSeconds ||
       rate_saturation_duration_ >= kRateSaturationFaultSeconds)) {
    effective_decision = makeDecision(state_machine_.latchFault(
        ControllerFaultCode::kPersistentSaturation, true));
    safety_guard_.discardNormalPreview();
    ControllerCoreOutput output = makeOutput(effective_decision);
    output.reapply_hold_candidate = true;
    output.absolute_saturated = safety.absolute_saturated;
    output.rate_saturated = safety.rate_saturated;
    output.absolute_saturation_duration = absolute_saturation_duration_;
    output.rate_saturation_duration = rate_saturation_duration_;
    return output;
  }
  if (!safety_guard_.commitNormalPreview()) {
    const auto hard = makeDecision(state_machine_.latchHardFault(
        ControllerFaultCode::kTorqueSafetyFailure));
    return applyEmergency(hard, steady_dt);
  }

  ControllerCoreOutput output = makeOutput(effective_decision);
  output.write_command = true;
  output.command = safety.command;
  output.absolute_saturated = safety.absolute_saturated;
  output.rate_saturated = safety.rate_saturated;
  output.absolute_saturation_duration = absolute_saturation_duration_;
  output.rate_saturation_duration = rate_saturation_duration_;
  return output;
}

ControllerCoreOutput
ControllerCore::applyFaultHoldCandidate(const math::Vector7d &hold_candidate,
                                        double steady_dt) {
  if (state_machine_.state() != ControllerState::kFaultHold) {
    const auto hard = makeDecision(state_machine_.latchHardFault(
        ControllerFaultCode::kTorqueSafetyFailure));
    return applyEmergency(hard, steady_dt);
  }

  const TorqueSafetyResult safety =
      safety_guard_.previewNormal(hold_candidate, steady_dt);
  if (safety.status != TorqueSafetyStatus::kOk) {
    const auto hard = makeDecision(
        state_machine_.latchHardFault(faultForSafetyStatus(safety.status)));
    return applyEmergency(hard, steady_dt);
  }
  if (!safety_guard_.commitNormalPreview()) {
    const auto hard = makeDecision(state_machine_.latchHardFault(
        ControllerFaultCode::kTorqueSafetyFailure));
    return applyEmergency(hard, steady_dt);
  }

  ControllerCoreOutput output = makeOutput(currentDecision());
  output.write_command = true;
  output.command = safety.command;
  output.absolute_saturated = safety.absolute_saturated;
  output.rate_saturated = safety.rate_saturated;
  return output;
}

ControllerCoreOutput
ControllerCore::finalizeCommand(const ControllerCoreOutput &proposed) noexcept {
  if (!proposed.write_command || proposed.command.allFinite()) {
    return proposed;
  }
  const auto hard = latchHardFault(ControllerFaultCode::kTorqueSafetyFailure);
  ControllerCoreOutput output = makeOutput(hard);
  output.command.setZero();
  output.write_command = false;
  return output;
}

ControllerState ControllerCore::state() const noexcept {
  return state_machine_.state();
}

ControllerFaultCode ControllerCore::fault() const noexcept {
  return state_machine_.fault();
}

ControllerCoreDecision ControllerCore::makeDecision(
    const ControllerTransitionDecision &transition) const noexcept {
  ControllerCoreDecision result;
  result.state = transition.state;
  result.fault = transition.fault;
  result.capture_hold_target = transition.capture_hold_target;
  result.reset_algorithm = transition.reset_algorithm;
  result.clear_active_reference = transition.clear_active_reference;
  result.stop_requested = transition.state == ControllerState::kHardFault;
  switch (transition.state) {
  case ControllerState::kHold:
  case ControllerState::kFaultHold:
    result.candidate = ControllerCandidate::kHold;
    break;
  case ControllerState::kTracking:
  case ControllerState::kTrackingHold:
    result.candidate = ControllerCandidate::kTracking;
    break;
  case ControllerState::kHardFault:
    result.candidate = ControllerCandidate::kEmergencyZero;
    break;
  }
  return result;
}

ControllerCoreDecision ControllerCore::currentDecision() const noexcept {
  ControllerTransitionDecision transition;
  transition.state = state_machine_.state();
  transition.fault = state_machine_.fault();
  return makeDecision(transition);
}

ControllerCoreOutput ControllerCore::makeOutput(
    const ControllerCoreDecision &decision) const noexcept {
  ControllerCoreOutput output;
  output.state = state_machine_.state();
  output.fault = state_machine_.fault();
  output.capture_hold_target = decision.capture_hold_target;
  output.reset_algorithm = decision.reset_algorithm;
  output.clear_active_reference = decision.clear_active_reference;
  output.stop_requested = output.state == ControllerState::kHardFault;
  output.absolute_saturation_duration = absolute_saturation_duration_;
  output.rate_saturation_duration = rate_saturation_duration_;
  return output;
}

ControllerCoreOutput
ControllerCore::applyEmergency(const ControllerCoreDecision &decision,
                               double steady_dt) {
  const TorqueSafetyResult safety = safety_guard_.applyEmergencyZero(steady_dt);
  ControllerCoreOutput output = makeOutput(decision);
  output.write_command = safety.status == TorqueSafetyStatus::kOk;
  if (output.write_command) {
    output.command = safety.command;
  }
  output.absolute_saturated = safety.absolute_saturated;
  output.rate_saturated = safety.rate_saturated;
  return output;
}

} // namespace space_assembly_control

#include <cmath>

namespace space_assembly_control {

void RobotHealthGate::reset() noexcept {
  fault_ = RobotHealthFault::kNone;
  low_success_duration_ = 0.0;
}

RobotHealthFault RobotHealthGate::update(const RobotHealthData &data,
                                         double steady_dt) noexcept {
  if (fault_ != RobotHealthFault::kNone) {
    return fault_;
  }
  if (!std::isfinite(steady_dt) || steady_dt <= 0.0) {
    fault_ = RobotHealthFault::kInvalidPeriod;
    return fault_;
  }
  if (!std::isfinite(data.control_command_success_rate)) {
    fault_ = RobotHealthFault::kInvalidData;
    return fault_;
  }
  if (!data.robot_mode_move || data.has_robot_error) {
    fault_ = RobotHealthFault::kRobotError;
    return fault_;
  }
  if (data.control_command_success_rate < kMinimumCommandSuccessRate) {
    low_success_duration_ += steady_dt;
    if (!std::isfinite(low_success_duration_)) {
      fault_ = RobotHealthFault::kInvalidData;
    } else if (low_success_duration_ >= kLowSuccessFaultSeconds) {
      fault_ = RobotHealthFault::kLowCommandSuccessRate;
    }
  } else {
    low_success_duration_ = 0.0;
  }
  return fault_;
}

RobotHealthFault RobotHealthGate::fault() const noexcept { return fault_; }

} // namespace space_assembly_control
