#include "space_assembly_control/controller_core.h"

#include <cmath>

namespace space_assembly_control {
namespace {

constexpr double kAbsoluteSaturationFaultSeconds = 0.100;
constexpr double kRateSaturationFaultSeconds = 0.500;

ControllerFaultCode faultForSafetyStatus(TorqueSafetyStatus status) {
  return status == TorqueSafetyStatus::kInvalidPeriod
             ? ControllerFaultCode::kInvalidPeriod
             : ControllerFaultCode::kTorqueSafetyFailure;
}

} // namespace

ControllerCore::ControllerCore(const TorqueSafetyLimits &limits)
    : safety_guard_(limits), max_period_(limits.max_period) {}

bool ControllerCore::valid() const noexcept { return safety_guard_.valid(); }

bool ControllerCore::restart(const math::Vector7d &handoff_torque) {
  state_machine_.reset();
  absolute_saturation_duration_ = 0.0;
  rate_saturation_duration_ = 0.0;
  if (!safety_guard_.valid()) {
    state_machine_.latchHardFault(
        ControllerFaultCode::kTorqueSafetyFailure);
    return false;
  }
  if (!safety_guard_.initialize(handoff_torque)) {
    state_machine_.latchHardFault(ControllerFaultCode::kInvalidHandoff);
    return false;
  }
  return true;
}

ControllerCoreDecision ControllerCore::decide(
    ReferenceEvent event, ControllerFaultCode reference_fault,
    bool model_healthy, double steady_dt) noexcept {
  ControllerTransitionDecision transition;
  if (!std::isfinite(steady_dt) || steady_dt <= 0.0 ||
      steady_dt > max_period_) {
    transition =
        state_machine_.latchHardFault(ControllerFaultCode::kInvalidPeriod);
  } else if (!model_healthy) {
    transition =
        state_machine_.latchHardFault(ControllerFaultCode::kInvalidModel);
  } else if (event == ReferenceEvent::kReferenceFault &&
             reference_fault != ControllerFaultCode::kNone &&
             reference_fault != ControllerFaultCode::kInvalidReference) {
    transition = state_machine_.latchFault(reference_fault, true);
  } else {
    transition = state_machine_.transition(event, true, steady_dt);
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

ControllerCoreOutput ControllerCore::apply(
    const ControllerCoreDecision &decision, const math::Vector7d *candidate,
    double steady_dt) {
  if (state_machine_.state() == ControllerState::kHardFault) {
    return applyEmergency(decision, steady_dt);
  }
  if (candidate == nullptr) {
    const auto hard = makeDecision(state_machine_.latchHardFault(
        ControllerFaultCode::kTorqueSafetyFailure));
    return applyEmergency(hard, steady_dt);
  }

  const TorqueSafetyResult safety =
      safety_guard_.previewNormal(*candidate, steady_dt);
  if (safety.status != TorqueSafetyStatus::kOk) {
    const auto hard = makeDecision(state_machine_.latchHardFault(
        faultForSafetyStatus(safety.status)));
    return applyEmergency(hard, steady_dt);
  }

  absolute_saturation_duration_ =
      safety.absolute_saturated
          ? absolute_saturation_duration_ + steady_dt
          : 0.0;
  rate_saturation_duration_ =
      safety.rate_saturated ? rate_saturation_duration_ + steady_dt : 0.0;

  ControllerCoreDecision effective_decision = decision;
  if (state_machine_.state() != ControllerState::kFaultHold &&
      (absolute_saturation_duration_ >=
           kAbsoluteSaturationFaultSeconds ||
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

ControllerCoreOutput ControllerCore::applyFaultHoldCandidate(
    const math::Vector7d &hold_candidate, double steady_dt) {
  if (state_machine_.state() != ControllerState::kFaultHold) {
    const auto hard = makeDecision(state_machine_.latchHardFault(
        ControllerFaultCode::kTorqueSafetyFailure));
    return applyEmergency(hard, steady_dt);
  }

  const TorqueSafetyResult safety =
      safety_guard_.previewNormal(hold_candidate, steady_dt);
  if (safety.status != TorqueSafetyStatus::kOk) {
    const auto hard = makeDecision(state_machine_.latchHardFault(
        faultForSafetyStatus(safety.status)));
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

ControllerCoreOutput ControllerCore::finalizeCommand(
    const ControllerCoreOutput &proposed) noexcept {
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

ControllerCoreOutput ControllerCore::applyEmergency(
    const ControllerCoreDecision &decision, double steady_dt) {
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
