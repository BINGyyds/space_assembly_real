#include "space_assembly_control/controller_state_machine.h"

#include <cmath>

namespace space_assembly_control {

void forceTrackingHoldEndpoint(ReferenceDesiredState *desired) noexcept {
  if (desired == nullptr) {
    return;
  }
  desired->body_twist.setZero();
  desired->body_acceleration.setZero();
  desired->feedforward_wrench_desired_tool.setZero();
}

bool allFinite(const ReferenceDesiredState &desired) noexcept {
  return desired.transform.allFinite() && desired.body_twist.allFinite() &&
         desired.body_acceleration.allFinite() &&
         desired.feedforward_wrench_desired_tool.allFinite() &&
         desired.q_nominal.allFinite() &&
         std::isfinite(desired.trajectory_elapsed_time);
}

void ControllerStateMachine::reset() noexcept {
  state_ = ControllerState::kHold;
  fault_ = ControllerFaultCode::kNone;
  tracking_hold_elapsed_ = 0.0;
}

ControllerTransitionDecision ControllerStateMachine::transition(
    ReferenceEvent event, bool model_healthy, double steady_dt) noexcept {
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

ControllerTransitionDecision ControllerStateMachine::latchFault(
    ControllerFaultCode fault, bool model_healthy) noexcept {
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

ControllerTransitionDecision ControllerStateMachine::latchHardFault(
    ControllerFaultCode fault) noexcept {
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

bool ControllerStateMachine::onFreshTrajectory() noexcept {
  const auto result =
      transition(ReferenceEvent::kFreshTrajectory, true, 0.001);
  return result.state == ControllerState::kTracking &&
         result.fault == ControllerFaultCode::kNone;
}

ControllerState ControllerStateMachine::state() const noexcept {
  return state_;
}

ControllerFaultCode ControllerStateMachine::fault() const noexcept {
  return fault_;
}

ControllerTransitionDecision
ControllerStateMachine::decision() const noexcept {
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
