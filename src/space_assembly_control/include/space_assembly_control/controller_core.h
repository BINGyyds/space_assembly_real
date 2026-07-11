#pragma once

#include "space_assembly_control/controller_state_machine.h"
#include "space_assembly_control/torque_safety_guard.h"

namespace space_assembly_control {

enum class ControllerCandidate : std::uint8_t {
  kHold,
  kTracking,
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

  explicit ControllerCore(const TorqueSafetyLimits &limits);

  bool valid() const noexcept;
  bool restart(const math::Vector7d &handoff_torque);
  ControllerCoreDecision decide(ReferenceEvent event,
                                ControllerFaultCode reference_fault,
                                bool model_healthy, double steady_dt) noexcept;
  ControllerCoreDecision latchAlgorithmFailure(bool model_healthy) noexcept;
  ControllerCoreDecision
  latchHardFault(ControllerFaultCode fault) noexcept;
  ControllerCoreOutput apply(const ControllerCoreDecision &decision,
                             const math::Vector7d *candidate,
                             double steady_dt);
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
  double absolute_saturation_duration_{0.0};
  double rate_saturation_duration_{0.0};
};

} // namespace space_assembly_control
