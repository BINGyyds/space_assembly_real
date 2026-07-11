#include "space_assembly_control/controller_status_publish_gate.h"

#include <cmath>

namespace space_assembly_control {

void ControllerStatusPublishGate::reset() noexcept {
  accumulated_period_ = 0.0;
  hard_fault_status_published_ = false;
}

bool ControllerStatusPublishGate::shouldAttempt(
    bool hard_fault_stop_requested, double control_period,
    double publish_interval) noexcept {
  const bool valid_control_period =
      std::isfinite(control_period) && control_period > 0.0;
  if (valid_control_period) {
    accumulated_period_ += control_period;
    if (!std::isfinite(accumulated_period_)) {
      accumulated_period_ =
          std::isfinite(publish_interval) && publish_interval > 0.0
              ? publish_interval
              : 0.0;
    }
  }
  if (hard_fault_stop_requested &&
      (!hard_fault_status_published_ || !valid_control_period)) {
    return true;
  }
  return std::isfinite(publish_interval) && publish_interval > 0.0 &&
         accumulated_period_ >= publish_interval;
}

void ControllerStatusPublishGate::recordPublished(
    bool hard_fault_stop_requested) noexcept {
  accumulated_period_ = 0.0;
  if (hard_fault_stop_requested) {
    hard_fault_status_published_ = true;
  }
}

} // namespace space_assembly_control
