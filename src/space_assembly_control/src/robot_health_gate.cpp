#include "space_assembly_control/robot_health_gate.h"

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
  if (!std::isfinite(steady_dt) || steady_dt <= 0.0 ||
      !std::isfinite(data.control_command_success_rate)) {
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
