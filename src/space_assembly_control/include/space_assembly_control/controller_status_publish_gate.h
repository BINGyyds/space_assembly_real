#pragma once

namespace space_assembly_control {

class ControllerStatusPublishGate {
public:
  void reset() noexcept;
  bool shouldAttempt(bool hard_fault_stop_requested, double control_period,
                     double publish_interval) noexcept;
  void recordPublished(bool hard_fault_stop_requested) noexcept;

private:
  double accumulated_period_{0.0};
  bool hard_fault_status_published_{false};
};

} // namespace space_assembly_control
