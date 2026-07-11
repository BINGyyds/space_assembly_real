#include "space_assembly_runtime/controller_watchdog_policy.h"

namespace space_assembly_runtime {

ControllerWatchdogPolicy::ControllerWatchdogPolicy(
    Duration retry_period) noexcept
    : retry_period_(retry_period < Duration::zero() ? Duration::zero()
                                                    : retry_period) {}

void ControllerWatchdogPolicy::observeStatus(
    const ControllerWatchdogStatus &status) noexcept {
  if (!status.hard_fault && !status.stop_requested) {
    stop_pending_ = false;
    has_attempted_ = false;
    stop_succeeded_ = false;
    last_attempt_ = TimePoint{};
    return;
  }
  if (status.hard_fault && status.stop_requested) {
    stop_pending_ = true;
  }
}

bool ControllerWatchdogPolicy::shouldAttemptStop(TimePoint now) const noexcept {
  if (!stop_pending_ || stop_succeeded_) {
    return false;
  }
  return !has_attempted_ || now - last_attempt_ >= retry_period_;
}

void ControllerWatchdogPolicy::recordStopAttempt(TimePoint now,
                                                 bool success) noexcept {
  has_attempted_ = true;
  last_attempt_ = now;
  stop_succeeded_ = stop_succeeded_ || success;
}

bool ControllerWatchdogPolicy::stopSucceeded() const noexcept {
  return stop_succeeded_;
}

} // namespace space_assembly_runtime
