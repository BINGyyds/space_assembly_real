#pragma once

#include <chrono>

namespace space_assembly_runtime {

struct ControllerWatchdogStatus {
  bool hard_fault = false;
  bool stop_requested = false;
};

class ControllerWatchdogPolicy {
public:
  using Clock = std::chrono::steady_clock;
  using Duration = Clock::duration;
  using TimePoint = Clock::time_point;

  explicit ControllerWatchdogPolicy(Duration retry_period) noexcept;

  void observeStatus(const ControllerWatchdogStatus &status) noexcept;
  bool shouldAttemptStop(TimePoint now) const noexcept;
  void recordStopAttempt(TimePoint now, bool success) noexcept;

  bool stopSucceeded() const noexcept;

private:
  Duration retry_period_;
  TimePoint last_attempt_{};
  bool stop_pending_{false};
  bool has_attempted_{false};
  bool stop_succeeded_{false};
};

} // namespace space_assembly_runtime
