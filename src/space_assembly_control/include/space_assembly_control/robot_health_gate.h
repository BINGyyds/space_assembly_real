#pragma once

#include <cstdint>

namespace space_assembly_control {

enum class RobotHealthFault : std::uint8_t {
  kNone = 0,
  kInvalidData,
  kRobotError,
  kLowCommandSuccessRate
};

struct RobotHealthData {
  bool robot_mode_move = false;
  bool has_robot_error = false;
  double control_command_success_rate = 1.0;
};

class RobotHealthGate {
public:
  static constexpr double kMinimumCommandSuccessRate = 0.95;
  static constexpr double kLowSuccessFaultSeconds = 0.100;

  void reset() noexcept;
  RobotHealthFault update(const RobotHealthData &data,
                          double steady_dt) noexcept;
  RobotHealthFault fault() const noexcept;

private:
  RobotHealthFault fault_{RobotHealthFault::kNone};
  double low_success_duration_{0.0};
};

} // namespace space_assembly_control
