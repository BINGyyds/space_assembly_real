#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>

#include <geometry_msgs/Pose.h>
#include <geometry_msgs/Twist.h>
#include <ros/time.h>
#include <space_assembly_msgs/ReferenceTrajectory.h>

#include "space_assembly_control/control_types.h"

namespace space_assembly_control {

using TrajectorySteadyClock = std::chrono::steady_clock;

struct TrajectoryValidationLimits {
  std::size_t max_points = 25000;
  double max_duration = 120.0;
  double max_past_start = 0.5;
  double max_future_start = 5.0;
  double max_linear_twist = 0.5;
  double max_angular_twist = 1.5;
  double max_linear_acceleration = 2.0;
  double max_angular_acceleration = 5.0;
  double quaternion_norm_tolerance = 1.0e-6;
};

struct TrajectoryContinuityLimits {
  double max_position_jump = 0.05;
  double max_orientation_jump = 0.20;
  double max_linear_twist_jump = 0.20;
  double max_angular_twist_jump = 0.50;
  double max_joint_position_jump = 0.10;
};

struct ValidatedTrajectoryCommand {
  space_assembly_msgs::ReferenceTrajectory trajectory;
  std::uint64_t generation = 0;
  TrajectorySteadyClock::time_point receipt_steady{};
  TrajectorySteadyClock::time_point scheduled_start_steady{};
  bool valid = false;
};

bool validateTrajectory(const space_assembly_msgs::ReferenceTrajectory &message,
                        const std::string &expected_frame,
                        const TrajectoryValidationLimits &limits,
                        const ros::Time &ros_now,
                        const TrajectorySteadyClock::time_point &steady_now,
                        ValidatedTrajectoryCommand *output,
                        std::string *detail);

bool isTrajectoryStartContinuous(const ValidatedTrajectoryCommand &candidate,
                                 const geometry_msgs::Pose &current_pose,
                                 const geometry_msgs::Twist &current_body_twist,
                                 const math::Vector7d &current_joint_position,
                                 const TrajectoryContinuityLimits &limits,
                                 std::string *detail);

double trajectoryElapsedTime(
    const ValidatedTrajectoryCommand &command,
    const TrajectorySteadyClock::time_point &steady_now) noexcept;

} // namespace space_assembly_control

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace space_assembly_control {

class TrajectoryReceiptCounter {
public:
  explicit TrajectoryReceiptCounter(
      std::uint64_t initial_generation = 0) noexcept;

  bool beginReceipt(std::uint64_t *generation) noexcept;
  std::uint64_t snapshot() const noexcept;

private:
  std::atomic<std::uint64_t> receipt_generation_;
};

class TrajectoryCommandMailbox {
public:
  static constexpr std::size_t kSlotCount = 3;
  static constexpr std::size_t kInvalidSlot = kSlotCount;

  enum class SlotState : std::uint8_t { FREE, WRITING, READY, ACTIVE };

  struct ReadyCommand {
    std::size_t slot = kInvalidSlot;
    std::uint64_t generation = 0;
    const ValidatedTrajectoryCommand *command = nullptr;

    explicit operator bool() const noexcept {
      return command != nullptr;
    }
  };

  TrajectoryCommandMailbox() noexcept;
  TrajectoryCommandMailbox(const TrajectoryCommandMailbox &) = delete;
  TrajectoryCommandMailbox &
  operator=(const TrajectoryCommandMailbox &) = delete;

  bool submit(ValidatedTrajectoryCommand &&command) noexcept;

  void markStarted(std::uint64_t generation) noexcept;
  std::uint64_t startGeneration() const noexcept;

  // 只返回已经到达计划起点的最新命令；未来命令继续保持 READY。
  ReadyCommand
  latestReady(const TrajectorySteadyClock::time_point &steady_now) noexcept;
  bool accept(const ReadyCommand &ready) noexcept;
  bool reject(const ReadyCommand &ready) noexcept;
  bool clearActive() noexcept;
  const ValidatedTrajectoryCommand *active() const noexcept;

private:
  struct Slot {
    std::atomic<SlotState> state{SlotState::FREE};
    ValidatedTrajectoryCommand command;
  };

  std::array<Slot, kSlotCount> slots_{};
  std::atomic<std::uint64_t> start_generation_{0};
};

} // namespace space_assembly_control
