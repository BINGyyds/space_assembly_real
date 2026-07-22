#include "space_assembly_control/trajectory_command.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace space_assembly_control {
namespace {
namespace trajectory_command_validator_detail {

void setDetail(std::string *detail, const char *value) {
  if (detail != nullptr) {
    *detail = value;
  }
}

bool finite(double value) {
  return std::isfinite(value);
}

template <typename Vector3Like> bool finiteVector(const Vector3Like &value) {
  return finite(value.x) && finite(value.y) && finite(value.z);
}

template <typename Vector3Like> double vectorNorm(const Vector3Like &value) {
  return std::hypot(std::hypot(value.x, value.y), value.z);
}

bool finiteQuaternion(const geometry_msgs::Quaternion &value) {
  return finite(value.x) && finite(value.y) && finite(value.z) &&
         finite(value.w);
}

double quaternionNorm(const geometry_msgs::Quaternion &value) {
  return std::hypot(std::hypot(value.x, value.y), std::hypot(value.z, value.w));
}

bool nonnegativeFinite(double value) {
  return finite(value) && value >= 0.0;
}

bool validLimits(const TrajectoryValidationLimits &limits) {
  return limits.max_points > 0 && nonnegativeFinite(limits.max_duration) &&
         nonnegativeFinite(limits.max_past_start) &&
         nonnegativeFinite(limits.max_future_start) &&
         nonnegativeFinite(limits.max_linear_twist) &&
         nonnegativeFinite(limits.max_angular_twist) &&
         nonnegativeFinite(limits.max_linear_acceleration) &&
         nonnegativeFinite(limits.max_angular_acceleration) &&
         nonnegativeFinite(limits.quaternion_norm_tolerance);
}

bool validLimits(const TrajectoryContinuityLimits &limits) {
  return nonnegativeFinite(limits.max_position_jump) &&
         nonnegativeFinite(limits.max_orientation_jump) &&
         nonnegativeFinite(limits.max_linear_twist_jump) &&
         nonnegativeFinite(limits.max_angular_twist_jump) &&
         nonnegativeFinite(limits.max_joint_position_jump);
}

bool validJointPtp(const space_assembly_msgs::ReferenceTrajectory &message,
                   double terminal_time, std::string *detail) {
  if (!message.has_leading_joint_ptp) {
    return true;
  }
  const double duration = message.joint_ptp_duration.toSec();
  if (!finite(duration) || duration <= 0.0 || duration > terminal_time ||
      std::abs(message.points.front().time_from_start.toSec()) > 1.0e-9) {
    setDetail(detail, "joint_ptp_duration_or_time_axis_is_invalid");
    return false;
  }
  for (std::size_t index = 0; index < 7U; ++index) {
    if (!finite(message.joint_ptp_start[index]) ||
        !finite(message.joint_ptp_goal[index])) {
      setDetail(detail, "joint_ptp_positions_must_be_finite");
      return false;
    }
  }
  return true;
}

template <typename LeftVector3Like, typename RightVector3Like>
double differenceNorm(const LeftVector3Like &left,
                      const RightVector3Like &right) {
  return std::hypot(std::hypot(left.x - right.x, left.y - right.y),
                    left.z - right.z);
}

bool validatePoint(const space_assembly_msgs::ReferenceTrajectoryPoint &point,
                   const TrajectoryValidationLimits &limits,
                   double previous_time, bool first_point, double *point_time,
                   std::string *detail) {
  const double time = point.time_from_start.toSec();
  if (!finite(time) || time < 0.0 || (!first_point && time <= previous_time)) {
    setDetail(detail, "point_times_must_be_finite_nonnegative_and_strict");
    return false;
  }
  if (!finiteVector(point.pose.position) ||
      !finiteQuaternion(point.pose.orientation)) {
    setDetail(detail, "pose_must_be_finite");
    return false;
  }
  const double orientation_norm = quaternionNorm(point.pose.orientation);
  if (!finite(orientation_norm) ||
      std::abs(orientation_norm - 1.0) > limits.quaternion_norm_tolerance) {
    setDetail(detail, "quaternion_must_be_unit_length");
    return false;
  }
  if (!finiteVector(point.body_twist.linear) ||
      !finiteVector(point.body_twist.angular) ||
      !finiteVector(point.body_acceleration.linear) ||
      !finiteVector(point.body_acceleration.angular)) {
    setDetail(detail, "kinematics_must_be_finite");
    return false;
  }
  if (vectorNorm(point.body_twist.linear) > limits.max_linear_twist ||
      vectorNorm(point.body_twist.angular) > limits.max_angular_twist) {
    setDetail(detail, "twist_limit_exceeded");
    return false;
  }
  if (vectorNorm(point.body_acceleration.linear) >
          limits.max_linear_acceleration ||
      vectorNorm(point.body_acceleration.angular) >
          limits.max_angular_acceleration) {
    setDetail(detail, "acceleration_limit_exceeded");
    return false;
  }
  *point_time = time;
  return true;
}

} // namespace trajectory_command_validator_detail
} // namespace
using namespace trajectory_command_validator_detail;
bool validateTrajectory(const space_assembly_msgs::ReferenceTrajectory &message,
                        const std::string &expected_frame,
                        const TrajectoryValidationLimits &limits,
                        const ros::Time &ros_now,
                        const TrajectorySteadyClock::time_point &steady_now,
                        ValidatedTrajectoryCommand *output,
                        std::string *detail) {
  if (!validLimits(limits)) {
    setDetail(detail, "invalid_validation_limits");
    return false;
  }
  if (expected_frame.empty() || message.header.frame_id != expected_frame) {
    setDetail(detail, "unexpected_base_frame");
    return false;
  }
  if (message.points.empty()) {
    setDetail(detail, "trajectory_has_no_points");
    return false;
  }
  if (message.points.size() > limits.max_points) {
    setDetail(detail, "trajectory_point_limit_exceeded");
    return false;
  }

  double previous_time = 0.0;
  for (std::size_t index = 0; index < message.points.size(); ++index) {
    double point_time = 0.0;
    if (!validatePoint(message.points[index], limits, previous_time, index == 0,
                       &point_time, detail)) {
      return false;
    }
    previous_time = point_time;
  }
  if (previous_time > limits.max_duration) {
    setDetail(detail, "trajectory_duration_limit_exceeded");
    return false;
  }
  if (!validJointPtp(message, previous_time, detail)) {
    return false;
  }

  double start_offset = 0.0;
  if (!message.header.stamp.isZero()) {
    start_offset = (message.header.stamp - ros_now).toSec();
  }
  if (!finite(start_offset)) {
    setDetail(detail, "trajectory_start_must_be_finite");
    return false;
  }
  if (start_offset < -limits.max_past_start) {
    setDetail(detail, "trajectory_start_too_old");
    return false;
  }
  if (start_offset > limits.max_future_start) {
    setDetail(detail, "trajectory_start_too_far_in_future");
    return false;
  }

  if (output != nullptr) {
    ValidatedTrajectoryCommand candidate;
    candidate.trajectory = message;
    // ROS 时间戳已换算为稳态时钟截止时间；这里只保留非零合成起点供采样器使用。
    candidate.trajectory.header.stamp = ros::Time(1, 0);
    candidate.receipt_steady = steady_now;
    candidate.scheduled_start_steady =
        steady_now +
        std::chrono::duration_cast<TrajectorySteadyClock::duration>(
            std::chrono::duration<double>(start_offset));
    candidate.valid = true;
    *output = std::move(candidate);
  }
  setDetail(detail, "ok");
  return true;
}

bool isTrajectoryStartContinuous(const ValidatedTrajectoryCommand &candidate,
                                 const geometry_msgs::Pose &current_pose,
                                 const geometry_msgs::Twist &current_body_twist,
                                 const math::Vector7d &current_joint_position,
                                 const TrajectoryContinuityLimits &limits,
                                 std::string *detail) {
  if (!validLimits(limits)) {
    setDetail(detail, "invalid_continuity_limits");
    return false;
  }
  if (!candidate.valid || candidate.trajectory.points.empty()) {
    setDetail(detail, "invalid_candidate");
    return false;
  }
  const auto &start = candidate.trajectory.points.front();
  if (!finiteVector(current_pose.position) ||
      !finiteQuaternion(current_pose.orientation) ||
      !finiteVector(current_body_twist.linear) ||
      !finiteVector(current_body_twist.angular) ||
      !finiteVector(start.pose.position) ||
      !finiteQuaternion(start.pose.orientation) ||
      !finiteVector(start.body_twist.linear) ||
      !finiteVector(start.body_twist.angular) ||
      !current_joint_position.allFinite()) {
    setDetail(detail, "continuity_state_must_be_finite");
    return false;
  }
  if (candidate.trajectory.has_leading_joint_ptp) {
    double max_joint_jump = 0.0;
    for (std::size_t index = 0; index < 7U; ++index) {
      max_joint_jump = std::max(
          max_joint_jump,
          std::abs(candidate.trajectory.joint_ptp_start[index] -
                   current_joint_position[static_cast<Eigen::Index>(index)]));
    }
    if (max_joint_jump > limits.max_joint_position_jump) {
      setDetail(detail, "joint_position_jump_limit_exceeded");
      return false;
    }
  }
  if (differenceNorm(start.pose.position, current_pose.position) >
      limits.max_position_jump) {
    setDetail(detail, "position_jump_limit_exceeded");
    return false;
  }

  const double start_norm = quaternionNorm(start.pose.orientation);
  const double current_norm = quaternionNorm(current_pose.orientation);
  if (!finite(start_norm) || !finite(current_norm) || start_norm <= 0.0 ||
      current_norm <= 0.0) {
    setDetail(detail, "continuity_quaternion_is_invalid");
    return false;
  }
  double quaternion_dot =
      (start.pose.orientation.x * current_pose.orientation.x +
       start.pose.orientation.y * current_pose.orientation.y +
       start.pose.orientation.z * current_pose.orientation.z +
       start.pose.orientation.w * current_pose.orientation.w) /
      (start_norm * current_norm);
  quaternion_dot = std::min(1.0, std::abs(quaternion_dot));
  const double orientation_jump = 2.0 * std::acos(quaternion_dot);
  if (!finite(orientation_jump) ||
      orientation_jump > limits.max_orientation_jump) {
    setDetail(detail, "orientation_jump_limit_exceeded");
    return false;
  }
  if (differenceNorm(start.body_twist.linear, current_body_twist.linear) >
      limits.max_linear_twist_jump) {
    setDetail(detail, "linear_twist_jump_limit_exceeded");
    return false;
  }
  if (differenceNorm(start.body_twist.angular, current_body_twist.angular) >
      limits.max_angular_twist_jump) {
    setDetail(detail, "angular_twist_jump_limit_exceeded");
    return false;
  }

  setDetail(detail, "ok");
  return true;
}

double trajectoryElapsedTime(
    const ValidatedTrajectoryCommand &command,
    const TrajectorySteadyClock::time_point &steady_now) noexcept {
  const double elapsed =
      std::chrono::duration<double>(steady_now - command.scheduled_start_steady)
          .count();
  return std::max(0.0, elapsed);
}

} // namespace space_assembly_control

#include <limits>
#include <utility>

namespace space_assembly_control {

TrajectoryReceiptCounter::TrajectoryReceiptCounter(
    std::uint64_t initial_generation) noexcept
    : receipt_generation_(initial_generation) {}

bool TrajectoryReceiptCounter::beginReceipt(
    std::uint64_t *generation) noexcept {
  if (generation == nullptr) {
    return false;
  }

  std::uint64_t current = receipt_generation_.load(std::memory_order_acquire);
  while (current != std::numeric_limits<std::uint64_t>::max()) {
    const std::uint64_t next = current + 1U;
    if (receipt_generation_.compare_exchange_weak(current, next,
                                                  std::memory_order_acq_rel,
                                                  std::memory_order_acquire)) {
      *generation = next;
      return true;
    }
  }
  return false;
}

std::uint64_t TrajectoryReceiptCounter::snapshot() const noexcept {
  return receipt_generation_.load(std::memory_order_acquire);
}

TrajectoryCommandMailbox::TrajectoryCommandMailbox() noexcept {
  for (auto &slot : slots_) {
    slot.state.store(SlotState::FREE, std::memory_order_relaxed);
  }
}

bool TrajectoryCommandMailbox::submit(
    ValidatedTrajectoryCommand &&command) noexcept {
  if (!command.valid || command.generation == 0) {
    return false;
  }

  for (auto &slot : slots_) {
    SlotState expected = SlotState::FREE;
    if (!slot.state.compare_exchange_strong(expected, SlotState::WRITING,
                                            std::memory_order_acq_rel,
                                            std::memory_order_acquire)) {
      continue;
    }
    try {
      slot.command = std::move(command);
    } catch (...) {
      slot.state.store(SlotState::FREE, std::memory_order_release);
      return false;
    }
    slot.state.store(SlotState::READY, std::memory_order_release);
    return true;
  }
  return false;
}

void TrajectoryCommandMailbox::markStarted(std::uint64_t generation) noexcept {
  start_generation_.store(generation, std::memory_order_release);
  for (auto &slot : slots_) {
    const SlotState state = slot.state.load(std::memory_order_acquire);
    if ((state == SlotState::READY || state == SlotState::ACTIVE) &&
        slot.command.generation <= generation) {
      slot.state.store(SlotState::FREE, std::memory_order_release);
    }
  }
}

std::uint64_t TrajectoryCommandMailbox::startGeneration() const noexcept {
  return start_generation_.load(std::memory_order_acquire);
}

TrajectoryCommandMailbox::ReadyCommand TrajectoryCommandMailbox::latestReady(
    const TrajectorySteadyClock::time_point &steady_now) noexcept {
  std::uint64_t minimum_generation = startGeneration();
  if (const auto *active_command = active(); active_command != nullptr) {
    if (active_command->generation > minimum_generation) {
      minimum_generation = active_command->generation;
    }
  }

  std::size_t newest_slot = kInvalidSlot;
  std::uint64_t newest_generation = minimum_generation;
  for (std::size_t index = 0; index < slots_.size(); ++index) {
    auto &slot = slots_[index];
    if (slot.state.load(std::memory_order_acquire) != SlotState::READY) {
      continue;
    }
    if (slot.command.generation <= minimum_generation) {
      slot.state.store(SlotState::FREE, std::memory_order_release);
      continue;
    }
    // 未来命令保持 READY，截止前既不抢占 active，也不参与连续性检查。
    if (slot.command.scheduled_start_steady > steady_now) {
      continue;
    }
    if (newest_slot == kInvalidSlot ||
        slot.command.generation > newest_generation) {
      newest_slot = index;
      newest_generation = slot.command.generation;
    }
  }

  if (newest_slot == kInvalidSlot) {
    return ReadyCommand{};
  }

  for (std::size_t index = 0; index < slots_.size(); ++index) {
    if (index == newest_slot) {
      continue;
    }
    auto &slot = slots_[index];
    if (slot.state.load(std::memory_order_acquire) == SlotState::READY &&
        slot.command.generation <= newest_generation) {
      slot.state.store(SlotState::FREE, std::memory_order_release);
    }
  }

  return ReadyCommand{newest_slot, newest_generation,
                      &slots_[newest_slot].command};
}

bool TrajectoryCommandMailbox::accept(const ReadyCommand &ready) noexcept {
  if (ready.slot >= slots_.size() || ready.command == nullptr) {
    return false;
  }
  Slot &candidate = slots_[ready.slot];
  if (ready.command != &candidate.command ||
      candidate.state.load(std::memory_order_acquire) != SlotState::READY ||
      candidate.command.generation != ready.generation ||
      candidate.command.generation <= startGeneration()) {
    return false;
  }

  std::size_t previous_active = kInvalidSlot;
  for (std::size_t index = 0; index < slots_.size(); ++index) {
    if (index != ready.slot &&
        slots_[index].state.load(std::memory_order_acquire) ==
            SlotState::ACTIVE) {
      previous_active = index;
      break;
    }
  }

  candidate.state.store(SlotState::ACTIVE, std::memory_order_release);
  if (previous_active != kInvalidSlot) {
    slots_[previous_active].state.store(SlotState::FREE,
                                        std::memory_order_release);
  }
  return true;
}

bool TrajectoryCommandMailbox::reject(const ReadyCommand &ready) noexcept {
  if (ready.slot >= slots_.size() || ready.command == nullptr) {
    return false;
  }
  Slot &candidate = slots_[ready.slot];
  if (ready.command != &candidate.command ||
      candidate.state.load(std::memory_order_acquire) != SlotState::READY ||
      candidate.command.generation != ready.generation) {
    return false;
  }
  candidate.state.store(SlotState::FREE, std::memory_order_release);
  return true;
}

bool TrajectoryCommandMailbox::clearActive() noexcept {
  for (auto &slot : slots_) {
    if (slot.state.load(std::memory_order_acquire) == SlotState::ACTIVE) {
      slot.state.store(SlotState::FREE, std::memory_order_release);
      return true;
    }
  }
  return false;
}

const ValidatedTrajectoryCommand *
TrajectoryCommandMailbox::active() const noexcept {
  for (const auto &slot : slots_) {
    if (slot.state.load(std::memory_order_acquire) == SlotState::ACTIVE) {
      return &slot.command;
    }
  }
  return nullptr;
}

} // namespace space_assembly_control
