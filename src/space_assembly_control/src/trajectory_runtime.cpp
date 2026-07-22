#include "space_assembly_control/trajectory_runtime.h"

#include <algorithm>
#include <chrono>
#include <limits>
#include <utility>

#include <ros/console.h>
#include <space_assembly_common/geometry.h>
#include <space_assembly_common/trajectory.h>

namespace space_assembly_control {
namespace reference_trajectory = space_assembly_common::reference_trajectory;
namespace transformations = space_assembly_common::transformations;

namespace {

double quinticBlend(double normalized_time) noexcept {
  const double tau = std::max(0.0, std::min(1.0, normalized_time));
  const double tau2 = tau * tau;
  const double tau3 = tau2 * tau;
  return 10.0 * tau3 - 15.0 * tau3 * tau + 6.0 * tau3 * tau2;
}

} // namespace

bool AdmittanceTrajectoryRuntime::init(
    ros::NodeHandle &public_node_handle, const std::string &base_frame_id,
    const space_assembly_common::InterfaceNames &interface_names) {
  if (base_frame_id.empty() || interface_names.trajectory.empty() ||
      interface_names.controller_cancel.empty()) {
    ROS_ERROR("AdmittanceTrajectoryRuntime: invalid fixed interface names");
    return false;
  }
  base_frame_id_ = base_frame_id;
  interface_names_ = interface_names;
  trajectory_subscriber_ = public_node_handle.subscribe(
      interface_names_.trajectory, 1,
      &AdmittanceTrajectoryRuntime::trajectoryCallback, this,
      ros::TransportHints().reliable().tcpNoDelay());
  cancel_subscriber_ = public_node_handle.subscribe(
      interface_names_.controller_cancel, 1,
      &AdmittanceTrajectoryRuntime::cancelCallback, this,
      ros::TransportHints().reliable().tcpNoDelay());
  return true;
}

void AdmittanceTrajectoryRuntime::starting() noexcept {
  const std::uint64_t startup_generation = receipt_counter_.snapshot();
  trajectory_mailbox_.markStarted(startup_generation);
  cancel_generation_.store(startup_generation, std::memory_order_release);
  cancel_requested_.store(false, std::memory_order_release);
}

AdmittanceTrajectorySelection AdmittanceTrajectoryRuntime::select(
    const TrajectorySteadyClock::time_point &steady_now,
    const math::KinematicData &model_data,
    const math::Vector7d &current_joint_position,
    const Eigen::Matrix4d &fallback_reference_transform) {
  AdmittanceTrajectorySelection result;
  result.transform_base_reference_attachment = fallback_reference_transform;

  const auto *active_before_cancel = trajectory_mailbox_.active();
  if (cancel_requested_.exchange(false, std::memory_order_acq_rel)) {
    const std::uint64_t cancel_generation =
        cancel_generation_.load(std::memory_order_acquire);
    result.generation = cancel_generation;
    if (active_before_cancel != nullptr) {
      result.generation = active_before_cancel->generation;
    }
    trajectory_mailbox_.markStarted(cancel_generation);
    result.event = AdmittanceTrajectoryEvent::kCancelled;
    return result;
  }

  const bool had_active = trajectory_mailbox_.active() != nullptr;
  const auto ready = trajectory_mailbox_.latestReady(steady_now);
  if (ready) {
    const geometry_msgs::Pose current_pose = transformations::poseFromTransform(
        model_data.transform_base_attachment);
    geometry_msgs::Twist current_body_twist;
    current_body_twist.linear.x = model_data.attachment_body_twist[0];
    current_body_twist.linear.y = model_data.attachment_body_twist[1];
    current_body_twist.linear.z = model_data.attachment_body_twist[2];
    current_body_twist.angular.x = model_data.attachment_body_twist[3];
    current_body_twist.angular.y = model_data.attachment_body_twist[4];
    current_body_twist.angular.z = model_data.attachment_body_twist[5];
    if (isTrajectoryStartContinuous(*ready.command, current_pose,
                                    current_body_twist, current_joint_position,
                                    continuity_limits_, nullptr) &&
        trajectory_mailbox_.accept(ready)) {
      result.event = had_active ? AdmittanceTrajectoryEvent::kPreempt
                                : AdmittanceTrajectoryEvent::kFreshTrajectory;
    } else {
      trajectory_mailbox_.reject(ready);
    }
  }

  const auto *command = trajectory_mailbox_.active();
  if (command == nullptr) {
    return result;
  }
  result.generation = command->generation;
  const double elapsed = trajectoryElapsedTime(*command, steady_now);
  const double terminal_time =
      command->trajectory.points.back().time_from_start.toSec();
  if (!command->trajectory.hold_last_point && elapsed >= terminal_time) {
    trajectory_mailbox_.clearActive();
    result.event = AdmittanceTrajectoryEvent::kCompleted;
    return result;
  }

  reference_trajectory::ReferenceTrajectorySample sample;
  const ros::Time sample_time =
      command->trajectory.header.stamp + ros::Duration(elapsed);
  if (!reference_trajectory::sample(command->trajectory, sample_time,
                                    std::numeric_limits<double>::infinity(),
                                    &sample)) {
    trajectory_mailbox_.clearActive();
    result.event = AdmittanceTrajectoryEvent::kReferenceFault;
    return result;
  }

  result.transform_base_reference_attachment = sample.transform;
  result.reference_body_twist = sample.body_twist;
  result.elapsed = elapsed;
  result.active = true;
  if (command->trajectory.has_leading_joint_ptp &&
      elapsed < command->trajectory.joint_ptp_duration.toSec()) {
    const double alpha =
        quinticBlend(elapsed / command->trajectory.joint_ptp_duration.toSec());
    for (std::size_t index = 0; index < 7U; ++index) {
      const double start = command->trajectory.joint_ptp_start[index];
      const double goal = command->trajectory.joint_ptp_goal[index];
      result.joint_position[static_cast<Eigen::Index>(index)] =
          start + alpha * (goal - start);
    }
    if (!result.joint_position.allFinite()) {
      trajectory_mailbox_.clearActive();
      result.event = AdmittanceTrajectoryEvent::kReferenceFault;
      result.active = false;
      result.joint_position_control = false;
      return result;
    }
    result.joint_position_control = true;
  }
  return result;
}

const std::string &
AdmittanceTrajectoryRuntime::trajectoryTopic() const noexcept {
  return interface_names_.trajectory;
}

const std::string &AdmittanceTrajectoryRuntime::cancelTopic() const noexcept {
  return interface_names_.controller_cancel;
}

void AdmittanceTrajectoryRuntime::trajectoryCallback(
    const space_assembly_msgs::ReferenceTrajectoryConstPtr &message) {
  std::uint64_t generation = 0;
  if (!receipt_counter_.beginReceipt(&generation)) {
    ROS_ERROR("AdmittanceTrajectoryRuntime: trajectory generation overflow");
    return;
  }
  if (message == nullptr) {
    ROS_WARN("AdmittanceTrajectoryRuntime: rejected null trajectory");
    return;
  }

  ValidatedTrajectoryCommand command;
  std::string detail;
  const ros::Time ros_now = ros::Time::now();
  const auto steady_now = TrajectorySteadyClock::now();
  if (!validateTrajectory(*message, base_frame_id_, validation_limits_, ros_now,
                          steady_now, &command, &detail)) {
    ROS_WARN_STREAM("AdmittanceTrajectoryRuntime: rejected trajectory `"
                    << message->trajectory_id << "`: " << detail);
    return;
  }
  command.generation = generation;
  if (!trajectory_mailbox_.submit(std::move(command))) {
    ROS_WARN_STREAM("AdmittanceTrajectoryRuntime: rejected trajectory `"
                    << message->trajectory_id
                    << "` because all command slots are occupied");
    return;
  }
  ROS_INFO_STREAM("AdmittanceTrajectoryRuntime: received trajectory `"
                  << message->trajectory_id << "` with "
                  << message->points.size() << " points, generation "
                  << generation);
}

void AdmittanceTrajectoryRuntime::cancelCallback(
    const std_msgs::EmptyConstPtr &message) {
  (void)message;
  std::uint64_t observed_generation =
      cancel_generation_.load(std::memory_order_acquire);
  const std::uint64_t cancel_generation = receipt_counter_.snapshot();
  while (observed_generation < cancel_generation &&
         !cancel_generation_.compare_exchange_weak(
             observed_generation, cancel_generation, std::memory_order_acq_rel,
             std::memory_order_acquire)) {
  }
  cancel_requested_.store(true, std::memory_order_release);
}

} // namespace space_assembly_control
