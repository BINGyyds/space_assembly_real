#include "space_assembly_control/controller_runtime.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <utility>
#include <vector>

#include <ros/console.h>
#include <space_assembly_common/lie_group.h>
#include <space_assembly_common/reference_trajectory_sampler.h>
#include <space_assembly_common/transformations.h>

namespace space_assembly_control {

namespace lie = space_assembly_common::lie_group;
namespace reference_trajectory = space_assembly_common::reference_trajectory;
namespace transformations = space_assembly_common::transformations;

namespace {

static_assert(
    static_cast<std::uint8_t>(ControllerType::kClassicalImpedance) ==
    space_assembly_msgs::ControllerStatus::
        CONTROLLER_TYPE_CLASSICAL_IMPEDANCE);
static_assert(static_cast<std::uint8_t>(ControllerType::kSe3Impedance) ==
              space_assembly_msgs::ControllerStatus::
                  CONTROLLER_TYPE_SE3_IMPEDANCE);
static_assert(static_cast<std::uint8_t>(ComplianceFrame::kBase) ==
              space_assembly_msgs::ControllerStatus::COMPLIANCE_FRAME_BASE);
static_assert(static_cast<std::uint8_t>(ComplianceFrame::kTool) ==
              space_assembly_msgs::ControllerStatus::COMPLIANCE_FRAME_TOOL);
static_assert(static_cast<std::uint8_t>(ConfigSource::kCodeDefault) ==
              space_assembly_msgs::ControllerStatus::
                  CONTROL_FRAME_SOURCE_CODE_DEFAULT);
static_assert(static_cast<std::uint8_t>(ConfigSource::kCanonical) ==
              space_assembly_msgs::ControllerStatus::
                  CONTROL_FRAME_SOURCE_CANONICAL);
static_assert(static_cast<std::uint8_t>(ConfigSource::kLegacy) ==
              space_assembly_msgs::ControllerStatus::
                  CONTROL_FRAME_SOURCE_LEGACY);
static_assert(static_cast<std::uint8_t>(ConfigSource::kExplicitScalar) ==
              space_assembly_msgs::ControllerStatus::
                  CONTROL_FRAME_SOURCE_EXPLICIT_SCALAR);
static_assert(
    space_assembly_msgs::ControllerStatus::
        CONTROLLER_TYPE_CLASSICAL_IMPEDANCE ==
    space_assembly_msgs::ControllerDiagnostics::
        CONTROLLER_TYPE_CLASSICAL_IMPEDANCE);
static_assert(space_assembly_msgs::ControllerStatus::
                  CONTROLLER_TYPE_SE3_IMPEDANCE ==
              space_assembly_msgs::ControllerDiagnostics::
                  CONTROLLER_TYPE_SE3_IMPEDANCE);
static_assert(space_assembly_msgs::ControllerStatus::COMPLIANCE_FRAME_BASE ==
              space_assembly_msgs::ControllerDiagnostics::
                  COMPLIANCE_FRAME_BASE);
static_assert(space_assembly_msgs::ControllerStatus::COMPLIANCE_FRAME_TOOL ==
              space_assembly_msgs::ControllerDiagnostics::
                  COMPLIANCE_FRAME_TOOL);
static_assert(space_assembly_msgs::ControllerStatus::ERROR_FRAME_BASE ==
              space_assembly_msgs::ControllerDiagnostics::ERROR_FRAME_BASE);
static_assert(
    space_assembly_msgs::ControllerStatus::ERROR_FRAME_CURRENT_TCP ==
    space_assembly_msgs::ControllerDiagnostics::ERROR_FRAME_CURRENT_TCP);
static_assert(
    space_assembly_msgs::ControllerStatus::CONTROL_FRAME_SOURCE_CODE_DEFAULT ==
    space_assembly_msgs::ControllerDiagnostics::
        CONTROL_FRAME_SOURCE_CODE_DEFAULT);
static_assert(
    space_assembly_msgs::ControllerStatus::CONTROL_FRAME_SOURCE_CANONICAL ==
    space_assembly_msgs::ControllerDiagnostics::
        CONTROL_FRAME_SOURCE_CANONICAL);
static_assert(
    space_assembly_msgs::ControllerStatus::CONTROL_FRAME_SOURCE_LEGACY ==
    space_assembly_msgs::ControllerDiagnostics::CONTROL_FRAME_SOURCE_LEGACY);
static_assert(
    space_assembly_msgs::ControllerStatus::
        CONTROL_FRAME_SOURCE_EXPLICIT_SCALAR ==
    space_assembly_msgs::ControllerDiagnostics::
        CONTROL_FRAME_SOURCE_EXPLICIT_SCALAR);

bool validControllerType(const ControllerType type) noexcept {
  switch (type) {
  case ControllerType::kClassicalImpedance:
  case ControllerType::kSe3Impedance:
    return true;
  }
  return false;
}

bool validComplianceFrame(const ComplianceFrame frame) noexcept {
  switch (frame) {
  case ComplianceFrame::kBase:
  case ComplianceFrame::kTool:
    return true;
  }
  return false;
}

bool validConfigSource(const ConfigSource source) noexcept {
  switch (source) {
  case ConfigSource::kCodeDefault:
  case ConfigSource::kCanonical:
  case ConfigSource::kLegacy:
  case ConfigSource::kExplicitScalar:
    return true;
  }
  return false;
}

} // namespace

bool ControllerRuntime::init(
    ros::NodeHandle &node_handle,
    const space_assembly_common::tcp_frame::TcpFrameConfig &tcp_frame,
    const ControllerIdentity &identity) {
  (void)tcp_frame;
  if (!validControllerType(identity.controller_type) ||
      !validComplianceFrame(identity.compliance_frame) ||
      !validConfigSource(identity.control_frame_source) ||
      identity.controller_profile_name.empty()) {
    ROS_ERROR_STREAM("ControllerRuntime: invalid fixed controller identity");
    return false;
  }
  ros::NodeHandle hardware_nh(node_handle, "hardware");
  ros::NodeHandle controller_nh(node_handle, "controller");
  ros::NodeHandle safety_nh(node_handle, "safety");
  ros::NodeHandle diagnostics_nh(node_handle, "diagnostics");
  ros::NodeHandle legacy_wrench_nh(node_handle, "external_wrench_feedback");

  if (!hardware_nh.getParam("base_frame_id", base_frame_id_) ||
      base_frame_id_.empty()) {
    ROS_ERROR_STREAM(
        "ControllerRuntime: required hardware/base_frame_id is missing");
    return false;
  }

  controller_nh.param<std::string>("trajectory_topic", trajectory_topic_,
                                   trajectory_topic_);
  controller_nh.param<std::string>("status_topic", status_topic_,
                                   status_topic_);
  controller_nh.param<std::string>("cancel_topic", cancel_topic_,
                                   cancel_topic_);
  controller_nh.param("command_timeout", command_timeout_, command_timeout_);
  controller_nh.param("status_publish_rate", status_publish_rate_,
                      status_publish_rate_);
  controller_nh.param("no_reference_joint_stiffness",
                      no_reference_joint_stiffness_,
                      no_reference_joint_stiffness_);
  controller_nh.param("no_reference_joint_damping",
                      no_reference_joint_damping_,
                      no_reference_joint_damping_);
  diagnostics_nh.param("enabled", diagnostics_enabled_, diagnostics_enabled_);
  diagnostics_nh.param<std::string>("topic", diagnostics_topic_,
                                    diagnostics_topic_);
  diagnostics_nh.param("publish_rate", diagnostics_publish_rate_,
                       diagnostics_publish_rate_);

  bool legacy_wrench_enabled = false;
  legacy_wrench_nh.param("enabled", legacy_wrench_enabled,
                         legacy_wrench_enabled);
  if (legacy_wrench_enabled) {
    ROS_ERROR_STREAM("ControllerRuntime: external_wrench_feedback/enabled is "
                     "no longer supported");
    return false;
  }

  std::vector<double> home_position_values;
  if (controller_nh.getParam("homepos", home_position_values)) {
    if (home_position_values.size() != math::kJointDof) {
      ROS_ERROR_STREAM("ControllerRuntime: controller/homepos must contain "
                       << math::kJointDof << " values");
      return false;
    }
    for (std::size_t index = 0; index < math::kJointDof; ++index) {
      home_joint_position_[static_cast<Eigen::Index>(index)] =
          home_position_values[index];
    }
    if (!home_joint_position_.allFinite()) {
      ROS_ERROR_STREAM(
          "ControllerRuntime: controller/homepos contains non-finite values");
      return false;
    }
    has_home_joint_position_ = true;
  }

  safety_nh.param("max_position_error", max_position_error_,
                  max_position_error_);
  safety_nh.param("max_orientation_error", max_orientation_error_,
                  max_orientation_error_);
  status_publish_rate_ = std::max(1.0, status_publish_rate_);
  diagnostics_publish_rate_ = std::max(1.0, diagnostics_publish_rate_);
  if (no_reference_joint_stiffness_ < 0.0 ||
      no_reference_joint_damping_ < 0.0) {
    ROS_ERROR_STREAM("ControllerRuntime: no_reference_joint_stiffness/damping "
                     "must be non-negative");
    return false;
  }

  trajectory_subscriber_ = node_handle.subscribe(
      trajectory_topic_, 1, &ControllerRuntime::trajectoryCallback, this,
      ros::TransportHints().reliable().tcpNoDelay());
  cancel_subscriber_ = node_handle.subscribe(
      cancel_topic_, 1, &ControllerRuntime::cancelCallback, this,
      ros::TransportHints().reliable().tcpNoDelay());
  status_publisher_ = std::make_unique<
      realtime_tools::RealtimePublisher<space_assembly_msgs::ControllerStatus>>(
      node_handle, status_topic_, 1);
  status_publisher_->msg_.detail = "see_state_and_fault_code";
  status_publisher_->msg_.controller_type =
      static_cast<std::uint8_t>(identity.controller_type);
  status_publisher_->msg_.compliance_frame =
      static_cast<std::uint8_t>(identity.compliance_frame);
  status_publisher_->msg_.error_frame =
      identity.controller_type == ControllerType::kClassicalImpedance
          ? space_assembly_msgs::ControllerStatus::ERROR_FRAME_BASE
          : space_assembly_msgs::ControllerStatus::ERROR_FRAME_CURRENT_TCP;
  status_publisher_->msg_.control_frame_source =
      static_cast<std::uint8_t>(identity.control_frame_source);
  status_publisher_->msg_.controller_profile_name =
      identity.controller_profile_name;
  if (diagnostics_enabled_) {
    diagnostics_publisher_ = std::make_unique<realtime_tools::RealtimePublisher<
        space_assembly_msgs::ControllerDiagnostics>>(node_handle,
                                                     diagnostics_topic_, 1);
    diagnostics_publisher_->msg_.controller_type =
        static_cast<std::uint8_t>(identity.controller_type);
    diagnostics_publisher_->msg_.compliance_frame =
        static_cast<std::uint8_t>(identity.compliance_frame);
    diagnostics_publisher_->msg_.error_frame =
        identity.controller_type == ControllerType::kClassicalImpedance
            ? space_assembly_msgs::ControllerDiagnostics::ERROR_FRAME_BASE
            : space_assembly_msgs::ControllerDiagnostics::
                  ERROR_FRAME_CURRENT_TCP;
    diagnostics_publisher_->msg_.control_frame_source =
        static_cast<std::uint8_t>(identity.control_frame_source);
    diagnostics_publisher_->msg_.controller_profile_name =
        identity.controller_profile_name;
  }
  return true;
}

void ControllerRuntime::starting(const ros::Time &time,
                                 const math::ModelData &model_data) {
  startup_joint_position_ = model_data.q;
  if (!has_home_joint_position_) {
    home_joint_position_ = startup_joint_position_;
  }
  hold_joint_position_ = startup_joint_position_;
  startup_transform_ = model_data.transform;
  trajectory_mailbox_.markStarted(receipt_counter_.snapshot());
  cancel_requested_.store(false, std::memory_order_release);
  status_publish_gate_.reset();
  last_diagnostics_publish_time_ = time;
}

void ControllerRuntime::trajectoryCallback(
    const space_assembly_msgs::ReferenceTrajectoryConstPtr &message) {
  std::uint64_t generation = 0;
  if (!receipt_counter_.beginReceipt(&generation)) {
    ROS_ERROR_STREAM("ControllerRuntime: rejected trajectory because receipt "
                     "generation overflowed");
    return;
  }
  if (message == nullptr) {
    ROS_WARN("ControllerRuntime: rejected null trajectory");
    return;
  }

  ValidatedTrajectoryCommand command;
  std::string detail;
  const ros::Time ros_now = ros::Time::now();
  const auto steady_now = TrajectorySteadyClock::now();
  if (!validateTrajectory(*message, base_frame_id_,
                          trajectory_validation_limits_, ros_now, steady_now,
                          &command, &detail)) {
    ROS_WARN_STREAM("ControllerRuntime: rejected trajectory `"
                    << message->trajectory_id << "`: " << detail);
    return;
  }

  command.generation = generation;
  if (!trajectory_mailbox_.submit(std::move(command))) {
    ROS_WARN_STREAM("ControllerRuntime: rejected trajectory `"
                    << message->trajectory_id
                    << "` because all command slots are occupied");
    return;
  }
  ROS_INFO_STREAM("ControllerRuntime: received trajectory `"
                  << message->trajectory_id << "` with "
                  << message->points.size() << " points, generation "
                  << generation);
}

void ControllerRuntime::cancelCallback(
    const std_msgs::EmptyConstPtr &message) {
  (void)message;
  cancel_requested_.store(true, std::memory_order_release);
}

ReferenceSelectionResult
ControllerRuntime::selectReference(const ros::Time &time,
                                   const math::ModelData &model_data) {
  (void)time;
  return selectReferenceAtSteadyTime(TrajectorySteadyClock::now(), model_data);
}

ReferenceSelectionResult ControllerRuntime::selectReferenceAtSteadyTime(
    const TrajectorySteadyClock::time_point &steady_now,
    const math::ModelData &model_data) {
  ReferenceSelectionResult result;
  result.desired.transform = startup_transform_;
  result.desired.q_nominal = nominalJointPosition();

  const auto *active_before_cancel = trajectory_mailbox_.active();
  if (cancel_requested_.exchange(false, std::memory_order_acq_rel)) {
    if (active_before_cancel != nullptr) {
      result.generation = active_before_cancel->generation;
      result.command_age = std::max(
          0.0, std::chrono::duration<double>(steady_now -
                                             active_before_cancel->receipt_steady)
                   .count());
    }
    trajectory_mailbox_.clearActive();
    result.event = ReferenceEvent::kCancelled;
    return result;
  }

  const bool had_active = trajectory_mailbox_.active() != nullptr;
  const auto ready = trajectory_mailbox_.latestReady();
  if (ready) {
    const geometry_msgs::Pose current_pose =
        transformations::poseFromTransform(model_data.transform);
    geometry_msgs::Twist current_body_twist;
    current_body_twist.linear.x = model_data.body_twist[0];
    current_body_twist.linear.y = model_data.body_twist[1];
    current_body_twist.linear.z = model_data.body_twist[2];
    current_body_twist.angular.x = model_data.body_twist[3];
    current_body_twist.angular.y = model_data.body_twist[4];
    current_body_twist.angular.z = model_data.body_twist[5];
    if (isTrajectoryStartContinuous(*ready.command, current_pose,
                                    current_body_twist,
                                    trajectory_continuity_limits_, nullptr) &&
        trajectory_mailbox_.accept(ready)) {
      result.event = had_active ? ReferenceEvent::kPreempt
                                : ReferenceEvent::kFreshTrajectory;
    } else {
      trajectory_mailbox_.reject(ready);
    }
  }

  const auto *command = trajectory_mailbox_.active();
  if (command == nullptr) {
    return result;
  }
  result.generation = command->generation;
  result.command_age =
      std::max(0.0, std::chrono::duration<double>(steady_now -
                                                  command->receipt_steady)
                        .count());
  const double elapsed = trajectoryElapsedTime(*command, steady_now);
  const double terminal_time =
      command->trajectory.points.back().time_from_start.toSec();
  if (!command->trajectory.hold_last_point && elapsed >= terminal_time) {
    trajectory_mailbox_.clearActive();
    result.event = ReferenceEvent::kCompleted;
    return result;
  }

  reference_trajectory::ReferenceTrajectorySample sample;
  const ros::Time sample_time =
      command->trajectory.header.stamp + ros::Duration(elapsed);
  if (!reference_trajectory::sample(command->trajectory, sample_time,
                                    command_timeout_, &sample)) {
    trajectory_mailbox_.clearActive();
    result.event = ReferenceEvent::kReferenceFault;
    result.fault = ControllerFaultCode::kInvalidReference;
    return result;
  }
  result.desired.transform = sample.transform;
  result.desired.body_twist = sample.body_twist;
  result.desired.body_acceleration = sample.body_acceleration;
  result.desired.feedforward_wrench_desired_tool =
      sample.has_feedforward_wrench
          ? sample.feedforward_wrench_desired_tool
          : math::Vector6d::Zero();
  result.desired.q_nominal = nominalJointPosition();
  result.desired.trajectory_elapsed_time = elapsed;

  if (command->trajectory.hold_last_point && elapsed >= terminal_time) {
    forceTrackingHoldEndpoint(&result.desired);
    if (result.event == ReferenceEvent::kNone) {
      result.event = ReferenceEvent::kHoldRequested;
    }
  }

  const math::Vector6d error = lie::logTransform(
      model_data.transform.inverse() * result.desired.transform);
  if ((max_position_error_ > 0.0 &&
       error.head<3>().norm() > max_position_error_) ||
      (max_orientation_error_ > 0.0 &&
       error.tail<3>().norm() > max_orientation_error_)) {
    trajectory_mailbox_.clearActive();
    result.desired = ReferenceDesiredState{};
    result.desired.transform = startup_transform_;
    result.desired.q_nominal = nominalJointPosition();
    result.event = ReferenceEvent::kReferenceFault;
    result.fault = ControllerFaultCode::kInvalidReference;
  }
  return result;
}

void ControllerRuntime::captureHoldTarget(
    const math::ModelData &model_data) noexcept {
  hold_joint_position_ = model_data.q;
}

math::Vector7d ControllerRuntime::computeHoldTorque(
    const math::ModelData &model_data) const noexcept {
  const math::Vector7d posture_error = hold_joint_position_ - model_data.q;
  const math::Vector7d velocity_error = -model_data.dq;
  return model_data.coriolis + no_reference_joint_stiffness_ * posture_error +
         no_reference_joint_damping_ * velocity_error;
}

bool ControllerRuntime::clearActiveReference() noexcept {
  return trajectory_mailbox_.clearActive();
}

void ControllerRuntime::publishStatus(
    const ros::Time &time, const ReferenceSelectionResult &selection,
    const ControllerCoreOutput &core_output, const math::Vector6d &error,
    const math::Vector6d &error_dot, const math::ModelData &model_data,
    double control_period, std::uint64_t deadline_overrun_count) {
  if (!status_publisher_) {
    return;
  }
  const double interval = 1.0 / status_publish_rate_;
  const bool hard_fault_stop_requested =
      core_output.state == ControllerState::kHardFault &&
      core_output.stop_requested;
  if (!status_publish_gate_.shouldAttempt(hard_fault_stop_requested,
                                          control_period, interval)) {
    return;
  }
  if (!status_publisher_->trylock()) {
    return;
  }

  auto &message = status_publisher_->msg_;
  message.header.stamp = time;
  message.state = static_cast<std::uint8_t>(core_output.state);
  message.fault_code = static_cast<std::uint16_t>(core_output.fault);
  message.command_generation = selection.generation;
  message.command_age = selection.command_age;
  message.absolute_torque_saturated = core_output.absolute_saturated;
  message.torque_rate_saturated = core_output.rate_saturated;
  message.absolute_saturation_duration =
      core_output.absolute_saturation_duration;
  message.rate_saturation_duration = core_output.rate_saturation_duration;
  message.control_period = control_period;
  message.deadline_overrun_count = deadline_overrun_count;
  message.command_success_rate = model_data.control_command_success_rate;
  message.stop_requested = core_output.stop_requested;
  message.hard_fault = core_output.state == ControllerState::kHardFault;
  message.active_reference =
      core_output.state == ControllerState::kTracking ||
      core_output.state == ControllerState::kTrackingHold;
  for (std::size_t index = 0; index < math::kTaskDof; ++index) {
    message.error[index] = error[static_cast<Eigen::Index>(index)];
    message.error_dot[index] = error_dot[static_cast<Eigen::Index>(index)];
    message.feedforward_wrench_desired_tool[index] =
        selection.desired.feedforward_wrench_desired_tool[
            static_cast<Eigen::Index>(index)];
  }
  for (std::size_t index = 0; index < math::kJointDof; ++index) {
    message.commanded_torque[index] =
        core_output.command[static_cast<Eigen::Index>(index)];
    message.measured_external_torque[index] =
        model_data.tau_ext[static_cast<Eigen::Index>(index)];
  }
  status_publisher_->unlockAndPublish();
  status_publish_gate_.recordPublished(hard_fault_stop_requested);
}

void ControllerRuntime::publishDiagnostics(const ros::Time &time,
                                           const Diagnostics &diagnostics) {
  if (!diagnostics_publisher_) {
    return;
  }
  const double interval = 1.0 / diagnostics_publish_rate_;
  if (!last_diagnostics_publish_time_.isZero() &&
      (time - last_diagnostics_publish_time_).toSec() < interval) {
    return;
  }
  if (!diagnostics_publisher_->trylock()) {
    return;
  }

  auto &message = diagnostics_publisher_->msg_;
  message.header.stamp = time;
  for (std::size_t index = 0; index < math::kTaskDof; ++index) {
    message.desired_body_twist[index] =
        diagnostics.desired_body_twist[static_cast<Eigen::Index>(index)];
    message.current_body_twist[index] =
        diagnostics.current_body_twist[static_cast<Eigen::Index>(index)];
    message.jacobian_dot_q_dot[index] =
        diagnostics.jacobian_dot_q_dot[static_cast<Eigen::Index>(index)];
  }
  for (std::size_t index = 0; index < math::kJointDof; ++index) {
    message.task_torque[index] =
        diagnostics.task_torque[static_cast<Eigen::Index>(index)];
    message.nullspace_torque[index] =
        diagnostics.nullspace_torque[static_cast<Eigen::Index>(index)];
    message.coriolis_torque[index] =
        diagnostics.coriolis_torque[static_cast<Eigen::Index>(index)];
    message.pre_limit_torque[index] =
        diagnostics.pre_limit_torque[static_cast<Eigen::Index>(index)];
    message.commanded_torque[index] =
        diagnostics.commanded_torque[static_cast<Eigen::Index>(index)];
  }
  message.trajectory_elapsed_time = diagnostics.trajectory_elapsed_time;
  diagnostics_publisher_->unlockAndPublish();
  last_diagnostics_publish_time_ = time;
}

const std::string &ControllerRuntime::trajectoryTopic() const noexcept {
  return trajectory_topic_;
}

const std::string &ControllerRuntime::statusTopic() const noexcept {
  return status_topic_;
}

const std::string &ControllerRuntime::cancelTopic() const noexcept {
  return cancel_topic_;
}

const math::Vector7d &ControllerRuntime::nominalJointPosition() const noexcept {
  return home_joint_position_;
}

} // namespace space_assembly_control
