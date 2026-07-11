#include "space_assembly_control/controller_runtime.h"

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

#include <ros/console.h>
#include <space_assembly_common/lie_group.h>
#include <space_assembly_common/math_utils.h>
#include <space_assembly_common/reference_trajectory_sampler.h>
#include <space_assembly_common/ros_params.h>
#include <space_assembly_common/transformations.h>

namespace space_assembly_control {

namespace lie = space_assembly_common::lie_group;
namespace math_utils = space_assembly_common::math_utils;
namespace ros_params = space_assembly_common::ros_params;
namespace transformations = space_assembly_common::transformations;
namespace reference_trajectory = space_assembly_common::reference_trajectory;

bool ControllerRuntime::init(
    ros::NodeHandle &node_handle,
    const space_assembly_common::tcp_frame::TcpFrameConfig &tcp_frame) {
  tcp_frame_ = tcp_frame;

  ros::NodeHandle hardware_nh(node_handle, "hardware");
  ros::NodeHandle controller_nh(node_handle, "controller");
  ros::NodeHandle safety_nh(node_handle, "safety");
  ros::NodeHandle diagnostics_nh(node_handle, "diagnostics");
  ros::NodeHandle external_wrench_nh(node_handle, "external_wrench_feedback");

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
  controller_nh.param("command_timeout", command_timeout_, command_timeout_);
  controller_nh.param("status_publish_rate", status_publish_rate_,
                      status_publish_rate_);
  controller_nh.param("no_reference_joint_stiffness",
                      no_reference_joint_stiffness_,
                      no_reference_joint_stiffness_);
  controller_nh.param("no_reference_joint_damping", no_reference_joint_damping_,
                      no_reference_joint_damping_);
  diagnostics_nh.param("enabled", diagnostics_enabled_, diagnostics_enabled_);
  diagnostics_nh.param<std::string>("topic", diagnostics_topic_,
                                    diagnostics_topic_);
  diagnostics_nh.param("publish_rate", diagnostics_publish_rate_,
                       diagnostics_publish_rate_);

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
  external_wrench_nh.param("enabled", external_wrench_feedback_enabled_,
                           external_wrench_feedback_enabled_);
  external_wrench_nh.param<std::string>("topic", external_wrench_topic_,
                                        external_wrench_topic_);
  external_wrench_nh.param("timeout", external_wrench_timeout_,
                           external_wrench_timeout_);

  if (!ros_params::readVector6Param(external_wrench_nh, "scale",
                                    math_utils::taskVector(1.0, 1.0),
                                    &external_wrench_scale_) ||
      !ros_params::readVector6Param(external_wrench_nh, "max_abs",
                                    math_utils::taskVector(50.0, 5.0),
                                    &external_wrench_max_abs_)) {
    return false;
  }

  status_publish_rate_ = std::max(1.0, status_publish_rate_);
  diagnostics_publish_rate_ = std::max(1.0, diagnostics_publish_rate_);
  if (no_reference_joint_stiffness_ < 0.0 ||
      no_reference_joint_damping_ < 0.0) {
    ROS_ERROR_STREAM("ControllerRuntime: no_reference_joint_stiffness/damping "
                     "must be non-negative");
    return false;
  }
  if (external_wrench_feedback_enabled_ && external_wrench_topic_.empty()) {
    ROS_ERROR_STREAM("ControllerRuntime: external_wrench_feedback/topic must "
                     "not be empty when feedback is enabled");
    return false;
  }
  if (external_wrench_timeout_ < 0.0) {
    ROS_ERROR_STREAM("ControllerRuntime: external_wrench_feedback/timeout must "
                     "be non-negative");
    return false;
  }
  for (Eigen::Index index = 0; index < external_wrench_max_abs_.size();
       ++index) {
    if (external_wrench_max_abs_[index] < 0.0) {
      ROS_ERROR_STREAM("ControllerRuntime: external_wrench_feedback/max_abs "
                       "values must be non-negative");
      return false;
    }
  }

  trajectory_subscriber_ = node_handle.subscribe(
      trajectory_topic_, 1, &ControllerRuntime::trajectoryCallback, this,
      ros::TransportHints().reliable().tcpNoDelay());
  external_wrench_buffer_.writeFromNonRT(ExternalWrenchSample{});
  if (external_wrench_feedback_enabled_) {
    external_wrench_subscriber_ = node_handle.subscribe(
        external_wrench_topic_, 1, &ControllerRuntime::externalWrenchCallback,
        this, ros::TransportHints().reliable().tcpNoDelay());
  }
  status_publisher_ = std::make_unique<
      realtime_tools::RealtimePublisher<space_assembly_msgs::ControllerStatus>>(
      node_handle, status_topic_, 1);
  if (diagnostics_enabled_) {
    diagnostics_publisher_ = std::make_unique<realtime_tools::RealtimePublisher<
        space_assembly_msgs::ControllerDiagnostics>>(node_handle,
                                                     diagnostics_topic_, 1);
  }

  return true;
}

void ControllerRuntime::starting(const ros::Time &time,
                                 const math::ModelData &model_data) {
  startup_joint_position_ = model_data.q;
  if (!has_home_joint_position_) {
    home_joint_position_ = startup_joint_position_;
  }
  no_reference_hold_joint_position_ = startup_joint_position_;
  startup_transform_ = model_data.transform;
  no_reference_hold_initialized_ = true;
  had_active_reference_last_cycle_ = false;
  trajectory_mailbox_.markStarted(
      receipt_generation_.load(std::memory_order_acquire));
  last_status_publish_time_ = time;
  last_diagnostics_publish_time_ = time;
}

void ControllerRuntime::trajectoryCallback(
    const space_assembly_msgs::ReferenceTrajectoryConstPtr &message) {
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

  std::uint64_t generation = 0;
  if (!tryAdvanceTrajectoryGeneration(&receipt_generation_, &generation)) {
    ROS_ERROR_STREAM("ControllerRuntime: rejected trajectory `"
                     << message->trajectory_id
                     << "` because receipt generation overflowed");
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

void ControllerRuntime::externalWrenchCallback(
    const geometry_msgs::WrenchStampedConstPtr &message) {
  if (message == nullptr) {
    return;
  }

  if (!message->header.frame_id.empty() &&
      message->header.frame_id != tcp_frame_.frame_id) {
    ROS_WARN_THROTTLE(1.0,
                      "ControllerRuntime: ignored external wrench in frame "
                      "`%s`; expected `%s`",
                      message->header.frame_id.c_str(),
                      tcp_frame_.frame_id.c_str());
    return;
  }

  ExternalWrenchSample sample;
  sample.valid = true;
  sample.stamp =
      message->header.stamp.isZero() ? ros::Time::now() : message->header.stamp;
  sample.wrench = transformations::vectorFromWrench(message->wrench)
                      .cwiseProduct(external_wrench_scale_);
  sample.wrench = math_utils::clampAbs(sample.wrench, external_wrench_max_abs_);

  if (!sample.wrench.allFinite()) {
    ROS_WARN_THROTTLE(
        1.0, "ControllerRuntime: ignored non-finite external wrench feedback");
    return;
  }

  external_wrench_buffer_.writeFromNonRT(sample);
}

ControllerRuntime::DesiredState
ControllerRuntime::selectDesiredState(const ros::Time &time,
                                      const math::ModelData &model_data) {
  (void)time;
  return selectDesiredStateAtSteadyTime(TrajectorySteadyClock::now(),
                                        model_data);
}

ControllerRuntime::DesiredState
ControllerRuntime::selectDesiredStateAtSteadyTime(
    const TrajectorySteadyClock::time_point &steady_now,
    const math::ModelData &model_data) {
  DesiredState desired;
  desired.transform = startup_transform_;
  desired.q_nominal = nominalJointPosition();
  desired.detail = "hold_joint_position";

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
                                    trajectory_continuity_limits_, nullptr)) {
      trajectory_mailbox_.accept(ready);
    } else {
      trajectory_mailbox_.reject(ready);
    }
  }

  const auto *command = trajectory_mailbox_.active();
  reference_trajectory::ReferenceTrajectorySample sample;
  if (command == nullptr) {
    return desired;
  }
  const double elapsed = trajectoryElapsedTime(*command, steady_now);
  const ros::Time sample_time =
      command->trajectory.header.stamp + ros::Duration(elapsed);
  if (!reference_trajectory::sample(command->trajectory, sample_time,
                                    command_timeout_, &sample)) {
    return desired;
  }
  desired.active_reference = true;
  desired.transform = sample.transform;
  desired.body_twist = sample.body_twist;
  desired.body_acceleration = sample.body_acceleration;
  desired.external_wrench =
      sample.has_wrench ? sample.wrench : math::Vector6d::Zero();
  desired.q_nominal = nominalJointPosition();
  desired.trajectory_elapsed_time = elapsed;
  desired.detail = "tracking_trajectory";

  const math::Vector6d error =
      lie::logTransform(model_data.transform.inverse() * desired.transform);
  if ((max_position_error_ > 0.0 &&
       error.head<3>().norm() > max_position_error_) ||
      (max_orientation_error_ > 0.0 &&
       error.tail<3>().norm() > max_orientation_error_)) {
    desired.active_reference = false;
    desired.transform = startup_transform_;
    desired.body_twist = math::Vector6d::Zero();
    desired.body_acceleration = math::Vector6d::Zero();
    desired.external_wrench = math::Vector6d::Zero();
    desired.q_nominal = nominalJointPosition();
    desired.detail = "hold_joint_position_trajectory_error_limit";
    return desired;
  }

  return desired;
}

ControllerRuntime::ExternalWrenchFeedback
ControllerRuntime::selectExternalWrenchFeedback(const ros::Time &time) {
  ExternalWrenchFeedback feedback;
  if (!external_wrench_feedback_enabled_) {
    return feedback;
  }

  const ExternalWrenchSample *sample = external_wrench_buffer_.readFromRT();
  if (sample == nullptr || !sample->valid) {
    return feedback;
  }

  if (external_wrench_timeout_ > 0.0 && !sample->stamp.isZero() &&
      (time - sample->stamp).toSec() > external_wrench_timeout_) {
    return feedback;
  }

  feedback.active = true;
  feedback.wrench = sample->wrench;
  return feedback;
}

void ControllerRuntime::prepareNoReferenceHold(
    const math::ModelData &model_data) {
  if (!no_reference_hold_initialized_) {
    no_reference_hold_joint_position_ = startup_joint_position_;
    no_reference_hold_initialized_ = true;
  } else if (had_active_reference_last_cycle_) {
    no_reference_hold_joint_position_ = model_data.q;
  }
}

math::Vector7d ControllerRuntime::computeNoReferenceHoldTorque(
    const math::ModelData &model_data) const {
  const math::Vector7d posture_error =
      no_reference_hold_joint_position_ - model_data.q;
  const math::Vector7d velocity_error = -model_data.dq;
  return model_data.coriolis + no_reference_joint_stiffness_ * posture_error +
         no_reference_joint_damping_ * velocity_error;
}

void ControllerRuntime::finishCycle(bool active_reference) {
  had_active_reference_last_cycle_ = active_reference;
}

void ControllerRuntime::publishStatus(
    const ros::Time &time, const DesiredState &desired,
    const math::Vector6d &error, const math::Vector6d &error_dot,
    const math::Vector7d &commanded_torque, bool torque_rate_saturated,
    const math::ModelData &model_data,
    const math::Vector6d &effective_external_wrench,
    bool external_wrench_feedback_active) {
  if (!status_publisher_) {
    return;
  }
  const double interval = 1.0 / status_publish_rate_;
  if (!last_status_publish_time_.isZero() &&
      (time - last_status_publish_time_).toSec() < interval) {
    return;
  }
  if (!status_publisher_->trylock()) {
    return;
  }

  auto &message = status_publisher_->msg_;
  message.header.stamp = time;
  message.active_reference = desired.active_reference;
  message.detail = desired.detail;
  for (std::size_t index = 0; index < math::kTaskDof; ++index) {
    message.error[index] = error[static_cast<Eigen::Index>(index)];
    message.error_dot[index] = error_dot[static_cast<Eigen::Index>(index)];
    message.external_wrench[index] =
        effective_external_wrench[static_cast<Eigen::Index>(index)];
  }
  for (std::size_t index = 0; index < math::kJointDof; ++index) {
    message.commanded_torque[index] =
        commanded_torque[static_cast<Eigen::Index>(index)];
    message.measured_external_torque[index] =
        model_data.tau_ext[static_cast<Eigen::Index>(index)];
  }
  message.external_wrench_feedback_active = external_wrench_feedback_active;
  message.torque_rate_saturated = torque_rate_saturated;
  status_publisher_->unlockAndPublish();
  last_status_publish_time_ = time;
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

const std::string &ControllerRuntime::trajectoryTopic() const {
  return trajectory_topic_;
}

const std::string &ControllerRuntime::statusTopic() const {
  return status_topic_;
}

bool ControllerRuntime::externalWrenchFeedbackEnabled() const {
  return external_wrench_feedback_enabled_;
}

const std::string &ControllerRuntime::externalWrenchTopic() const {
  return external_wrench_topic_;
}

const math::Vector7d &ControllerRuntime::nominalJointPosition() const {
  return home_joint_position_;
}

} // namespace space_assembly_control
