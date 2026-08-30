#include "space_assembly_control/impedance_controller.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <utility>

#include <Eigen/Cholesky>
#include <pluginlib/class_list_macros.h>
#include <ros/console.h>
#include <ros/service.h>
#include <space_assembly_common/geometry.h>
#include <space_assembly_msgs/HardwareSafetyStatus.h>

namespace space_assembly_control {
namespace {

namespace lie = space_assembly_common::lie_group;
namespace transformations = space_assembly_common::transformations;

constexpr double kHardwareSafetyStatusWaitTimeoutSeconds = 15.0;
constexpr double kOnlineReferenceFreshTimeoutSeconds = 0.1;
constexpr double kOnlineReferenceLivenessTimeoutSeconds = 0.5;
constexpr double kTorqueRatePeriodCapSeconds = 0.002;

const char *hardwareSafetyStatusName(HardwareSafetyMatchStatus status) {
  switch (status) {
  case HardwareSafetyMatchStatus::kReady:
    return "ready";
  case HardwareSafetyMatchStatus::kInvalidExpectedRobotProfileId:
    return "invalid_expected_robot_profile_id";
  case HardwareSafetyMatchStatus::kServiceUnavailable:
    return "service_unavailable";
  case HardwareSafetyMatchStatus::kTransportFailure:
    return "transport_failure";
  case HardwareSafetyMatchStatus::kHardwareNotReady:
    return "hardware_not_ready";
  case HardwareSafetyMatchStatus::kEmptyObservedRobotProfileId:
    return "empty_observed_robot_profile_id";
  case HardwareSafetyMatchStatus::kRobotProfileIdMismatch:
    return "robot_profile_id_mismatch";
  }
  return "unknown";
}

Eigen::Matrix4d rigidInverse(const Eigen::Matrix4d &transform) noexcept {
  Eigen::Matrix4d inverse = Eigen::Matrix4d::Identity();
  const Eigen::Matrix3d rotation = transform.block<3, 3>(0, 0);
  inverse.block<3, 3>(0, 0) = rotation.transpose();
  inverse.block<3, 1>(0, 3) =
      -rotation.transpose() * transform.block<3, 1>(0, 3);
  return inverse;
}

} // namespace

bool ImpedanceController::init(hardware_interface::RobotHW *robot_hw,
                               ros::NodeHandle &node_handle) {
  if (!loadParameters() || !verifyHardwareSafetyStatus(node_handle) ||
      !initHandles(robot_hw)) {
    return false;
  }

  ros::NodeHandle public_node_handle(interface_namespace_);
  if (!trajectory_runtime_.init(public_node_handle,
                                robot_profile_.base_frame_id, interface_names_,
                                configuration_.trajectory_validation)) {
    return false;
  }
  online_reference_subscriber_ = public_node_handle.subscribe(
      interface_names_.contact_manifold_reference, 1,
      &ImpedanceController::onlineReferenceCallback, this,
      ros::TransportHints().reliable().tcpNoDelay());

  ROS_INFO_STREAM("ImpedanceController initialized: frame="
                  << robot_profile_.tcp.frame_id
                  << ", trajectory=" << trajectory_runtime_.trajectoryTopic()
                  << ", online_reference="
                  << interface_names_.contact_manifold_reference);
  return true;
}

void ImpedanceController::starting(const ros::Time & /*time*/) {
  const franka::RobotState robot_state = state_handle_->getRobotState();
  const math::KinematicData model_data = math::buildAttachmentKinematicData(
      robot_state, *model_handle_, robot_profile_.tcp.transform_ee_tcp);
  nominal_joint_position_ = math::arrayToVector7(robot_state.q);
  last_torque_command_ = math::arrayToVector7(robot_state.tau_J_d);
  initialized_ = math::allFinite(model_data) &&
                 nominal_joint_position_.allFinite() &&
                 last_torque_command_.allFinite();
  for (Eigen::Index index = 0;
       initialized_ && index < last_torque_command_.size(); ++index) {
    initialized_ = std::abs(last_torque_command_[index]) <=
                   configuration_.absolute_torque_limit[index];
  }
  if (!initialized_) {
    ROS_ERROR("ImpedanceController: invalid startup state");
    return;
  }

  static_reference_transform_ = model_data.transform_base_attachment;
  last_online_reference_transform_ = static_reference_transform_;
  trajectory_runtime_.starting();
  online_reference_active_ = false;
  writeLastCommand();
}

void ImpedanceController::update(const ros::Time & /*time*/,
                                 const ros::Duration &period) {
  if (!initialized_) {
    writeLastCommand();
    return;
  }
  const double dt = period.toSec();
  if (!std::isfinite(dt) || dt <= 0.0 || dt > configuration_.freeze_period) {
    writeLastCommand();
    return;
  }

  const franka::RobotState robot_state = state_handle_->getRobotState();
  const math::KinematicData model_data = math::buildAttachmentKinematicData(
      robot_state, *model_handle_, robot_profile_.tcp.transform_ee_tcp);
  const math::Vector7d q = math::arrayToVector7(robot_state.q);
  const math::Vector7d dq = math::arrayToVector7(robot_state.dq);
  const math::Vector7d coriolis =
      math::arrayToVector7(model_handle_->getCoriolis());
  if (!math::allFinite(model_data) || !q.allFinite() || !dq.allFinite() ||
      !coriolis.allFinite()) {
    writeLastCommand();
    return;
  }

  const Reference reference = selectReference(model_data);
  math::Vector7d desired_torque;
  math::Vector7d command;
  if (computeTorque(model_data, q, dq, coriolis, reference, &desired_torque) &&
      limitTorque(desired_torque, dt, &command)) {
    last_torque_command_ = command;
  }
  writeLastCommand();
}

void ImpedanceController::stopping(const ros::Time & /*time*/) {}

bool ImpedanceController::loadParameters() {
  constexpr const char *kInterfaceNamespace = "/space_assembly";
  constexpr const char *kRobotConfigNamespace = "/space_assembly/config/robot";
  constexpr const char *kImpedanceConfigNamespace =
      "/space_assembly/config/control/impedance";

  std::string detail;
  space_assembly_common::InterfaceNames interface_names;
  if (!space_assembly_common::makeInterfaceNames(kInterfaceNamespace,
                                                 &interface_names, &detail)) {
    ROS_ERROR_STREAM("ImpedanceController: " << detail);
    return false;
  }

  ros::NodeHandle robot_nh(kRobotConfigNamespace);
  XmlRpc::XmlRpcValue robot_root;
  space_assembly_common::RobotKinematicsProfile robot_profile;
  if (!robot_nh.getParam("", robot_root) ||
      !space_assembly_common::parseRobotKinematicsProfile(
          robot_root, &robot_profile, &detail)) {
    ROS_ERROR_STREAM("ImpedanceController: invalid robot profile: " << detail);
    return false;
  }

  ros::NodeHandle controller_nh(kImpedanceConfigNamespace);
  ImpedanceControllerConfiguration configuration;
  if (!loadImpedanceControllerConfiguration(controller_nh, &configuration,
                                            &detail)) {
    ROS_ERROR_STREAM("ImpedanceController: invalid configuration: " << detail);
    return false;
  }
  if (!makeHardwareSafetyExpectation(robot_profile.profile_name,
                                     &hardware_safety_expectation_, &detail)) {
    ROS_ERROR_STREAM("ImpedanceController: invalid robot identity: " << detail);
    return false;
  }

  interface_namespace_ = kInterfaceNamespace;
  interface_names_ = std::move(interface_names);
  robot_profile_ = std::move(robot_profile);
  configuration_ = std::move(configuration);
  return true;
}

bool ImpedanceController::verifyHardwareSafetyStatus(
    ros::NodeHandle &node_handle) {
  HardwareSafetyObservation observation;
  const std::string &service_name = interface_names_.hardware_safety_status;
  observation.service_available = ros::service::waitForService(
      service_name, ros::Duration(kHardwareSafetyStatusWaitTimeoutSeconds));

  space_assembly_msgs::HardwareSafetyStatus service;
  if (observation.service_available) {
    ros::ServiceClient client =
        node_handle.serviceClient<space_assembly_msgs::HardwareSafetyStatus>(
            service_name);
    observation.transport_ok = client.call(service);
    if (observation.transport_ok) {
      observation.ready = service.response.ready;
      observation.robot_profile_id = service.response.robot_profile_id;
    }
  }
  const HardwareSafetyMatchResult result =
      matchHardwareSafetyStatus(hardware_safety_expectation_, observation);
  if (!result.ready()) {
    ROS_ERROR_STREAM(
        "ImpedanceController: hardware safety gate rejected startup (status="
        << hardwareSafetyStatusName(result.status) << ", service=`"
        << service_name << "`, detail=`" << service.response.detail << "`)");
    return false;
  }
  return true;
}

bool ImpedanceController::initHandles(hardware_interface::RobotHW *robot_hw) {
  auto *model_interface = robot_hw->get<franka_hw::FrankaModelInterface>();
  auto *state_interface = robot_hw->get<franka_hw::FrankaStateInterface>();
  auto *effort_interface =
      robot_hw->get<hardware_interface::EffortJointInterface>();
  if (model_interface == nullptr || state_interface == nullptr ||
      effort_interface == nullptr) {
    ROS_ERROR("ImpedanceController: required model/state/effort interfaces "
              "are unavailable");
    return false;
  }
  try {
    model_handle_ = std::make_unique<franka_hw::FrankaModelHandle>(
        model_interface->getHandle(robot_profile_.arm_id + "_model"));
    state_handle_ = std::make_unique<franka_hw::FrankaStateHandle>(
        state_interface->getHandle(robot_profile_.arm_id + "_robot"));
    joint_handles_.clear();
    joint_handles_.reserve(robot_profile_.joint_names.size());
    for (const auto &joint_name : robot_profile_.joint_names) {
      joint_handles_.push_back(effort_interface->getHandle(joint_name));
    }
  } catch (const hardware_interface::HardwareInterfaceException &error) {
    ROS_ERROR_STREAM("ImpedanceController: failed to acquire hardware handle: "
                     << error.what());
    return false;
  }
  return true;
}

void ImpedanceController::onlineReferenceCallback(
    const space_assembly_msgs::ContactManifoldReferenceConstPtr &message) {
  if (message == nullptr) {
    return;
  }
  OnlineReferenceSample sample;
  sample.active = message->active;
  sample.receipt_steady = SteadyClock::now();
  if (sample.active) {
    if (message->header.frame_id != robot_profile_.base_frame_id ||
        message->generation == 0U) {
      ROS_WARN_STREAM_THROTTLE(
          1.0, "ImpedanceController: rejected online reference frame `"
                   << message->header.frame_id << "`, expected `"
                   << robot_profile_.base_frame_id << "`");
      return;
    }
    sample.transform_base_reference_attachment =
        transformations::transformFromPose(message->reference_pose);
    sample.reference_body_twist =
        transformations::vectorFromTwist(message->reference_body_twist);
    if (!sample.transform_base_reference_attachment.allFinite() ||
        !sample.reference_body_twist.allFinite()) {
      return;
    }
  }
  online_reference_buffer_.writeFromNonRT(sample);
}

ImpedanceController::Reference
ImpedanceController::selectReference(const math::KinematicData &model_data) {
  TrajectorySelection trajectory = trajectory_runtime_.select(
      TrajectorySteadyClock::now(), model_data, static_reference_transform_);
  if (trajectory.event == TrajectoryEvent::kCompleted ||
      trajectory.event == TrajectoryEvent::kCancelled ||
      trajectory.event == TrajectoryEvent::kReferenceFault) {
    static_reference_transform_ = model_data.transform_base_attachment;
    trajectory.transform_base_reference_attachment =
        static_reference_transform_;
    trajectory.reference_body_twist.setZero();
  }

  Reference reference;
  reference.transform_base_reference_attachment =
      trajectory.transform_base_reference_attachment;
  reference.reference_body_twist = trajectory.reference_body_twist;

  const SteadyClock::time_point now_steady = SteadyClock::now();
  OnlineReferenceSample online_sample;
  const OnlineReferenceSample *online_ptr =
      online_reference_buffer_.readFromRT();
  if (online_ptr != nullptr) {
    online_sample = *online_ptr;
  }
  const double reference_age =
      online_sample.active
          ? std::max(0.0, std::chrono::duration<double>(
                              now_steady - online_sample.receipt_steady)
                              .count())
          : kOnlineReferenceLivenessTimeoutSeconds + 1.0;
  const bool online_reference_live =
      online_sample.active &&
      reference_age <= kOnlineReferenceLivenessTimeoutSeconds;
  if (online_reference_live) {
    if (!online_reference_active_) {
      // 在线WGC接管后不允许旧probe的hold_last_point在退出时重新生效。
      trajectory_runtime_.discardActiveTrajectory();
    }
    if (reference_age <= kOnlineReferenceFreshTimeoutSeconds) {
      reference.transform_base_reference_attachment =
          online_sample.transform_base_reference_attachment *
          lie::expTransform(reference_age * online_sample.reference_body_twist);
      reference.reference_body_twist = online_sample.reference_body_twist;
      last_online_reference_transform_ =
          reference.transform_base_reference_attachment;
    } else {
      reference.transform_base_reference_attachment =
          last_online_reference_transform_;
      reference.reference_body_twist.setZero();
    }
    online_reference_active_ = true;
  } else if (online_reference_active_) {
    // WGC发布器退出或停止更新时自动撤销在线参考，防止污染下一轮实验。
    online_reference_active_ = false;
    static_reference_transform_ = model_data.transform_base_attachment;
    reference.transform_base_reference_attachment = static_reference_transform_;
    reference.reference_body_twist.setZero();
  }
  return reference;
}

bool ImpedanceController::computeTorque(
    const math::KinematicData &model_data, const math::Vector7d &q,
    const math::Vector7d &dq, const math::Vector7d &coriolis,
    const Reference &reference, math::Vector7d *desired_torque) const noexcept {
  if (desired_torque == nullptr || !math::allFinite(model_data) ||
      !q.allFinite() || !dq.allFinite() || !coriolis.allFinite() ||
      !reference.transform_base_reference_attachment.allFinite() ||
      !reference.reference_body_twist.allFinite()) {
    return false;
  }

  const Eigen::Matrix4d transform_actual_reference =
      rigidInverse(model_data.transform_base_attachment) *
      reference.transform_base_reference_attachment;
  const math::Vector6d pose_error =
      lie::logTransform(transform_actual_reference);
  const math::Vector6d twist_error = lie::adjoint(transform_actual_reference) *
                                         reference.reference_body_twist -
                                     model_data.attachment_body_twist;
  const math::Vector6d impedance_wrench =
      configuration_.stiffness * pose_error +
      configuration_.damping * twist_error;
  const math::Vector7d task_torque =
      model_data.attachment_body_jacobian.transpose() * impedance_wrench;

  const math::Matrix6d regularized =
      model_data.attachment_body_jacobian *
          model_data.attachment_body_jacobian.transpose() +
      configuration_.pseudoinverse_damping *
          configuration_.pseudoinverse_damping * math::Matrix6d::Identity();
  Eigen::LDLT<math::Matrix6d> decomposition(regularized);
  if (decomposition.info() != Eigen::Success ||
      (decomposition.vectorD().array() <= 0.0).any()) {
    return false;
  }
  const math::Matrix6d regularized_inverse =
      decomposition.solve(math::Matrix6d::Identity());
  if (decomposition.info() != Eigen::Success ||
      !regularized_inverse.allFinite()) {
    return false;
  }
  const math::Matrix7x6d pseudoinverse =
      model_data.attachment_body_jacobian.transpose() * regularized_inverse;
  const Eigen::Matrix<double, 7, 7> nullspace_projector =
      Eigen::Matrix<double, 7, 7>::Identity() -
      model_data.attachment_body_jacobian.transpose() *
          pseudoinverse.transpose();
  const math::Vector7d nullspace_torque =
      nullspace_projector *
      (configuration_.nullspace_stiffness * (nominal_joint_position_ - q) -
       configuration_.nullspace_damping * dq);
  const math::Vector7d candidate = task_torque + nullspace_torque + coriolis;
  if (!pose_error.allFinite() || !twist_error.allFinite() ||
      !impedance_wrench.allFinite() || !task_torque.allFinite() ||
      !pseudoinverse.allFinite() || !nullspace_projector.allFinite() ||
      !nullspace_torque.allFinite() || !candidate.allFinite()) {
    return false;
  }
  *desired_torque = candidate;
  return true;
}

bool ImpedanceController::limitTorque(const math::Vector7d &desired_torque,
                                      double dt,
                                      math::Vector7d *command) const noexcept {
  if (command == nullptr || !desired_torque.allFinite() ||
      !last_torque_command_.allFinite() || !std::isfinite(dt) || dt <= 0.0) {
    return false;
  }
  const double rate_period = std::min(dt, kTorqueRatePeriodCapSeconds);
  math::Vector7d candidate;
  for (Eigen::Index index = 0; index < candidate.size(); ++index) {
    const double limit = configuration_.absolute_torque_limit[index];
    const double target =
        std::max(-limit, std::min(limit, desired_torque[index]));
    const double max_delta =
        configuration_.max_torque_rate[index] * rate_period;
    const double delta = target - last_torque_command_[index];
    candidate[index] = last_torque_command_[index] +
                       std::max(-max_delta, std::min(max_delta, delta));
  }
  if (!candidate.allFinite()) {
    return false;
  }
  *command = candidate;
  return true;
}

void ImpedanceController::writeLastCommand() noexcept {
  if (!last_torque_command_.allFinite()) {
    return;
  }
  for (std::size_t index = 0; index < joint_handles_.size(); ++index) {
    joint_handles_[index].setCommand(
        last_torque_command_[static_cast<Eigen::Index>(index)]);
  }
}

} // namespace space_assembly_control

PLUGINLIB_EXPORT_CLASS(space_assembly_control::ImpedanceController,
                       controller_interface::ControllerBase)
