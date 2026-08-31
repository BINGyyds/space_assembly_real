#include "space_assembly_control/admittance_controller.h"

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

const char *algorithmName(AdmittanceAlgorithmType type) noexcept {
  return type == AdmittanceAlgorithmType::kSe3 ? "se3" : "decoupled";
}

math::Vector7d commandedPosition(const franka::RobotState &state) {
  return math::arrayToVector7(state.q_d);
}

math::Vector7d measuredPosition(
    const std::vector<hardware_interface::JointHandle> &joint_handles) {
  math::Vector7d position;
  for (std::size_t index = 0; index < joint_handles.size(); ++index) {
    position[static_cast<Eigen::Index>(index)] =
        joint_handles[index].getPosition();
  }
  return position;
}

Eigen::Matrix4d rigidInverse(const Eigen::Matrix4d &transform) noexcept {
  Eigen::Matrix4d inverse = Eigen::Matrix4d::Identity();
  const Eigen::Matrix3d rotation = transform.block<3, 3>(0, 0);
  inverse.block<3, 3>(0, 0) = rotation.transpose();
  inverse.block<3, 1>(0, 3) =
      -rotation.transpose() * transform.block<3, 1>(0, 3);
  return inverse;
}

bool xmlNumber(const XmlRpc::XmlRpcValue &value, const std::string &path,
               double *output, std::string *detail) {
  double candidate = 0.0;
  if (value.getType() == XmlRpc::XmlRpcValue::TypeInt) {
    candidate = static_cast<int>(value);
  } else if (value.getType() == XmlRpc::XmlRpcValue::TypeDouble) {
    candidate = static_cast<double>(value);
  } else {
    if (detail != nullptr) {
      *detail = path + ": expected numeric value";
    }
    return false;
  }
  if (!std::isfinite(candidate)) {
    if (detail != nullptr) {
      *detail = path + ": value must be finite";
    }
    return false;
  }
  *output = candidate;
  return true;
}

bool parseAttachmentMaleTransform(const XmlRpc::XmlRpcValue &robot_root,
                                  const std::string &attachment_frame_id,
                                  Eigen::Matrix4d *transform,
                                  std::string *detail) {
  constexpr double kSo3Tolerance = 1.0e-6;
  const std::string path = "robot_profile.docking_interface";
  if (transform == nullptr ||
      robot_root.getType() != XmlRpc::XmlRpcValue::TypeStruct ||
      !robot_root.hasMember("docking_interface")) {
    if (detail != nullptr) {
      *detail = path + ": missing required configuration";
    }
    return false;
  }
  const XmlRpc::XmlRpcValue &value = robot_root["docking_interface"];
  if (value.getType() != XmlRpc::XmlRpcValue::TypeStruct ||
      !value.hasMember("attachment_frame_id") ||
      !value.hasMember("male_frame_id") ||
      !value.hasMember("rotation_attachment_male") ||
      !value.hasMember("position_attachment_male")) {
    if (detail != nullptr) {
      *detail = path + ": incomplete configuration";
    }
    return false;
  }
  if (value["attachment_frame_id"].getType() !=
          XmlRpc::XmlRpcValue::TypeString ||
      static_cast<std::string>(value["attachment_frame_id"]) !=
          attachment_frame_id ||
      value["male_frame_id"].getType() != XmlRpc::XmlRpcValue::TypeString ||
      static_cast<std::string>(value["male_frame_id"]).empty()) {
    if (detail != nullptr) {
      *detail = path + ": frame ids are invalid or inconsistent with TCP";
    }
    return false;
  }
  const XmlRpc::XmlRpcValue &rotation_values =
      value["rotation_attachment_male"];
  const XmlRpc::XmlRpcValue &position_values =
      value["position_attachment_male"];
  if (rotation_values.getType() != XmlRpc::XmlRpcValue::TypeArray ||
      rotation_values.size() != 9 ||
      position_values.getType() != XmlRpc::XmlRpcValue::TypeArray ||
      position_values.size() != 3) {
    if (detail != nullptr) {
      *detail = path + ": expected rotation[9] and position[3]";
    }
    return false;
  }

  Eigen::Matrix4d candidate = Eigen::Matrix4d::Identity();
  for (int index = 0; index < 9; ++index) {
    double element = 0.0;
    if (!xmlNumber(rotation_values[index],
                   path + ".rotation_attachment_male[" + std::to_string(index) +
                       "]",
                   &element, detail)) {
      return false;
    }
    candidate(index / 3, index % 3) = element;
  }
  for (int index = 0; index < 3; ++index) {
    if (!xmlNumber(position_values[index],
                   path + ".position_attachment_male[" + std::to_string(index) +
                       "]",
                   &candidate(index, 3), detail)) {
      return false;
    }
  }
  const Eigen::Matrix3d rotation = candidate.block<3, 3>(0, 0);
  const double orthogonality_error =
      (rotation.transpose() * rotation - Eigen::Matrix3d::Identity()).norm();
  const double determinant_error = std::abs(rotation.determinant() - 1.0);
  if (!std::isfinite(orthogonality_error) ||
      orthogonality_error >= kSo3Tolerance ||
      !std::isfinite(determinant_error) || determinant_error >= kSo3Tolerance) {
    if (detail != nullptr) {
      *detail = path + ".rotation_attachment_male: invalid SO(3) matrix";
    }
    return false;
  }
  *transform = candidate;
  return true;
}

} // namespace

bool AdmittanceController::init(hardware_interface::RobotHW *robot_hw,
                                ros::NodeHandle &node_handle) {
  if (!loadParameters(node_handle) ||
      !verifyHardwareSafetyStatus(node_handle) || !initHandles(robot_hw)) {
    return false;
  }

  if (joint_hold_only_) {
    ROS_WARN("AdmittanceController: 已启用最小关节位置保持；导纳和 IK 均禁用");
    return true;
  }

  admittance_algorithm_ =
      std::make_unique<AdmittanceAlgorithm>(configuration_.algorithm);
  axial_contact_support_ = std::make_unique<AxialContactSupport>(
      configuration_.axial_contact_support);
  joint_reference_limiter_ =
      std::make_unique<JointReferenceLimiter>(configuration_.joint_reference);
  if (!admittance_algorithm_->valid() || !axial_contact_support_->valid() ||
      !joint_reference_limiter_->valid()) {
    ROS_ERROR("AdmittanceController: invalid minimal control configuration");
    return false;
  }

  ros::NodeHandle public_node_handle(interface_namespace_);
  if (!trajectory_runtime_.init(public_node_handle,
                                robot_profile_.base_frame_id, interface_names_,
                                configuration_.trajectory_validation)) {
    return false;
  }
  if (wrench_required_) {
    wrench_subscriber_ = public_node_handle.subscribe(
        interface_names_.contact_wrench, 1,
        &AdmittanceController::wrenchCallback, this,
        ros::TransportHints().reliable().tcpNoDelay());
  }
  contact_state_subscriber_ = public_node_handle.subscribe(
      interface_names_.contact_state, 1,
      &AdmittanceController::contactStateCallback, this,
      ros::TransportHints().reliable().tcpNoDelay());
  online_reference_subscriber_ = public_node_handle.subscribe(
      interface_names_.contact_manifold_reference, 1,
      &AdmittanceController::onlineReferenceCallback, this,
      ros::TransportHints().reliable().tcpNoDelay());

  ROS_INFO_STREAM(
      "AdmittanceController initialized: algorithm="
      << algorithmName(configuration_.algorithm.type)
      << ", equilibrium=current " << robot_profile_.tcp.frame_id << ", wrench="
      << (wrench_required_ ? interface_names_.contact_wrench : "disabled")
      << ", contact_state=" << interface_names_.contact_state
      << ", trajectory=" << trajectory_runtime_.trajectoryTopic()
      << ", online_reference=" << interface_names_.contact_manifold_reference);
  return true;
}

void AdmittanceController::starting(const ros::Time & /*time*/) {
  const franka::RobotState robot_state = state_handle_->getRobotState();
  const math::Vector7d handoff_position = commandedPosition(robot_state);
  last_joint_command_ = handoff_position.allFinite()
                            ? handoff_position
                            : measuredPosition(joint_handles_);
  writeLastCommand();

  if (joint_hold_only_) {
    initialized_ = last_joint_command_.allFinite();
    return;
  }

  const math::KinematicData model_data = math::buildAttachmentKinematicData(
      robot_state, *model_handle_, robot_profile_.tcp.transform_ee_tcp);
  initialized_ = math::allFinite(model_data) &&
                 last_joint_command_.allFinite() &&
                 joint_reference_limiter_->reset(last_joint_command_);
  if (!initialized_) {
    return;
  }

  static_reference_transform_ = model_data.transform_base_attachment;
  trajectory_runtime_.starting();
  admittance_algorithm_->reset();
  axial_contact_support_->reset();
  online_reference_active_ = false;
  online_reference_generation_ = 0U;
  AdmittanceInput initial_input;
  initial_input.transform_base_reference_attachment =
      static_reference_transform_;
  initial_input.wrench_valid = false;
  initial_input.dt = 0.0;
  initialized_ =
      admittance_algorithm_->update(initial_input, &admittance_output_);
}

void AdmittanceController::update(const ros::Time & /*time*/,
                                  const ros::Duration &period) {
  if (!initialized_) {
    writeLastCommand();
    return;
  }
  if (joint_hold_only_) {
    writeLastCommand();
    return;
  }

  const double dt = period.toSec();
  const bool valid_period = std::isfinite(dt) && dt > 0.0 &&
                            dt <= configuration_.algorithm.freeze_period;
  if (!valid_period) {
    freezeJointReference();
    return;
  }
  const franka::RobotState robot_state = state_handle_->getRobotState();
  const math::KinematicData model_data = math::buildAttachmentKinematicData(
      robot_state, *model_handle_, robot_profile_.tcp.transform_ee_tcp);
  if (!math::allFinite(model_data)) {
    freezeJointReference();
    return;
  }

  TrajectorySelection trajectory = trajectory_runtime_.select(
      TrajectorySteadyClock::now(), model_data, static_reference_transform_);
  if (trajectory.event == TrajectoryEvent::kFreshTrajectory ||
      trajectory.event == TrajectoryEvent::kPreempt) {
    // 新轨迹接管时清零相对柔顺偏移。
    admittance_algorithm_->reset();
    axial_contact_support_->reset();
  } else if (trajectory.event == TrajectoryEvent::kCompleted ||
             trajectory.event == TrajectoryEvent::kCancelled ||
             trajectory.event == TrajectoryEvent::kReferenceFault) {
    // 不保持末点的轨迹结束或取消时，从当前实际 TCP 继续静态导纳。
    static_reference_transform_ = model_data.transform_base_attachment;
    trajectory.transform_base_reference_attachment =
        static_reference_transform_;
    trajectory.reference_body_twist.setZero();
    trajectory.active = false;
    trajectory.axial_contact_support = false;
    admittance_algorithm_->reset();
    axial_contact_support_->reset();
  }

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
    if (!online_reference_active_ ||
        online_sample.generation != online_reference_generation_) {
      if (!online_reference_active_) {
        // 在线WGC接管后不允许旧probe的hold_last_point在退出时重新生效。
        trajectory_runtime_.discardActiveTrajectory();
      }
      online_reference_active_ = true;
      online_reference_generation_ = online_sample.generation;
      last_online_reference_transform_ =
          online_sample.transform_base_reference_attachment;
      admittance_algorithm_->reset();
    }
    if (reference_age <= kOnlineReferenceFreshTimeoutSeconds) {
      trajectory.transform_base_reference_attachment =
          online_sample.transform_base_reference_attachment *
          lie::expTransform(reference_age * online_sample.reference_body_twist);
      trajectory.reference_body_twist = online_sample.reference_body_twist;
      last_online_reference_transform_ =
          trajectory.transform_base_reference_attachment;
    } else {
      trajectory.transform_base_reference_attachment =
          last_online_reference_transform_;
      trajectory.reference_body_twist.setZero();
    }
    trajectory.active = true;
  } else if (online_reference_active_) {
    // WGC发布器退出或停止更新时自动撤销在线参考，防止污染下一轮实验。
    online_reference_active_ = false;
    static_reference_transform_ = model_data.transform_base_attachment;
    trajectory.transform_base_reference_attachment =
        static_reference_transform_;
    trajectory.reference_body_twist.setZero();
    trajectory.active = false;
    trajectory.axial_contact_support = false;
    admittance_algorithm_->reset();
    axial_contact_support_->reset();
  }

  // 只在轨迹点显式标记的接触建立/探索区间启用；WGC接管后完全退出。
  ContactStateSample contact_state_sample;
  const ContactStateSample *contact_state_ptr =
      contact_state_buffer_.readFromRT();
  if (contact_state_ptr != nullptr) {
    contact_state_sample = *contact_state_ptr;
  }
  const double contact_state_age =
      contact_state_sample.valid
          ? std::max(0.0, std::chrono::duration<double>(
                              now_steady - contact_state_sample.receipt_steady)
                              .count())
          : configuration_.axial_contact_support.source_timeout + 1.0;
  AxialContactSupportInput support_input;
  support_input.enabled = trajectory.active &&
                          trajectory.axial_contact_support &&
                          !online_reference_active_;
  support_input.measurement_valid =
      contact_state_sample.valid &&
      contact_state_age <= configuration_.axial_contact_support.source_timeout;
  support_input.in_contact = contact_state_sample.in_contact;
  support_input.force_norm = contact_state_sample.force_norm;
  support_input.dt = dt;
  AxialContactSupportOutput support_output;
  if (!axial_contact_support_->update(support_input, &support_output)) {
    freezeJointReference();
    return;
  }
  if (support_input.enabled && support_output.force_limit_exceeded) {
    // 5 N超限时终止当前探索，转为当前实测位姿的静态导纳，避免轨迹继续扫过尖角。
    trajectory_runtime_.discardActiveTrajectory();
    static_reference_transform_ = model_data.transform_base_attachment;
    trajectory.transform_base_reference_attachment =
        static_reference_transform_;
    trajectory.reference_body_twist.setZero();
    trajectory.active = false;
    trajectory.axial_contact_support = false;
    admittance_algorithm_->reset();
    axial_contact_support_->reset();
    ROS_ERROR_THROTTLE(
        1.0, "AdmittanceController: axial contact support cancelled the "
             "active exploration because force_norm reached the configured "
             "limit");
  } else if (support_input.enabled) {
    Eigen::Matrix4d delta_male = Eigen::Matrix4d::Identity();
    delta_male(2, 3) = support_output.offset_male_z;
    const Eigen::Matrix4d delta_attachment =
        transform_attachment_male_ * delta_male *
        rigidInverse(transform_attachment_male_);
    trajectory.transform_base_reference_attachment *= delta_attachment;

    math::Vector6d support_body_twist = math::Vector6d::Zero();
    support_body_twist.head<3>() =
        transform_attachment_male_.block<3, 3>(0, 0) *
        (Eigen::Vector3d::UnitZ() * support_output.velocity_male_z);
    trajectory.reference_body_twist =
        lie::adjoint(rigidInverse(delta_attachment)) *
            trajectory.reference_body_twist +
        support_body_twist;
  }

  bool wrench_fresh = false;
  math::Vector6d measured_wrench_reference_frame = math::Vector6d::Zero();
  if (wrench_required_) {
    WrenchSample wrench_sample;
    const WrenchSample *wrench_ptr = wrench_buffer_.readFromRT();
    if (wrench_ptr != nullptr) {
      wrench_sample = *wrench_ptr;
    }
    const double wrench_age =
        wrench_sample.valid
            ? std::max(0.0, std::chrono::duration<double>(
                                now_steady - wrench_sample.receipt_steady)
                                .count())
            : configuration_.wrench_fresh_timeout + 1.0;
    wrench_fresh = wrench_sample.valid &&
                   wrench_age <= configuration_.wrench_fresh_timeout;
    if (wrench_fresh) {
      const Eigen::Matrix4d transform_reference_actual =
          rigidInverse(trajectory.transform_base_reference_attachment) *
          model_data.transform_base_attachment;
      measured_wrench_reference_frame = transformations::wrenchInTargetFrame(
          transform_reference_actual, wrench_sample.measured_wrench_attachment);
      if (online_reference_active_) {
        // 最终在线参考统一负责轴向力保持；WGC变体还负责x/y与姿态。
        // 内层导纳不再重复使用wrench，避免零力平衡点抵消外层接触目标。
        measured_wrench_reference_frame.setZero();
      }
    }
  }

  AdmittanceInput admittance_input;
  admittance_input.transform_base_reference_attachment =
      trajectory.transform_base_reference_attachment;
  admittance_input.reference_body_twist = trajectory.reference_body_twist;
  admittance_input.measured_wrench_reference_frame =
      measured_wrench_reference_frame;
  admittance_input.wrench_valid = wrench_fresh;
  admittance_input.dt = dt;
  if (!admittance_algorithm_->update(admittance_input, &admittance_output_)) {
    freezeJointReference();
    return;
  }

  math::Vector7d joint_velocity = math::Vector7d::Zero();
  if (!solveDifferentialIk(
          model_data, admittance_output_.transform_base_compliant_attachment,
          admittance_output_.compliant_body_twist, &joint_velocity)) {
    freezeJointReference();
    return;
  }

  JointReferenceLimiterInput joint_input;
  joint_input.desired_velocity = joint_velocity;
  joint_input.dt = dt;
  JointReferenceLimiterOutput joint_output;
  if (joint_reference_limiter_->update(joint_input, &joint_output) &&
      joint_output.position.allFinite()) {
    last_joint_command_ = joint_output.position;
    writeLastCommand();
    return;
  }
  freezeJointReference();
}

void AdmittanceController::stopping(const ros::Time & /*time*/) {}

bool AdmittanceController::loadParameters(ros::NodeHandle &node_handle) {
  constexpr const char *kInterfaceNamespace = "/space_assembly";
  constexpr const char *kRobotConfigNamespace = "/space_assembly/config/robot";
  constexpr const char *kAdmittanceConfigNamespace =
      "/space_assembly/config/control/admittance";

  std::string algorithm;
  node_handle.param("joint_hold_only", joint_hold_only_, false);
  if (!node_handle.getParam("algorithm", algorithm) ||
      (algorithm != "decoupled" && algorithm != "se3")) {
    ROS_ERROR("AdmittanceController: algorithm must be decoupled or se3");
    return false;
  }
  const AdmittanceAlgorithmType algorithm_type =
      algorithm == "se3" ? AdmittanceAlgorithmType::kSe3
                         : AdmittanceAlgorithmType::kDecoupled;

  std::string detail;
  space_assembly_common::InterfaceNames interface_names;
  if (!space_assembly_common::makeInterfaceNames(kInterfaceNamespace,
                                                 &interface_names, &detail)) {
    ROS_ERROR_STREAM("AdmittanceController: " << detail);
    return false;
  }

  ros::NodeHandle robot_nh(kRobotConfigNamespace);
  XmlRpc::XmlRpcValue robot_root;
  space_assembly_common::RobotKinematicsProfile robot_profile;
  if (!robot_nh.getParam("", robot_root) ||
      !space_assembly_common::parseRobotKinematicsProfile(
          robot_root, &robot_profile, &detail)) {
    ROS_ERROR_STREAM("AdmittanceController: invalid robot profile: " << detail);
    return false;
  }
  Eigen::Matrix4d transform_attachment_male = Eigen::Matrix4d::Identity();
  if (!parseAttachmentMaleTransform(robot_root, robot_profile.tcp.frame_id,
                                    &transform_attachment_male, &detail)) {
    ROS_ERROR_STREAM(
        "AdmittanceController: invalid docking interface: " << detail);
    return false;
  }

  ros::NodeHandle controller_nh(kAdmittanceConfigNamespace);
  AdmittanceControllerConfiguration configuration;
  if (!loadAdmittanceControllerConfiguration(controller_nh, algorithm_type,
                                             &configuration, &detail)) {
    ROS_ERROR_STREAM("AdmittanceController: invalid configuration: " << detail);
    return false;
  }

  if (!makeHardwareSafetyExpectation(robot_profile.profile_name,
                                     &hardware_safety_expectation_, &detail)) {
    ROS_ERROR_STREAM(
        "AdmittanceController: invalid robot identity: " << detail);
    return false;
  }

  interface_namespace_ = kInterfaceNamespace;
  interface_names_ = std::move(interface_names);
  robot_profile_ = std::move(robot_profile);
  transform_attachment_male_ = transform_attachment_male;
  configuration_ = std::move(configuration);
  wrench_required_ =
      configuration_.algorithm.select.cwiseAbs().maxCoeff() > 0.0;
  return true;
}

bool AdmittanceController::verifyHardwareSafetyStatus(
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
        "AdmittanceController: hardware safety gate rejected startup (status="
        << hardwareSafetyStatusName(result.status) << ", service=`"
        << service_name << "`, detail=`" << service.response.detail << "`)");
    return false;
  }
  return true;
}

bool AdmittanceController::initHandles(hardware_interface::RobotHW *robot_hw) {
  auto *model_interface = robot_hw->get<franka_hw::FrankaModelInterface>();
  auto *state_interface = robot_hw->get<franka_hw::FrankaStateInterface>();
  auto *position_interface =
      robot_hw->get<hardware_interface::PositionJointInterface>();
  if (model_interface == nullptr || state_interface == nullptr ||
      position_interface == nullptr) {
    ROS_ERROR("AdmittanceController: required model/state/position interfaces "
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
      joint_handles_.push_back(position_interface->getHandle(joint_name));
    }
  } catch (const hardware_interface::HardwareInterfaceException &error) {
    ROS_ERROR_STREAM("AdmittanceController: failed to acquire hardware "
                     "handle: "
                     << error.what());
    return false;
  }
  return true;
}

void AdmittanceController::wrenchCallback(
    const space_assembly_msgs::FtWrenchStampedConstPtr &message) {
  if (message == nullptr ||
      message->header.frame_id != robot_profile_.tcp.frame_id) {
    ROS_WARN_STREAM_THROTTLE(
        1.0, "AdmittanceController: rejected contact wrench frame `"
                 << (message == nullptr ? "<null>" : message->header.frame_id)
                 << "`, expected `" << robot_profile_.tcp.frame_id << "`");
    return;
  }
  WrenchSample sample;
  sample.measured_wrench_attachment =
      transformations::vectorFromWrench(message->wrench);
  sample.receipt_steady = SteadyClock::now();
  sample.valid = sample.measured_wrench_attachment.allFinite();
  if (sample.valid) {
    wrench_buffer_.writeFromNonRT(sample);
  }
}

void AdmittanceController::contactStateCallback(
    const space_assembly_msgs::ContactStateConstPtr &message) {
  ContactStateSample sample;
  sample.receipt_steady = SteadyClock::now();
  if (message == nullptr ||
      message->header.frame_id != robot_profile_.tcp.frame_id) {
    contact_state_buffer_.writeFromNonRT(sample);
    ROS_WARN_STREAM_THROTTLE(
        1.0, "AdmittanceController: rejected contact state frame `"
                 << (message == nullptr ? "<null>" : message->header.frame_id)
                 << "`, expected `" << robot_profile_.tcp.frame_id << "`");
    return;
  }
  sample.force_norm = message->force_norm;
  sample.source_frame_number = message->source_frame_number;
  sample.valid = message->valid && sample.source_frame_number > 0U &&
                 std::isfinite(sample.force_norm) && sample.force_norm >= 0.0;
  sample.in_contact = sample.valid && message->in_contact;
  contact_state_buffer_.writeFromNonRT(sample);
}

void AdmittanceController::onlineReferenceCallback(
    const space_assembly_msgs::ContactManifoldReferenceConstPtr &message) {
  if (message == nullptr) {
    return;
  }
  OnlineReferenceSample sample;
  sample.active = message->active;
  sample.receipt_steady = SteadyClock::now();
  sample.generation = message->generation;
  if (sample.active) {
    if (message->header.frame_id != robot_profile_.base_frame_id ||
        sample.generation == 0U) {
      ROS_WARN_STREAM_THROTTLE(
          1.0, "AdmittanceController: rejected online reference frame `"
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

bool AdmittanceController::solveDifferentialIk(
    const math::KinematicData &model_data,
    const Eigen::Matrix4d &transform_base_compliant_attachment,
    const math::Vector6d &compliant_body_twist,
    math::Vector7d *joint_velocity) const noexcept {
  if (joint_velocity == nullptr || !math::allFinite(model_data) ||
      !transform_base_compliant_attachment.allFinite() ||
      !compliant_body_twist.allFinite()) {
    return false;
  }

  // T_trk = T^-1 T_c，lambda_trk = Log(T_trk)。
  const Eigen::Matrix4d transform_actual_compliant =
      rigidInverse(model_data.transform_base_attachment) *
      transform_base_compliant_attachment;
  const math::Vector6d lambda_tracking =
      lie::logTransform(transform_actual_compliant);
  const math::Vector6d commanded_body_twist =
      lie::adjoint(transform_actual_compliant) * compliant_body_twist +
      configuration_.ik.tracking_error_gain.cwiseProduct(lambda_tracking);

  const math::Matrix6d regularized =
      model_data.attachment_body_jacobian *
          model_data.attachment_body_jacobian.transpose() +
      configuration_.ik.damping * configuration_.ik.damping *
          math::Matrix6d::Identity();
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
  const math::Vector7d candidate = pseudoinverse * commanded_body_twist;
  if (!lambda_tracking.allFinite() || !commanded_body_twist.allFinite() ||
      !pseudoinverse.allFinite() || !candidate.allFinite()) {
    return false;
  }
  *joint_velocity = candidate;
  return true;
}

void AdmittanceController::freezeJointReference() noexcept {
  if (joint_reference_limiter_ != nullptr) {
    joint_reference_limiter_->reset(last_joint_command_);
  }
  writeLastCommand();
}

void AdmittanceController::writeLastCommand() noexcept {
  if (!last_joint_command_.allFinite()) {
    return;
  }
  for (std::size_t index = 0; index < joint_handles_.size(); ++index) {
    joint_handles_[index].setCommand(
        last_joint_command_[static_cast<Eigen::Index>(index)]);
  }
}

} // namespace space_assembly_control

PLUGINLIB_EXPORT_CLASS(space_assembly_control::AdmittanceController,
                       controller_interface::ControllerBase)
