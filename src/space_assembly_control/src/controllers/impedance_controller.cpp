#include "space_assembly_control/impedance_controller.h"

#include <cmath>
#include <cstdint>
#include <utility>

#include <pluginlib/class_list_macros.h>
#include <ros/console.h>
#include <ros/service.h>
#include <space_assembly_msgs/HardwareSafetyStatus.h>

#include "space_assembly_control/classical_impedance_algorithm.h"
#include "space_assembly_control/hardware_safety.h"
#include "space_assembly_control/impedance_controller.h"
#include "space_assembly_control/impedance_controller_configuration.h"
#include "space_assembly_control/se3_impedance_algorithm.h"

namespace space_assembly_control {

namespace {

// 覆盖硬件侧 load 与 collision 两段服务等待，并保留启动调度余量。
constexpr double kHardwareSafetyStatusWaitTimeoutSeconds = 15.0;
constexpr double kRotationTolerance = 1.0e-6;

bool validRotation(const Eigen::Matrix3d &rotation) noexcept {
  if (!rotation.allFinite()) {
    return false;
  }
  const Eigen::Matrix3d orthogonality_error =
      rotation.transpose() * rotation - Eigen::Matrix3d::Identity();
  const double determinant = rotation.determinant();
  return orthogonality_error.allFinite() && std::isfinite(determinant) &&
         orthogonality_error.cwiseAbs().maxCoeff() <= kRotationTolerance &&
         std::abs(determinant - 1.0) <= kRotationTolerance;
}

math::Matrix6d taskRotation(const Eigen::Matrix3d &rotation) noexcept {
  math::Matrix6d result = math::Matrix6d::Zero();
  result.topLeftCorner<3, 3>() = rotation;
  result.bottomRightCorner<3, 3>() = rotation;
  return result;
}

[[maybe_unused]] const char *
hardwareSafetyStatusName(HardwareSafetyMatchStatus status) {
  switch (status) {
  case HardwareSafetyMatchStatus::kReady:
    return "ready";
  case HardwareSafetyMatchStatus::kInvalidExpectedRobotProfileId:
    return "invalid_expected_robot_profile_id";
  case HardwareSafetyMatchStatus::kInvalidExpectedSafetyProfileId:
    return "invalid_expected_safety_profile_id";
  case HardwareSafetyMatchStatus::kInvalidExpectedSafetyProfileVersion:
    return "invalid_expected_safety_profile_version";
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
  case HardwareSafetyMatchStatus::kEmptyObservedSafetyProfileId:
    return "empty_observed_safety_profile_id";
  case HardwareSafetyMatchStatus::kSafetyProfileIdMismatch:
    return "safety_profile_id_mismatch";
  case HardwareSafetyMatchStatus::kSafetyProfileVersionMismatch:
    return "safety_profile_version_mismatch";
  }
  return "unknown";
}

[[maybe_unused]] const char *
impedanceAlgorithmName(const ImpedanceAlgorithmType type) noexcept {
  switch (type) {
  case ImpedanceAlgorithmType::kClassicalImpedance:
    return "classical";
  case ImpedanceAlgorithmType::kSe3Impedance:
    return "se3";
  }
  return "invalid";
}

} // namespace

bool ImpedanceController::init(hardware_interface::RobotHW *robot_hw,
                               ros::NodeHandle &node_handle) {
  if (!loadParameters(node_handle)) {
    return false;
  }
  if (!verifyHardwareSafetyStatus(node_handle)) {
    return false;
  }
  ros::NodeHandle public_node_handle(interface_namespace_);
  controller_core_ = std::make_unique<TorqueControllerCore>(
      configuration_.torque_safety_limits);
  if (!controller_core_->valid()) {
    ROS_ERROR_STREAM("Controller: invalid torque safety configuration");
    return false;
  }
  ImpedanceControllerIdentity identity;
  identity.algorithm_type = configuration_.algorithm_profile.algorithm_type;
  if (!runtime_.init(node_handle, public_node_handle, robot_profile_,
                     interface_names_, identity, configuration_.runtime)) {
    return false;
  }

  if (!initHandles(robot_hw, robot_profile_.joint_names)) {
    return false;
  }

  ROS_INFO_STREAM("Controller initialized: controller="
                  << impedanceAlgorithmName(identity.algorithm_type)
                  << ", robot_id=" << robot_profile_.profile_name
                  << ", safety_id=" << configuration_.safety.profile_id << "_v"
                  << configuration_.safety.profile_version
                  << ", TCP=" << robot_profile_.tcp.frame_id);
  ROS_INFO_STREAM("Controller interfaces: trajectory="
                  << runtime_.trajectoryTopic()
                  << ", status=" << runtime_.statusTopic()
                  << ", cancel=" << runtime_.cancelTopic());
  return true;
}

void ImpedanceController::starting(const ros::Time &time) {
  const franka::RobotState robot_state = state_handle_->getRobotState();
  const math::ModelData model_data = math::transformModelDataToTcp(
      math::buildModelData(robot_state, *model_handle_),
      robot_profile_.tcp.transform_ee_tcp);

  runtime_.starting(time, model_data);
  controller_core_->restart(model_data.coriolis);
  resetSelectedAlgorithm();
  if (!math::allFinite(model_data)) {
    controller_core_->latchHardFault(ControllerFaultCode::kInvalidModel);
  }
  deadline_overrun_count_ = 0;

  // Match the pre-refactor handoff: command Coriolis compensation before the
  // first realtime update, without making startup depend on the first period.
  for (std::size_t index = 0; index < joint_handles_.size(); ++index) {
    joint_handles_[index].setCommand(
        model_data.coriolis[static_cast<Eigen::Index>(index)]);
  }
}

void ImpedanceController::update(const ros::Time &time,
                                 const ros::Duration &period) {
  const franka::RobotState robot_state = state_handle_->getRobotState();
  const math::ModelData model_data = math::transformModelDataToTcp(
      math::buildModelData(robot_state, *model_handle_),
      robot_profile_.tcp.transform_ee_tcp);
  const double steady_dt = period.toSec();
  if (!std::isfinite(steady_dt) || steady_dt <= 0.0 ||
      steady_dt > configuration_.torque_safety_limits.max_period) {
    ++deadline_overrun_count_;
  }

  const bool model_healthy = math::allFinite(model_data);

  ReferenceSelectionResult selection;
  if (model_healthy) {
    selection = runtime_.selectReference(time, model_data);
  }
  ControllerCoreDecision decision = controller_core_->decide(
      selection.event, selection.fault, model_healthy, steady_dt);
  if (decision.clear_active_reference) {
    runtime_.clearActiveReference();
  }
  if (decision.reset_algorithm) {
    resetSelectedAlgorithm();
  }
  if (decision.capture_hold_target && model_healthy) {
    runtime_.captureHoldTarget(model_data);
  }

  CommandResult command;
  math::Vector7d candidate = math::Vector7d::Zero();
  const math::Vector7d *candidate_ptr = nullptr;
  if (decision.candidate == ControllerCandidate::kTracking) {
    if (computeImpedanceCommand(model_data, selection.desired, period,
                                &command) &&
        math::allFinite(command.torque)) {
      candidate = command.torque;
      candidate_ptr = &candidate;
    } else {
      command = CommandResult{};
      decision = controller_core_->latchAlgorithmFailure(model_healthy);
      if (decision.clear_active_reference) {
        runtime_.clearActiveReference();
      }
      if (decision.capture_hold_target && model_healthy) {
        runtime_.captureHoldTarget(model_data);
      }
    }
  }
  if (decision.candidate == ControllerCandidate::kHold && model_healthy) {
    candidate = runtime_.computeHoldTorque(model_data);
    candidate_ptr = &candidate;
  }
  ControllerCoreOutput core_output =
      controller_core_->apply(decision, candidate_ptr, steady_dt);
  if (core_output.reapply_hold_candidate && model_healthy) {
    if (core_output.clear_active_reference) {
      runtime_.clearActiveReference();
    }
    if (core_output.capture_hold_target) {
      runtime_.captureHoldTarget(model_data);
    }
    command = CommandResult{};
    candidate = runtime_.computeHoldTorque(model_data);
    core_output =
        controller_core_->applyFaultHoldCandidate(candidate, steady_dt);
  }
  core_output = controller_core_->finalizeCommand(core_output);
  if (core_output.clear_active_reference) {
    runtime_.clearActiveReference();
  }
  if (core_output.capture_hold_target && model_healthy &&
      !decision.capture_hold_target) {
    runtime_.captureHoldTarget(model_data);
  }
  if (core_output.write_command && core_output.command.allFinite()) {
    for (std::size_t index = 0; index < joint_handles_.size(); ++index) {
      joint_handles_[index].setCommand(
          core_output.command[static_cast<Eigen::Index>(index)]);
    }
  }

  ImpedanceControllerRuntime::Diagnostics diagnostics;
  const bool tracking =
      core_output.state == space_assembly_control::ControllerState::kTracking ||
      core_output.state ==
          space_assembly_control::ControllerState::kTrackingHold;
  diagnostics.desired_body_twist =
      tracking ? selection.desired.body_twist : math::Vector6d::Zero();
  diagnostics.current_body_twist = model_data.body_twist;
  diagnostics.task_torque = command.task_torque;
  diagnostics.nullspace_torque = command.nullspace_torque;
  diagnostics.coriolis_torque = model_data.coriolis;
  diagnostics.pre_limit_torque = candidate;
  diagnostics.commanded_torque = core_output.command;
  diagnostics.jacobian_dot_q_dot = command.jacobian_dot_q_dot;
  diagnostics.trajectory_elapsed_time =
      selection.desired.trajectory_elapsed_time;
  runtime_.publishDiagnostics(time, diagnostics);

  runtime_.publishStatus(time, selection, core_output, command.error,
                         command.error_dot, model_data, steady_dt,
                         deadline_overrun_count_);
}

void ImpedanceController::stopping(const ros::Time & /*time*/) {}

bool ImpedanceController::loadParameters(ros::NodeHandle &node_handle) {
  constexpr const char *kInterfaceNamespace = "/space_assembly";
  constexpr const char *kRobotConfigNamespace = "/space_assembly/config/robot";
  constexpr const char *kSafetyConfigNamespace =
      "/space_assembly/config/safety";
  constexpr const char *kControllerNamespace =
      "/space_assembly/config/control/impedance/algorithms";

  const std::string candidate_interface_namespace = kInterfaceNamespace;
  std::string control_mode;
  if (!node_handle.getParam("control_mode", control_mode) ||
      control_mode != "impedance") {
    ROS_ERROR("ImpedanceController: control_mode must be impedance");
    return false;
  }
  std::string candidate_controller;
  if (!node_handle.getParam("algorithm", candidate_controller)) {
    ROS_ERROR_STREAM("ImpedanceController: algorithm is a required string");
    return false;
  }
  if (candidate_controller != "classical" && candidate_controller != "se3") {
    ROS_ERROR_STREAM("ImpedanceController: algorithm must be classical or se3");
    return false;
  }
  const std::string candidate_controller_config_ns =
      std::string(kControllerNamespace) + "/" + candidate_controller;

  space_assembly_common::InterfaceNames candidate_interface_names;
  std::string detail;
  if (!space_assembly_common::makeInterfaceNames(
          candidate_interface_namespace, &candidate_interface_names, &detail)) {
    ROS_ERROR_STREAM("Controller: invalid interface_namespace `"
                     << candidate_interface_namespace << "`: " << detail);
    return false;
  }

  ros::NodeHandle robot_profile_nh(kRobotConfigNamespace);
  XmlRpc::XmlRpcValue robot_profile_root;
  if (!robot_profile_nh.getParam("", robot_profile_root)) {
    ROS_ERROR_STREAM("Controller: robot profile namespace `"
                     << kRobotConfigNamespace << "` is missing");
    return false;
  }
  space_assembly_common::RobotKinematicsProfile candidate_robot_profile;
  if (!space_assembly_common::parseRobotKinematicsProfile(
          robot_profile_root, &candidate_robot_profile, &detail)) {
    ROS_ERROR_STREAM("Controller: failed to parse robot profile from `"
                     << kRobotConfigNamespace << "`: " << detail);
    return false;
  }

  ros::NodeHandle controller_config_nh(candidate_controller_config_ns);
  ros::NodeHandle safety_config_nh(kSafetyConfigNamespace);
  ImpedanceControllerConfiguration candidate_configuration;
  if (!loadImpedanceControllerConfiguration(
          controller_config_nh, safety_config_nh, &candidate_configuration,
          &detail)) {
    ROS_ERROR_STREAM(
        "Controller: failed to load startup configuration: " << detail);
    return false;
  }

  HardwareSafetyExpectation candidate_hardware_safety_expectation;
  if (!makeHardwareSafetyExpectation(
          candidate_robot_profile.profile_name,
          candidate_configuration.safety.profile_id,
          candidate_configuration.safety.profile_version,
          &candidate_hardware_safety_expectation, &detail)) {
    ROS_ERROR_STREAM("Controller: invalid robot/safety identity: " << detail);
    return false;
  }

  std::unique_ptr<ImpedanceAlgorithm> selected_algorithm;
  const AlgorithmProfile &profile =
      candidate_configuration.algorithm_profile;
  if (profile.algorithm_type ==
      ImpedanceAlgorithmType::kClassicalImpedance) {
    selected_algorithm =
        std::make_unique<ClassicalImpedanceAlgorithm>(profile.classical_config);
  } else if (profile.algorithm_type ==
             ImpedanceAlgorithmType::kSe3Impedance) {
    selected_algorithm =
        std::make_unique<Se3ImpedanceAlgorithm>(profile.se3_config);
  } else {
    ROS_ERROR("Controller: unsupported impedance algorithm");
    return false;
  }
  robot_profile_ = std::move(candidate_robot_profile);
  interface_namespace_ = std::move(candidate_interface_namespace);
  interface_names_ = std::move(candidate_interface_names);
  configuration_ = std::move(candidate_configuration);
  hardware_safety_expectation_ =
      std::move(candidate_hardware_safety_expectation);
  impedance_algorithm_ = std::move(selected_algorithm);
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
      observation.safety_profile_id = service.response.safety_profile_id;
      observation.safety_profile_version =
          service.response.safety_profile_version;
    }
  }

  const HardwareSafetyMatchResult result =
      matchHardwareSafetyStatus(hardware_safety_expectation_, observation);
  if (!result.ready()) {
    ROS_ERROR_STREAM(
        "Controller: live hardware safety gate rejected startup (status="
        << hardwareSafetyStatusName(result.status) << ", service=`"
        << service_name << "`, detail=`" << service.response.detail << "`)");
    return false;
  }
  ROS_INFO_STREAM("Controller: live hardware safety gate matched robot `"
                  << observation.robot_profile_id << "` and safety `"
                  << observation.safety_profile_id << "` v"
                  << observation.safety_profile_version);
  return true;
}

bool ImpedanceController::initHandles(
    hardware_interface::RobotHW *robot_hw,
    const std::array<std::string, 7> &joint_names) {
  auto *model_interface = robot_hw->get<franka_hw::FrankaModelInterface>();
  auto *state_interface = robot_hw->get<franka_hw::FrankaStateInterface>();
  auto *effort_interface =
      robot_hw->get<hardware_interface::EffortJointInterface>();
  if (model_interface == nullptr || state_interface == nullptr ||
      effort_interface == nullptr) {
    ROS_ERROR_STREAM("Controller: required Franka state/model/effort "
                     "interfaces are unavailable");
    return false;
  }

  try {
    model_handle_ = std::make_unique<franka_hw::FrankaModelHandle>(
        model_interface->getHandle(robot_profile_.arm_id + "_model"));
    state_handle_ = std::make_unique<franka_hw::FrankaStateHandle>(
        state_interface->getHandle(robot_profile_.arm_id + "_robot"));
    joint_handles_.clear();
    joint_handles_.reserve(joint_names.size());
    for (const auto &joint_name : joint_names) {
      joint_handles_.push_back(effort_interface->getHandle(joint_name));
    }
  } catch (const hardware_interface::HardwareInterfaceException &error) {
    ROS_ERROR_STREAM(
        "Controller: failed to acquire hardware handle: " << error.what());
    return false;
  }

  return true;
}

bool ImpedanceController::computeImpedanceCommand(
    const math::ModelData &model_data,
    const ImpedanceControllerRuntime::DesiredState &desired,
    const ros::Duration &period, CommandResult *result) {
  if (result == nullptr || !math::allFinite(model_data) ||
      !allFinite(desired) || impedance_algorithm_ == nullptr) {
    return false;
  }

  const double dt = period.toSec();
  const Eigen::Matrix3d current_rotation =
      model_data.transform.topLeftCorner<3, 3>();
  const Eigen::Matrix3d desired_rotation =
      desired.transform.topLeftCorner<3, 3>();
  if (!std::isfinite(dt) || dt <= 0.0 ||
      !validRotation(current_rotation) || !validRotation(desired_rotation)) {
    return false;
  }

  Eigen::Matrix3d native_rotation;
  if (impedance_algorithm_->type() ==
      ImpedanceAlgorithmType::kClassicalImpedance) {
    native_rotation = desired_rotation;
  } else if (impedance_algorithm_->type() ==
             ImpedanceAlgorithmType::kSe3Impedance) {
    native_rotation = current_rotation.transpose() * desired_rotation;
  } else {
    return false;
  }
  const math::Matrix6d task_rotation = taskRotation(native_rotation);

  ImpedanceInput input;
  input.model = model_data;
  input.desired_transform = desired.transform;
  input.desired_body_twist = desired.body_twist;
  input.desired_body_acceleration = desired.body_acceleration;
  input.native_stiffness =
      task_rotation * configuration_.algorithm_profile.nominal_stiffness *
      task_rotation.transpose();
  input.native_damping =
      task_rotation * configuration_.algorithm_profile.nominal_damping *
      task_rotation.transpose();
  input.native_feedforward_wrench =
      task_rotation * desired.feedforward_wrench_desired_tcp;
  input.q_nominal = desired.q_nominal;
  input.dt = dt;
  if (!input.native_stiffness.allFinite() ||
      !input.native_damping.allFinite() ||
      !input.native_feedforward_wrench.allFinite()) {
    return false;
  }
  ImpedanceOutput output;
  if (!impedance_algorithm_->update(input, &output)) {
    return false;
  }
  CommandResult candidate;
  candidate.torque = output.torque;
  candidate.error = output.error;
  candidate.error_dot = output.error_dot;
  candidate.task_torque = output.task_torque;
  candidate.nullspace_torque = output.nullspace_torque;
  candidate.jacobian_dot_q_dot = output.jacobian_dot_q_dot;
  *result = candidate;
  return true;
}

void ImpedanceController::resetSelectedAlgorithm() {
  if (impedance_algorithm_ != nullptr) {
    impedance_algorithm_->reset();
  }
}

} // namespace space_assembly_control

PLUGINLIB_EXPORT_CLASS(space_assembly_control::ImpedanceController,
                       controller_interface::ControllerBase)
