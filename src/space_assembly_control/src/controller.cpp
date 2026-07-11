#include "space_assembly_control/controller.h"

#include <algorithm>
#include <cmath>

#include <pluginlib/class_list_macros.h>
#include <ros/console.h>
#include <space_assembly_common/math_utils.h>
#include <space_assembly_common/ros_params.h>
#include <space_assembly_common/tcp_frame.h>

namespace space_assembly_control {

namespace math_utils = space_assembly_common::math_utils;
namespace ros_params = space_assembly_common::ros_params;
namespace tcp_frame = space_assembly_common::tcp_frame;

namespace {

ControllerFaultCode faultForRobotHealth(RobotHealthFault fault) noexcept {
  switch (fault) {
  case RobotHealthFault::kNone:
    return ControllerFaultCode::kNone;
  case RobotHealthFault::kInvalidData:
    return ControllerFaultCode::kInvalidModel;
  case RobotHealthFault::kRobotError:
    return ControllerFaultCode::kRobotError;
  case RobotHealthFault::kLowCommandSuccessRate:
    return ControllerFaultCode::kLowCommandSuccessRate;
  }
  return ControllerFaultCode::kInvalidModel;
}

} // namespace

bool Controller::init(hardware_interface::RobotHW *robot_hw,
                      ros::NodeHandle &node_handle) {
  if (!loadParameters(node_handle)) {
    return false;
  }
  controller_core_ =
      std::make_unique<ControllerCore>(torque_safety_limits_);
  if (!controller_core_->valid()) {
    ROS_ERROR_STREAM("Controller: invalid torque safety configuration");
    return false;
  }
  if (!runtime_.init(node_handle, tcp_frame_)) {
    return false;
  }

  ros::NodeHandle hardware_nh(node_handle, "hardware");
  std::vector<std::string> joint_names;
  if (!hardware_nh.getParam("joint_names", joint_names) ||
      joint_names.size() != math::kJointDof) {
    ROS_ERROR_STREAM("Controller: expected 7 `joint_names` entries");
    return false;
  }

  if (!initHandles(robot_hw, joint_names)) {
    return false;
  }

  ROS_INFO_STREAM("Controller: control_mode=impedance, impedance_type="
                  << impedanceTypeName()
                  << ", TCP frame=" << tcp_frame_.frame_id);
  ROS_INFO_STREAM("Controller: listening on " << runtime_.trajectoryTopic()
                                              << ", status on "
                                              << runtime_.statusTopic()
                                              << ", cancel on "
                                              << runtime_.cancelTopic());
  return true;
}

void Controller::starting(const ros::Time &time) {
  const franka::RobotState robot_state = state_handle_->getRobotState();
  const math::ModelData model_data = math::transformModelDataToTcp(
      math::buildModelData(robot_state, *model_handle_),
      tcp_frame_.transform_ee_tcp);

  robot_health_gate_.reset();
  runtime_.starting(time, model_data);
  controller_core_->restart(model_data.tau_commanded);
  if (!math::allFinite(model_data)) {
    controller_core_->latchHardFault(ControllerFaultCode::kInvalidModel);
  }
  deadline_overrun_count_ = 0;
}

void Controller::update(const ros::Time &time, const ros::Duration &period) {
  const franka::RobotState robot_state = state_handle_->getRobotState();
  const math::ModelData model_data = math::transformModelDataToTcp(
      math::buildModelData(robot_state, *model_handle_),
      tcp_frame_.transform_ee_tcp);
  const double steady_dt = period.toSec();
  if (!std::isfinite(steady_dt) || steady_dt <= 0.0 ||
      steady_dt > torque_safety_limits_.max_period) {
    ++deadline_overrun_count_;
  }
  RobotHealthData health_data;
  health_data.robot_mode_move = model_data.robot_mode_move;
  health_data.has_robot_error = model_data.has_robot_error;
  health_data.control_command_success_rate =
      model_data.control_command_success_rate;
  const RobotHealthFault health_fault =
      robot_health_gate_.update(health_data, steady_dt);
  const bool model_healthy = math::allFinite(model_data);

  ReferenceSelectionResult selection;
  if (health_fault == RobotHealthFault::kNone && model_healthy) {
    selection = runtime_.selectReference(time, model_data);
  }
  ControllerCoreDecision decision;
  if (health_fault != RobotHealthFault::kNone) {
    decision = controller_core_->latchHardFault(
        faultForRobotHealth(health_fault));
  } else {
    decision = controller_core_->decide(selection.event, selection.fault,
                                        model_healthy, steady_dt);
  }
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

  ControllerRuntime::Diagnostics diagnostics;
  const bool tracking = core_output.state == ControllerState::kTracking ||
                        core_output.state == ControllerState::kTrackingHold;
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

void Controller::stopping(const ros::Time & /*time*/) {}

bool Controller::loadParameters(ros::NodeHandle &node_handle) {
  ros::NodeHandle hardware_nh(node_handle, "hardware");
  ros::NodeHandle controller_nh(node_handle, "controller");
  ros::NodeHandle tcp_nh(node_handle, "tcp");
  ros::NodeHandle safety_nh(node_handle, "safety");
  ros::NodeHandle impedance_nh(node_handle, "algorithm/impedance");
  ros::NodeHandle impedance_parameters_nh(impedance_nh, "parameters");

  // 基础硬件和算法类型配置。
  if (!hardware_nh.getParam("arm_id", arm_id_) || arm_id_.empty()) {
    ROS_ERROR_STREAM(
        "Controller: missing required parameter `hardware/arm_id`");
    return false;
  }

  std::string control_mode = "impedance";
  controller_nh.param<std::string>("control_mode", control_mode, control_mode);
  if (control_mode == "admittance") {
    ROS_ERROR_STREAM("Controller: control_mode=admittance is reserved but not "
                     "implemented yet");
    return false;
  }
  if (control_mode != "impedance") {
    ROS_ERROR_STREAM("Controller: unsupported control_mode `"
                     << control_mode << "`; expected `impedance`");
    return false;
  }

  std::string impedance_type = "classical";
  impedance_nh.param<std::string>("type", impedance_type, impedance_type);
  if (impedance_type == "classical") {
    impedance_type_ = ImpedanceType::kClassical;
  } else if (impedance_type == "se3") {
    impedance_type_ = ImpedanceType::kSe3;
  } else {
    ROS_ERROR_STREAM("Controller: unsupported algorithm/impedance/type `"
                     << impedance_type << "`; expected `classical` or `se3`");
    return false;
  }

  // TCP frame 与力矩安全参数。
  if (!tcp_frame::readTcpFrameParameters(tcp_nh, &tcp_frame_)) {
    ROS_ERROR_STREAM("Controller: failed to read `tcp` frame parameters");
    return false;
  }
  std::vector<double> absolute_torque_limit;
  std::vector<double> max_torque_rate;
  if (!safety_nh.getParam("absolute_torque_limit", absolute_torque_limit) ||
      absolute_torque_limit.size() != math::kJointDof ||
      !safety_nh.getParam("max_torque_rate", max_torque_rate) ||
      max_torque_rate.size() != math::kJointDof) {
    ROS_ERROR_STREAM("Controller: safety/absolute_torque_limit and "
                     "safety/max_torque_rate must each contain 7 values");
    return false;
  }
  for (std::size_t index = 0; index < math::kJointDof; ++index) {
    torque_safety_limits_.absolute[static_cast<Eigen::Index>(index)] =
        absolute_torque_limit[index];
    torque_safety_limits_.rate[static_cast<Eigen::Index>(index)] =
        max_torque_rate[index];
  }
  if (!TorqueSafetyGuard(torque_safety_limits_).valid()) {
    ROS_ERROR_STREAM("Controller: torque safety limits exceed approved hard "
                     "limits or contain invalid values");
    return false;
  }

  // 阻抗算法参数。
  impedance_parameters_nh.param(
      "nullspace_stiffness",
      classical_impedance_parameters_.nullspace_stiffness,
      classical_impedance_parameters_.nullspace_stiffness);
  impedance_parameters_nh.param(
      "nullspace_damping", classical_impedance_parameters_.nullspace_damping,
      classical_impedance_parameters_.nullspace_damping);
  impedance_parameters_nh.param(
      "pseudoinverse_damping",
      classical_impedance_parameters_.pseudoinverse_damping,
      classical_impedance_parameters_.pseudoinverse_damping);
  double operational_space_damping = 1.0e-4;
  double jacobian_dot_filter_cutoff_hz = 10.0;
  impedance_parameters_nh.param("operational_space_damping",
                                operational_space_damping,
                                operational_space_damping);
  impedance_parameters_nh.param("jacobian_dot_filter_cutoff_hz",
                                jacobian_dot_filter_cutoff_hz,
                                jacobian_dot_filter_cutoff_hz);
  impedance_parameters_nh.param(
      "wrench_feedforward_scale",
      classical_impedance_parameters_.wrench_feedforward_scale,
      classical_impedance_parameters_.wrench_feedforward_scale);
  impedance_parameters_nh.param(
      "translational_error_clip",
      classical_impedance_parameters_.translational_error_clip,
      classical_impedance_parameters_.translational_error_clip);
  impedance_parameters_nh.param(
      "rotational_error_clip",
      classical_impedance_parameters_.rotational_error_clip,
      classical_impedance_parameters_.rotational_error_clip);
  if (operational_space_damping < 0.0 || jacobian_dot_filter_cutoff_hz < 0.0) {
    ROS_ERROR_STREAM("Controller: operational_space_damping and "
                     "jacobian_dot_filter_cutoff_hz must be non-negative");
    return false;
  }

  math::Vector6d apparent_inertia_diag = math::Vector6d::Zero();
  math::Vector6d stiffness_diag = math::Vector6d::Zero();
  math::Vector6d damping_diag = math::Vector6d::Zero();
  if (!ros_params::readVector6Param(impedance_parameters_nh, "stiffness",
                                    math_utils::taskVector(120.0, 8.0),
                                    &stiffness_diag) ||
      !ros_params::readVector6Param(impedance_parameters_nh, "damping",
                                    math_utils::taskVector(35.0, 6.0),
                                    &damping_diag)) {
    return false;
  }
  if (impedance_type_ == ImpedanceType::kSe3 &&
      !ros_params::readVector6Param(impedance_parameters_nh, "apparent_inertia",
                                    math_utils::taskVector(2.0, 0.15),
                                    &apparent_inertia_diag)) {
    return false;
  }

  // 参数合法性检查。
  for (Eigen::Index index = 0; index < stiffness_diag.size(); ++index) {
    if (stiffness_diag[index] < 0.0 || damping_diag[index] < 0.0) {
      ROS_ERROR_STREAM("Controller: stiffness/damping must be non-negative");
      return false;
    }
    if (impedance_type_ == ImpedanceType::kSe3 &&
        apparent_inertia_diag[index] <= 0.0) {
      ROS_ERROR_STREAM("Controller: apparent_inertia must be positive");
      return false;
    }
  }

  classical_impedance_parameters_.stiffness =
      math_utils::diagonalMatrix(stiffness_diag);
  classical_impedance_parameters_.damping =
      math_utils::diagonalMatrix(damping_diag);
  classical_impedance_parameters_.jacobian_dot_filter_cutoff_hz =
      jacobian_dot_filter_cutoff_hz;
  se3_impedance_parameters_ = Se3ImpedanceParameters{};
  if (impedance_type_ == ImpedanceType::kSe3) {
    se3_impedance_parameters_.apparent_inertia =
        math_utils::diagonalMatrix(apparent_inertia_diag);
  }
  se3_impedance_parameters_.stiffness =
      classical_impedance_parameters_.stiffness;
  se3_impedance_parameters_.damping = classical_impedance_parameters_.damping;
  se3_impedance_parameters_.nullspace_stiffness =
      classical_impedance_parameters_.nullspace_stiffness;
  se3_impedance_parameters_.nullspace_damping =
      classical_impedance_parameters_.nullspace_damping;
  se3_impedance_parameters_.pseudoinverse_damping =
      classical_impedance_parameters_.pseudoinverse_damping;
  se3_impedance_parameters_.operational_space_damping =
      operational_space_damping;
  se3_impedance_parameters_.jacobian_dot_filter_cutoff_hz =
      jacobian_dot_filter_cutoff_hz;
  se3_impedance_parameters_.wrench_feedforward_scale =
      classical_impedance_parameters_.wrench_feedforward_scale;
  se3_impedance_parameters_.translational_error_clip =
      classical_impedance_parameters_.translational_error_clip;
  se3_impedance_parameters_.rotational_error_clip =
      classical_impedance_parameters_.rotational_error_clip;
  return true;
}

bool Controller::initHandles(hardware_interface::RobotHW *robot_hw,
                             const std::vector<std::string> &joint_names) {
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
        model_interface->getHandle(arm_id_ + "_model"));
    state_handle_ = std::make_unique<franka_hw::FrankaStateHandle>(
        state_interface->getHandle(arm_id_ + "_robot"));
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

bool Controller::computeImpedanceCommand(
    const math::ModelData &model_data,
    const ControllerRuntime::DesiredState &desired, const ros::Duration &period,
    CommandResult *result) {
  if (result == nullptr || !math::allFinite(model_data) ||
      !allFinite(desired)) {
    return false;
  }
  *result = CommandResult{};

  switch (impedance_type_) {
  case ImpedanceType::kClassical: {
    ClassicalImpedanceInput input;
    input.model = model_data;
    input.desired_transform = desired.transform;
    input.desired_body_twist = desired.body_twist;
    input.desired_body_acceleration = desired.body_acceleration;
    input.desired_external_wrench = desired.external_wrench;
    input.q_nominal = desired.q_nominal;
    input.parameters = classical_impedance_parameters_;
    input.dt = period.toSec();

    ClassicalImpedanceOutput output;
    if (!classical_impedance_algorithm_.update(input, output)) {
      return false;
    }
    result->torque = output.torque;
    result->error = output.error;
    result->error_dot = output.error_dot;
    result->task_torque = output.tau_task;
    result->nullspace_torque = output.tau_null;
    result->jacobian_dot_q_dot = output.jacobian_dot_q_dot;
    return true;
  }
  case ImpedanceType::kSe3: {
    Se3ImpedanceInput input;
    input.model = model_data;
    input.desired_transform = desired.transform;
    input.desired_body_twist = desired.body_twist;
    input.desired_body_acceleration = desired.body_acceleration;
    input.desired_external_wrench = desired.external_wrench;
    input.q_nominal = desired.q_nominal;
    input.parameters = se3_impedance_parameters_;
    input.dt = period.toSec();

    Se3ImpedanceOutput output;
    if (!se3_impedance_algorithm_.update(input, output)) {
      return false;
    }
    result->torque = output.torque;
    result->error = output.error;
    result->error_dot = output.error_dot;
    result->task_torque = output.tau_task;
    result->nullspace_torque = output.tau_null;
    result->jacobian_dot_q_dot = output.jacobian_dot_q_dot;
    return true;
  }
  }
  return false;
}

void Controller::resetSelectedAlgorithm() {
  switch (impedance_type_) {
  case ImpedanceType::kClassical:
    classical_impedance_algorithm_.reset();
    break;
  case ImpedanceType::kSe3:
    se3_impedance_algorithm_.reset();
    break;
  }
}

const char *Controller::impedanceTypeName() const {
  switch (impedance_type_) {
  case ImpedanceType::kClassical:
    return "classical";
  case ImpedanceType::kSe3:
    return "se3";
  }
  return "unknown";
}

} // namespace space_assembly_control

PLUGINLIB_EXPORT_CLASS(space_assembly_control::Controller,
                       controller_interface::ControllerBase)
