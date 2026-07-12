#include "space_assembly_control/controller.h"

#include <algorithm>
#include <cmath>

#include <pluginlib/class_list_macros.h>
#include <ros/console.h>
#include <space_assembly_common/math_utils.h>
#include <space_assembly_common/ros_params.h>
#include <space_assembly_common/tcp_frame.h>

#include "space_assembly_control/classical_impedance_algorithm.h"
#include "space_assembly_control/fixed_size_solver_checks.h"
#include "space_assembly_control/se3_impedance_algorithm.h"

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
  resetSelectedAlgorithm();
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
    impedance_type_ = ControllerType::kClassicalImpedance;
  } else if (impedance_type == "se3") {
    impedance_type_ = ControllerType::kSe3Impedance;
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
  NullspaceParameters nullspace;
  double pseudoinverse_damping = 1.0e-4;
  double operational_space_damping = 1.0e-4;
  double jacobian_dot_filter_cutoff_hz = 10.0;
  double wrench_feedforward_scale = 1.0;
  double translational_error_clip = 0.05;
  double rotational_error_clip = 0.35;
  impedance_parameters_nh.param("nullspace_stiffness", nullspace.stiffness,
                                nullspace.stiffness);
  impedance_parameters_nh.param("nullspace_damping", nullspace.damping,
                                nullspace.damping);
  impedance_parameters_nh.param("pseudoinverse_damping",
                                pseudoinverse_damping,
                                pseudoinverse_damping);
  impedance_parameters_nh.param("operational_space_damping",
                                operational_space_damping,
                                operational_space_damping);
  impedance_parameters_nh.param("jacobian_dot_filter_cutoff_hz",
                                jacobian_dot_filter_cutoff_hz,
                                jacobian_dot_filter_cutoff_hz);
  impedance_parameters_nh.param("wrench_feedforward_scale",
                                wrench_feedforward_scale,
                                wrench_feedforward_scale);
  impedance_parameters_nh.param("translational_error_clip",
                                translational_error_clip,
                                translational_error_clip);
  impedance_parameters_nh.param("rotational_error_clip",
                                rotational_error_clip,
                                rotational_error_clip);
  double max_position_error = 0.05;
  double max_orientation_error = 0.35;
  safety_nh.param("max_position_error", max_position_error,
                  max_position_error);
  safety_nh.param("max_orientation_error", max_orientation_error,
                  max_orientation_error);
  const bool scalar_parameters_valid =
      std::isfinite(nullspace.stiffness) && nullspace.stiffness >= 0.0 &&
      std::isfinite(nullspace.damping) && nullspace.damping >= 0.0 &&
      std::isfinite(pseudoinverse_damping) &&
      pseudoinverse_damping >= 0.0 &&
      std::isfinite(operational_space_damping) &&
      operational_space_damping >= 0.0 &&
      std::isfinite(jacobian_dot_filter_cutoff_hz) &&
      jacobian_dot_filter_cutoff_hz >= 0.0 &&
      std::isfinite(wrench_feedforward_scale) &&
      std::isfinite(translational_error_clip) &&
      std::isfinite(rotational_error_clip) &&
      std::isfinite(max_position_error) &&
      std::isfinite(max_orientation_error);
  if (!scalar_parameters_valid) {
    ROS_ERROR_STREAM("Controller: impedance and runtime error-limit scalars "
                     "must be finite and algorithm settings non-negative");
    return false;
  }
  if (wrench_feedforward_scale != 1.0) {
    ROS_ERROR_STREAM("Controller: legacy wrench_feedforward_scale must equal "
                     "1.0 for normalized feedforward semantics");
    return false;
  }
  const bool translational_clip_redundant =
      translational_error_clip <= 0.0 ||
      (max_position_error > 0.0 &&
       translational_error_clip >= max_position_error);
  const bool rotational_clip_redundant =
      rotational_error_clip <= 0.0 ||
      (max_orientation_error > 0.0 &&
       rotational_error_clip >= max_orientation_error);
  if (!translational_clip_redundant || !rotational_clip_redundant) {
    ROS_ERROR_STREAM(
        "Controller: legacy component error clips would change behavior "
        "relative to the runtime norm limits and cannot be migrated");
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
  if (impedance_type_ == ControllerType::kSe3Impedance &&
      !ros_params::readVector6Param(impedance_parameters_nh, "apparent_inertia",
                                    math_utils::taskVector(2.0, 0.15),
                                    &apparent_inertia_diag)) {
    return false;
  }

  // 参数合法性检查。
  for (Eigen::Index index = 0; index < stiffness_diag.size(); ++index) {
    if (!std::isfinite(stiffness_diag[index]) ||
        !std::isfinite(damping_diag[index]) || stiffness_diag[index] < 0.0 ||
        damping_diag[index] < 0.0) {
      ROS_ERROR_STREAM(
          "Controller: stiffness/damping must be finite and non-negative");
      return false;
    }
    if (impedance_type_ == ControllerType::kSe3Impedance &&
        (!std::isfinite(apparent_inertia_diag[index]) ||
         apparent_inertia_diag[index] <= 0.0)) {
      ROS_ERROR_STREAM(
          "Controller: apparent_inertia must be finite and positive");
      return false;
    }
  }
  if (impedance_type_ == ControllerType::kSe3Impedance &&
      apparent_inertia_diag.minCoeff() / apparent_inertia_diag.maxCoeff() <
          fixed_size_solver_checks::kMinimumPivotRatio) {
    ROS_ERROR_STREAM(
        "Controller: apparent_inertia is too ill-conditioned for checked "
        "fixed-size solves");
    return false;
  }

  native_stiffness_ = math_utils::diagonalMatrix(stiffness_diag);
  native_damping_ = math_utils::diagonalMatrix(damping_diag);
  if (impedance_type_ == ControllerType::kClassicalImpedance) {
    ClassicalAlgorithmConfig config;
    config.nullspace = nullspace;
    config.pseudoinverse_damping = pseudoinverse_damping;
    config.jacobian_dot_cutoff_hz = jacobian_dot_filter_cutoff_hz;
    impedance_algorithm_ =
        std::make_unique<ClassicalImpedanceAlgorithm>(config);
  } else {
    Se3AlgorithmConfig config;
    config.native_apparent_inertia =
        math_utils::diagonalMatrix(apparent_inertia_diag);
    config.nullspace = nullspace;
    config.pseudoinverse_damping = pseudoinverse_damping;
    config.operational_space_damping = operational_space_damping;
    config.jacobian_dot_cutoff_hz = jacobian_dot_filter_cutoff_hz;
    impedance_algorithm_ = std::make_unique<Se3ImpedanceAlgorithm>(config);
  }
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
  if (impedance_algorithm_ == nullptr) {
    return false;
  }
  *result = CommandResult{};

  ImpedanceInput input;
  input.model = model_data;
  input.desired_transform = desired.transform;
  input.desired_body_twist = desired.body_twist;
  input.desired_body_acceleration = desired.body_acceleration;
  input.native_stiffness = native_stiffness_;
  input.native_damping = native_damping_;
  input.native_feedforward_wrench =
      desired.feedforward_wrench_desired_tool;
  input.q_nominal = desired.q_nominal;
  input.dt = period.toSec();

  ImpedanceOutput output;
  if (!impedance_algorithm_->update(input, &output)) {
    return false;
  }
  result->torque = output.torque;
  result->error = output.error;
  result->error_dot = output.error_dot;
  result->task_torque = output.task_torque;
  result->nullspace_torque = output.nullspace_torque;
  result->jacobian_dot_q_dot = output.jacobian_dot_q_dot;
  return true;
}

void Controller::resetSelectedAlgorithm() {
  if (impedance_algorithm_ != nullptr) {
    impedance_algorithm_->reset();
  }
}

const char *Controller::impedanceTypeName() const {
  switch (impedance_type_) {
  case ControllerType::kClassicalImpedance:
    return "classical";
  case ControllerType::kSe3Impedance:
    return "se3";
  }
  return "unknown";
}

} // namespace space_assembly_control

PLUGINLIB_EXPORT_CLASS(space_assembly_control::Controller,
                       controller_interface::ControllerBase)
