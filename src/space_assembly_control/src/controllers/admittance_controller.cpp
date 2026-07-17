#include "space_assembly_control/admittance_controller.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <utility>

#include <Eigen/Cholesky>
#include <pluginlib/class_list_macros.h>
#include <ros/console.h>
#include <ros/service.h>
#include <space_assembly_common/geometry.h>
#include <space_assembly_common/trajectory.h>
#include <space_assembly_msgs/HardwareSafetyStatus.h>

namespace space_assembly_control {
namespace {

namespace reference_trajectory = space_assembly_common::reference_trajectory;
namespace lie = space_assembly_common::lie_group;
namespace transformations = space_assembly_common::transformations;

constexpr double kHardwareSafetyStatusWaitTimeoutSeconds = 15.0;

const char *hardwareSafetyStatusName(HardwareSafetyMatchStatus status) {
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

bool jointReferenceSaturated(const JointReferenceLimiterOutput &output) {
  return output.velocity_saturated || output.acceleration_saturated ||
         output.jerk_saturated || output.step_saturated ||
         output.position_saturated;
}

} // namespace

bool AdmittanceController::init(hardware_interface::RobotHW *robot_hw,
                                ros::NodeHandle &node_handle) {
  if (!loadParameters(node_handle) ||
      !verifyHardwareSafetyStatus(node_handle) || !initHandles(robot_hw)) {
    return false;
  }

  admittance_algorithm_ =
      std::make_unique<Se3AdmittanceAlgorithm>(configuration_.dynamics);
  joint_reference_limiter_ =
      std::make_unique<JointReferenceLimiter>(configuration_.joint_reference);
  if (!admittance_algorithm_->valid() ||
      !joint_reference_limiter_->valid()) {
    ROS_ERROR("AdmittanceController: invalid algorithm configuration");
    return false;
  }

  ros::NodeHandle public_node_handle(interface_namespace_);
  trajectory_subscriber_ = public_node_handle.subscribe(
      interface_names_.trajectory, 1, &AdmittanceController::trajectoryCallback,
      this, ros::TransportHints().reliable().tcpNoDelay());
  cancel_subscriber_ = public_node_handle.subscribe(
      interface_names_.controller_cancel, 1,
      &AdmittanceController::cancelCallback, this,
      ros::TransportHints().reliable().tcpNoDelay());
  if (wrench_required_) {
    wrench_subscriber_ = public_node_handle.subscribe(
        interface_names_.contact_wrench, 1,
        &AdmittanceController::wrenchCallback, this,
        ros::TransportHints().reliable().tcpNoDelay());
  }
  status_publisher_ = std::make_unique<
      realtime_tools::RealtimePublisher<space_assembly_msgs::ControllerStatus>>(
      public_node_handle, interface_names_.controller_status, 1);
  status_publisher_->msg_.controller_type = space_assembly_msgs::
      ControllerStatus::CONTROLLER_TYPE_ADMITTANCE_POSITION;
  status_publisher_->msg_.detail = "admittance_position";
  if (configuration_.diagnostics_enabled) {
    diagnostics_publisher_ = std::make_unique<realtime_tools::RealtimePublisher<
        space_assembly_msgs::AdmittanceDiagnostics>>(
        public_node_handle, interface_names_.admittance_diagnostics, 1);
    diagnostics_publisher_->msg_.mode =
        configuration_.dynamics.mode == AdmittanceMode::kCommutative
            ? space_assembly_msgs::AdmittanceDiagnostics::MODE_COMMUTATIVE
            : space_assembly_msgs::AdmittanceDiagnostics::MODE_SIMPLIFIED;
  }

  ROS_INFO_STREAM(
      "AdmittanceController initialized: mode="
      << (configuration_.dynamics.mode == AdmittanceMode::kCommutative
              ? "commutative"
              : "simplified")
      << ", TCP=" << robot_profile_.tcp.frame_id
      << ", trajectory=" << interface_names_.trajectory << ", wrench="
      << (wrench_required_ ? interface_names_.contact_wrench : "disabled"));
  return true;
}

void AdmittanceController::starting(const ros::Time & /*time*/) {
  const franka::RobotState robot_state = state_handle_->getRobotState();
  const math::KinematicData model_data = math::transformKinematicDataToTcp(
      math::buildKinematicData(robot_state, *model_handle_),
      robot_profile_.tcp.transform_ee_tcp);
  const math::Vector7d handoff_position = commandedPosition(robot_state);

  hard_fault_ = false;
  hard_fault_code_ = space_assembly_msgs::ControllerStatus::FAULT_NONE;
  last_joint_command_ =
      handoff_position.allFinite()
          ? handoff_position
          : (model_data.q.allFinite() ? model_data.q
                                      : measuredPosition(joint_handles_));
  if (!math::allFinite(model_data)) {
    latchHardFault(space_assembly_msgs::ControllerStatus::FAULT_INVALID_MODEL);
  }
  if (!handoff_position.allFinite() ||
      !joint_reference_limiter_->reset(last_joint_command_)) {
    latchHardFault(
        space_assembly_msgs::ControllerStatus::FAULT_INVALID_HANDOFF);
  }
  hold_transform_ = model_data.transform.allFinite()
                        ? model_data.transform
                        : Eigen::Matrix4d::Identity();
  admittance_algorithm_->reset();
  Se3AdmittanceInput initial_input;
  initial_input.nominal_transform = hold_transform_;
  initial_input.nominal_body_twist.setZero();
  initial_input.measured_wrench_desired_frame.setZero();
  initial_input.trajectory_wrench_reference_desired_frame.setZero();
  initial_input.dt = 0.0;
  initial_input.integrate = false;
  if (!admittance_algorithm_->update(initial_input, &admittance_output_)) {
    latchHardFault(
        space_assembly_msgs::ControllerStatus::FAULT_ALGORITHM_FAILURE);
  }

  const std::uint64_t startup_generation = receipt_counter_.snapshot();
  trajectory_mailbox_.markStarted(startup_generation);
  cancel_generation_.store(startup_generation, std::memory_order_release);
  cancel_requested_.store(false, std::memory_order_release);
  status_elapsed_ = 0.0;
  diagnostics_elapsed_ = 0.0;
  period_overrun_count_ = 0;
  algorithm_failure_count_ = 0;
  initialized_ = !hard_fault_;

  if (last_joint_command_.allFinite()) {
    for (std::size_t index = 0; index < joint_handles_.size(); ++index) {
      joint_handles_[index].setCommand(
          last_joint_command_[static_cast<Eigen::Index>(index)]);
    }
  }
}

void AdmittanceController::update(const ros::Time &time,
                                  const ros::Duration &period) {
  const double dt = period.toSec();
  const bool valid_period = std::isfinite(dt) && dt > 0.0;
  if (!valid_period || dt > configuration_.dynamics.freeze_period) {
    ++period_overrun_count_;
  }

  const franka::RobotState robot_state = state_handle_->getRobotState();
  const math::KinematicData model_data = math::transformKinematicDataToTcp(
      math::buildKinematicData(robot_state, *model_handle_),
      robot_profile_.tcp.transform_ee_tcp);
  if (!initialized_ || !math::allFinite(model_data)) {
    latchHardFault(space_assembly_msgs::ControllerStatus::FAULT_INVALID_MODEL);
  }

  const auto steady_now = TrajectorySteadyClock::now();
  NominalReference reference;
  bool reference_ok = false;
  if (!hard_fault_) {
    reference_ok = selectNominalReference(steady_now, model_data, &reference);
  }

  WrenchSample wrench_sample;
  const WrenchSample *wrench_ptr = wrench_buffer_.readFromRT();
  if (wrench_ptr != nullptr) {
    wrench_sample = *wrench_ptr;
  }
  double wrench_age = std::numeric_limits<double>::infinity();
  if (wrench_sample.valid) {
    wrench_age = std::max(0.0, std::chrono::duration<double>(
                                   steady_now - wrench_sample.receipt_steady)
                                   .count());
  }
  const bool wrench_fresh =
      !wrench_required_ || (wrench_sample.valid &&
                            wrench_age <= configuration_.wrench_fresh_timeout);
  const double wrench_scale = wrench_required_ && wrench_fresh ? 1.0 : 0.0;

  math::Vector6d measured_wrench_desired_frame = math::Vector6d::Zero();
  if (wrench_required_ && wrench_sample.valid && reference_ok) {
    Eigen::Matrix4d transform_desired_actual = Eigen::Matrix4d::Identity();
    const Eigen::Matrix3d rotation_desired_world =
        reference.transform.block<3, 3>(0, 0).transpose();
    transform_desired_actual.block<3, 3>(0, 0) =
        rotation_desired_world * model_data.transform.block<3, 3>(0, 0);
    transform_desired_actual.block<3, 1>(0, 3) =
        rotation_desired_world * (model_data.transform.block<3, 1>(0, 3) -
                                  reference.transform.block<3, 1>(0, 3));
    measured_wrench_desired_frame = transformations::wrenchInTargetFrame(
        transform_desired_actual, wrench_sample.wrench_body);
  }

  RuntimeState runtime_state = RuntimeState::kHold;
  DifferentialIkResult ik_output;
  JointReferenceLimiterOutput joint_output;
  bool cycle_ok = reference_ok && !hard_fault_;
  if (cycle_ok) {
    Se3AdmittanceInput admittance_input;
    admittance_input.nominal_transform = reference.transform;
    admittance_input.nominal_body_twist = reference.body_twist;
    admittance_input.measured_wrench_desired_frame =
        measured_wrench_desired_frame;
    admittance_input.trajectory_wrench_reference_desired_frame =
        reference.desired_wrench;
    admittance_input.wrench_scale = wrench_scale;
    admittance_input.dt = valid_period ? dt : 0.0;
    admittance_input.integrate = valid_period;
    cycle_ok =
        admittance_algorithm_->update(admittance_input, &admittance_output_);
    cycle_ok = cycle_ok &&
               solveDifferentialIk(model_data,
                                   admittance_output_.admitted_transform,
                                   admittance_output_.admitted_body_twist,
                                   &ik_output);

    JointReferenceLimiterInput joint_input;
    joint_input.measured_position = model_data.q;
    joint_input.desired_velocity = ik_output.joint_velocity;
    joint_input.dt = valid_period ? dt : 0.0;
    cycle_ok = cycle_ok &&
               joint_reference_limiter_->update(joint_input, &joint_output);
    if (cycle_ok && joint_output.position.allFinite()) {
      last_joint_command_ = joint_output.position;
    } else {
      cycle_ok = false;
    }
  }

  if (!cycle_ok && !hard_fault_) {
    ++algorithm_failure_count_;
    runtime_state = RuntimeState::kWrenchDegraded;
  } else if (hard_fault_) {
    runtime_state = RuntimeState::kHardFault;
  } else if (reference.active && wrench_required_ && !wrench_fresh) {
    runtime_state = RuntimeState::kWrenchDegraded;
  } else if (reference.active) {
    runtime_state = RuntimeState::kTracking;
  }

  if (!last_joint_command_.allFinite()) {
    latchHardFault(
        space_assembly_msgs::ControllerStatus::FAULT_INVALID_HANDOFF);
    runtime_state = RuntimeState::kHardFault;
  }
  if (last_joint_command_.allFinite()) {
    for (std::size_t index = 0; index < joint_handles_.size(); ++index) {
      joint_handles_[index].setCommand(
          last_joint_command_[static_cast<Eigen::Index>(index)]);
    }
  }

  publishStatus(time, runtime_state, reference, ik_output, model_data, dt,
                hard_fault_);
  publishDiagnostics(time, runtime_state, reference,
                     measured_wrench_desired_frame, ik_output, joint_output,
                     model_data, wrench_age, wrench_fresh, dt);
}

void AdmittanceController::stopping(const ros::Time & /*time*/) {}

bool AdmittanceController::loadParameters(ros::NodeHandle &node_handle) {
  constexpr const char *kInterfaceNamespace = "/space_assembly";
  constexpr const char *kRobotConfigNamespace = "/space_assembly/config/robot";
  constexpr const char *kSafetyConfigNamespace =
      "/space_assembly/config/safety";
  constexpr const char *kAdmittanceConfigNamespace =
      "/space_assembly/config/control/admittance";

  std::string control_mode;
  std::string algorithm;
  if (!node_handle.getParam("control_mode", control_mode) ||
      control_mode != "admittance") {
    ROS_ERROR("AdmittanceController: control_mode must be admittance");
    return false;
  }
  if (!node_handle.getParam("algorithm", algorithm) ||
      (algorithm != "simplified" && algorithm != "commutative")) {
    ROS_ERROR("AdmittanceController: algorithm must be simplified or "
              "commutative");
    return false;
  }
  const AdmittanceMode mode = algorithm == "commutative"
                                  ? AdmittanceMode::kCommutative
                                  : AdmittanceMode::kSimplified;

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

  ros::NodeHandle controller_nh(kAdmittanceConfigNamespace);
  AdmittanceControllerConfiguration configuration;
  if (!loadAdmittanceControllerConfiguration(controller_nh, mode,
                                             &configuration, &detail)) {
    ROS_ERROR_STREAM("AdmittanceController: invalid configuration: " << detail);
    return false;
  }

  ros::NodeHandle safety_nh(kSafetyConfigNamespace);
  std::string safety_profile_id;
  int safety_profile_version = 0;
  bool safety_approved = false;
  if (!safety_nh.getParam("profile_id", safety_profile_id) ||
      !safety_nh.getParam("profile_version", safety_profile_version) ||
      !safety_nh.getParam("approved", safety_approved) || !safety_approved ||
      !makeHardwareSafetyExpectation(robot_profile.profile_name,
                                     safety_profile_id, safety_profile_version,
                                     &hardware_safety_expectation_, &detail)) {
    ROS_ERROR_STREAM(
        "AdmittanceController: invalid safety identity: " << detail);
    return false;
  }

  interface_namespace_ = kInterfaceNamespace;
  interface_names_ = std::move(interface_names);
  robot_profile_ = std::move(robot_profile);
  configuration_ = std::move(configuration);
  wrench_required_ = configuration_.dynamics.select.cwiseAbs().maxCoeff() > 0.0;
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
      observation.safety_profile_id = service.response.safety_profile_id;
      observation.safety_profile_version =
          service.response.safety_profile_version;
    }
  }
  const HardwareSafetyMatchResult result =
      matchHardwareSafetyStatus(hardware_safety_expectation_, observation);
  if (!result.ready()) {
    ROS_ERROR_STREAM(
        "AdmittanceController: hardware safety gate rejected startup "
        "(status="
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
    ROS_ERROR("AdmittanceController: required model/state/position "
              "interfaces are unavailable");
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
    ROS_ERROR_STREAM("AdmittanceController: failed to acquire "
                     "hardware handle: "
                     << error.what());
    return false;
  }
  return true;
}

void AdmittanceController::trajectoryCallback(
    const space_assembly_msgs::ReferenceTrajectoryConstPtr &message) {
  std::uint64_t generation = 0;
  if (message == nullptr || !receipt_counter_.beginReceipt(&generation)) {
    ROS_WARN("AdmittanceController: rejected empty trajectory");
    return;
  }
  ValidatedTrajectoryCommand command;
  std::string detail;
  const ros::Time ros_now = ros::Time::now();
  const auto steady_now = TrajectorySteadyClock::now();
  if (!validateTrajectory(*message, robot_profile_.base_frame_id,
                          trajectory_validation_limits_, ros_now, steady_now,
                          &command, &detail)) {
    ROS_WARN_STREAM("AdmittanceController: rejected trajectory `"
                    << message->trajectory_id << "`: " << detail);
    return;
  }
  command.generation = generation;
  if (!trajectory_mailbox_.submit(std::move(command))) {
    ROS_WARN_STREAM("AdmittanceController: no free trajectory slot for `"
                    << message->trajectory_id << "`");
  }
}

void AdmittanceController::cancelCallback(
    const std_msgs::EmptyConstPtr & /*message*/) {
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
  sample.wrench_body = transformations::vectorFromWrench(message->wrench);
  sample.receipt_steady = TrajectorySteadyClock::now();
  sample.valid = sample.wrench_body.allFinite();
  if (sample.valid) {
    wrench_buffer_.writeFromNonRT(sample);
  }
}

bool AdmittanceController::selectNominalReference(
    const TrajectorySteadyClock::time_point &steady_now,
    const math::KinematicData &model_data, NominalReference *reference) {
  if (reference == nullptr) {
    return false;
  }
  NominalReference candidate;
  candidate.transform = hold_transform_;

  if (cancel_requested_.exchange(false, std::memory_order_acq_rel)) {
    trajectory_mailbox_.markStarted(
        cancel_generation_.load(std::memory_order_acquire));
    resetToMeasuredHold(model_data);
    candidate.transform = hold_transform_;
    *reference = candidate;
    return true;
  }

  const auto ready = trajectory_mailbox_.latestReady(steady_now);
  if (ready) {
    const geometry_msgs::Pose current_pose =
        transformations::poseFromTransform(model_data.transform);
    geometry_msgs::Twist current_twist;
    current_twist.linear.x = model_data.body_twist[0];
    current_twist.linear.y = model_data.body_twist[1];
    current_twist.linear.z = model_data.body_twist[2];
    current_twist.angular.x = model_data.body_twist[3];
    current_twist.angular.y = model_data.body_twist[4];
    current_twist.angular.z = model_data.body_twist[5];

    reference_trajectory::ReferenceTrajectorySample sample;
    const double elapsed = trajectoryElapsedTime(*ready.command, steady_now);
    const ros::Time sample_time =
        ready.command->trajectory.header.stamp + ros::Duration(elapsed);
    const bool sample_ok =
        reference_trajectory::sample(ready.command->trajectory, sample_time,
                                     configuration_.command_timeout, &sample);
    const bool continuous =
        isTrajectoryStartContinuous(*ready.command, current_pose, current_twist,
                                    trajectory_continuity_limits_, nullptr);
    const bool rebased =
        sample_ok && continuous &&
        admittance_algorithm_->rebase(sample.transform, sample.body_twist,
                                      admittance_output_.admitted_transform,
                                      admittance_output_.admitted_body_twist);
    if (rebased && trajectory_mailbox_.accept(ready)) {
    } else {
      trajectory_mailbox_.reject(ready);
    }
  }

  const ValidatedTrajectoryCommand *active = trajectory_mailbox_.active();
  if (active == nullptr) {
    *reference = candidate;
    return true;
  }

  const double elapsed = trajectoryElapsedTime(*active, steady_now);
  const double terminal_time =
      active->trajectory.points.back().time_from_start.toSec();
  if (!active->trajectory.hold_last_point && elapsed >= terminal_time) {
    trajectory_mailbox_.clearActive();
    resetToMeasuredHold(model_data);
    candidate.transform = hold_transform_;
    *reference = candidate;
    return true;
  }

  reference_trajectory::ReferenceTrajectorySample sample;
  const ros::Time sample_time =
      active->trajectory.header.stamp + ros::Duration(elapsed);
  if (!reference_trajectory::sample(active->trajectory, sample_time,
                                    configuration_.command_timeout, &sample)) {
    trajectory_mailbox_.clearActive();
    resetToMeasuredHold(model_data);
    return false;
  }
  candidate.transform = sample.transform;
  candidate.body_twist = sample.body_twist;
  candidate.body_acceleration = sample.body_acceleration;
  candidate.desired_wrench = sample.has_feedforward_wrench
                                 ? sample.feedforward_wrench_desired_tcp
                                 : math::Vector6d::Zero();
  candidate.generation = active->generation;
  candidate.command_age = std::max(
      0.0, std::chrono::duration<double>(steady_now - active->receipt_steady)
               .count());
  candidate.elapsed = elapsed;
  candidate.active = true;
  *reference = candidate;
  return true;
}

bool AdmittanceController::solveDifferentialIk(
    const math::KinematicData &model_data,
    const Eigen::Matrix4d &desired_transform,
    const math::Vector6d &desired_body_twist,
    DifferentialIkResult *result) const noexcept {
  if (result == nullptr || !math::allFinite(model_data) ||
      !desired_transform.allFinite() || !desired_body_twist.allFinite()) {
    return false;
  }

  DifferentialIkResult candidate;

  // 将虚拟 TCP 位姿误差转换为受限的 body twist 命令。
  const Eigen::Matrix4d error_transform =
      model_data.transform.inverse() * desired_transform;
  candidate.pose_error = lie::logTransform(error_transform);
  candidate.command_body_twist =
      lie::adjoint(error_transform) * desired_body_twist +
      configuration_.ik.pose_error_gain.cwiseProduct(candidate.pose_error);
  for (Eigen::Index index = 0;
       index < candidate.command_body_twist.size(); ++index) {
    const double clamped =
        std::clamp(candidate.command_body_twist[index],
                   -configuration_.ik.task_velocity_limit[index],
                   configuration_.ik.task_velocity_limit[index]);
    candidate.task_velocity_saturated |=
        clamped != candidate.command_body_twist[index];
    candidate.command_body_twist[index] = clamped;
  }

  // 固定阻尼 DLS 将 TCP body twist 映射为关节速度。
  const math::Matrix6d regularized =
      model_data.body_jacobian * model_data.body_jacobian.transpose() +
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
      model_data.body_jacobian.transpose() * regularized_inverse;
  const math::Matrix7d nullspace =
      math::Matrix7d::Identity() -
      pseudoinverse * model_data.body_jacobian;
  const math::Vector7d nullspace_velocity =
      configuration_.ik.nullspace_gain *
      (robot_profile_.home_joint_position - model_data.q);
  candidate.joint_velocity =
      pseudoinverse * candidate.command_body_twist +
      nullspace * nullspace_velocity;
  candidate.damping = configuration_.ik.damping;

  if (!error_transform.allFinite() || !candidate.pose_error.allFinite() ||
      !candidate.command_body_twist.allFinite() ||
      !pseudoinverse.allFinite() || !candidate.joint_velocity.allFinite()) {
    return false;
  }
  *result = candidate;
  return true;
}

void AdmittanceController::latchHardFault(std::uint16_t fault_code) noexcept {
  if (!hard_fault_) {
    hard_fault_code_ = fault_code;
  }
  hard_fault_ = true;
}

void AdmittanceController::resetToMeasuredHold(
    const math::KinematicData &model_data) noexcept {
  hold_transform_ = model_data.transform;
  admittance_algorithm_->reset();
  Se3AdmittanceInput input;
  input.nominal_transform = hold_transform_;
  input.measured_wrench_desired_frame.setZero();
  input.trajectory_wrench_reference_desired_frame.setZero();
  input.integrate = false;
  input.dt = 0.0;
  admittance_algorithm_->update(input, &admittance_output_);
}

void AdmittanceController::publishStatus(const ros::Time &time,
                                         RuntimeState state,
                                         const NominalReference &reference,
                                         const DifferentialIkResult &ik_output,
                                         const math::KinematicData &model_data,
                                         double control_period,
                                         bool hard_fault) {
  if (!status_publisher_) {
    return;
  }
  if (std::isfinite(control_period) && control_period > 0.0) {
    status_elapsed_ += control_period;
  }
  const bool due = status_elapsed_ >= 1.0 / configuration_.status_publish_rate;
  if (!due && !hard_fault) {
    return;
  }
  if (!status_publisher_->trylock()) {
    return;
  }
  auto &message = status_publisher_->msg_;
  message.header.stamp = time;
  message.state =
      hard_fault
          ? space_assembly_msgs::ControllerStatus::STATE_HARD_FAULT
          : (state == RuntimeState::kHold
                 ? space_assembly_msgs::ControllerStatus::STATE_HOLD
                 : space_assembly_msgs::ControllerStatus::STATE_TRACKING);
  message.fault_code =
      hard_fault ? hard_fault_code_
                 : static_cast<std::uint16_t>(
                       space_assembly_msgs::ControllerStatus::FAULT_NONE);
  message.command_generation = reference.generation;
  message.command_age = reference.command_age;
  message.absolute_torque_saturated = false;
  message.torque_rate_saturated = false;
  message.absolute_saturation_duration = 0.0;
  message.rate_saturation_duration = 0.0;
  message.control_period = control_period;
  message.deadline_overrun_count = period_overrun_count_;
  message.command_success_rate = model_data.control_command_success_rate;
  message.stop_requested = hard_fault;
  message.hard_fault = hard_fault;
  message.active_reference = reference.active;
  message.tracking_error_limit_exceeded = false;
  message.position_tracking_error_norm = ik_output.pose_error.head<3>().norm();
  message.orientation_tracking_error_norm =
      ik_output.pose_error.tail<3>().norm();
  for (Eigen::Index index = 0; index < 6; ++index) {
    message.error[static_cast<std::size_t>(index)] =
        ik_output.pose_error[index];
    message.error_dot[static_cast<std::size_t>(index)] = 0.0;
    message.feedforward_wrench_desired_tcp[static_cast<std::size_t>(index)] =
        reference.desired_wrench[index];
  }
  for (Eigen::Index index = 0; index < 7; ++index) {
    message.commanded_torque[static_cast<std::size_t>(index)] = 0.0;
    message.measured_external_torque[static_cast<std::size_t>(index)] =
        model_data.tau_ext[index];
  }
  status_publisher_->unlockAndPublish();
  status_elapsed_ = 0.0;
}

void AdmittanceController::publishDiagnostics(
    const ros::Time &time, RuntimeState state,
    const NominalReference &reference,
    const math::Vector6d &measured_wrench_desired_frame,
    const DifferentialIkResult &ik_output,
    const JointReferenceLimiterOutput &joint_output,
    const math::KinematicData &model_data, double wrench_age, bool wrench_fresh,
    double control_period) {
  if (!diagnostics_publisher_) {
    return;
  }
  if (std::isfinite(control_period) && control_period > 0.0) {
    diagnostics_elapsed_ += control_period;
  }
  if (diagnostics_elapsed_ < 1.0 / configuration_.diagnostics_publish_rate) {
    return;
  }
  if (!diagnostics_publisher_->trylock()) {
    return;
  }
  auto &message = diagnostics_publisher_->msg_;
  message.header.stamp = time;
  message.header.frame_id = robot_profile_.base_frame_id;
  message.state = static_cast<std::uint8_t>(state);
  message.active_reference = reference.active;
  message.wrench_fresh = wrench_fresh;
  message.wrench_age = std::isfinite(wrench_age) ? wrench_age : -1.0;
  message.trajectory_elapsed_time = reference.elapsed;
  message.nominal_pose =
      transformations::poseFromTransform(reference.transform);
  message.admitted_pose =
      transformations::poseFromTransform(admittance_output_.admitted_transform);
  message.actual_pose =
      transformations::poseFromTransform(model_data.transform);
  for (Eigen::Index index = 0; index < 6; ++index) {
    const std::size_t message_index = static_cast<std::size_t>(index);
    message.wrench_desired_frame[message_index] =
        measured_wrench_desired_frame[index];
    message.processed_wrench[message_index] =
        admittance_output_.processed_wrench[index];
    message.lambda[message_index] = admittance_output_.lambda[index];
    message.lambda_dot[message_index] = admittance_output_.lambda_dot[index];
    message.lambda_ddot[message_index] = admittance_output_.lambda_ddot[index];
    message.ik_pose_error[message_index] = ik_output.pose_error[index];
  }
  for (Eigen::Index index = 0; index < 7; ++index) {
    const std::size_t message_index = static_cast<std::size_t>(index);
    message.q_reference[message_index] = last_joint_command_[index];
    message.q_measured[message_index] = model_data.q[index];
    message.qdot_command[message_index] = ik_output.joint_velocity[index];
  }
  message.minimum_singular_value = ik_output.minimum_singular_value;
  message.ik_damping = ik_output.damping;
  message.task_scale = ik_output.task_scale;
  message.wrench_saturated = admittance_output_.wrench_saturated;
  message.admittance_position_saturated = admittance_output_.position_saturated;
  message.admittance_velocity_saturated = admittance_output_.velocity_saturated;
  message.joint_reference_saturated = jointReferenceSaturated(joint_output);
  message.tracking_error_limited = joint_output.tracking_error_limited;
  message.period_frozen =
      admittance_output_.period_frozen || joint_output.period_frozen;
  message.period_overrun_count = period_overrun_count_;
  message.algorithm_failure_count = algorithm_failure_count_;
  diagnostics_publisher_->unlockAndPublish();
  diagnostics_elapsed_ = 0.0;
}

} // namespace space_assembly_control

PLUGINLIB_EXPORT_CLASS(space_assembly_control::AdmittanceController,
                       controller_interface::ControllerBase)
