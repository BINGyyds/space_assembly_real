#include "space_assembly_control/se3_impedance_controller.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <pluginlib/class_list_macros.h>
#include <ros/console.h>

namespace space_assembly_control {

namespace {

std::vector<double> defaultTaskVector(double translation, double rotation)
{
    return {translation, translation, translation, rotation, rotation, rotation};
}

bool readTaskVector(ros::NodeHandle& node_handle,
                    const std::string& name,
                    const std::vector<double>& fallback,
                    math::Vector6d* output)
{
    std::vector<double> values;
    if (!node_handle.getParam(name, values)) {
        values = fallback;
    }
    if (values.size() != math::kTaskDof) {
        ROS_ERROR_STREAM("Se3ImpedanceController: parameter `" << name << "` must contain 6 values");
        return false;
    }
    for (std::size_t index = 0; index < math::kTaskDof; ++index) {
        (*output)[static_cast<Eigen::Index>(index)] = values[index];
    }
    return true;
}

math::Matrix6d diagonalMatrix(const math::Vector6d& diagonal)
{
    return diagonal.asDiagonal();
}

math::Vector6d vectorFromTwist(const geometry_msgs::Twist& twist)
{
    math::Vector6d output = math::Vector6d::Zero();
    output << twist.linear.x, twist.linear.y, twist.linear.z,
        twist.angular.x, twist.angular.y, twist.angular.z;
    return output;
}

math::Vector6d vectorFromAccel(const geometry_msgs::Accel& acceleration)
{
    math::Vector6d output = math::Vector6d::Zero();
    output << acceleration.linear.x, acceleration.linear.y, acceleration.linear.z,
        acceleration.angular.x, acceleration.angular.y, acceleration.angular.z;
    return output;
}

math::Vector6d vectorFromWrench(const geometry_msgs::Wrench& wrench)
{
    math::Vector6d output = math::Vector6d::Zero();
    output << wrench.force.x, wrench.force.y, wrench.force.z,
        wrench.torque.x, wrench.torque.y, wrench.torque.z;
    return output;
}

Eigen::Matrix4d transformFromPose(const geometry_msgs::Pose& pose)
{
    Eigen::Quaterniond quaternion(pose.orientation.w,
                                  pose.orientation.x,
                                  pose.orientation.y,
                                  pose.orientation.z);
    if (quaternion.norm() < 1.0e-9) {
        quaternion = Eigen::Quaterniond::Identity();
    } else {
        quaternion.normalize();
    }

    Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
    transform.block<3, 3>(0, 0) = quaternion.toRotationMatrix();
    transform(0, 3) = pose.position.x;
    transform(1, 3) = pose.position.y;
    transform(2, 3) = pose.position.z;
    return transform;
}

bool isTorqueRateSaturated(const math::Vector7d& before, const math::Vector7d& after)
{
    return (before - after).cwiseAbs().maxCoeff() > 1.0e-9;
}

}  // 匿名命名空间

bool Se3ImpedanceController::init(hardware_interface::RobotHW* robot_hw, ros::NodeHandle& node_handle)
{
    if (!loadParameters(node_handle)) {
        return false;
    }

    std::vector<std::string> joint_names;
    if (!node_handle.getParam("joint_names", joint_names) || joint_names.size() != math::kJointDof) {
        ROS_ERROR_STREAM("Se3ImpedanceController: expected 7 `joint_names` entries");
        return false;
    }

    if (!initHandles(robot_hw, joint_names)) {
        return false;
    }

    reference_buffer_.writeFromNonRT(Reference{});
    reference_subscriber_ = node_handle.subscribe(reference_topic_,
                                                  1,
                                                  &Se3ImpedanceController::referenceCallback,
                                                  this,
                                                  ros::TransportHints().reliable().tcpNoDelay());
    status_publisher_ =
        std::make_unique<realtime_tools::RealtimePublisher<space_assembly_msgs::Se3ControllerStatus>>(
            node_handle, status_topic_, 1);

    ROS_INFO_STREAM("Se3ImpedanceController: listening on " << reference_topic_
                                                            << ", status on " << status_topic_);
    return true;
}

bool Se3ImpedanceController::loadParameters(ros::NodeHandle& node_handle)
{
    if (!node_handle.getParam("arm_id", arm_id_) || arm_id_.empty()) {
        ROS_ERROR_STREAM("Se3ImpedanceController: missing required parameter `arm_id`");
        return false;
    }

    node_handle.param<std::string>("reference_topic", reference_topic_, reference_topic_);
    node_handle.param<std::string>("status_topic", status_topic_, status_topic_);
    node_handle.param("command_timeout", command_timeout_, command_timeout_);
    node_handle.param("status_publish_rate", status_publish_rate_, status_publish_rate_);
    node_handle.param("max_delta_torque", max_delta_torque_, max_delta_torque_);
    node_handle.param("absolute_torque_limit", absolute_torque_limit_, absolute_torque_limit_);
    node_handle.param("max_position_error", max_position_error_, max_position_error_);
    node_handle.param("max_orientation_error", max_orientation_error_, max_orientation_error_);
    node_handle.param("operational_space_damping", operational_space_damping_, operational_space_damping_);
    node_handle.param("body_jacobian_dot_filter_alpha",
                      body_jacobian_dot_filter_alpha_,
                      body_jacobian_dot_filter_alpha_);
    node_handle.param("nullspace_stiffness", nullspace_stiffness_, nullspace_stiffness_);
    node_handle.param("nullspace_damping", nullspace_damping_, nullspace_damping_);

    status_publish_rate_ = std::max(1.0, status_publish_rate_);
    body_jacobian_dot_filter_alpha_ = std::max(0.0, std::min(1.0, body_jacobian_dot_filter_alpha_));

    math::Vector6d apparent_inertia_diag = math::Vector6d::Zero();
    math::Vector6d stiffness_diag = math::Vector6d::Zero();
    if (!readTaskVector(node_handle, "apparent_inertia", defaultTaskVector(2.0, 0.15), &apparent_inertia_diag) ||
        !readTaskVector(node_handle, "stiffness", defaultTaskVector(120.0, 8.0), &stiffness_diag)) {
        return false;
    }

    double damping_ratio = 1.0;
    node_handle.param("damping_ratio", damping_ratio, damping_ratio);
    math::Vector6d damping_diag = math::Vector6d::Zero();
    for (Eigen::Index index = 0; index < damping_diag.size(); ++index) {
        if (apparent_inertia_diag[index] <= 0.0 || stiffness_diag[index] < 0.0) {
            ROS_ERROR_STREAM("Se3ImpedanceController: apparent_inertia must be positive and stiffness non-negative");
            return false;
        }
        damping_diag[index] = 2.0 * damping_ratio * std::sqrt(apparent_inertia_diag[index] * stiffness_diag[index]);
    }

    apparent_inertia_ = diagonalMatrix(apparent_inertia_diag);
    stiffness_ = diagonalMatrix(stiffness_diag);
    damping_ = diagonalMatrix(damping_diag);
    return true;
}

bool Se3ImpedanceController::initHandles(hardware_interface::RobotHW* robot_hw,
                                         const std::vector<std::string>& joint_names)
{
    auto* model_interface = robot_hw->get<franka_hw::FrankaModelInterface>();
    auto* state_interface = robot_hw->get<franka_hw::FrankaStateInterface>();
    auto* effort_interface = robot_hw->get<hardware_interface::EffortJointInterface>();
    if (model_interface == nullptr || state_interface == nullptr || effort_interface == nullptr) {
        ROS_ERROR_STREAM("Se3ImpedanceController: required Franka/effort interfaces are unavailable");
        return false;
    }

    try {
        model_handle_ = std::make_unique<franka_hw::FrankaModelHandle>(model_interface->getHandle(arm_id_ + "_model"));
        state_handle_ = std::make_unique<franka_hw::FrankaStateHandle>(state_interface->getHandle(arm_id_ + "_robot"));
        joint_handles_.clear();
        joint_handles_.reserve(joint_names.size());
        for (const auto& joint_name : joint_names) {
            joint_handles_.push_back(effort_interface->getHandle(joint_name));
        }
    } catch (const hardware_interface::HardwareInterfaceException& error) {
        ROS_ERROR_STREAM("Se3ImpedanceController: failed to acquire hardware handle: " << error.what());
        return false;
    }

    return true;
}

void Se3ImpedanceController::starting(const ros::Time& time)
{
    const franka::RobotState robot_state = state_handle_->getRobotState();
    const math::ModelData model_data = math::buildModelData(robot_state, *model_handle_);
    startup_joint_position_ = model_data.q;
    startup_transform_ = model_data.transform;
    previous_body_jacobian_.setZero();
    filtered_body_jacobian_dot_.setZero();
    has_previous_body_jacobian_ = false;
    last_status_publish_time_ = time;
    reference_buffer_.writeFromNonRT(Reference{});

    for (std::size_t index = 0; index < joint_handles_.size(); ++index) {
        joint_handles_[index].setCommand(model_data.coriolis[static_cast<Eigen::Index>(index)]);
    }
}

void Se3ImpedanceController::update(const ros::Time& time, const ros::Duration& period)
{
    const franka::RobotState robot_state = state_handle_->getRobotState();
    const math::ModelData model_data = math::buildModelData(robot_state, *model_handle_);
    const DesiredState desired = selectDesiredState(time, model_data);
    TorqueResult result = computeTorque(model_data, desired, period);

    if (!math::allFinite(result.torque)) {
        result.torque = model_data.coriolis;
        result.error.setZero();
        result.error_dot.setZero();
    }

    const math::Vector7d limited_torque = math::clampAbs(result.torque, absolute_torque_limit_);
    const math::Vector7d commanded_torque =
        math::saturateTorqueRate(limited_torque, model_data.tau_commanded, max_delta_torque_);
    const bool torque_rate_saturated = isTorqueRateSaturated(limited_torque, commanded_torque);

    for (std::size_t index = 0; index < joint_handles_.size(); ++index) {
        joint_handles_[index].setCommand(commanded_torque[static_cast<Eigen::Index>(index)]);
    }

    publishStatus(time, desired, result, commanded_torque, torque_rate_saturated, model_data);
}

void Se3ImpedanceController::stopping(const ros::Time& /*time*/)
{
    const franka::RobotState robot_state = state_handle_->getRobotState();
    const math::ModelData model_data = math::buildModelData(robot_state, *model_handle_);
    for (std::size_t index = 0; index < joint_handles_.size(); ++index) {
        joint_handles_[index].setCommand(model_data.coriolis[static_cast<Eigen::Index>(index)]);
    }
}

void Se3ImpedanceController::referenceCallback(const space_assembly_msgs::Se3ReferenceConstPtr& message)
{
    Reference reference;
    reference.valid = true;
    reference.stamp = message->header.stamp.isZero() ? ros::Time::now() : message->header.stamp;
    reference.transform = transformFromPose(message->pose);
    reference.body_twist = message->has_body_twist ? vectorFromTwist(message->body_twist) : math::Vector6d::Zero();
    reference.body_acceleration =
        message->has_body_acceleration ? vectorFromAccel(message->body_acceleration) : math::Vector6d::Zero();
    reference.external_wrench =
        message->has_external_wrench ? vectorFromWrench(message->external_wrench) : math::Vector6d::Zero();
    reference.has_q_nominal = message->has_q_nominal;
    reference.q_nominal = startup_joint_position_;
    if (reference.has_q_nominal) {
        for (std::size_t index = 0; index < math::kJointDof; ++index) {
            reference.q_nominal[static_cast<Eigen::Index>(index)] = message->q_nominal[index];
        }
    }
    reference.detail = message->detail;
    reference_buffer_.writeFromNonRT(reference);
}

Se3ImpedanceController::DesiredState Se3ImpedanceController::selectDesiredState(
    const ros::Time& time,
    const math::ModelData& model_data)
{
    DesiredState desired;
    desired.transform = model_data.transform;
    desired.q_nominal = model_data.q;
    desired.detail = "hold_current_state";

    const Reference* reference = reference_buffer_.readFromRT();
    if (reference == nullptr || !reference->valid) {
        return desired;
    }

    const double age = std::max(0.0, (time - reference->stamp).toSec());
    if (command_timeout_ > 0.0 && age > command_timeout_) {
        desired.detail = "reference_timeout";
        return desired;
    }

    desired.active_reference = true;
    desired.transform = reference->transform;
    desired.body_twist = reference->body_twist;
    desired.body_acceleration = reference->body_acceleration;
    desired.external_wrench = reference->external_wrench;
    desired.q_nominal = reference->has_q_nominal ? reference->q_nominal : startup_joint_position_;
    desired.detail = reference->detail.empty() ? "tracking_reference" : reference->detail;

    const math::Vector6d error = math::logSe3(model_data.transform.inverse() * desired.transform);
    if (max_position_error_ > 0.0 && error.head<3>().norm() > max_position_error_) {
        desired = DesiredState{};
        desired.transform = model_data.transform;
        desired.q_nominal = model_data.q;
        desired.detail = "position_error_limit";
        return desired;
    }
    if (max_orientation_error_ > 0.0 && error.tail<3>().norm() > max_orientation_error_) {
        desired = DesiredState{};
        desired.transform = model_data.transform;
        desired.q_nominal = model_data.q;
        desired.detail = "orientation_error_limit";
        return desired;
    }

    return desired;
}

Se3ImpedanceController::TorqueResult Se3ImpedanceController::computeTorque(
    const math::ModelData& model_data,
    const DesiredState& desired,
    const ros::Duration& period)
{
    TorqueResult result;
    const math::Matrix6x7d& body_jacobian = model_data.body_jacobian;
    math::Matrix6x7d body_jacobian_dot = math::Matrix6x7d::Zero();

    if (has_previous_body_jacobian_ && period.toSec() > 1.0e-9) {
        const math::Matrix6x7d raw_body_jacobian_dot = (body_jacobian - previous_body_jacobian_) / period.toSec();
        filtered_body_jacobian_dot_ = body_jacobian_dot_filter_alpha_ * raw_body_jacobian_dot +
                                      (1.0 - body_jacobian_dot_filter_alpha_) * filtered_body_jacobian_dot_;
        body_jacobian_dot = filtered_body_jacobian_dot_;
    } else {
        filtered_body_jacobian_dot_.setZero();
    }
    previous_body_jacobian_ = body_jacobian;
    has_previous_body_jacobian_ = true;

    result.error = math::logSe3(model_data.transform.inverse() * desired.transform);
    const math::Matrix6d adjoint_error = math::adjoint(model_data.transform.inverse() * desired.transform);
    const math::Vector6d twist_error = adjoint_error * desired.body_twist - model_data.body_twist;
    const math::Matrix6d dexp_inv = math::dexpInvSe3(result.error);
    result.error_dot = dexp_inv * twist_error;
    const math::Matrix6d dexp = math::dexpSe3(result.error);
    const math::Matrix6d dexp_dot = math::dexpDotSe3(result.error, result.error_dot);

    const math::Matrix6d inertia_error = dexp.transpose() * apparent_inertia_ * dexp;
    const math::Matrix6d damping_error =
        dexp.transpose() * damping_ * dexp + dexp.transpose() * apparent_inertia_ * dexp_dot;
    const math::Vector6d generalized_force = dexp.transpose() * (-desired.external_wrench);
    const math::Vector6d error_ddot_reference =
        inertia_error.ldlt().solve(generalized_force - damping_error * result.error_dot - stiffness_ * result.error);
    const math::Vector6d twist_error_dot = dexp * error_ddot_reference + dexp_dot * result.error_dot;
    const math::Vector6d twist_reference_dot =
        adjoint_error * desired.body_acceleration - twist_error_dot +
        math::littleAdjoint(twist_error) * model_data.body_twist;

    const math::Matrix7d regularized_mass = 0.5 * (model_data.mass + model_data.mass.transpose());
    const math::Matrix7d mass_inverse = regularized_mass.ldlt().solve(math::Matrix7d::Identity());
    const math::Matrix6d task_inertia_inverse = body_jacobian * mass_inverse * body_jacobian.transpose();
    const math::Matrix6d task_inertia =
        (task_inertia_inverse + operational_space_damping_ * math::Matrix6d::Identity())
        .ldlt()
        .solve(math::Matrix6d::Identity());
    const math::Matrix7x6d dynamic_pseudo_inverse = mass_inverse * body_jacobian.transpose() * task_inertia;
    const math::Vector6d jacobian_dot_q_dot = body_jacobian_dot * model_data.dq;

    const math::Vector7d tau_task =
        body_jacobian.transpose() * task_inertia * (twist_reference_dot - jacobian_dot_q_dot) +
        model_data.coriolis - body_jacobian.transpose() * desired.external_wrench;

    const math::Matrix7d null_projector =
        math::Matrix7d::Identity() - body_jacobian.transpose() * dynamic_pseudo_inverse.transpose();
    const math::Vector7d tau_null_base =
        -nullspace_stiffness_ * (model_data.q - desired.q_nominal) - nullspace_damping_ * model_data.dq;
    result.torque = tau_task + null_projector * tau_null_base;
    return result;
}

void Se3ImpedanceController::publishStatus(const ros::Time& time,
                                           const DesiredState& desired,
                                           const TorqueResult& result,
                                           const math::Vector7d& commanded_torque,
                                           bool torque_rate_saturated,
                                           const math::ModelData& model_data)
{
    if (!status_publisher_) {
        return;
    }
    const double interval = 1.0 / status_publish_rate_;
    if (!last_status_publish_time_.isZero() && (time - last_status_publish_time_).toSec() < interval) {
        return;
    }
    if (!status_publisher_->trylock()) {
        return;
    }

    auto& message = status_publisher_->msg_;
    message.header.stamp = time;
    message.active_reference = desired.active_reference;
    message.detail = desired.detail;
    for (std::size_t index = 0; index < math::kTaskDof; ++index) {
        message.error[index] = result.error[static_cast<Eigen::Index>(index)];
        message.error_dot[index] = result.error_dot[static_cast<Eigen::Index>(index)];
    }
    for (std::size_t index = 0; index < math::kJointDof; ++index) {
        message.commanded_torque[index] = commanded_torque[static_cast<Eigen::Index>(index)];
        message.measured_external_torque[index] = model_data.tau_ext[static_cast<Eigen::Index>(index)];
    }
    message.torque_rate_saturated = torque_rate_saturated;
    status_publisher_->unlockAndPublish();
    last_status_publish_time_ = time;
}

}  // 命名空间 space_assembly_control

PLUGINLIB_EXPORT_CLASS(space_assembly_control::Se3ImpedanceController, controller_interface::ControllerBase)
