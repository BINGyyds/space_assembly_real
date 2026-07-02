#include "space_assembly_control/controller.h"

#include <algorithm>
#include <cmath>

#include <pluginlib/class_list_macros.h>
#include <ros/console.h>
#include <space_assembly_common/se3_lie.h>
#include <space_assembly_common/tcp_frame.h>
#include <space_assembly_common/transformations.h>

namespace space_assembly_control {

namespace lie = space_assembly_common::se3_lie;
namespace tcp_frame = space_assembly_common::tcp_frame;
namespace transformations = space_assembly_common::transformations;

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
        ROS_ERROR_STREAM("Controller: parameter `" << name << "` must contain 6 values");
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

bool isTorqueRateSaturated(const math::Vector7d& before, const math::Vector7d& after)
{
    return (before - after).cwiseAbs().maxCoeff() > 1.0e-9;
}

}  // 匿名命名空间

bool Controller::init(hardware_interface::RobotHW* robot_hw, ros::NodeHandle& node_handle)
{
    if (!loadParameters(node_handle)) {
        return false;
    }

    ros::NodeHandle hardware_nh(node_handle, "hardware");
    std::vector<std::string> joint_names;
    if (!hardware_nh.getParam("joint_names", joint_names) || joint_names.size() != math::kJointDof) {
        ROS_ERROR_STREAM("Controller: expected 7 `joint_names` entries");
        return false;
    }

    if (!initHandles(robot_hw, joint_names)) {
        return false;
    }

    reference_buffer_.writeFromNonRT(Reference{});
    reference_subscriber_ = node_handle.subscribe(reference_topic_,
                                                  1,
                                                  &Controller::referenceCallback,
                                                  this,
                                                  ros::TransportHints().reliable().tcpNoDelay());
    status_publisher_ =
        std::make_unique<realtime_tools::RealtimePublisher<space_assembly_msgs::Se3ControllerStatus>>(
            node_handle, status_topic_, 1);

    ROS_INFO_STREAM("Controller: control_mode=impedance, impedance_type=" << impedanceTypeName()
                                                                          << ", TCP frame=" << tcp_frame_.frame_id);
    ROS_INFO_STREAM("Controller: listening on " << reference_topic_ << ", status on " << status_topic_);
    return true;
}

bool Controller::loadParameters(ros::NodeHandle& node_handle)
{
    ros::NodeHandle hardware_nh(node_handle, "hardware");
    ros::NodeHandle controller_nh(node_handle, "controller");
    ros::NodeHandle tcp_nh(node_handle, "tcp");
    ros::NodeHandle safety_nh(node_handle, "safety");
    ros::NodeHandle impedance_nh(node_handle, "algorithm/impedance");
    ros::NodeHandle impedance_parameters_nh(impedance_nh, "parameters");

    if (!hardware_nh.getParam("arm_id", arm_id_) || arm_id_.empty()) {
        ROS_ERROR_STREAM("Controller: missing required parameter `hardware/arm_id`");
        return false;
    }

    std::string control_mode = "impedance";
    controller_nh.param<std::string>("control_mode", control_mode, control_mode);
    if (control_mode == "admittance") {
        ROS_ERROR_STREAM("Controller: control_mode=admittance is reserved but not implemented yet");
        return false;
    }
    if (control_mode != "impedance") {
        ROS_ERROR_STREAM("Controller: unsupported control_mode `" << control_mode
                                                                  << "`; expected `impedance`");
        return false;
    }

    std::string impedance_type = "classical";
    impedance_nh.param<std::string>("type", impedance_type, impedance_type);
    if (impedance_type == "classical") {
        impedance_type_ = ImpedanceType::kClassical;
    } else if (impedance_type == "se3") {
        impedance_type_ = ImpedanceType::kSe3;
    } else {
        ROS_ERROR_STREAM("Controller: unsupported algorithm/impedance/type `" << impedance_type
                                                                               << "`; expected `classical` or `se3`");
        return false;
    }

    if (!tcp_frame::readTcpFrameParameters(tcp_nh, &tcp_frame_)) {
        ROS_ERROR_STREAM("Controller: failed to read `tcp` frame parameters");
        return false;
    }

    controller_nh.param<std::string>("reference_topic", reference_topic_, reference_topic_);
    controller_nh.param<std::string>("status_topic", status_topic_, status_topic_);
    controller_nh.param("command_timeout", command_timeout_, command_timeout_);
    controller_nh.param("status_publish_rate", status_publish_rate_, status_publish_rate_);
    controller_nh.param("no_reference_joint_stiffness",
                        no_reference_joint_stiffness_,
                        no_reference_joint_stiffness_);
    controller_nh.param("no_reference_joint_damping",
                        no_reference_joint_damping_,
                        no_reference_joint_damping_);
    safety_nh.param("max_delta_torque", max_delta_torque_, max_delta_torque_);
    safety_nh.param("absolute_torque_limit", absolute_torque_limit_, absolute_torque_limit_);
    safety_nh.param("max_position_error", max_position_error_, max_position_error_);
    safety_nh.param("max_orientation_error", max_orientation_error_, max_orientation_error_);
    impedance_parameters_nh.param("nullspace_stiffness",
                                  impedance_parameters_.nullspace_stiffness,
                                  impedance_parameters_.nullspace_stiffness);
    impedance_parameters_nh.param("nullspace_damping",
                                  impedance_parameters_.nullspace_damping,
                                  impedance_parameters_.nullspace_damping);
    impedance_parameters_nh.param("pseudoinverse_damping",
                                  impedance_parameters_.pseudoinverse_damping,
                                  impedance_parameters_.pseudoinverse_damping);
    impedance_parameters_nh.param("operational_space_damping",
                                  impedance_parameters_.operational_space_damping,
                                  impedance_parameters_.operational_space_damping);
    impedance_parameters_nh.param("body_jacobian_dot_filter_alpha",
                                  impedance_parameters_.body_jacobian_dot_filter_alpha,
                                  impedance_parameters_.body_jacobian_dot_filter_alpha);
    impedance_parameters_nh.param("wrench_feedforward_scale",
                                  impedance_parameters_.wrench_feedforward_scale,
                                  impedance_parameters_.wrench_feedforward_scale);
    impedance_parameters_nh.param("translational_error_clip",
                                  impedance_parameters_.translational_error_clip,
                                  impedance_parameters_.translational_error_clip);
    impedance_parameters_nh.param("rotational_error_clip",
                                  impedance_parameters_.rotational_error_clip,
                                  impedance_parameters_.rotational_error_clip);

    status_publish_rate_ = std::max(1.0, status_publish_rate_);
    impedance_parameters_.body_jacobian_dot_filter_alpha =
        std::max(0.0, std::min(1.0, impedance_parameters_.body_jacobian_dot_filter_alpha));

    math::Vector6d apparent_inertia_diag = math::Vector6d::Zero();
    math::Vector6d stiffness_diag = math::Vector6d::Zero();
    math::Vector6d damping_diag = math::Vector6d::Zero();
    if (!readTaskVector(impedance_parameters_nh,
                        "apparent_inertia",
                        defaultTaskVector(2.0, 0.15),
                        &apparent_inertia_diag) ||
        !readTaskVector(impedance_parameters_nh, "stiffness", defaultTaskVector(120.0, 8.0), &stiffness_diag) ||
        !readTaskVector(impedance_parameters_nh, "damping", defaultTaskVector(35.0, 6.0), &damping_diag)) {
        return false;
    }

    for (Eigen::Index index = 0; index < apparent_inertia_diag.size(); ++index) {
        if (apparent_inertia_diag[index] <= 0.0 || stiffness_diag[index] < 0.0 || damping_diag[index] < 0.0) {
            ROS_ERROR_STREAM("Controller: apparent_inertia must be positive; stiffness/damping must be non-negative");
            return false;
        }
    }
    if (no_reference_joint_stiffness_ < 0.0 || no_reference_joint_damping_ < 0.0) {
        ROS_ERROR_STREAM("Controller: no_reference_joint_stiffness/damping must be non-negative");
        return false;
    }

    impedance_parameters_.apparent_inertia = diagonalMatrix(apparent_inertia_diag);
    impedance_parameters_.stiffness = diagonalMatrix(stiffness_diag);
    impedance_parameters_.damping = diagonalMatrix(damping_diag);
    return true;
}

bool Controller::initHandles(hardware_interface::RobotHW* robot_hw,
                             const std::vector<std::string>& joint_names)
{
    auto* model_interface = robot_hw->get<franka_hw::FrankaModelInterface>();
    auto* state_interface = robot_hw->get<franka_hw::FrankaStateInterface>();
    auto* effort_interface = robot_hw->get<hardware_interface::EffortJointInterface>();
    if (model_interface == nullptr || state_interface == nullptr || effort_interface == nullptr) {
        ROS_ERROR_STREAM("Controller: required Franka state/model/effort interfaces are unavailable");
        return false;
    }

    try {
        model_handle_ = std::make_unique<franka_hw::FrankaModelHandle>(
            model_interface->getHandle(arm_id_ + "_model"));
        state_handle_ = std::make_unique<franka_hw::FrankaStateHandle>(
            state_interface->getHandle(arm_id_ + "_robot"));
        joint_handles_.clear();
        joint_handles_.reserve(joint_names.size());
        for (const auto& joint_name : joint_names) {
            joint_handles_.push_back(effort_interface->getHandle(joint_name));
        }
    } catch (const hardware_interface::HardwareInterfaceException& error) {
        ROS_ERROR_STREAM("Controller: failed to acquire hardware handle: " << error.what());
        return false;
    }

    return true;
}

void Controller::starting(const ros::Time& time)
{
    const franka::RobotState robot_state = state_handle_->getRobotState();
    const math::ModelData model_data =
        math::transformModelDataToTcp(math::buildModelData(robot_state, *model_handle_), tcp_frame_.transform_ee_tcp);

    startup_joint_position_ = model_data.q;
    no_reference_hold_joint_position_ = startup_joint_position_;
    startup_transform_ = model_data.transform;
    no_reference_hold_initialized_ = true;
    had_active_reference_last_cycle_ = false;
    classical_impedance_algorithm_.reset();
    se3_impedance_algorithm_.reset();
    last_status_publish_time_ = time;
    reference_buffer_.writeFromNonRT(Reference{});

    for (std::size_t index = 0; index < joint_handles_.size(); ++index) {
        joint_handles_[index].setCommand(model_data.coriolis[static_cast<Eigen::Index>(index)]);
    }
}

void Controller::update(const ros::Time& time, const ros::Duration& period)
{
    const franka::RobotState robot_state = state_handle_->getRobotState();
    const math::ModelData model_data =
        math::transformModelDataToTcp(math::buildModelData(robot_state, *model_handle_), tcp_frame_.transform_ee_tcp);
    DesiredState desired = selectDesiredState(time, model_data);

    ImpedanceOutput output;
    if (desired.active_reference) {
        ImpedanceInput input;
        input.model = model_data;
        input.desired_transform = desired.transform;
        input.desired_body_twist = desired.body_twist;
        input.desired_body_acceleration = desired.body_acceleration;
        input.desired_external_wrench = desired.external_wrench;
        input.q_nominal = desired.q_nominal;
        input.parameters = impedance_parameters_;
        input.dt = period.toSec();

        if (!computeImpedanceCommand(input, output) || !math::allFinite(output.torque)) {
            output = ImpedanceOutput{};
            output.torque = computeNoReferenceHoldTorque(model_data);
            desired.active_reference = false;
            desired.detail = "hold_joint_position_invalid_impedance_output";
        }
    } else {
        if (!no_reference_hold_initialized_) {
            no_reference_hold_joint_position_ = startup_joint_position_;
            no_reference_hold_initialized_ = true;
        } else if (had_active_reference_last_cycle_) {
            no_reference_hold_joint_position_ = model_data.q;
        }
        output.torque = computeNoReferenceHoldTorque(model_data);
    }
    had_active_reference_last_cycle_ = desired.active_reference;

    const math::Vector7d limited_torque = math::clampAbs(output.torque, absolute_torque_limit_);
    const math::Vector7d commanded_torque =
        math::saturateTorqueRate(limited_torque, model_data.tau_commanded, max_delta_torque_);
    const bool torque_rate_saturated = isTorqueRateSaturated(limited_torque, commanded_torque);

    for (std::size_t index = 0; index < joint_handles_.size(); ++index) {
        joint_handles_[index].setCommand(commanded_torque[static_cast<Eigen::Index>(index)]);
    }

    publishStatus(time, desired, output, commanded_torque, torque_rate_saturated, model_data);
}

void Controller::stopping(const ros::Time& /*time*/)
{
    const franka::RobotState robot_state = state_handle_->getRobotState();
    const math::ModelData model_data =
        math::transformModelDataToTcp(math::buildModelData(robot_state, *model_handle_), tcp_frame_.transform_ee_tcp);
    for (std::size_t index = 0; index < joint_handles_.size(); ++index) {
        joint_handles_[index].setCommand(model_data.coriolis[static_cast<Eigen::Index>(index)]);
    }
}

void Controller::referenceCallback(const space_assembly_msgs::Se3ReferenceConstPtr& message)
{
    Reference reference;
    reference.valid = true;
    reference.stamp = message->header.stamp.isZero() ? ros::Time::now() : message->header.stamp;
    reference.transform = transformations::transformFromPose(message->pose);
    reference.body_twist =
        message->has_body_twist ? transformations::vectorFromTwist(message->body_twist) : math::Vector6d::Zero();
    reference.body_acceleration =
        message->has_body_acceleration ? transformations::vectorFromAccel(message->body_acceleration)
                                       : math::Vector6d::Zero();
    reference.external_wrench =
        message->has_external_wrench ? transformations::vectorFromWrench(message->external_wrench)
                                     : math::Vector6d::Zero();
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

Controller::DesiredState Controller::selectDesiredState(const ros::Time& time,
                                                        const math::ModelData& model_data)
{
    DesiredState desired;
    desired.transform = startup_transform_;
    desired.q_nominal = startup_joint_position_;
    desired.detail = "hold_joint_position";

    const Reference* reference = reference_buffer_.readFromRT();
    if (reference == nullptr || !reference->valid) {
        return desired;
    }

    const double age = std::max(0.0, (time - reference->stamp).toSec());
    if (command_timeout_ > 0.0 && age > command_timeout_) {
        desired.detail = "hold_joint_position_reference_timeout";
        return desired;
    }

    desired.active_reference = true;
    desired.transform = reference->transform;
    desired.body_twist = reference->body_twist;
    desired.body_acceleration = reference->body_acceleration;
    desired.external_wrench = reference->external_wrench;
    desired.q_nominal = reference->has_q_nominal ? reference->q_nominal : startup_joint_position_;
    desired.detail = reference->detail.empty() ? "tracking_reference" : reference->detail;

    const math::Vector6d error = lie::logSe3(model_data.transform.inverse() * desired.transform);
    if ((max_position_error_ > 0.0 && error.head<3>().norm() > max_position_error_) ||
        (max_orientation_error_ > 0.0 && error.tail<3>().norm() > max_orientation_error_)) {
        return DesiredState{false,
                            startup_transform_,
                            math::Vector6d::Zero(),
                            math::Vector6d::Zero(),
                            math::Vector6d::Zero(),
                            startup_joint_position_,
                            "hold_joint_position_reference_error_limit"};
    }

    return desired;
}

bool Controller::computeImpedanceCommand(const ImpedanceInput& input, ImpedanceOutput& output)
{
    switch (impedance_type_) {
        case ImpedanceType::kClassical:
            return classical_impedance_algorithm_.update(input, output);
        case ImpedanceType::kSe3:
            return se3_impedance_algorithm_.update(input, output);
    }
    return false;
}

math::Vector7d Controller::computeNoReferenceHoldTorque(const math::ModelData& model_data) const
{
    const math::Vector7d posture_error = no_reference_hold_joint_position_ - model_data.q;
    const math::Vector7d velocity_error = -model_data.dq;
    return model_data.coriolis +
           no_reference_joint_stiffness_ * posture_error +
           no_reference_joint_damping_ * velocity_error;
}

const char* Controller::impedanceTypeName() const
{
    switch (impedance_type_) {
        case ImpedanceType::kClassical:
            return "classical";
        case ImpedanceType::kSe3:
            return "se3";
    }
    return "unknown";
}

void Controller::publishStatus(const ros::Time& time,
                               const DesiredState& desired,
                               const ImpedanceOutput& output,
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
        message.error[index] = output.error[static_cast<Eigen::Index>(index)];
        message.error_dot[index] = output.error_dot[static_cast<Eigen::Index>(index)];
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

PLUGINLIB_EXPORT_CLASS(space_assembly_control::Controller, controller_interface::ControllerBase)
