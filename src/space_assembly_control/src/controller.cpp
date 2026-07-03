#include "space_assembly_control/controller.h"

#include <algorithm>
#include <cmath>
#include <iterator>

#include <pluginlib/class_list_macros.h>
#include <Eigen/Geometry>
#include <ros/console.h>
#include <space_assembly_common/lie_group.h>
#include <space_assembly_common/tcp_frame.h>
#include <space_assembly_common/transformations.h>

namespace space_assembly_control {

namespace lie = space_assembly_common::lie_group;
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

math::Vector6d clampTaskVectorAbs(const math::Vector6d& values, const math::Vector6d& limits)
{
    math::Vector6d output = values;
    for (Eigen::Index index = 0; index < output.size(); ++index) {
        const double limit = limits[index];
        if (std::isfinite(limit) && limit > 0.0) {
            output[index] = std::max(-limit, std::min(limit, output[index]));
        }
    }
    return output;
}

Eigen::Matrix4d interpolateTransform(const Eigen::Matrix4d& start,
                                     const Eigen::Matrix4d& end,
                                     double alpha)
{
    const double clipped_alpha = std::max(0.0, std::min(1.0, alpha));

    Eigen::Quaterniond q_start(start.block<3, 3>(0, 0));
    Eigen::Quaterniond q_end(end.block<3, 3>(0, 0));
    if (q_start.norm() < 1.0e-9) {
        q_start = Eigen::Quaterniond::Identity();
    } else {
        q_start.normalize();
    }
    if (q_end.norm() < 1.0e-9) {
        q_end = Eigen::Quaterniond::Identity();
    } else {
        q_end.normalize();
    }
    if (q_start.dot(q_end) < 0.0) {
        q_end.coeffs() *= -1.0;
    }

    Eigen::Matrix4d output = Eigen::Matrix4d::Identity();
    output.block<3, 3>(0, 0) = q_start.slerp(clipped_alpha, q_end).toRotationMatrix();
    output.block<3, 1>(0, 3) =
        (1.0 - clipped_alpha) * start.block<3, 1>(0, 3) +
        clipped_alpha * end.block<3, 1>(0, 3);
    return output;
}

template <typename VectorType>
bool interpolateOptionalVector(bool has_start,
                               const VectorType& start,
                               bool has_end,
                               const VectorType& end,
                               double alpha,
                               VectorType* output)
{
    if (has_start && has_end) {
        *output = (1.0 - alpha) * start + alpha * end;
        return true;
    }
    if (alpha < 0.5 && has_start) {
        *output = start;
        return true;
    }
    if (has_end) {
        *output = end;
        return true;
    }
    if (has_start) {
        *output = start;
        return true;
    }
    *output = VectorType::Zero();
    return false;
}

}  // 匿名命名空间

// ============================================================================
// ROS-control 生命周期
// ============================================================================

bool Controller::init(hardware_interface::RobotHW* robot_hw, ros::NodeHandle& node_handle)
{
    // 读取配置并获取 Franka hardware handle。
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

    // 初始化非实时输入和低频状态发布接口。
    trajectory_buffer_.writeFromNonRT(TrajectoryCommand{});
    trajectory_subscriber_ = node_handle.subscribe(trajectory_topic_,
                                                   1,
                                                   &Controller::trajectoryCallback,
                                                   this,
                                                   ros::TransportHints().reliable().tcpNoDelay());
    external_wrench_buffer_.writeFromNonRT(ExternalWrenchSample{});
    if (external_wrench_feedback_enabled_) {
        external_wrench_subscriber_ = node_handle.subscribe(external_wrench_topic_,
                                                            1,
                                                            &Controller::externalWrenchCallback,
                                                            this,
                                                            ros::TransportHints().reliable().tcpNoDelay());
    }
    status_publisher_ =
        std::make_unique<realtime_tools::RealtimePublisher<space_assembly_msgs::ControllerStatus>>(
            node_handle, status_topic_, 1);

    ROS_INFO_STREAM("Controller: control_mode=impedance, impedance_type=" << impedanceTypeName()
                                                                          << ", TCP frame=" << tcp_frame_.frame_id);
    ROS_INFO_STREAM("Controller: listening on " << trajectory_topic_ << ", status on " << status_topic_);
    if (external_wrench_feedback_enabled_) {
        ROS_INFO_STREAM("Controller: external wrench feedback enabled on " << external_wrench_topic_);
    }
    return true;
}

void Controller::starting(const ros::Time& time)
{
    // 以启动瞬间状态初始化 fallback 和算法内部历史量。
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

    // 启动瞬间先下发 Coriolis，避免未初始化力矩跳变。
    for (std::size_t index = 0; index < joint_handles_.size(); ++index) {
        joint_handles_[index].setCommand(model_data.coriolis[static_cast<Eigen::Index>(index)]);
    }
}

void Controller::update(const ros::Time& time, const ros::Duration& period)
{
    // 读取当前机器人动力学状态。
    const franka::RobotState robot_state = state_handle_->getRobotState();
    const math::ModelData model_data =
        math::transformModelDataToTcp(math::buildModelData(robot_state, *model_handle_), tcp_frame_.transform_ee_tcp);

    // 选择当前控制目标，并叠加可选六维力反馈。
    DesiredState desired = selectDesiredState(time, model_data);
    const ExternalWrenchFeedback external_wrench_feedback = selectExternalWrenchFeedback(time);
    if (desired.active_reference && external_wrench_feedback.active) {
        desired.external_wrench += external_wrench_feedback.wrench;
    }

    // 组装阻抗算法输入并计算期望力矩。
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
        // 无有效 reference 时回退到关节空间 hold，避免控制器空跑。
        if (!no_reference_hold_initialized_) {
            no_reference_hold_joint_position_ = startup_joint_position_;
            no_reference_hold_initialized_ = true;
        } else if (had_active_reference_last_cycle_) {
            no_reference_hold_joint_position_ = model_data.q;
        }
        output.torque = computeNoReferenceHoldTorque(model_data);
    }
    had_active_reference_last_cycle_ = desired.active_reference;
    const math::Vector6d effective_external_wrench =
        desired.active_reference ? desired.external_wrench : math::Vector6d::Zero();
    const bool external_wrench_feedback_active =
        desired.active_reference && external_wrench_feedback.active;

    // 力矩限幅并下发给 Franka。
    const math::Vector7d limited_torque = math::clampAbs(output.torque, absolute_torque_limit_);
    const math::Vector7d commanded_torque =
        math::saturateTorqueRate(limited_torque, model_data.tau_commanded, max_delta_torque_);
    const bool torque_rate_saturated = isTorqueRateSaturated(limited_torque, commanded_torque);

    for (std::size_t index = 0; index < joint_handles_.size(); ++index) {
        joint_handles_[index].setCommand(commanded_torque[static_cast<Eigen::Index>(index)]);
    }

    // 低频状态发布。
    publishStatus(time,
                  desired,
                  output,
                  commanded_torque,
                  torque_rate_saturated,
                  model_data,
                  effective_external_wrench,
                  external_wrench_feedback_active);
}

void Controller::stopping(const ros::Time& /*time*/)
{
    // 停止时回到模型 Coriolis 补偿，避免保留最后一帧控制力矩。
    const franka::RobotState robot_state = state_handle_->getRobotState();
    const math::ModelData model_data =
        math::transformModelDataToTcp(math::buildModelData(robot_state, *model_handle_), tcp_frame_.transform_ee_tcp);
    for (std::size_t index = 0; index < joint_handles_.size(); ++index) {
        joint_handles_[index].setCommand(model_data.coriolis[static_cast<Eigen::Index>(index)]);
    }
}

// ============================================================================
// 参数与硬件接口
// ============================================================================

bool Controller::loadParameters(ros::NodeHandle& node_handle)
{
    ros::NodeHandle hardware_nh(node_handle, "hardware");
    ros::NodeHandle controller_nh(node_handle, "controller");
    ros::NodeHandle tcp_nh(node_handle, "tcp");
    ros::NodeHandle safety_nh(node_handle, "safety");
    ros::NodeHandle impedance_nh(node_handle, "algorithm/impedance");
    ros::NodeHandle impedance_parameters_nh(impedance_nh, "parameters");
    ros::NodeHandle external_wrench_nh(node_handle, "external_wrench_feedback");

    // 基础硬件和算法类型配置。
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

    // TCP、topic、超时和安全限制。
    if (!tcp_frame::readTcpFrameParameters(tcp_nh, &tcp_frame_)) {
        ROS_ERROR_STREAM("Controller: failed to read `tcp` frame parameters");
        return false;
    }

    controller_nh.param<std::string>("trajectory_topic", trajectory_topic_, trajectory_topic_);
    controller_nh.param<std::string>("status_topic", status_topic_, status_topic_);
    controller_nh.param("command_timeout", command_timeout_, command_timeout_);
    controller_nh.param("status_publish_rate", status_publish_rate_, status_publish_rate_);
    controller_nh.param("no_reference_joint_stiffness",
                        no_reference_joint_stiffness_,
                        no_reference_joint_stiffness_);
    controller_nh.param("no_reference_joint_damping",
                        no_reference_joint_damping_,
                        no_reference_joint_damping_);
    external_wrench_nh.param("enabled",
                             external_wrench_feedback_enabled_,
                             external_wrench_feedback_enabled_);
    external_wrench_nh.param<std::string>("topic",
                                          external_wrench_topic_,
                                          external_wrench_topic_);
    external_wrench_nh.param("timeout", external_wrench_timeout_, external_wrench_timeout_);
    safety_nh.param("max_delta_torque", max_delta_torque_, max_delta_torque_);
    safety_nh.param("absolute_torque_limit", absolute_torque_limit_, absolute_torque_limit_);
    safety_nh.param("max_position_error", max_position_error_, max_position_error_);
    safety_nh.param("max_orientation_error", max_orientation_error_, max_orientation_error_);

    // 阻抗算法参数和六维力反馈参数。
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
        !readTaskVector(impedance_parameters_nh, "damping", defaultTaskVector(35.0, 6.0), &damping_diag) ||
        !readTaskVector(external_wrench_nh, "scale", defaultTaskVector(1.0, 1.0), &external_wrench_scale_) ||
        !readTaskVector(external_wrench_nh,
                        "max_abs",
                        defaultTaskVector(50.0, 5.0),
                        &external_wrench_max_abs_)) {
        return false;
    }

    // 参数合法性检查。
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
    if (external_wrench_feedback_enabled_ && external_wrench_topic_.empty()) {
        ROS_ERROR_STREAM("Controller: external_wrench_feedback/topic must not be empty when feedback is enabled");
        return false;
    }
    if (external_wrench_timeout_ < 0.0) {
        ROS_ERROR_STREAM("Controller: external_wrench_feedback/timeout must be non-negative");
        return false;
    }
    for (Eigen::Index index = 0; index < external_wrench_max_abs_.size(); ++index) {
        if (external_wrench_max_abs_[index] < 0.0) {
            ROS_ERROR_STREAM("Controller: external_wrench_feedback/max_abs values must be non-negative");
            return false;
        }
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

// ============================================================================
// 非实时输入回调
// ============================================================================

void Controller::trajectoryCallback(const space_assembly_msgs::ReferenceTrajectoryConstPtr& message)
{
    TrajectoryCommand command;
    command.valid = true;
    command.stamp = message->header.stamp.isZero() ? ros::Time::now() : message->header.stamp;
    command.hold_last_point = message->hold_last_point;
    command.points.reserve(message->points.size());

    double previous_time = -1.0e-9;
    for (const auto& message_point : message->points) {
        const double point_time = message_point.time_from_start.toSec();
        if (point_time < -1.0e-9) {
            ROS_WARN_STREAM("Controller: rejected trajectory `" << message->trajectory_id
                                                                << "` because a point has negative time");
            trajectory_buffer_.writeFromNonRT(TrajectoryCommand{});
            return;
        }
        if (point_time + 1.0e-9 < previous_time) {
            ROS_WARN_STREAM("Controller: rejected trajectory `" << message->trajectory_id
                                                                << "` because point times are not sorted");
            trajectory_buffer_.writeFromNonRT(TrajectoryCommand{});
            return;
        }
        previous_time = point_time;

        TrajectoryPoint point;
        point.time_from_start = ros::Duration(std::max(0.0, point_time));
        point.has_pose = message_point.has_pose;
        if (point.has_pose) {
            point.transform = transformations::transformFromPose(message_point.pose);
        }
        point.has_body_twist = message_point.has_body_twist;
        if (point.has_body_twist) {
            point.body_twist = transformations::vectorFromTwist(message_point.body_twist);
        }
        point.has_body_acceleration = message_point.has_body_acceleration;
        if (point.has_body_acceleration) {
            point.body_acceleration = transformations::vectorFromAccel(message_point.body_acceleration);
        }
        point.has_external_wrench = message_point.has_wrench;
        if (point.has_external_wrench) {
            point.external_wrench = transformations::vectorFromWrench(message_point.wrench);
        }
        point.has_q_nominal = message_point.has_joint_position;
        if (point.has_q_nominal) {
            if (message_point.joint_position.position.size() < math::kJointDof) {
                ROS_WARN_STREAM("Controller: rejected trajectory `" << message->trajectory_id
                                                                    << "` because joint_position has "
                                                                    << message_point.joint_position.position.size()
                                                                    << " values");
                trajectory_buffer_.writeFromNonRT(TrajectoryCommand{});
                return;
            }
            for (std::size_t index = 0; index < math::kJointDof; ++index) {
                point.q_nominal[static_cast<Eigen::Index>(index)] =
                    message_point.joint_position.position[index];
            }
        }
        command.points.push_back(point);
    }

    if (command.points.empty()) {
        ROS_WARN_STREAM("Controller: rejected empty trajectory `" << message->trajectory_id << "`");
        trajectory_buffer_.writeFromNonRT(TrajectoryCommand{});
        return;
    }

    trajectory_buffer_.writeFromNonRT(command);
    ROS_INFO_STREAM("Controller: received trajectory `" << message->trajectory_id << "` from `"
                                                        << message->source << "` with "
                                                        << command.points.size() << " points");
}

void Controller::externalWrenchCallback(const geometry_msgs::WrenchStampedConstPtr& message)
{
    if (message == nullptr) {
        return;
    }

    if (!message->header.frame_id.empty() && message->header.frame_id != tcp_frame_.frame_id) {
        ROS_WARN_THROTTLE(1.0,
                          "Controller: ignored external wrench in frame `%s`; expected `%s`",
                          message->header.frame_id.c_str(),
                          tcp_frame_.frame_id.c_str());
        return;
    }

    ExternalWrenchSample sample;
    sample.valid = true;
    sample.stamp = message->header.stamp.isZero() ? ros::Time::now() : message->header.stamp;
    sample.wrench = transformations::vectorFromWrench(message->wrench).cwiseProduct(external_wrench_scale_);
    sample.wrench = clampTaskVectorAbs(sample.wrench, external_wrench_max_abs_);

    if (!sample.wrench.allFinite()) {
        ROS_WARN_THROTTLE(1.0, "Controller: ignored non-finite external wrench feedback");
        return;
    }

    external_wrench_buffer_.writeFromNonRT(sample);
}

// ============================================================================
// 实时 reference 和 wrench 选择
// ============================================================================

bool Controller::sampleTrajectory(const TrajectoryCommand& trajectory,
                                  const ros::Time& time,
                                  TrajectoryPoint* sample) const
{
    if (!trajectory.valid || trajectory.points.empty() || sample == nullptr) {
        return false;
    }

    const double elapsed = std::max(0.0, (time - trajectory.stamp).toSec());
    const auto& points = trajectory.points;
    const double first_time = points.front().time_from_start.toSec();
    const double last_time = points.back().time_from_start.toSec();

    if (elapsed <= first_time) {
        *sample = points.front();
        return true;
    }
    if (elapsed >= last_time) {
        const double age_after_end = elapsed - last_time;
        if (!trajectory.hold_last_point &&
            (command_timeout_ <= 0.0 || age_after_end > command_timeout_)) {
            return false;
        }
        *sample = points.back();
        return true;
    }

    const auto upper = std::lower_bound(points.begin(),
                                        points.end(),
                                        elapsed,
                                        [](const TrajectoryPoint& point, double seconds) {
                                            return point.time_from_start.toSec() < seconds;
                                        });
    if (upper == points.begin()) {
        *sample = *upper;
        return true;
    }
    if (upper == points.end()) {
        *sample = points.back();
        return true;
    }

    const auto lower = std::prev(upper);
    const double lower_time = lower->time_from_start.toSec();
    const double upper_time = upper->time_from_start.toSec();
    const double alpha =
        (upper_time - lower_time > 1.0e-9) ? (elapsed - lower_time) / (upper_time - lower_time) : 1.0;

    sample->time_from_start = ros::Duration(elapsed);
    sample->has_pose = lower->has_pose && upper->has_pose;
    if (sample->has_pose) {
        sample->transform = interpolateTransform(lower->transform, upper->transform, alpha);
    } else if (alpha < 0.5 && lower->has_pose) {
        sample->has_pose = true;
        sample->transform = lower->transform;
    } else if (upper->has_pose) {
        sample->has_pose = true;
        sample->transform = upper->transform;
    }

    sample->has_body_twist = interpolateOptionalVector(lower->has_body_twist,
                                                       lower->body_twist,
                                                       upper->has_body_twist,
                                                       upper->body_twist,
                                                       alpha,
                                                       &sample->body_twist);
    sample->has_body_acceleration = interpolateOptionalVector(lower->has_body_acceleration,
                                                              lower->body_acceleration,
                                                              upper->has_body_acceleration,
                                                              upper->body_acceleration,
                                                              alpha,
                                                              &sample->body_acceleration);
    sample->has_external_wrench = interpolateOptionalVector(lower->has_external_wrench,
                                                           lower->external_wrench,
                                                           upper->has_external_wrench,
                                                           upper->external_wrench,
                                                           alpha,
                                                           &sample->external_wrench);
    sample->has_q_nominal = interpolateOptionalVector(lower->has_q_nominal,
                                                      lower->q_nominal,
                                                      upper->has_q_nominal,
                                                      upper->q_nominal,
                                                      alpha,
                                                      &sample->q_nominal);
    return true;
}

Controller::DesiredState Controller::selectDesiredState(const ros::Time& time,
                                                        const math::ModelData& model_data)
{
    DesiredState desired;
    desired.transform = startup_transform_;
    desired.q_nominal = startup_joint_position_;
    desired.detail = "hold_joint_position";

    const TrajectoryCommand* trajectory = trajectory_buffer_.readFromRT();
    TrajectoryPoint sample;
    if (trajectory == nullptr || !sampleTrajectory(*trajectory, time, &sample)) {
        return desired;
    }
    if (!sample.has_pose) {
        desired.detail = "hold_joint_position_trajectory_missing_pose";
        return desired;
    }

    desired.active_reference = true;
    desired.transform = sample.transform;
    desired.body_twist = sample.has_body_twist ? sample.body_twist : math::Vector6d::Zero();
    desired.body_acceleration =
        sample.has_body_acceleration ? sample.body_acceleration : math::Vector6d::Zero();
    desired.external_wrench =
        sample.has_external_wrench ? sample.external_wrench : math::Vector6d::Zero();
    desired.q_nominal = sample.has_q_nominal ? sample.q_nominal : startup_joint_position_;
    desired.detail = "tracking_trajectory";

    const math::Vector6d error = lie::logTransform(model_data.transform.inverse() * desired.transform);
    if ((max_position_error_ > 0.0 && error.head<3>().norm() > max_position_error_) ||
        (max_orientation_error_ > 0.0 && error.tail<3>().norm() > max_orientation_error_)) {
        desired.active_reference = false;
        desired.transform = startup_transform_;
        desired.body_twist = math::Vector6d::Zero();
        desired.body_acceleration = math::Vector6d::Zero();
        desired.external_wrench = math::Vector6d::Zero();
        desired.q_nominal = startup_joint_position_;
        desired.detail = "hold_joint_position_trajectory_error_limit";
        return desired;
    }

    return desired;
}

Controller::ExternalWrenchFeedback Controller::selectExternalWrenchFeedback(const ros::Time& time)
{
    ExternalWrenchFeedback feedback;
    if (!external_wrench_feedback_enabled_) {
        return feedback;
    }

    const ExternalWrenchSample* sample = external_wrench_buffer_.readFromRT();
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

// ============================================================================
// 力矩计算、fallback 和状态发布
// ============================================================================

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
                               const math::ModelData& model_data,
                               const math::Vector6d& effective_external_wrench,
                               bool external_wrench_feedback_active)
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
        message.external_wrench[index] =
            effective_external_wrench[static_cast<Eigen::Index>(index)];
    }
    for (std::size_t index = 0; index < math::kJointDof; ++index) {
        message.commanded_torque[index] = commanded_torque[static_cast<Eigen::Index>(index)];
        message.measured_external_torque[index] = model_data.tau_ext[static_cast<Eigen::Index>(index)];
    }
    message.external_wrench_feedback_active = external_wrench_feedback_active;
    message.torque_rate_saturated = torque_rate_saturated;
    status_publisher_->unlockAndPublish();
    last_status_publish_time_ = time;
}

}  // 命名空间 space_assembly_control

PLUGINLIB_EXPORT_CLASS(space_assembly_control::Controller, controller_interface::ControllerBase)
