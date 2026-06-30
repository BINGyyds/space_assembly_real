#include "space_assembly_control/se3_impedance_controller.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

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

/**
 * @brief 生成任务空间 6 维默认参数。
 * @param translation 平移方向默认值。
 * @param rotation 旋转方向默认值。
 * @return 顺序为 [x, y, z, rx, ry, rz] 的数组。
 */
std::vector<double> defaultTaskVector(double translation, double rotation)
{
    return {translation, translation, translation, rotation, rotation, rotation};
}

/**
 * @brief 从 ROS 参数读取 6 维任务空间向量。
 * @param node_handle 控制器参数命名空间。
 * @param name 参数名。
 * @param fallback 参数不存在时使用的默认数组。
 * @param output 输出 Eigen 6 维向量。
 * @return 参数存在且长度正确时返回 true。
 */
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

/**
 * @brief 从 ROS 参数读取 7 维关节空间向量。
 * @param node_handle 控制器参数命名空间。
 * @param name 参数名。
 * @param fallback 参数不存在时使用的默认数组。
 * @param output 输出 Eigen 7 维向量。
 * @return 参数存在且长度正确时返回 true。
 */
bool readJointVector(ros::NodeHandle& node_handle,
                     const std::string& name,
                     const std::vector<double>& fallback,
                     math::Vector7d* output)
{
    std::vector<double> values;
    if (!node_handle.getParam(name, values)) {
        values = fallback;
    }
    if (values.size() != math::kJointDof) {
        ROS_ERROR_STREAM("Se3ImpedanceController: parameter `" << name << "` must contain 7 values");
        return false;
    }
    for (std::size_t index = 0; index < math::kJointDof; ++index) {
        (*output)[static_cast<Eigen::Index>(index)] = values[index];
    }
    return true;
}

/**
 * @brief 将 6 维向量转为对角矩阵。
 * @param diagonal 对角线元素。
 * @return 对角矩阵。
 */
math::Matrix6d diagonalMatrix(const math::Vector6d& diagonal)
{
    return diagonal.asDiagonal();
}

/**
 * @brief 判断力矩变化率限制是否生效。
 * @param before 限制前力矩。
 * @param after 限制后力矩。
 * @return 限制前后存在可观差异时返回 true。
 */
bool isTorqueRateSaturated(const math::Vector7d& before, const math::Vector7d& after)
{
    return (before - after).cwiseAbs().maxCoeff() > 1.0e-9;
}

}  // 匿名命名空间

/**
 * @brief ros_control 初始化入口。
 * @param robot_hw ros_control 硬件抽象指针。
 * @param node_handle 控制器私有命名空间 NodeHandle。
 * @return 初始化成功返回 true，否则返回 false。
 */
bool Se3ImpedanceController::init(hardware_interface::RobotHW* robot_hw, ros::NodeHandle& node_handle)
{
    // init() 运行在非实时阶段，可以安全分配内存、读取参数和创建 ROS 通信对象。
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

/**
 * @brief 读取控制器 YAML 参数。
 * @param node_handle 控制器私有命名空间 NodeHandle。
 * @return 参数读取和检查成功返回 true。
 */
bool Se3ImpedanceController::loadParameters(ros::NodeHandle& node_handle)
{
    if (!node_handle.getParam("arm_id", arm_id_) || arm_id_.empty()) {
        ROS_ERROR_STREAM("Se3ImpedanceController: missing required parameter `arm_id`");
        return false;
    }
    if (!tcp_frame::readTcpFrameParameters(node_handle, &tcp_frame_)) {
        ROS_ERROR_STREAM("Se3ImpedanceController: failed to read TCP frame parameters");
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
    if (!readJointVector(node_handle,
                         "joint_hold_stiffness",
                         {80.0, 80.0, 80.0, 60.0, 30.0, 20.0, 10.0},
                         &joint_hold_stiffness_) ||
        !readJointVector(node_handle,
                         "joint_hold_damping",
                         {8.0, 8.0, 8.0, 6.0, 3.0, 2.0, 1.0},
                         &joint_hold_damping_)) {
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

    // 当前版本使用对角任务空间参数，后续 benchmark 再扩展完整矩阵。
    apparent_inertia_ = diagonalMatrix(apparent_inertia_diag);
    stiffness_ = diagonalMatrix(stiffness_diag);
    damping_ = diagonalMatrix(damping_diag);
    ROS_INFO_STREAM("Se3ImpedanceController: TCP frame = " << tcp_frame_.frame_id);
    return true;
}

/**
 * @brief 获取 Franka model/state 和 effort joint interface 的硬件句柄。
 * @param robot_hw ros_control 硬件抽象指针。
 * @param joint_names 7 个 Panda 关节名称。
 * @return 所有 handle 获取成功返回 true。
 */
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

/**
 * @brief 控制器启动回调。
 * @param time 启动时间戳。
 */
void Se3ImpedanceController::starting(const ros::Time& time)
{
    // 记录启动瞬间状态。没有有效 reference 时，控制器默认保持启动时的关节角。
    const franka::RobotState robot_state = state_handle_->getRobotState();
    const math::ModelData model_data =
        math::transformModelDataToTcp(math::buildModelData(robot_state, *model_handle_), tcp_frame_.transform_ee_tcp);
    startup_joint_position_ = model_data.q;
    startup_transform_ = model_data.transform;
    previous_body_jacobian_.setZero();
    filtered_body_jacobian_dot_.setZero();
    has_previous_body_jacobian_ = false;
    last_status_publish_time_ = time;
    reference_buffer_.writeFromNonRT(Reference{});

    for (std::size_t index = 0; index < joint_handles_.size(); ++index) {
        // 启动瞬间只发送 coriolis 补偿，避免第一周期出现突变力矩。
        joint_handles_[index].setCommand(model_data.coriolis[static_cast<Eigen::Index>(index)]);
    }
}

/**
 * @brief 1 kHz 实时控制周期。
 * @param time 当前控制周期时间戳。
 * @param period 与上一周期的时间间隔。
 */
void Se3ImpedanceController::update(const ros::Time& time, const ros::Duration& period)
{
    // update() 是 1 kHz 实时路径，避免动态分配和阻塞式 ROS 操作。
    const franka::RobotState robot_state = state_handle_->getRobotState();
    const math::ModelData model_data =
        math::transformModelDataToTcp(math::buildModelData(robot_state, *model_handle_), tcp_frame_.transform_ee_tcp);
    const DesiredState desired = selectDesiredState(time, model_data);
    TorqueResult result;
    if (desired.active_reference) {
        result = computeTorque(model_data, desired, period);
    } else {
        // 没有有效 SE(3) reference 时只做关节空间保持，避免无目标状态下进入完整任务空间控制律。
        previous_body_jacobian_.setZero();
        filtered_body_jacobian_dot_.setZero();
        has_previous_body_jacobian_ = false;
        result = computeJointSpaceHoldTorque(model_data);
    }

    if (!math::allFinite(result.torque)) {
        // 数值异常时回退到 coriolis 补偿，防止 NaN/Inf 写入硬件接口。
        result.torque = model_data.coriolis;
        result.error.setZero();
        result.error_dot.setZero();
    }

    // 最终下发前做绝对力矩限幅和相邻周期力矩变化率限制。
    const math::Vector7d limited_torque = math::clampAbs(result.torque, absolute_torque_limit_);
    const math::Vector7d commanded_torque =
        math::saturateTorqueRate(limited_torque, model_data.tau_commanded, max_delta_torque_);
    const bool torque_rate_saturated = isTorqueRateSaturated(limited_torque, commanded_torque);

    for (std::size_t index = 0; index < joint_handles_.size(); ++index) {
        joint_handles_[index].setCommand(commanded_torque[static_cast<Eigen::Index>(index)]);
    }

    publishStatus(time, desired, result, commanded_torque, torque_rate_saturated, model_data);
}

/**
 * @brief 控制器停止回调。
 * @param time 停止时间戳，本实现不直接使用。
 */
void Se3ImpedanceController::stopping(const ros::Time& /*time*/)
{
    // 停止阶段不继续追踪 reference，只保留基础动力学补偿。
    const franka::RobotState robot_state = state_handle_->getRobotState();
    const math::ModelData model_data =
        math::transformModelDataToTcp(math::buildModelData(robot_state, *model_handle_), tcp_frame_.transform_ee_tcp);
    for (std::size_t index = 0; index < joint_handles_.size(); ++index) {
        joint_handles_[index].setCommand(model_data.coriolis[static_cast<Eigen::Index>(index)]);
    }
}

/**
 * @brief reference topic 的非实时回调。
 * @param message 输入的 SE(3) reference 消息。
 */
void Se3ImpedanceController::referenceCallback(const space_assembly_msgs::Se3ReferenceConstPtr& message)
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

/**
 * @brief 根据 reference 有效性、超时和误差阈值选择本周期目标。
 * @param time 当前控制周期时间戳。
 * @param model_data 当前机器人模型数据。
 * @return 本周期实际用于控制的目标状态。
 */
Se3ImpedanceController::DesiredState Se3ImpedanceController::selectDesiredState(
    const ros::Time& time,
    const math::ModelData& model_data)
{
    // 默认目标是关节空间保持；只有有效 reference 才进入 SE(3) 阻抗控制。
    DesiredState desired;
    desired.transform = startup_transform_;
    desired.q_nominal = startup_joint_position_;
    desired.detail = "joint_space_torque_hold";

    const Reference* reference = reference_buffer_.readFromRT();
    if (reference == nullptr || !reference->valid) {
        return desired;
    }

    const double age = std::max(0.0, (time - reference->stamp).toSec());
    if (command_timeout_ > 0.0 && age > command_timeout_) {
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
    if (max_position_error_ > 0.0 && error.head<3>().norm() > max_position_error_) {
        // 目标跳变过大时保持当前状态，不让控制器追逐危险 reference。
        desired = DesiredState{};
        desired.transform = startup_transform_;
        desired.q_nominal = startup_joint_position_;
        desired.detail = "joint_space_torque_hold";
        return desired;
    }
    if (max_orientation_error_ > 0.0 && error.tail<3>().norm() > max_orientation_error_) {
        // 姿态误差超限同样退回当前状态。
        desired = DesiredState{};
        desired.transform = startup_transform_;
        desired.q_nominal = startup_joint_position_;
        desired.detail = "joint_space_torque_hold";
        return desired;
    }

    return desired;
}

/**
 * @brief 在没有有效 reference 时保持控制器启动瞬间的关节角。
 * @param model_data 当前机器人模型数据。
 * @return 关节空间 PD 保持力矩。
 */
Se3ImpedanceController::TorqueResult Se3ImpedanceController::computeJointSpaceHoldTorque(
    const math::ModelData& model_data)
{
    TorqueResult result;
    result.torque = model_data.coriolis -
                    joint_hold_stiffness_.cwiseProduct(model_data.q - startup_joint_position_) -
                    joint_hold_damping_.cwiseProduct(model_data.dq);
    result.error.setZero();
    result.error_dot.setZero();
    return result;
}

/**
 * @brief 执行 SE(3) 阻抗控制律和 nullspace 力矩计算。
 * @param model_data 当前机器人模型数据。
 * @param desired 本周期目标状态。
 * @param period 与上一周期的时间间隔。
 * @return 7 维关节力矩以及用于状态发布的误差。
 */
Se3ImpedanceController::TorqueResult Se3ImpedanceController::computeTorque(
    const math::ModelData& model_data,
    const DesiredState& desired,
    const ros::Duration& period)
{
    TorqueResult result;
    const math::Matrix6x7d& body_jacobian = model_data.body_jacobian;
    math::Matrix6x7d body_jacobian_dot = math::Matrix6x7d::Zero();

    // Franka model handle 不直接给 Jdot，这里用相邻周期 body Jacobian 差分估计。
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

    // 误差定义在当前末端 body 坐标下，符合 SE(3) 右误差形式。
    result.error = lie::logSe3(model_data.transform.inverse() * desired.transform);
    const math::Matrix6d adjoint_error = lie::adjoint(model_data.transform.inverse() * desired.transform);
    const math::Vector6d twist_error = adjoint_error * desired.body_twist - model_data.body_twist;
    const math::Matrix6d dexp_inv = lie::dexpInvSe3(result.error);
    result.error_dot = dexp_inv * twist_error;
    const math::Matrix6d dexp = lie::dexpSe3(result.error);
    const math::Matrix6d dexp_dot = lie::dexpDotSe3(result.error, result.error_dot);

    // 将论文中的 SE(3) 阻抗方程写在误差切空间中，求出参考 twist 加速度。
    const math::Matrix6d inertia_error = dexp.transpose() * apparent_inertia_ * dexp;
    const math::Matrix6d damping_error =
        dexp.transpose() * damping_ * dexp + dexp.transpose() * apparent_inertia_ * dexp_dot;
    const math::Vector6d generalized_force = dexp.transpose() * (-desired.external_wrench);
    const math::Vector6d error_ddot_reference =
        inertia_error.ldlt().solve(generalized_force - damping_error * result.error_dot - stiffness_ * result.error);
    const math::Vector6d twist_error_dot = dexp * error_ddot_reference + dexp_dot * result.error_dot;
    const math::Vector6d twist_reference_dot =
        adjoint_error * desired.body_acceleration - twist_error_dot +
        lie::littleAdjoint(twist_error) * model_data.body_twist;

    // 操作空间惯量 Λ = (J M^-1 J^T)^-1，加入微小阻尼避免奇异点附近数值发散。
    const math::Matrix7d regularized_mass = 0.5 * (model_data.mass + model_data.mass.transpose());
    const math::Matrix7d mass_inverse = regularized_mass.ldlt().solve(math::Matrix7d::Identity());
    const math::Matrix6d task_inertia_inverse = body_jacobian * mass_inverse * body_jacobian.transpose();
    const math::Matrix6d task_inertia =
        (task_inertia_inverse + operational_space_damping_ * math::Matrix6d::Identity())
        .ldlt()
        .solve(math::Matrix6d::Identity());
    const math::Matrix7x6d dynamic_pseudo_inverse = mass_inverse * body_jacobian.transpose() * task_inertia;
    const math::Vector6d jacobian_dot_q_dot = body_jacobian_dot * model_data.dq;

    // 任务空间力矩负责末端 SE(3) 阻抗；Franka coriolis 项在这里显式补偿。
    const math::Vector7d tau_task =
        body_jacobian.transpose() * task_inertia * (twist_reference_dot - jacobian_dot_q_dot) +
        model_data.coriolis - body_jacobian.transpose() * desired.external_wrench;

    // nullspace 项用于把冗余自由度拉回 nominal joint，不影响主任务方向。
    const math::Matrix7d null_projector =
        math::Matrix7d::Identity() - body_jacobian.transpose() * dynamic_pseudo_inverse.transpose();
    const math::Vector7d tau_null_base =
        -nullspace_stiffness_ * (model_data.q - desired.q_nominal) - nullspace_damping_ * model_data.dq;
    result.torque = tau_task + null_projector * tau_null_base;
    return result;
}

/**
 * @brief 非实时节流发布控制状态。
 * @param time 当前控制周期时间戳。
 * @param desired 本周期目标状态。
 * @param result 力矩计算结果。
 * @param commanded_torque 实际下发到关节接口的力矩。
 * @param torque_rate_saturated 本周期是否触发力矩变化率限制。
 * @param model_data 当前机器人模型数据。
 */
void Se3ImpedanceController::publishStatus(const ros::Time& time,
                                           const DesiredState& desired,
                                           const TorqueResult& result,
                                           const math::Vector7d& commanded_torque,
                                           bool torque_rate_saturated,
                                           const math::ModelData& model_data)
{
    // 状态发布不是实时控制必需路径，使用 trylock 避免阻塞 1 kHz update()。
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
