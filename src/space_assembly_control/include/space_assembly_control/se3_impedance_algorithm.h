#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "space_assembly_control/franka_model.h"

namespace space_assembly_control {

/**
 * @brief SE(3) 阻抗算法参数。
 *
 * 该结构只保存控制律计算所需的固定尺寸参数，不包含 ROS 通信或硬件 handle。
 */
struct Se3ImpedanceParameters
{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    math::Matrix6d apparent_inertia = math::Matrix6d::Identity();
    math::Matrix6d stiffness = math::Matrix6d::Identity();
    math::Matrix6d damping = math::Matrix6d::Identity();
    double nullspace_stiffness = 1.0;
    double nullspace_damping = 0.5;
    double operational_space_damping = 1.0e-5;
    double body_jacobian_dot_filter_alpha = 0.2;
};

/**
 * @brief SE(3) 阻抗算法输入。
 *
 * current 部分来自 Franka 当前模型数据，desired 部分来自 controller 选择出的目标 reference。
 */
struct Se3ImpedanceInput
{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    math::Vector7d q = math::Vector7d::Zero();
    math::Vector7d dq = math::Vector7d::Zero();
    math::Vector7d coriolis = math::Vector7d::Zero();
    math::Vector7d tau_commanded = math::Vector7d::Zero();
    math::Matrix7d mass = math::Matrix7d::Identity();
    math::Matrix6x7d body_jacobian = math::Matrix6x7d::Zero();
    Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
    math::Vector6d body_twist = math::Vector6d::Zero();

    Eigen::Matrix4d desired_transform = Eigen::Matrix4d::Identity();
    math::Vector6d desired_body_twist = math::Vector6d::Zero();
    math::Vector6d desired_body_acceleration = math::Vector6d::Zero();
    math::Vector6d desired_external_wrench = math::Vector6d::Zero();
    math::Vector7d q_nominal = math::Vector7d::Zero();

    Se3ImpedanceParameters parameters;
    double dt = 0.001;
};

/**
 * @brief SE(3) 阻抗算法输出。
 */
struct Se3ImpedanceOutput
{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    math::Vector7d torque = math::Vector7d::Zero();
    math::Vector6d error = math::Vector6d::Zero();
    math::Vector6d error_dot = math::Vector6d::Zero();
    math::Vector7d tau_task = math::Vector7d::Zero();
    math::Vector7d tau_null = math::Vector7d::Zero();
    math::Vector6d jacobian_dot_q_dot = math::Vector6d::Zero();
};

/**
 * @brief SE(3) 阻抗算法对象。
 *
 * 算法对象内部维护 Jdot 差分估计等跨周期状态；外部 controller 只负责提供当前周期输入并接收输出。
 */
class Se3ImpedanceAlgorithm
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    /**
     * @brief 重置算法内部历史状态。
     */
    void reset();

    /**
     * @brief 计算一个控制周期的 SE(3) 阻抗输出。
     * @param input 当前机器人状态、期望状态和控制参数。
     * @param output 输出关节力矩、SE(3) 误差以及调试量。
     * @return 计算成功返回 true。
     */
    bool update(const Se3ImpedanceInput& input, Se3ImpedanceOutput& output);

private:
    struct State
    {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW

        math::Matrix6x7d previous_body_jacobian = math::Matrix6x7d::Zero();
        math::Matrix6x7d filtered_body_jacobian_dot = math::Matrix6x7d::Zero();
        bool has_previous_body_jacobian = false;
    };

    State state_;
};

}  // namespace space_assembly_control
