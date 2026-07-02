#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "space_assembly_control/franka_model.h"

namespace space_assembly_control {

/**
 * @brief 控制器选择的各类阻抗算法共用参数。
 */
struct ImpedanceParameters
{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    math::Matrix6d apparent_inertia = math::Matrix6d::Identity();
    math::Matrix6d stiffness = math::Matrix6d::Identity();
    math::Matrix6d damping = math::Matrix6d::Identity();
    double nullspace_stiffness = 1.0;
    double nullspace_damping = 0.5;
    double pseudoinverse_damping = 1.0e-4;
    double operational_space_damping = 1.0e-4;
    double body_jacobian_dot_filter_alpha = 0.2;
    double wrench_feedforward_scale = 1.0;
    double translational_error_clip = 0.05;
    double rotational_error_clip = 0.35;
};

/**
 * @brief 从 ROS 控制层传给阻抗算法的纯数据输入。
 */
struct ImpedanceInput
{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    math::ModelData model;
    Eigen::Matrix4d desired_transform = Eigen::Matrix4d::Identity();
    math::Vector6d desired_body_twist = math::Vector6d::Zero();
    math::Vector6d desired_body_acceleration = math::Vector6d::Zero();
    math::Vector6d desired_external_wrench = math::Vector6d::Zero();
    math::Vector7d q_nominal = math::Vector7d::Zero();
    ImpedanceParameters parameters;
    double dt = 0.001;
};

/**
 * @brief 阻抗算法输出的纯数据结果。
 */
struct ImpedanceOutput
{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    math::Vector7d torque = math::Vector7d::Zero();
    math::Vector6d error = math::Vector6d::Zero();
    math::Vector6d error_dot = math::Vector6d::Zero();
    math::Vector7d tau_task = math::Vector7d::Zero();
    math::Vector7d tau_null = math::Vector7d::Zero();
    math::Vector6d jacobian_dot_q_dot = math::Vector6d::Zero();
};

}  // 命名空间 space_assembly_control
