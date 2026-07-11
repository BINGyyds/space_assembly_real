#pragma once

#include "space_assembly_control/franka_model.h"

namespace space_assembly_control {

/**
 * @brief 传统笛卡尔阻抗算法参数。
 */
struct ClassicalImpedanceParameters {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  math::Matrix6d stiffness = math::Matrix6d::Identity();
  math::Matrix6d damping = math::Matrix6d::Identity();
  double nullspace_stiffness = 1.0;
  double nullspace_damping = 0.5;
  double pseudoinverse_damping = 1.0e-4;
  double jacobian_dot_filter_cutoff_hz = 10.0;
  double wrench_feedforward_scale = 1.0;
  double translational_error_clip = 0.05;
  double rotational_error_clip = 0.35;
};

/**
 * @brief 传统笛卡尔阻抗算法输入。
 */
struct ClassicalImpedanceInput {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  math::ModelData model;
  Eigen::Matrix4d desired_transform = Eigen::Matrix4d::Identity();
  math::Vector6d desired_body_twist = math::Vector6d::Zero();
  math::Vector6d desired_body_acceleration = math::Vector6d::Zero();
  math::Vector6d desired_external_wrench = math::Vector6d::Zero();
  math::Vector7d q_nominal = math::Vector7d::Zero();
  ClassicalImpedanceParameters parameters;
  double dt = 0.001;
};

/**
 * @brief 传统笛卡尔阻抗算法输出。
 */
struct ClassicalImpedanceOutput {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  math::Vector7d torque = math::Vector7d::Zero();
  math::Vector6d error = math::Vector6d::Zero();
  math::Vector6d error_dot = math::Vector6d::Zero();
  math::Vector7d tau_task = math::Vector7d::Zero();
  math::Vector7d tau_null = math::Vector7d::Zero();
  math::Vector6d jacobian_dot_q_dot = math::Vector6d::Zero();
};

bool allFinite(const ClassicalImpedanceInput &input) noexcept;
bool allFinite(const ClassicalImpedanceOutput &output) noexcept;

/**
 * @brief 传统笛卡尔阻抗算法。
 *
 * 算法层不依赖 ROS，使用真实操作空间惯量计算期望加速度和 Jdot*qdot
 * 动力学前馈，再叠加保持物理单位的笛卡尔阻抗项与零空间姿态项。
 */
class ClassicalImpedanceAlgorithm {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  void reset();
  bool update(const ClassicalImpedanceInput &input,
              ClassicalImpedanceOutput &output);

private:
  struct State {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    math::Matrix6x7d previous_jacobian = math::Matrix6x7d::Zero();
    math::Matrix6x7d filtered_jacobian_dot = math::Matrix6x7d::Zero();
    bool has_previous_jacobian = false;
  };

  State state_;
};

} // namespace space_assembly_control
