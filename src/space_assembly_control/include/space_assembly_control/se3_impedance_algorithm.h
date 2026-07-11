#pragma once

#include "space_assembly_control/franka_model.h"

namespace space_assembly_control {

/**
 * @brief SE(3) 李群阻抗算法参数。
 */
struct Se3ImpedanceParameters {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  math::Matrix6d apparent_inertia = math::Matrix6d::Identity();
  math::Matrix6d stiffness = math::Matrix6d::Identity();
  math::Matrix6d damping = math::Matrix6d::Identity();
  double nullspace_stiffness = 1.0;
  double nullspace_damping = 0.5;
  double pseudoinverse_damping = 1.0e-4;
  double operational_space_damping = 1.0e-4;
  double jacobian_dot_filter_cutoff_hz = 10.0;
  double wrench_feedforward_scale = 1.0;
  double translational_error_clip = 0.05;
  double rotational_error_clip = 0.35;
};

/**
 * @brief SE(3) 李群阻抗算法输入。
 */
struct Se3ImpedanceInput {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  math::ModelData model;
  Eigen::Matrix4d desired_transform = Eigen::Matrix4d::Identity();
  math::Vector6d desired_body_twist = math::Vector6d::Zero();
  math::Vector6d desired_body_acceleration = math::Vector6d::Zero();
  math::Vector6d desired_external_wrench = math::Vector6d::Zero();
  math::Vector7d q_nominal = math::Vector7d::Zero();
  Se3ImpedanceParameters parameters;
  double dt = 0.001;
};

/**
 * @brief SE(3) 李群阻抗算法输出。
 */
struct Se3ImpedanceOutput {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  math::Vector7d torque = math::Vector7d::Zero();
  math::Vector6d error = math::Vector6d::Zero();
  math::Vector6d error_dot = math::Vector6d::Zero();
  math::Vector7d tau_task = math::Vector7d::Zero();
  math::Vector7d tau_null = math::Vector7d::Zero();
  math::Vector6d jacobian_dot_q_dot = math::Vector6d::Zero();
};

bool allFinite(const Se3ImpedanceInput &input) noexcept;
bool allFinite(const Se3ImpedanceOutput &output) noexcept;

/**
 * @brief SE(3) 李群阻抗算法。
 *
 * 算法层不依赖 ROS，使用 TCP body frame 下的动力学量计算关节力矩命令。
 */
class Se3ImpedanceAlgorithm {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  void reset();
  bool update(const Se3ImpedanceInput &input, Se3ImpedanceOutput &output);

private:
  struct State {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    math::Matrix6x7d previous_body_jacobian = math::Matrix6x7d::Zero();
    math::Matrix6x7d filtered_body_jacobian_dot = math::Matrix6x7d::Zero();
    bool has_previous_body_jacobian = false;
  };

  State state_;
};

} // namespace space_assembly_control
