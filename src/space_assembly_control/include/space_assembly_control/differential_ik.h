#pragma once

#include "space_assembly_control/franka_model.h"

namespace space_assembly_control {

/** @brief body-frame 微分逆运动学参数。 */
struct DifferentialIkConfig {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  math::Vector6d pose_error_gain = math::Vector6d::Ones();
  math::Vector6d task_velocity_limit = math::Vector6d::Ones();
  double nullspace_gain = 0.0;
  double damping_min = 1.0e-4;
  double damping_max = 0.05;
  double singular_value_threshold = 0.1;
  double minimum_task_scale = 0.1;
};

/** @brief 单周期 IK 输入；twist 和 Jacobian 均为实际 TCP body 表达。 */
struct DifferentialIkInput {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Eigen::Matrix4d current_transform = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d desired_transform = Eigen::Matrix4d::Identity();
  math::Vector6d desired_body_twist = math::Vector6d::Zero();
  math::Matrix6x7d body_jacobian = math::Matrix6x7d::Zero();
  math::Vector7d q = math::Vector7d::Zero();
  math::Vector7d q_nominal = math::Vector7d::Zero();
};

/** @brief IK 输出及奇异性诊断。 */
struct DifferentialIkOutput {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  math::Vector7d joint_velocity = math::Vector7d::Zero();
  math::Vector6d pose_error = math::Vector6d::Zero();
  math::Vector6d command_body_twist = math::Vector6d::Zero();
  double minimum_singular_value = 0.0;
  double damping = 0.0;
  double task_scale = 1.0;
  bool task_velocity_saturated = false;
  bool near_singularity = false;
};

/** @brief 固定尺寸、自适应阻尼的 attachment body-frame DLS IK。 */
class DifferentialIk {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  explicit DifferentialIk(const DifferentialIkConfig &config) noexcept;

  bool valid() const noexcept;
  bool solve(const DifferentialIkInput &input,
             DifferentialIkOutput *output) const noexcept;

private:
  DifferentialIkConfig config_;
  bool config_valid_ = false;
};

} // namespace space_assembly_control
