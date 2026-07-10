#include "space_assembly_control/se3_impedance_algorithm.h"

#include <algorithm>
#include <cmath>

#include <space_assembly_common/lie_group.h>

namespace space_assembly_control {

namespace lie = space_assembly_common::lie_group;

void Se3ImpedanceAlgorithm::reset() {
  state_.previous_body_jacobian.setZero();
  state_.filtered_body_jacobian_dot.setZero();
  state_.has_previous_body_jacobian = false;
}

bool Se3ImpedanceAlgorithm::update(const Se3ImpedanceInput &input,
                                   Se3ImpedanceOutput &output) {
  output = Se3ImpedanceOutput{};

  const math::Matrix6x7d &body_jacobian = input.model.body_jacobian;
  math::Matrix6x7d body_jacobian_dot = math::Matrix6x7d::Zero();

  // 1. 估计 body Jacobian 的时间导数，用于后续操作空间动力学补偿。
  if (state_.has_previous_body_jacobian && input.dt > 1.0e-9) {
    const math::Matrix6x7d raw_body_jacobian_dot =
        (body_jacobian - state_.previous_body_jacobian) / input.dt;
    if (input.parameters.jacobian_dot_filter_cutoff_hz > 0.0) {
      constexpr double kTwoPi = 6.28318530717958647692;
      const double alpha = std::clamp(
          1.0 - std::exp(-kTwoPi *
                         input.parameters.jacobian_dot_filter_cutoff_hz *
                         input.dt),
          0.0, 1.0);
      state_.filtered_body_jacobian_dot =
          alpha * raw_body_jacobian_dot +
          (1.0 - alpha) * state_.filtered_body_jacobian_dot;
      body_jacobian_dot = state_.filtered_body_jacobian_dot;
    } else {
      state_.filtered_body_jacobian_dot.setZero();
    }
  } else {
    state_.filtered_body_jacobian_dot.setZero();
  }
  state_.previous_body_jacobian = body_jacobian;
  state_.has_previous_body_jacobian = true;

  // 2. 计算当前 TCP 到期望 TCP 的 SE(3) body error。
  const Eigen::Matrix4d error_transform =
      input.model.transform.inverse() * input.desired_transform;
  output.error = lie::logTransform(error_transform);

  // 3. 计算误差速度。期望 twist 先通过 Adjoint 转到当前误差表达下，再与当前
  // twist 相减。
  const math::Matrix6d adjoint_error = lie::adjoint(error_transform);
  const math::Vector6d twist_error =
      adjoint_error * input.desired_body_twist - input.model.body_twist;
  const math::Matrix6d dexp_inv = lie::dexpInvTransform(output.error);
  output.error_dot = dexp_inv * twist_error;

  // 4. 计算 dexp 相关项，用于把 SE(3) 李代数误差动力学映射回 twist 动力学。
  const math::Matrix6d dexp = lie::dexpTransform(output.error);
  const math::Matrix6d dexp_dot =
      lie::dexpDotTransform(output.error, output.error_dot);

  // 5. 在误差切空间中构造阻抗方程的惯量项、阻尼项和外力项。
  const math::Matrix6d inertia_error =
      dexp.transpose() * input.parameters.apparent_inertia * dexp;
  const math::Matrix6d damping_error =
      dexp.transpose() * input.parameters.damping * dexp +
      dexp.transpose() * input.parameters.apparent_inertia * dexp_dot;
  const math::Vector6d generalized_force =
      dexp.transpose() * (-input.desired_external_wrench);

  // 6. 求解误差参考加速度，对应论文中的 SE(3) 阻抗误差动力学。
  const math::Vector6d error_ddot_reference = inertia_error.ldlt().solve(
      generalized_force - damping_error * output.error_dot -
      input.parameters.stiffness * output.error);

  // 7. 将误差加速度转换成期望 TCP twist 加速度。
  const math::Vector6d twist_error_dot =
      dexp * error_ddot_reference + dexp_dot * output.error_dot;
  const math::Vector6d twist_reference_dot =
      adjoint_error * input.desired_body_acceleration - twist_error_dot +
      lie::littleAdjoint(twist_error) * input.model.body_twist;

  // 8. 计算操作空间惯量和动态伪逆。
  const math::Matrix7d regularized_mass =
      0.5 * (input.model.mass + input.model.mass.transpose());
  const math::Matrix7d mass_inverse =
      regularized_mass.ldlt().solve(math::Matrix7d::Identity());
  const math::Matrix6d task_inertia_inverse =
      body_jacobian * mass_inverse * body_jacobian.transpose();
  const math::Matrix6d task_inertia =
      (task_inertia_inverse +
       input.parameters.operational_space_damping * math::Matrix6d::Identity())
          .ldlt()
          .solve(math::Matrix6d::Identity());
  const math::Matrix7x6d dynamic_pseudo_inverse =
      mass_inverse * body_jacobian.transpose() * task_inertia;
  output.jacobian_dot_q_dot = body_jacobian_dot * input.model.dq;

  // 9. 计算任务空间力矩。Franka coriolis 在这里显式叠加，外部期望 wrench 按 J^T
  // 映射扣除。
  output.tau_task = body_jacobian.transpose() * task_inertia *
                        (twist_reference_dot - output.jacobian_dot_q_dot) +
                    input.model.coriolis -
                    body_jacobian.transpose() * input.desired_external_wrench;

  // 10. 计算零空间力矩，用于把冗余自由度拉回 nominal joint。
  const math::Matrix7d null_projector =
      math::Matrix7d::Identity() -
      body_jacobian.transpose() * dynamic_pseudo_inverse.transpose();
  const math::Vector7d tau_null_base =
      -input.parameters.nullspace_stiffness *
          (input.model.q - input.q_nominal) -
      input.parameters.nullspace_damping * input.model.dq;
  output.tau_null = null_projector * tau_null_base;

  // 11. 合成最终关节力矩。
  output.torque = output.tau_task + output.tau_null;
  return true;
}

} // namespace space_assembly_control
