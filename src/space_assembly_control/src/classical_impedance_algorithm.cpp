#include "space_assembly_control/classical_impedance_algorithm.h"

#include <algorithm>
#include <cmath>

#include <space_assembly_common/lie_group.h>
#include <space_assembly_common/transformations.h>

namespace space_assembly_control {

namespace lie = space_assembly_common::lie_group;
namespace transformations = space_assembly_common::transformations;

void ClassicalImpedanceAlgorithm::reset() {
  state_.previous_jacobian.setZero();
  state_.filtered_jacobian_dot.setZero();
  state_.has_previous_jacobian = false;
}

bool ClassicalImpedanceAlgorithm::update(const ClassicalImpedanceInput &input,
                                         ClassicalImpedanceOutput &output) {
  output = ClassicalImpedanceOutput{};

  // 1. 读取当前 TCP 位姿、目标 TCP 位姿和空间速度。
  const Eigen::Vector3d position = input.model.transform.block<3, 1>(0, 3);
  const Eigen::Matrix3d rotation = input.model.transform.block<3, 3>(0, 0);
  const Eigen::Vector3d target_position =
      input.desired_transform.block<3, 1>(0, 3);
  const Eigen::Matrix3d target_rotation =
      input.desired_transform.block<3, 3>(0, 0);
  const math::Vector6d current_twist = input.model.twist;
  const math::Vector6d target_twist =
      transformations::worldGeometricTwistFromBody(input.desired_transform,
                                                   input.desired_body_twist);
  const math::Vector6d target_acceleration =
      transformations::worldGeometricAccelerationFromBody(
          input.desired_transform, input.desired_body_twist,
          input.desired_body_acceleration);

  // 2. 估计 world geometric Jacobian 的时间导数。
  math::Matrix6x7d jacobian_dot = math::Matrix6x7d::Zero();
  if (state_.has_previous_jacobian && input.dt > 1.0e-9) {
    const math::Matrix6x7d raw_jacobian_dot =
        (input.model.jacobian - state_.previous_jacobian) / input.dt;
    if (input.parameters.jacobian_dot_filter_cutoff_hz > 0.0) {
      constexpr double kTwoPi = 6.28318530717958647692;
      const double alpha = std::clamp(
          1.0 - std::exp(-kTwoPi *
                         input.parameters.jacobian_dot_filter_cutoff_hz *
                         input.dt),
          0.0, 1.0);
      state_.filtered_jacobian_dot =
          alpha * raw_jacobian_dot +
          (1.0 - alpha) * state_.filtered_jacobian_dot;
      jacobian_dot = state_.filtered_jacobian_dot;
    } else {
      state_.filtered_jacobian_dot.setZero();
    }
  } else {
    state_.filtered_jacobian_dot.setZero();
  }
  state_.previous_jacobian = input.model.jacobian;
  state_.has_previous_jacobian = true;
  output.jacobian_dot_q_dot = jacobian_dot * input.model.dq;

  // 3. 计算 desired-current 方向的笛卡尔位姿误差和速度误差。
  // 位置误差，表达在 base/world frame。
  output.error.head<3>() = target_position - position;
  if (std::isfinite(input.parameters.translational_error_clip) &&
      input.parameters.translational_error_clip > 0.0) {
    const Eigen::Vector3d limit =
        Eigen::Vector3d::Constant(input.parameters.translational_error_clip);
    output.error.head<3>() =
        output.error.head<3>().cwiseMax(-limit).cwiseMin(limit);
  }

  // 姿态误差 so(3)，表达为从当前姿态转到目标姿态的旋转向量。
  output.error.tail<3>() =
      lie::logRotation(target_rotation * rotation.transpose());
  if (std::isfinite(input.parameters.rotational_error_clip) &&
      input.parameters.rotational_error_clip > 0.0) {
    const Eigen::Vector3d limit =
        Eigen::Vector3d::Constant(input.parameters.rotational_error_clip);
    output.error.tail<3>() =
        output.error.tail<3>().cwiseMax(-limit).cwiseMin(limit);
  }

  // 速度误差。几何 twist 只旋转坐标表达，不引入 screw twist 的 p x omega
  // 平移耦合。
  output.error_dot = target_twist - current_twist;

  // 4. 计算操作空间惯量、质量加权伪逆和力矩空间零空间投影。
  // 质量矩阵对称化，避免数值误差影响 LDLT 分解。
  const math::Matrix7d mass =
      0.5 * (input.model.mass + input.model.mass.transpose());
  const math::Matrix7d mass_inverse =
      mass.ldlt().solve(math::Matrix7d::Identity());
  // Lambda inverse = J M^-1 J^T，附加阻尼用于奇异附近正则化。
  const math::Matrix6d task_inertia_inverse =
      input.model.jacobian * mass_inverse * input.model.jacobian.transpose() +
      std::max(0.0, input.parameters.pseudoinverse_damping) *
          math::Matrix6d::Identity();
  const math::Matrix6d task_inertia =
      task_inertia_inverse.ldlt().solve(math::Matrix6d::Identity());
  // 质量加权伪逆 J# = M^-1 J^T Lambda。
  const math::Matrix7x6d pseudo_inverse =
      mass_inverse * input.model.jacobian.transpose() * task_inertia;
  // 力矩空间零空间投影，用于让姿态项不影响一阶任务力矩。
  const math::Matrix7d null_projector =
      math::Matrix7d::Identity() -
      input.model.jacobian.transpose() * pseudo_inverse.transpose();

  // 5. 计算操作空间动力学前馈和保持原物理单位的阻抗 wrench。
  const math::Vector6d dynamics_feedforward_wrench =
      task_inertia * (target_acceleration - output.jacobian_dot_q_dot);
  const math::Vector6d impedance_wrench =
      input.parameters.stiffness * output.error +
      input.parameters.damping * output.error_dot;
  const math::Vector6d task_wrench =
      dynamics_feedforward_wrench + impedance_wrench +
      input.parameters.wrench_feedforward_scale * input.desired_external_wrench;
  output.tau_task = input.model.jacobian.transpose() * task_wrench;

  // 6. 在零空间中加入 nominal 关节姿态保持，不改变一阶任务力矩方向。
  // 关节姿态误差和阻尼项。
  const math::Vector7d posture_error = input.q_nominal - input.model.q;
  const math::Vector7d velocity_error = -input.model.dq;
  const math::Vector7d tau_null_base =
      input.parameters.nullspace_stiffness * posture_error +
      input.parameters.nullspace_damping * velocity_error;
  output.tau_null = null_projector * tau_null_base;

  // 7. 叠加 Franka 模型 Coriolis 补偿，输出最终 torque command。
  output.torque = output.tau_task + input.model.coriolis + output.tau_null;
  return true;
}

} // namespace space_assembly_control
