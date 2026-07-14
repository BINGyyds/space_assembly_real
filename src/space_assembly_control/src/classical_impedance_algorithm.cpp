#include "space_assembly_control/classical_impedance_algorithm.h"

#include <algorithm>
#include <cmath>

#include <space_assembly_common/geometry.h>

namespace space_assembly_control {

namespace lie = space_assembly_common::lie_group;
namespace transformations = space_assembly_common::transformations;
namespace solver_checks = fixed_size_solver_checks;

namespace {

constexpr double kMaximumControlPeriod = 0.005;

bool configValid(const ClassicalAlgorithmConfig &config) noexcept {
  return std::isfinite(config.nullspace.stiffness) &&
         config.nullspace.stiffness >= 0.0 &&
         std::isfinite(config.nullspace.damping) &&
         config.nullspace.damping >= 0.0 &&
         std::isfinite(config.pseudoinverse_damping) &&
         config.pseudoinverse_damping >= 0.0 &&
         std::isfinite(config.jacobian_dot_cutoff_hz) &&
         config.jacobian_dot_cutoff_hz >= 0.0;
}

bool inputAllFinite(const ImpedanceInput &input) noexcept {
  return math::allFinite(input.model) && input.desired_transform.allFinite() &&
         input.desired_body_twist.allFinite() &&
         input.desired_body_acceleration.allFinite() &&
         input.native_stiffness.allFinite() &&
         input.native_damping.allFinite() &&
         input.native_feedforward_wrench.allFinite() &&
         input.q_nominal.allFinite() && std::isfinite(input.dt);
}

bool outputAllFinite(const ImpedanceOutput &output) noexcept {
  return output.torque.allFinite() && output.error.allFinite() &&
         output.error_dot.allFinite() && output.task_torque.allFinite() &&
         output.nullspace_torque.allFinite() &&
         output.jacobian_dot_q_dot.allFinite();
}

} // namespace

ClassicalImpedanceAlgorithm::ClassicalImpedanceAlgorithm(
    const ClassicalAlgorithmConfig &config) noexcept
    : config_(config), config_valid_(configValid(config_)) {}

ControllerType ClassicalImpedanceAlgorithm::type() const noexcept {
  return ControllerType::kClassicalImpedance;
}

void ClassicalImpedanceAlgorithm::reset() noexcept {
  state_.previous_jacobian.setZero();
  state_.filtered_jacobian_dot.setZero();
  state_.has_previous_jacobian = false;
}

bool ClassicalImpedanceAlgorithm::update(const ImpedanceInput &input,
                                         ImpedanceOutput *output) noexcept {
  if (output == nullptr || !config_valid_ || !inputAllFinite(input) ||
      input.dt <= 0.0 || input.dt > kMaximumControlPeriod) {
    return false;
  }

  ImpedanceOutput candidate;

  // 1. 读取当前 TCP 状态与期望 TCP 状态。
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
  if (!target_twist.allFinite() || !target_acceleration.allFinite()) {
    return false;
  }

  // 2. 对 world geometric Jacobian 的时间导数做低通滤波。
  math::Matrix6x7d next_filtered_jacobian_dot = math::Matrix6x7d::Zero();
  math::Matrix6x7d jacobian_dot = math::Matrix6x7d::Zero();
  if (state_.has_previous_jacobian && input.dt > 1.0e-9) {
    const math::Matrix6x7d raw_jacobian_dot =
        (input.model.jacobian - state_.previous_jacobian) / input.dt;
    if (!raw_jacobian_dot.allFinite()) {
      return false;
    }
    if (config_.jacobian_dot_cutoff_hz > 0.0) {
      constexpr double kTwoPi = 6.28318530717958647692;
      const double alpha = std::clamp(
          1.0 - std::exp(-kTwoPi * config_.jacobian_dot_cutoff_hz * input.dt),
          0.0, 1.0);
      next_filtered_jacobian_dot =
          alpha * raw_jacobian_dot +
          (1.0 - alpha) * state_.filtered_jacobian_dot;
      jacobian_dot = next_filtered_jacobian_dot;
    }
  }
  if (!jacobian_dot.allFinite() || !next_filtered_jacobian_dot.allFinite()) {
    return false;
  }
  candidate.jacobian_dot_q_dot = jacobian_dot * input.model.dq;

  // 3. 位置误差，表达在 base/world frame。
  candidate.error.head<3>() = target_position - position;

  // 4. 姿态误差 so(3)，表达在 base/world frame。
  candidate.error.tail<3>() =
      lie::logRotation(target_rotation * rotation.transpose());

  // 5. 速度误差，采用期望减当前的 world geometric twist。
  candidate.error_dot = target_twist - current_twist;
  if (!candidate.error.allFinite() || !candidate.error_dot.allFinite() ||
      !candidate.jacobian_dot_q_dot.allFinite()) {
    return false;
  }

  // 6. 计算真实操作空间惯量和质量加权伪逆。
  const math::Matrix7d mass =
      0.5 * (input.model.mass + input.model.mass.transpose());
  const math::Matrix7d joint_identity = math::Matrix7d::Identity();
  math::Matrix7d mass_inverse;
  if (!solver_checks::solvePositiveDefinite(mass, joint_identity,
                                            &mass_inverse)) {
    return false;
  }
  const math::Matrix6d task_inertia_inverse =
      input.model.jacobian * mass_inverse * input.model.jacobian.transpose() +
      config_.pseudoinverse_damping * math::Matrix6d::Identity();
  const math::Matrix6d task_identity = math::Matrix6d::Identity();
  math::Matrix6d task_inertia;
  if (!task_inertia_inverse.allFinite() ||
      !solver_checks::solvePositiveDefinite(task_inertia_inverse,
                                            task_identity, &task_inertia)) {
    return false;
  }
  const math::Matrix7x6d pseudo_inverse =
      mass_inverse * input.model.jacobian.transpose() * task_inertia;
  const math::Matrix7d null_projector =
      math::Matrix7d::Identity() -
      input.model.jacobian.transpose() * pseudo_inverse.transpose();
  if (!pseudo_inverse.allFinite() || !null_projector.allFinite()) {
    return false;
  }

  // 7. 计算期望加速度与 Jdot*qdot 对应的动力学前馈 wrench。
  const math::Vector6d dynamics_feedforward_wrench =
      task_inertia * (target_acceleration - candidate.jacobian_dot_q_dot);

  // 8. 计算保持物理单位的任务空间阻抗 wrench。
  const math::Vector6d impedance_wrench =
      input.native_stiffness * candidate.error +
      input.native_damping * candidate.error_dot;
  const math::Vector6d task_wrench =
      dynamics_feedforward_wrench + impedance_wrench +
      input.native_feedforward_wrench;

  // 9. 通过 Jacobian 转置映射得到任务关节力矩。
  candidate.task_torque = input.model.jacobian.transpose() * task_wrench;

  // 10. 在动力学零空间中保持名义关节姿态。
  const math::Vector7d posture_error = input.q_nominal - input.model.q;
  const math::Vector7d velocity_error = -input.model.dq;
  const math::Vector7d nullspace_torque_base =
      config_.nullspace.stiffness * posture_error +
      config_.nullspace.damping * velocity_error;
  candidate.nullspace_torque = null_projector * nullspace_torque_base;

  // 11. 叠加任务、零空间和科氏力矩，得到最终控制力矩。
  candidate.torque = candidate.task_torque + candidate.nullspace_torque +
                     input.model.coriolis;
  if (!dynamics_feedforward_wrench.allFinite() ||
      !impedance_wrench.allFinite() || !task_wrench.allFinite() ||
      !posture_error.allFinite() || !velocity_error.allFinite() ||
      !nullspace_torque_base.allFinite() || !outputAllFinite(candidate)) {
    return false;
  }

  state_.previous_jacobian = input.model.jacobian;
  state_.filtered_jacobian_dot = next_filtered_jacobian_dot;
  state_.has_previous_jacobian = true;
  *output = candidate;
  return true;
}

} // namespace space_assembly_control
