#include "space_assembly_control/se3_impedance_algorithm.h"

#include <algorithm>
#include <cmath>

#include <space_assembly_common/geometry.h>

namespace space_assembly_control {

namespace lie = space_assembly_common::lie_group;
namespace solver_checks = fixed_size_solver_checks;

namespace {

constexpr double kMaximumControlPeriod = 0.005;

bool configValid(const Se3AlgorithmConfig &config) noexcept {
  if (!config.native_apparent_inertia.allFinite() ||
      !config.native_apparent_inertia.isApprox(
          config.native_apparent_inertia.transpose(), 1.0e-12) ||
      !std::isfinite(config.nullspace.stiffness) ||
      config.nullspace.stiffness < 0.0 ||
      !std::isfinite(config.nullspace.damping) ||
      config.nullspace.damping < 0.0 ||
      !std::isfinite(config.pseudoinverse_damping) ||
      config.pseudoinverse_damping < 0.0 ||
      !std::isfinite(config.operational_space_damping) ||
      config.operational_space_damping < 0.0 ||
      !std::isfinite(config.jacobian_dot_cutoff_hz) ||
      config.jacobian_dot_cutoff_hz < 0.0) {
    return false;
  }
  const math::Matrix6d identity = math::Matrix6d::Identity();
  math::Matrix6d inverse;
  return solver_checks::solvePositiveDefinite(config.native_apparent_inertia,
                                              identity, &inverse);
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

Se3ImpedanceAlgorithm::Se3ImpedanceAlgorithm(
    const Se3AlgorithmConfig &config) noexcept
    : config_(config), config_valid_(configValid(config_)) {}

ControllerType Se3ImpedanceAlgorithm::type() const noexcept {
  return ControllerType::kSe3Impedance;
}

void Se3ImpedanceAlgorithm::reset() noexcept {
  state_.previous_body_jacobian.setZero();
  state_.filtered_body_jacobian_dot.setZero();
  state_.has_previous_body_jacobian = false;
}

bool Se3ImpedanceAlgorithm::update(const ImpedanceInput &input,
                                   ImpedanceOutput *output) noexcept {
  if (output == nullptr || !config_valid_ || !inputAllFinite(input) ||
      input.dt <= 0.0 || input.dt > kMaximumControlPeriod) {
    return false;
  }

  ImpedanceOutput candidate;

  // 1. 读取当前 body Jacobian，并对其时间导数做低通滤波。
  const math::Matrix6x7d &body_jacobian = input.model.body_jacobian;
  math::Matrix6x7d next_filtered_body_jacobian_dot =
      math::Matrix6x7d::Zero();
  math::Matrix6x7d body_jacobian_dot = math::Matrix6x7d::Zero();
  if (state_.has_previous_body_jacobian && input.dt > 1.0e-9) {
    const math::Matrix6x7d raw_body_jacobian_dot =
        (body_jacobian - state_.previous_body_jacobian) / input.dt;
    if (!raw_body_jacobian_dot.allFinite()) {
      return false;
    }
    if (config_.jacobian_dot_cutoff_hz > 0.0) {
      constexpr double kTwoPi = 6.28318530717958647692;
      const double alpha = std::clamp(
          1.0 - std::exp(-kTwoPi * config_.jacobian_dot_cutoff_hz * input.dt),
          0.0, 1.0);
      next_filtered_body_jacobian_dot =
          alpha * raw_body_jacobian_dot +
          (1.0 - alpha) * state_.filtered_body_jacobian_dot;
      body_jacobian_dot = next_filtered_body_jacobian_dot;
    }
  }
  if (!body_jacobian_dot.allFinite() ||
      !next_filtered_body_jacobian_dot.allFinite()) {
    return false;
  }

  // 2. 计算当前 TCP 到期望 TCP 的 SE(3) body error。
  const Eigen::Matrix4d current_transform_inverse =
      input.model.transform.inverse();
  const Eigen::Matrix4d error_transform =
      current_transform_inverse * input.desired_transform;
  if (!current_transform_inverse.allFinite() ||
      !error_transform.allFinite()) {
    return false;
  }
  candidate.error = lie::logTransform(error_transform);

  // 3. 计算 twist error 和李代数误差导数。
  const math::Matrix6d adjoint_error = lie::adjoint(error_transform);
  const math::Vector6d twist_error =
      adjoint_error * input.desired_body_twist - input.model.body_twist;
  const math::Matrix6d dexp_inv = lie::dexpInvTransform(candidate.error);
  candidate.error_dot = dexp_inv * twist_error;

  // 4. 计算 dexp、dexp_inv 和 dexp_dot 映射。
  const math::Matrix6d dexp = lie::dexpTransform(candidate.error);
  const math::Matrix6d dexp_dot =
      lie::dexpDotTransform(candidate.error, candidate.error_dot);
  if (!candidate.error.allFinite() || !adjoint_error.allFinite() ||
      !twist_error.allFinite() || !dexp_inv.allFinite() ||
      !candidate.error_dot.allFinite() || !dexp.allFinite() ||
      !dexp_dot.allFinite()) {
    return false;
  }

  // 5. 在误差切空间中构造惯量和阻尼项。
  const math::Matrix6d inertia_error =
      dexp.transpose() * config_.native_apparent_inertia * dexp;
  const math::Matrix6d damping_error =
      dexp.transpose() * input.native_damping * dexp +
      dexp.transpose() * config_.native_apparent_inertia * dexp_dot;
  const math::Vector6d error_acceleration_rhs =
      -damping_error * candidate.error_dot -
      input.native_stiffness * candidate.error;

  // 6. 求解满足 SE(3) 阻抗误差动力学的参考误差加速度。
  math::Vector6d error_ddot_reference;
  if (!inertia_error.allFinite() || !damping_error.allFinite() ||
      !error_acceleration_rhs.allFinite() ||
      !solver_checks::solvePositiveDefinite(
          inertia_error, error_acceleration_rhs, &error_ddot_reference)) {
    return false;
  }

  // 7. 将误差参考加速度换算为目标 body twist 加速度。
  const math::Vector6d twist_error_dot =
      dexp * error_ddot_reference + dexp_dot * candidate.error_dot;
  const math::Vector6d twist_reference_dot =
      adjoint_error * input.desired_body_acceleration - twist_error_dot +
      lie::littleAdjoint(twist_error) * input.model.body_twist;
  if (!twist_error_dot.allFinite() || !twist_reference_dot.allFinite()) {
    return false;
  }

  // 8. 计算操作空间惯量和质量加权动力学伪逆。
  const math::Matrix7d mass =
      0.5 * (input.model.mass + input.model.mass.transpose());
  const math::Matrix7d joint_identity = math::Matrix7d::Identity();
  math::Matrix7d mass_inverse;
  if (!solver_checks::solvePositiveDefinite(mass, joint_identity,
                                            &mass_inverse)) {
    return false;
  }
  const math::Matrix6d unregularized_task_inertia_inverse =
      body_jacobian * mass_inverse * body_jacobian.transpose();
  const math::Matrix6d operational_task_inertia_inverse =
      unregularized_task_inertia_inverse +
      config_.operational_space_damping * math::Matrix6d::Identity();
  const math::Matrix6d pseudoinverse_task_inertia_inverse =
      unregularized_task_inertia_inverse +
      config_.pseudoinverse_damping * math::Matrix6d::Identity();
  const math::Matrix6d task_identity = math::Matrix6d::Identity();
  math::Matrix6d operational_task_inertia;
  math::Matrix6d pseudoinverse_task_inertia;
  if (!unregularized_task_inertia_inverse.allFinite() ||
      !operational_task_inertia_inverse.allFinite() ||
      !pseudoinverse_task_inertia_inverse.allFinite() ||
      !solver_checks::solvePositiveDefinite(operational_task_inertia_inverse,
                                            task_identity,
                                            &operational_task_inertia)) {
    return false;
  }
  if (config_.pseudoinverse_damping ==
      config_.operational_space_damping) {
    pseudoinverse_task_inertia = operational_task_inertia;
  } else if (!solver_checks::solvePositiveDefinite(
                 pseudoinverse_task_inertia_inverse, task_identity,
                 &pseudoinverse_task_inertia)) {
    return false;
  }
  const math::Matrix7x6d dynamic_pseudo_inverse =
      mass_inverse * body_jacobian.transpose() * pseudoinverse_task_inertia;
  candidate.jacobian_dot_q_dot = body_jacobian_dot * input.model.dq;
  if (!dynamic_pseudo_inverse.allFinite() ||
      !candidate.jacobian_dot_q_dot.allFinite()) {
    return false;
  }

  // 9. 计算任务力矩，并叠加期望 attachment 轴适配后的前馈 wrench。
  const math::Vector7d motion_torque =
      body_jacobian.transpose() * operational_task_inertia *
      (twist_reference_dot - candidate.jacobian_dot_q_dot);
  candidate.task_torque =
      motion_torque +
      body_jacobian.transpose() * input.native_feedforward_wrench;

  // 10. 在动力学零空间中保持名义关节姿态。
  const math::Matrix7d null_projector =
      math::Matrix7d::Identity() -
      body_jacobian.transpose() * dynamic_pseudo_inverse.transpose();
  const math::Vector7d nullspace_torque_base =
      config_.nullspace.stiffness * (input.q_nominal - input.model.q) -
      config_.nullspace.damping * input.model.dq;
  candidate.nullspace_torque = null_projector * nullspace_torque_base;

  // 11. 叠加任务、零空间和科氏力矩，得到最终控制力矩。
  candidate.torque = candidate.task_torque + candidate.nullspace_torque +
                     input.model.coriolis;
  if (!motion_torque.allFinite() || !null_projector.allFinite() ||
      !nullspace_torque_base.allFinite() || !outputAllFinite(candidate)) {
    return false;
  }

  state_.previous_body_jacobian = body_jacobian;
  state_.filtered_body_jacobian_dot = next_filtered_body_jacobian_dot;
  state_.has_previous_body_jacobian = true;
  *output = candidate;
  return true;
}

} // namespace space_assembly_control
