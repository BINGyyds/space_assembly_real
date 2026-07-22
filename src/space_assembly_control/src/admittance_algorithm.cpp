#include "space_assembly_control/admittance_algorithm.h"

#include <algorithm>
#include <cmath>

#include <Eigen/Cholesky>
#include <space_assembly_common/geometry.h>

namespace space_assembly_control {
namespace {

namespace lie = space_assembly_common::lie_group;

bool diagonalNonnegative(const math::Matrix6d &matrix,
                         bool strictly_positive) noexcept {
  const math::Matrix6d diagonal = matrix.diagonal().asDiagonal();
  if (!matrix.allFinite() || !matrix.isApprox(diagonal, 1.0e-12)) {
    return false;
  }
  return strictly_positive ? (matrix.diagonal().array() > 0.0).all()
                           : (matrix.diagonal().array() >= 0.0).all();
}

bool positiveVector(const math::Vector6d &value,
                    bool strictly_positive) noexcept {
  if (!value.allFinite()) {
    return false;
  }
  return strictly_positive ? (value.array() > 0.0).all()
                           : (value.array() >= 0.0).all();
}

bool selectedDynamicsPositive(
    const AdmittanceAlgorithmConfig &config) noexcept {
  for (Eigen::Index index = 0; index < config.select.size(); ++index) {
    if (config.select[index] > 0.0 &&
        (!(config.virtual_inertia(index, index) > 0.0) ||
         !(config.damping(index, index) > 0.0) ||
         !(config.stiffness(index, index) > 0.0))) {
      return false;
    }
  }
  return true;
}

bool isConfigValid(const AdmittanceAlgorithmConfig &config) noexcept {
  const bool known_type =
      config.type == AdmittanceAlgorithmType::kDecoupled ||
      config.type == AdmittanceAlgorithmType::kSe3;
  return known_type && diagonalNonnegative(config.virtual_inertia, true) &&
         diagonalNonnegative(config.damping, false) &&
         diagonalNonnegative(config.stiffness, false) &&
         config.select.allFinite() && (config.select.array() >= 0.0).all() &&
         (config.select.array() <= 1.0).all() &&
         config.wrench_sign.allFinite() &&
         config.wrench_reference.allFinite() &&
         positiveVector(config.wrench_deadzone, false) &&
         std::isfinite(config.wrench_loss_decay_time_constant) &&
         config.wrench_loss_decay_time_constant > 0.0 &&
         std::isfinite(config.integration_max_step) &&
         config.integration_max_step > 0.0 &&
         std::isfinite(config.freeze_period) &&
         config.freeze_period >= config.integration_max_step &&
         selectedDynamicsPositive(config);
}

bool solvePositiveDefinite(const math::Matrix6d &matrix,
                           const math::Vector6d &rhs,
                           math::Vector6d *solution) noexcept {
  if (solution == nullptr || !matrix.allFinite() || !rhs.allFinite()) {
    return false;
  }
  Eigen::LDLT<math::Matrix6d> decomposition(matrix);
  if (decomposition.info() != Eigen::Success ||
      (decomposition.vectorD().array() <= 0.0).any()) {
    return false;
  }
  *solution = decomposition.solve(rhs);
  if (decomposition.info() != Eigen::Success || !solution->allFinite()) {
    return false;
  }
  const double residual = (matrix * (*solution) - rhs).norm();
  return std::isfinite(residual) &&
         residual <= 1.0e-8 * std::max(1.0, rhs.norm());
}

double deadzone(double value, double width) noexcept {
  if (std::abs(value) <= width) {
    return 0.0;
  }
  return value - std::copysign(width, value);
}

Eigen::Matrix4d rigidInverse(const Eigen::Matrix4d &transform) noexcept {
  Eigen::Matrix4d inverse = Eigen::Matrix4d::Identity();
  const Eigen::Matrix3d rotation = transform.block<3, 3>(0, 0);
  inverse.block<3, 3>(0, 0) = rotation.transpose();
  inverse.block<3, 1>(0, 3) =
      -rotation.transpose() * transform.block<3, 1>(0, 3);
  return inverse;
}

bool buildOutput(const AdmittanceAlgorithmConfig &config,
                 const AdmittanceInput &input,
                 const math::Vector6d &lambda_delta,
                 const math::Vector6d &lambda_delta_dot,
                 AdmittanceOutput *output) noexcept {
  Eigen::Matrix4d transform_reference_compliant = Eigen::Matrix4d::Identity();
  math::Vector6d relative_body_twist = math::Vector6d::Zero();

  if (config.type == AdmittanceAlgorithmType::kDecoupled) {
    // 传统解耦式导纳分别重建平移和旋转，不引入 SE(3) 平移-转动耦合。
    const Eigen::Vector3d rotation_vector = lambda_delta.tail<3>();
    const Eigen::Matrix3d rotation = lie::expRotation(rotation_vector);
    transform_reference_compliant.block<3, 3>(0, 0) = rotation;
    transform_reference_compliant.block<3, 1>(0, 3) = lambda_delta.head<3>();
    relative_body_twist.head<3>() =
        rotation.transpose() * lambda_delta_dot.head<3>();
    relative_body_twist.tail<3>() =
        lie::dexpRotation(-rotation_vector) * lambda_delta_dot.tail<3>();
  } else {
    // SE(3) 导纳使用群指数和右平凡化速度重建虚拟 TCP。
    transform_reference_compliant = lie::expTransform(lambda_delta);
    relative_body_twist = lie::dexpTransform(-lambda_delta) * lambda_delta_dot;
  }

  output->transform_base_compliant_attachment =
      input.transform_base_reference_attachment * transform_reference_compliant;
  output->compliant_body_twist =
      lie::adjoint(rigidInverse(transform_reference_compliant)) *
          input.reference_body_twist +
      relative_body_twist;
  return output->transform_base_compliant_attachment.allFinite() &&
         output->compliant_body_twist.allFinite();
}

} // namespace

AdmittanceAlgorithm::AdmittanceAlgorithm(
    const AdmittanceAlgorithmConfig &config) noexcept
    : config_(config), config_valid_(isConfigValid(config_)) {}

bool AdmittanceAlgorithm::valid() const noexcept { return config_valid_; }

AdmittanceAlgorithmType AdmittanceAlgorithm::type() const noexcept {
  return config_.type;
}

void AdmittanceAlgorithm::reset() noexcept {
  lambda_delta_.setZero();
  lambda_delta_dot_.setZero();
  last_applied_wrench_.setZero();
}

bool AdmittanceAlgorithm::update(const AdmittanceInput &input,
                                 AdmittanceOutput *output) noexcept {
  // 1. 先拒绝非法输入。后续全部在局部候选状态上计算，失败时不污染成员状态。
  if (output == nullptr || !config_valid_ ||
      !input.transform_base_reference_attachment.allFinite() ||
      !input.reference_body_twist.allFinite() ||
      !input.measured_wrench_reference_frame.allFinite() ||
      !std::isfinite(input.dt)) {
    return false;
  }

  // 2. 生成导纳方程使用的 wrench：符号/参考值 -> 轴选择 -> 死区。
  // wrench 无效时目标明确置零，后续从上一次输入平滑衰减而不是突变。
  math::Vector6d processed_wrench = math::Vector6d::Zero();
  if (input.wrench_valid) {
    processed_wrench = config_.wrench_sign.cwiseProduct(
                           input.measured_wrench_reference_frame) -
                       config_.wrench_reference;
  }
  for (Eigen::Index index = 0; index < processed_wrench.size(); ++index) {
    processed_wrench[index] =
        config_.select[index] *
        deadzone(processed_wrench[index], config_.wrench_deadzone[index]);
  }

  // 3. 有效 wrench 直接进入动力学。输入失效时才从上一输入平滑衰减到零；
  //    只有合法控制周期才推进衰减和动力学，异常周期保持上一状态。
  const bool integrate = input.dt > 0.0 && input.dt <= config_.freeze_period;
  math::Vector6d applied_wrench = processed_wrench;
  if (integrate && !input.wrench_valid) {
    const double decay = std::exp(
        -input.dt / config_.wrench_loss_decay_time_constant);
    applied_wrench = decay * last_applied_wrench_;
  }

  math::Vector6d candidate_lambda_delta = lambda_delta_;
  math::Vector6d candidate_lambda_delta_dot = lambda_delta_dot_;
  math::Vector6d candidate_acceleration = math::Vector6d::Zero();
  AdmittanceOutput candidate_output;
  if (!integrate) {
    if (!buildOutput(config_, input, candidate_lambda_delta,
                     candidate_lambda_delta_dot, &candidate_output)) {
      return false;
    }
    *output = candidate_output;
    return true;
  }

  // 4. 将异常偏大的合法周期拆成固定上限的子步，按半隐式 Euler 积分：
  //    dot(lambda_delta)[k+1] = dot(lambda_delta)[k] + a[k] * h
  //    lambda_delta[k+1] = lambda_delta[k]
  //                              + dot(lambda_delta)[k+1] * h
  const int substeps = std::max(
      1, static_cast<int>(std::ceil(input.dt / config_.integration_max_step)));
  const double integration_step = input.dt / static_cast<double>(substeps);
  for (int step = 0; step < substeps; ++step) {
    math::Matrix6d effective_inertia = config_.virtual_inertia;
    math::Matrix6d effective_damping = config_.damping;
    math::Vector6d generalized_wrench = applied_wrench;

    if (config_.type == AdmittanceAlgorithmType::kSe3) {
      // SE(3) 模式把虚拟惯量、阻尼和 wrench 映射到指数坐标。
      const math::Matrix6d dexp = lie::dexpTransform(candidate_lambda_delta);
      const math::Matrix6d dexp_dot = lie::dexpDotTransform(
          candidate_lambda_delta, candidate_lambda_delta_dot);
      effective_inertia =
          dexp.transpose() * config_.virtual_inertia * dexp;
      effective_damping =
          dexp.transpose() *
          (config_.damping * dexp + config_.virtual_inertia * dexp_dot);
      generalized_wrench = dexp.transpose() * applied_wrench;
    }

    // M(lambda_delta) * ddot(lambda_delta)
    //   = F - D * dot(lambda_delta) - K * lambda_delta。
    const math::Vector6d dynamics_rhs =
        generalized_wrench - effective_damping * candidate_lambda_delta_dot -
        config_.stiffness * candidate_lambda_delta;
    if (config_.type == AdmittanceAlgorithmType::kDecoupled) {
      candidate_acceleration = dynamics_rhs.cwiseQuotient(
          config_.virtual_inertia.diagonal());
    } else if (!solvePositiveDefinite(effective_inertia, dynamics_rhs,
                                      &candidate_acceleration)) {
      return false;
    }

    candidate_lambda_delta_dot += integration_step * candidate_acceleration;
    candidate_lambda_delta += integration_step * candidate_lambda_delta_dot;
    if (!candidate_lambda_delta.allFinite() ||
        !candidate_lambda_delta_dot.allFinite() ||
        !candidate_acceleration.allFinite()) {
      return false;
    }
  }

  // 5. 状态可完整重建为虚拟 TCP 后，才一次性提交本周期结果。
  if (!buildOutput(config_, input, candidate_lambda_delta,
                   candidate_lambda_delta_dot, &candidate_output)) {
    return false;
  }

  lambda_delta_ = candidate_lambda_delta;
  lambda_delta_dot_ = candidate_lambda_delta_dot;
  last_applied_wrench_ = applied_wrench;
  *output = candidate_output;
  return true;
}

} // namespace space_assembly_control
