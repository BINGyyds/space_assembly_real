#include "space_assembly_control/admittance_algorithm.h"

#include <algorithm>
#include <cmath>

#include <Eigen/Cholesky>
#include <space_assembly_common/geometry.h>

namespace space_assembly_control {
namespace {

namespace lie = space_assembly_common::lie_group;

constexpr double kTwoPi = 6.28318530717958647692;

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
         std::isfinite(config.wrench_filter_cutoff_hz) &&
         config.wrench_filter_cutoff_hz > 0.0 &&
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
                 const math::Vector6d &displacement,
                 const math::Vector6d &velocity,
                 AdmittanceOutput *output) noexcept {
  Eigen::Matrix4d offset = Eigen::Matrix4d::Identity();
  math::Vector6d relative_body_twist = math::Vector6d::Zero();

  if (config.type == AdmittanceAlgorithmType::kDecoupled) {
    // 传统解耦式导纳分别重建平移和旋转，不引入 SE(3) 平移-转动耦合。
    const Eigen::Vector3d rotation_vector = displacement.tail<3>();
    const Eigen::Matrix3d rotation = lie::expRotation(rotation_vector);
    offset.block<3, 3>(0, 0) = rotation;
    offset.block<3, 1>(0, 3) = displacement.head<3>();
    relative_body_twist.head<3>() =
        rotation.transpose() * velocity.head<3>();
    relative_body_twist.tail<3>() =
        lie::dexpRotation(-rotation_vector) * velocity.tail<3>();
  } else {
    // SE(3) 导纳使用群指数和右平凡化速度重建虚拟 TCP。
    offset = lie::expTransform(displacement);
    relative_body_twist = lie::dexpTransform(-displacement) * velocity;
  }

  output->admitted_transform = input.nominal_transform * offset;
  output->admitted_body_twist =
      lie::adjoint(rigidInverse(offset)) * input.nominal_body_twist +
      relative_body_twist;
  return output->admitted_transform.allFinite() &&
         output->admitted_body_twist.allFinite();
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
  displacement_.setZero();
  velocity_.setZero();
  filtered_wrench_.setZero();
}

bool AdmittanceAlgorithm::update(const AdmittanceInput &input,
                                 AdmittanceOutput *output) noexcept {
  // 1. 先拒绝非法输入。后续全部在局部候选状态上计算，失败时不污染成员状态。
  if (output == nullptr || !config_valid_ ||
      !input.nominal_transform.allFinite() ||
      !input.nominal_body_twist.allFinite() ||
      !input.measured_wrench_nominal_frame.allFinite() ||
      !std::isfinite(input.dt)) {
    return false;
  }

  // 2. 生成导纳方程使用的 wrench：符号/参考值 -> 轴选择 -> 死区。
  // wrench 无效时目标明确置零，使已滤波 wrench 平滑衰减而不是突变。
  math::Vector6d processed_wrench = math::Vector6d::Zero();
  if (input.wrench_valid) {
    processed_wrench =
        config_.wrench_sign.cwiseProduct(
            input.measured_wrench_nominal_frame) -
        config_.wrench_reference;
  }
  for (Eigen::Index index = 0; index < processed_wrench.size(); ++index) {
    processed_wrench[index] =
        config_.select[index] *
        deadzone(processed_wrench[index], config_.wrench_deadzone[index]);
  }

  // 3. 只有合法控制周期才推进低通和动力学；超时周期保持上一状态。
  const bool integrate = input.dt > 0.0 && input.dt <= config_.freeze_period;
  math::Vector6d applied_wrench = processed_wrench;
  if (integrate) {
    const double alpha =
        1.0 - std::exp(-kTwoPi * config_.wrench_filter_cutoff_hz * input.dt);
    applied_wrench =
        filtered_wrench_ + alpha * (processed_wrench - filtered_wrench_);
  }

  math::Vector6d candidate_displacement = displacement_;
  math::Vector6d candidate_velocity = velocity_;
  math::Vector6d candidate_acceleration = math::Vector6d::Zero();
  AdmittanceOutput candidate_output;
  if (!integrate) {
    if (!buildOutput(config_, input, candidate_displacement,
                     candidate_velocity, &candidate_output)) {
      return false;
    }
    *output = candidate_output;
    return true;
  }

  // 4. 将异常偏大的合法周期拆成固定上限的子步，按半隐式 Euler 积分：
  //    v[k+1] = v[k] + a[k] * h
  //    x[k+1] = x[k] + v[k+1] * h
  const int substeps = std::max(
      1, static_cast<int>(std::ceil(input.dt / config_.integration_max_step)));
  const double integration_step = input.dt / static_cast<double>(substeps);
  for (int step = 0; step < substeps; ++step) {
    math::Matrix6d effective_inertia = config_.virtual_inertia;
    math::Matrix6d effective_damping = config_.damping;
    math::Vector6d generalized_wrench = applied_wrench;

    if (config_.type == AdmittanceAlgorithmType::kSe3) {
      // SE(3) 模式把虚拟惯量、阻尼和 wrench 映射到指数坐标。
      const math::Matrix6d dexp =
          lie::dexpTransform(candidate_displacement);
      const math::Matrix6d dexp_dot =
          lie::dexpDotTransform(candidate_displacement, candidate_velocity);
      effective_inertia =
          dexp.transpose() * config_.virtual_inertia * dexp;
      effective_damping =
          dexp.transpose() *
          (config_.damping * dexp + config_.virtual_inertia * dexp_dot);
      generalized_wrench = dexp.transpose() * applied_wrench;
    }

    // M(x) * a = F(x) - D(x,v) * v - K * x。
    const math::Vector6d dynamics_rhs =
        generalized_wrench - effective_damping * candidate_velocity -
        config_.stiffness * candidate_displacement;
    if (config_.type == AdmittanceAlgorithmType::kDecoupled) {
      candidate_acceleration = dynamics_rhs.cwiseQuotient(
          config_.virtual_inertia.diagonal());
    } else if (!solvePositiveDefinite(effective_inertia, dynamics_rhs,
                                      &candidate_acceleration)) {
      return false;
    }

    candidate_velocity += integration_step * candidate_acceleration;
    candidate_displacement += integration_step * candidate_velocity;
    if (!candidate_displacement.allFinite() ||
        !candidate_velocity.allFinite() ||
        !candidate_acceleration.allFinite()) {
      return false;
    }
  }

  // 5. 状态可完整重建为虚拟 TCP 后，才一次性提交本周期结果。
  if (!buildOutput(config_, input, candidate_displacement,
                   candidate_velocity, &candidate_output)) {
    return false;
  }

  displacement_ = candidate_displacement;
  velocity_ = candidate_velocity;
  filtered_wrench_ = applied_wrench;
  *output = candidate_output;
  return true;
}

} // namespace space_assembly_control
