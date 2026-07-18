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

bool configValid(const AdmittanceAlgorithmConfig &config) noexcept {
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
         positiveVector(config.wrench_limit, true) &&
         std::isfinite(config.wrench_filter_cutoff_hz) &&
         config.wrench_filter_cutoff_hz > 0.0 &&
         positiveVector(config.position_limit, true) &&
         positiveVector(config.velocity_limit, true) &&
         positiveVector(config.acceleration_limit, true) &&
         std::isfinite(config.integration_max_step) &&
         config.integration_max_step > 0.0 &&
         std::isfinite(config.freeze_period) &&
         config.freeze_period >= config.integration_max_step;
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

math::Vector6d clampVector(const math::Vector6d &value,
                           const math::Vector6d &limit) noexcept {
  math::Vector6d output = value;
  for (Eigen::Index index = 0; index < output.size(); ++index) {
    output[index] = std::clamp(output[index], -limit[index], limit[index]);
  }
  return output;
}

bool outputFromState(const AdmittanceAlgorithmConfig &config,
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
  output->admitted_body_twist = relative_body_twist;
  return output->admitted_transform.allFinite() &&
         output->admitted_body_twist.allFinite();
}

} // namespace

AdmittanceAlgorithm::AdmittanceAlgorithm(
    const AdmittanceAlgorithmConfig &config) noexcept
    : config_(config), config_valid_(configValid(config_)) {}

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
  if (output == nullptr || !config_valid_ ||
      !input.nominal_transform.allFinite() ||
      !input.measured_wrench_nominal_frame.allFinite() ||
      !std::isfinite(input.dt)) {
    return false;
  }

  AdmittanceOutput candidate;
  math::Vector6d wrench_target = math::Vector6d::Zero();
  if (input.wrench_valid) {
    wrench_target =
        config_.wrench_sign.cwiseProduct(
            input.measured_wrench_nominal_frame) -
        config_.wrench_reference;
  }
  for (Eigen::Index index = 0; index < wrench_target.size(); ++index) {
    wrench_target[index] =
        config_.select[index] *
        deadzone(wrench_target[index], config_.wrench_deadzone[index]);
  }
  wrench_target = clampVector(wrench_target, config_.wrench_limit);

  math::Vector6d wrench = wrench_target;
  if (input.dt > 0.0 && input.dt <= config_.freeze_period) {
    const double alpha =
        1.0 - std::exp(-kTwoPi * config_.wrench_filter_cutoff_hz * input.dt);
    wrench = filtered_wrench_ + alpha * (wrench_target - filtered_wrench_);
  }
  math::Vector6d next_displacement = displacement_;
  math::Vector6d next_velocity = velocity_;
  math::Vector6d next_acceleration = math::Vector6d::Zero();
  if (input.dt <= 0.0 || input.dt > config_.freeze_period) {
    if (!outputFromState(config_, input, next_displacement, next_velocity,
                         &candidate)) {
      return false;
    }
    *output = candidate;
    return true;
  }

  const int substeps = std::max(
      1, static_cast<int>(std::ceil(input.dt / config_.integration_max_step)));
  const double substep = input.dt / static_cast<double>(substeps);
  for (int step = 0; step < substeps; ++step) {
    math::Matrix6d inertia = config_.virtual_inertia;
    math::Matrix6d damping = config_.damping;
    math::Vector6d generalized_wrench = wrench;

    if (config_.type == AdmittanceAlgorithmType::kSe3) {
      const math::Matrix6d dexp = lie::dexpTransform(next_displacement);
      const math::Matrix6d dexp_dot =
          lie::dexpDotTransform(next_displacement, next_velocity);
      inertia = dexp.transpose() * config_.virtual_inertia * dexp;
      damping = dexp.transpose() *
                (config_.damping * dexp +
                 config_.virtual_inertia * dexp_dot);
      generalized_wrench = dexp.transpose() * wrench;
    }

    const math::Vector6d rhs = generalized_wrench - damping * next_velocity -
                               config_.stiffness * next_displacement;
    if (config_.type == AdmittanceAlgorithmType::kDecoupled) {
      next_acceleration =
          rhs.cwiseQuotient(config_.virtual_inertia.diagonal());
    } else if (!solvePositiveDefinite(inertia, rhs, &next_acceleration)) {
      return false;
    }

    next_acceleration =
        clampVector(next_acceleration, config_.acceleration_limit);
    next_velocity += substep * next_acceleration;
    next_velocity = clampVector(next_velocity, config_.velocity_limit);
    next_displacement += substep * next_velocity;
    for (Eigen::Index index = 0; index < next_displacement.size(); ++index) {
      const double clamped =
          std::clamp(next_displacement[index], -config_.position_limit[index],
                     config_.position_limit[index]);
      if (clamped != next_displacement[index]) {
        next_displacement[index] = clamped;
        if ((clamped >= config_.position_limit[index] &&
             next_velocity[index] > 0.0) ||
            (clamped <= -config_.position_limit[index] &&
             next_velocity[index] < 0.0)) {
          next_velocity[index] = 0.0;
        }
      }
    }
    if (!next_displacement.allFinite() || !next_velocity.allFinite() ||
        !next_acceleration.allFinite()) {
      return false;
    }
  }

  if (!outputFromState(config_, input, next_displacement, next_velocity,
                       &candidate)) {
    return false;
  }

  displacement_ = next_displacement;
  velocity_ = next_velocity;
  filtered_wrench_ = wrench;
  *output = candidate;
  return true;
}

} // namespace space_assembly_control
