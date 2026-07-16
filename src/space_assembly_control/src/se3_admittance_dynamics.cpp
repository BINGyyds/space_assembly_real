#include "space_assembly_control/se3_admittance_dynamics.h"

#include <algorithm>
#include <cmath>

#include <Eigen/Cholesky>

#include "space_assembly_common/geometry.h"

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

bool vectorNonnegative(const math::Vector6d &value,
                       bool strictly_positive) noexcept {
  if (!value.allFinite()) {
    return false;
  }
  return strictly_positive ? (value.array() > 0.0).all()
                           : (value.array() >= 0.0).all();
}

bool configValid(const AdmittanceDynamicsConfig &config) noexcept {
  return diagonalNonnegative(config.virtual_inertia, true) &&
         diagonalNonnegative(config.damping, false) &&
         diagonalNonnegative(config.stiffness, false) &&
         config.select.allFinite() && (config.select.array() >= 0.0).all() &&
         (config.select.array() <= 1.0).all() &&
         config.wrench_sign.allFinite() &&
         config.wrench_reference.allFinite() &&
         vectorNonnegative(config.wrench_deadzone, false) &&
         vectorNonnegative(config.wrench_limit, true) &&
         vectorNonnegative(config.position_limit, true) &&
         vectorNonnegative(config.velocity_limit, true) &&
         vectorNonnegative(config.acceleration_limit, true) &&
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
                           const math::Vector6d &limit,
                           bool *saturated) noexcept {
  math::Vector6d output = value;
  for (Eigen::Index index = 0; index < output.size(); ++index) {
    const double clamped =
        std::clamp(output[index], -limit[index], limit[index]);
    if (saturated != nullptr && clamped != output[index]) {
      *saturated = true;
    }
    output[index] = clamped;
  }
  return output;
}

bool outputFromState(const AdmittanceDynamicsInput &input,
                     const math::Vector6d &lambda,
                     const math::Vector6d &lambda_dot,
                     AdmittanceDynamicsOutput *output) noexcept {
  const Eigen::Matrix4d offset = lie::expTransform(lambda);
  output->admitted_transform = input.nominal_transform * offset;
  output->admitted_body_twist =
      lie::adjoint(offset.inverse()) * input.nominal_body_twist +
      lie::dexpTransform(-lambda) * lambda_dot;
  return output->admitted_transform.allFinite() &&
         output->admitted_body_twist.allFinite();
}

} // namespace

Se3AdmittanceDynamics::Se3AdmittanceDynamics(
    const AdmittanceDynamicsConfig &config) noexcept
    : config_(config), config_valid_(configValid(config_)) {}

bool Se3AdmittanceDynamics::valid() const noexcept { return config_valid_; }

void Se3AdmittanceDynamics::reset() noexcept {
  lambda_.setZero();
  lambda_dot_.setZero();
  lambda_ddot_.setZero();
}

bool Se3AdmittanceDynamics::rebase(
    const Eigen::Matrix4d &new_nominal_transform,
    const math::Vector6d &new_nominal_body_twist,
    const Eigen::Matrix4d &old_admitted_transform,
    const math::Vector6d &old_admitted_body_twist) noexcept {
  if (!config_valid_ || !new_nominal_transform.allFinite() ||
      !new_nominal_body_twist.allFinite() ||
      !old_admitted_transform.allFinite() ||
      !old_admitted_body_twist.allFinite()) {
    return false;
  }

  math::Vector6d next_lambda = lie::logTransform(
      new_nominal_transform.inverse() * old_admitted_transform);
  bool saturated = false;
  next_lambda = clampVector(next_lambda, config_.position_limit, &saturated);
  const Eigen::Matrix4d offset = lie::expTransform(next_lambda);
  const math::Vector6d relative_body_twist =
      old_admitted_body_twist -
      lie::adjoint(offset.inverse()) * new_nominal_body_twist;
  math::Vector6d next_lambda_dot =
      lie::dexpInvTransform(-next_lambda) * relative_body_twist;
  next_lambda_dot =
      clampVector(next_lambda_dot, config_.velocity_limit, nullptr);
  if (!next_lambda.allFinite() || !next_lambda_dot.allFinite()) {
    return false;
  }
  lambda_ = next_lambda;
  lambda_dot_ = next_lambda_dot;
  lambda_ddot_.setZero();
  return true;
}

bool Se3AdmittanceDynamics::update(const AdmittanceDynamicsInput &input,
                                   AdmittanceDynamicsOutput *output) noexcept {
  if (output == nullptr || !config_valid_ ||
      !input.nominal_transform.allFinite() ||
      !input.nominal_body_twist.allFinite() ||
      !input.measured_wrench_desired_frame.allFinite() ||
      !input.trajectory_wrench_reference_desired_frame.allFinite() ||
      !std::isfinite(input.wrench_scale) || input.wrench_scale < 0.0 ||
      input.wrench_scale > 1.0 || !std::isfinite(input.dt)) {
    return false;
  }

  AdmittanceDynamicsOutput candidate;
  math::Vector6d wrench =
      input.wrench_scale *
      (config_.wrench_sign.cwiseProduct(input.measured_wrench_desired_frame) -
       config_.wrench_reference -
       input.trajectory_wrench_reference_desired_frame);
  for (Eigen::Index index = 0; index < wrench.size(); ++index) {
    wrench[index] = config_.select[index] *
                    deadzone(wrench[index], config_.wrench_deadzone[index]);
  }
  wrench =
      clampVector(wrench, config_.wrench_limit, &candidate.wrench_saturated);
  candidate.processed_wrench = wrench;

  math::Vector6d next_lambda = lambda_;
  math::Vector6d next_lambda_dot = lambda_dot_;
  math::Vector6d next_lambda_ddot = lambda_ddot_;
  if (!input.integrate || input.dt <= 0.0 || input.dt > config_.freeze_period) {
    candidate.period_frozen =
        input.dt <= 0.0 || input.dt > config_.freeze_period;
    candidate.lambda = next_lambda;
    candidate.lambda_dot = next_lambda_dot;
    candidate.lambda_ddot = next_lambda_ddot;
    if (!outputFromState(input, next_lambda, next_lambda_dot, &candidate)) {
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
    if (config_.mode == AdmittanceMode::kCommutative) {
      const math::Matrix6d dexp = lie::dexpTransform(next_lambda);
      const math::Matrix6d dexp_dot =
          lie::dexpDotTransform(next_lambda, next_lambda_dot);
      inertia = dexp.transpose() * config_.virtual_inertia * dexp;
      damping = dexp.transpose() *
                (config_.damping * dexp + config_.virtual_inertia * dexp_dot);
      generalized_wrench = dexp.transpose() * wrench;
    }

    const math::Vector6d rhs = generalized_wrench - damping * next_lambda_dot -
                               config_.stiffness * next_lambda;
    if (!solvePositiveDefinite(inertia, rhs, &next_lambda_ddot)) {
      return false;
    }
    next_lambda_ddot = clampVector(next_lambda_ddot, config_.acceleration_limit,
                                   &candidate.acceleration_saturated);
    next_lambda_dot += substep * next_lambda_ddot;
    next_lambda_dot = clampVector(next_lambda_dot, config_.velocity_limit,
                                  &candidate.velocity_saturated);
    next_lambda += substep * next_lambda_dot;
    for (Eigen::Index index = 0; index < next_lambda.size(); ++index) {
      const double clamped =
          std::clamp(next_lambda[index], -config_.position_limit[index],
                     config_.position_limit[index]);
      if (clamped != next_lambda[index]) {
        candidate.position_saturated = true;
        next_lambda[index] = clamped;
        if ((clamped >= config_.position_limit[index] &&
             next_lambda_dot[index] > 0.0) ||
            (clamped <= -config_.position_limit[index] &&
             next_lambda_dot[index] < 0.0)) {
          next_lambda_dot[index] = 0.0;
        }
      }
    }
    if (!next_lambda.allFinite() || !next_lambda_dot.allFinite() ||
        !next_lambda_ddot.allFinite()) {
      return false;
    }
  }

  candidate.lambda = next_lambda;
  candidate.lambda_dot = next_lambda_dot;
  candidate.lambda_ddot = next_lambda_ddot;
  if (!outputFromState(input, next_lambda, next_lambda_dot, &candidate)) {
    return false;
  }
  lambda_ = next_lambda;
  lambda_dot_ = next_lambda_dot;
  lambda_ddot_ = next_lambda_ddot;
  *output = candidate;
  return true;
}

} // namespace space_assembly_control
