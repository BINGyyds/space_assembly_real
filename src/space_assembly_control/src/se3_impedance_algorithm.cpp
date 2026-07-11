#include "space_assembly_control/se3_impedance_algorithm.h"

#include <algorithm>
#include <cmath>

#include <space_assembly_common/lie_group.h>

#include "space_assembly_control/fixed_size_solver_checks.h"

namespace space_assembly_control {

namespace lie = space_assembly_common::lie_group;
namespace solver_checks = fixed_size_solver_checks;

namespace {

constexpr double kMaximumControlPeriod = 0.005;

bool parametersAllFinite(const Se3ImpedanceParameters &parameters) noexcept {
  return parameters.apparent_inertia.allFinite() &&
         parameters.stiffness.allFinite() && parameters.damping.allFinite() &&
         std::isfinite(parameters.nullspace_stiffness) &&
         std::isfinite(parameters.nullspace_damping) &&
         std::isfinite(parameters.pseudoinverse_damping) &&
         std::isfinite(parameters.operational_space_damping) &&
         std::isfinite(parameters.jacobian_dot_filter_cutoff_hz) &&
         std::isfinite(parameters.wrench_feedforward_scale) &&
         std::isfinite(parameters.translational_error_clip) &&
         std::isfinite(parameters.rotational_error_clip);
}

} // namespace

bool allFinite(const Se3ImpedanceInput &input) noexcept {
  return math::allFinite(input.model) && input.desired_transform.allFinite() &&
         input.desired_body_twist.allFinite() &&
         input.desired_body_acceleration.allFinite() &&
         input.desired_external_wrench.allFinite() &&
         input.q_nominal.allFinite() && parametersAllFinite(input.parameters) &&
         std::isfinite(input.dt);
}

bool allFinite(const Se3ImpedanceOutput &output) noexcept {
  return output.torque.allFinite() && output.error.allFinite() &&
         output.error_dot.allFinite() && output.tau_task.allFinite() &&
         output.tau_null.allFinite() &&
         output.jacobian_dot_q_dot.allFinite();
}

void Se3ImpedanceAlgorithm::reset() {
  state_.previous_body_jacobian.setZero();
  state_.filtered_body_jacobian_dot.setZero();
  state_.has_previous_body_jacobian = false;
}

bool Se3ImpedanceAlgorithm::update(const Se3ImpedanceInput &input,
                                   Se3ImpedanceOutput &output) {
  output = Se3ImpedanceOutput{};
  if (!allFinite(input) || input.dt <= 0.0 ||
      input.dt > kMaximumControlPeriod) {
    return false;
  }

  Se3ImpedanceOutput candidate;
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
    if (input.parameters.jacobian_dot_filter_cutoff_hz > 0.0) {
      constexpr double kTwoPi = 6.28318530717958647692;
      const double alpha = std::clamp(
          1.0 - std::exp(-kTwoPi *
                         input.parameters.jacobian_dot_filter_cutoff_hz *
                         input.dt),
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

  const Eigen::Matrix4d current_transform_inverse =
      input.model.transform.inverse();
  const Eigen::Matrix4d error_transform =
      current_transform_inverse * input.desired_transform;
  if (!current_transform_inverse.allFinite() ||
      !error_transform.allFinite()) {
    return false;
  }
  candidate.error = lie::logTransform(error_transform);
  const math::Matrix6d adjoint_error = lie::adjoint(error_transform);
  const math::Vector6d twist_error =
      adjoint_error * input.desired_body_twist - input.model.body_twist;
  const math::Matrix6d dexp_inv = lie::dexpInvTransform(candidate.error);
  candidate.error_dot = dexp_inv * twist_error;
  const math::Matrix6d dexp = lie::dexpTransform(candidate.error);
  const math::Matrix6d dexp_dot =
      lie::dexpDotTransform(candidate.error, candidate.error_dot);
  if (!candidate.error.allFinite() || !adjoint_error.allFinite() ||
      !twist_error.allFinite() || !dexp_inv.allFinite() ||
      !candidate.error_dot.allFinite() || !dexp.allFinite() ||
      !dexp_dot.allFinite()) {
    return false;
  }

  const math::Matrix6d inertia_error =
      dexp.transpose() * input.parameters.apparent_inertia * dexp;
  const math::Matrix6d damping_error =
      dexp.transpose() * input.parameters.damping * dexp +
      dexp.transpose() * input.parameters.apparent_inertia * dexp_dot;
  const math::Vector6d generalized_force =
      dexp.transpose() * (-input.desired_external_wrench);
  const math::Vector6d error_acceleration_rhs =
      generalized_force - damping_error * candidate.error_dot -
      input.parameters.stiffness * candidate.error;
  math::Vector6d error_ddot_reference;
  if (!inertia_error.allFinite() || !damping_error.allFinite() ||
      !generalized_force.allFinite() ||
      !error_acceleration_rhs.allFinite() ||
      !solver_checks::solvePositiveDefinite(
          inertia_error, error_acceleration_rhs, &error_ddot_reference)) {
    return false;
  }

  const math::Vector6d twist_error_dot =
      dexp * error_ddot_reference + dexp_dot * candidate.error_dot;
  const math::Vector6d twist_reference_dot =
      adjoint_error * input.desired_body_acceleration - twist_error_dot +
      lie::littleAdjoint(twist_error) * input.model.body_twist;
  if (!twist_error_dot.allFinite() || !twist_reference_dot.allFinite()) {
    return false;
  }

  const math::Matrix7d regularized_mass =
      0.5 * (input.model.mass + input.model.mass.transpose());
  const math::Matrix7d joint_identity = math::Matrix7d::Identity();
  math::Matrix7d mass_inverse;
  if (!solver_checks::solvePositiveDefinite(
          regularized_mass, joint_identity, &mass_inverse)) {
    return false;
  }
  const math::Matrix6d task_inertia_inverse =
      body_jacobian * mass_inverse * body_jacobian.transpose();
  const math::Matrix6d regularized_task_inertia_inverse =
      task_inertia_inverse +
      input.parameters.operational_space_damping * math::Matrix6d::Identity();
  const math::Matrix6d task_identity = math::Matrix6d::Identity();
  math::Matrix6d task_inertia;
  if (!task_inertia_inverse.allFinite() ||
      !regularized_task_inertia_inverse.allFinite() ||
      !solver_checks::solvePositiveDefinite(regularized_task_inertia_inverse,
                                            task_identity, &task_inertia)) {
    return false;
  }
  const math::Matrix7x6d dynamic_pseudo_inverse =
      mass_inverse * body_jacobian.transpose() * task_inertia;
  candidate.jacobian_dot_q_dot = body_jacobian_dot * input.model.dq;
  if (!dynamic_pseudo_inverse.allFinite() ||
      !candidate.jacobian_dot_q_dot.allFinite()) {
    return false;
  }

  candidate.tau_task =
      body_jacobian.transpose() * task_inertia *
          (twist_reference_dot - candidate.jacobian_dot_q_dot) +
      input.model.coriolis -
      body_jacobian.transpose() * input.desired_external_wrench;
  const math::Matrix7d null_projector =
      math::Matrix7d::Identity() -
      body_jacobian.transpose() * dynamic_pseudo_inverse.transpose();
  const math::Vector7d tau_null_base =
      -input.parameters.nullspace_stiffness *
          (input.model.q - input.q_nominal) -
      input.parameters.nullspace_damping * input.model.dq;
  candidate.tau_null = null_projector * tau_null_base;
  candidate.torque = candidate.tau_task + candidate.tau_null;
  if (!null_projector.allFinite() || !tau_null_base.allFinite() ||
      !allFinite(candidate)) {
    return false;
  }

  state_.previous_body_jacobian = body_jacobian;
  state_.filtered_body_jacobian_dot =
      next_filtered_body_jacobian_dot;
  state_.has_previous_body_jacobian = true;
  output = candidate;
  return true;
}

} // namespace space_assembly_control
