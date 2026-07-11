#include "space_assembly_control/classical_impedance_algorithm.h"

#include <algorithm>
#include <cmath>

#include <space_assembly_common/lie_group.h>
#include <space_assembly_common/transformations.h>

#include "space_assembly_control/fixed_size_solver_checks.h"

namespace space_assembly_control {

namespace lie = space_assembly_common::lie_group;
namespace transformations = space_assembly_common::transformations;
namespace solver_checks = fixed_size_solver_checks;

namespace {

constexpr double kMaximumControlPeriod = 0.005;

bool parametersAllFinite(
    const ClassicalImpedanceParameters &parameters) noexcept {
  return parameters.stiffness.allFinite() && parameters.damping.allFinite() &&
         std::isfinite(parameters.nullspace_stiffness) &&
         std::isfinite(parameters.nullspace_damping) &&
         std::isfinite(parameters.pseudoinverse_damping) &&
         std::isfinite(parameters.jacobian_dot_filter_cutoff_hz) &&
         std::isfinite(parameters.wrench_feedforward_scale) &&
         std::isfinite(parameters.translational_error_clip) &&
         std::isfinite(parameters.rotational_error_clip);
}

} // namespace

bool allFinite(const ClassicalImpedanceInput &input) noexcept {
  return math::allFinite(input.model) && input.desired_transform.allFinite() &&
         input.desired_body_twist.allFinite() &&
         input.desired_body_acceleration.allFinite() &&
         input.desired_external_wrench.allFinite() &&
         input.q_nominal.allFinite() && parametersAllFinite(input.parameters) &&
         std::isfinite(input.dt);
}

bool allFinite(const ClassicalImpedanceOutput &output) noexcept {
  return output.torque.allFinite() && output.error.allFinite() &&
         output.error_dot.allFinite() && output.tau_task.allFinite() &&
         output.tau_null.allFinite() &&
         output.jacobian_dot_q_dot.allFinite();
}

void ClassicalImpedanceAlgorithm::reset() {
  state_.previous_jacobian.setZero();
  state_.filtered_jacobian_dot.setZero();
  state_.has_previous_jacobian = false;
}

bool ClassicalImpedanceAlgorithm::update(const ClassicalImpedanceInput &input,
                                         ClassicalImpedanceOutput &output) {
  output = ClassicalImpedanceOutput{};
  if (!allFinite(input) || input.dt <= 0.0 ||
      input.dt > kMaximumControlPeriod) {
    return false;
  }

  ClassicalImpedanceOutput candidate;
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

  math::Matrix6x7d next_filtered_jacobian_dot = math::Matrix6x7d::Zero();
  math::Matrix6x7d jacobian_dot = math::Matrix6x7d::Zero();
  if (state_.has_previous_jacobian && input.dt > 1.0e-9) {
    const math::Matrix6x7d raw_jacobian_dot =
        (input.model.jacobian - state_.previous_jacobian) / input.dt;
    if (!raw_jacobian_dot.allFinite()) {
      return false;
    }
    if (input.parameters.jacobian_dot_filter_cutoff_hz > 0.0) {
      constexpr double kTwoPi = 6.28318530717958647692;
      const double alpha = std::clamp(
          1.0 - std::exp(-kTwoPi *
                         input.parameters.jacobian_dot_filter_cutoff_hz *
                         input.dt),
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

  candidate.error.head<3>() = target_position - position;
  if (input.parameters.translational_error_clip > 0.0) {
    const Eigen::Vector3d limit =
        Eigen::Vector3d::Constant(input.parameters.translational_error_clip);
    candidate.error.head<3>() =
        candidate.error.head<3>().cwiseMax(-limit).cwiseMin(limit);
  }
  candidate.error.tail<3>() =
      lie::logRotation(target_rotation * rotation.transpose());
  if (input.parameters.rotational_error_clip > 0.0) {
    const Eigen::Vector3d limit =
        Eigen::Vector3d::Constant(input.parameters.rotational_error_clip);
    candidate.error.tail<3>() =
        candidate.error.tail<3>().cwiseMax(-limit).cwiseMin(limit);
  }
  candidate.error_dot = target_twist - current_twist;
  if (!candidate.error.allFinite() || !candidate.error_dot.allFinite() ||
      !candidate.jacobian_dot_q_dot.allFinite()) {
    return false;
  }

  const math::Matrix7d mass =
      0.5 * (input.model.mass + input.model.mass.transpose());
  const math::Matrix7d joint_identity = math::Matrix7d::Identity();
  math::Matrix7d mass_inverse;
  if (!solver_checks::solvePositiveDefinite(
          mass, joint_identity, &mass_inverse)) {
    return false;
  }
  const math::Matrix6d task_inertia_inverse =
      input.model.jacobian * mass_inverse * input.model.jacobian.transpose() +
      std::max(0.0, input.parameters.pseudoinverse_damping) *
          math::Matrix6d::Identity();
  const math::Matrix6d task_identity = math::Matrix6d::Identity();
  math::Matrix6d task_inertia;
  if (!task_inertia_inverse.allFinite() ||
      !solver_checks::solvePositiveDefinite(
          task_inertia_inverse, task_identity, &task_inertia)) {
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

  const math::Vector6d dynamics_feedforward_wrench =
      task_inertia * (target_acceleration - candidate.jacobian_dot_q_dot);
  const math::Vector6d impedance_wrench =
      input.parameters.stiffness * candidate.error +
      input.parameters.damping * candidate.error_dot;
  const math::Vector6d task_wrench =
      dynamics_feedforward_wrench + impedance_wrench +
      input.parameters.wrench_feedforward_scale *
          input.desired_external_wrench;
  candidate.tau_task = input.model.jacobian.transpose() * task_wrench;

  const math::Vector7d posture_error = input.q_nominal - input.model.q;
  const math::Vector7d velocity_error = -input.model.dq;
  const math::Vector7d tau_null_base =
      input.parameters.nullspace_stiffness * posture_error +
      input.parameters.nullspace_damping * velocity_error;
  candidate.tau_null = null_projector * tau_null_base;
  candidate.torque =
      candidate.tau_task + input.model.coriolis + candidate.tau_null;
  if (!dynamics_feedforward_wrench.allFinite() ||
      !impedance_wrench.allFinite() || !task_wrench.allFinite() ||
      !posture_error.allFinite() || !velocity_error.allFinite() ||
      !tau_null_base.allFinite() || !allFinite(candidate)) {
    return false;
  }

  state_.previous_jacobian = input.model.jacobian;
  state_.filtered_jacobian_dot = next_filtered_jacobian_dot;
  state_.has_previous_jacobian = true;
  output = candidate;
  return true;
}

} // namespace space_assembly_control
