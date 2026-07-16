#include "space_assembly_control/differential_ik.h"

#include <algorithm>
#include <cmath>

#include <Eigen/Cholesky>

#include "space_assembly_common/geometry.h"

namespace space_assembly_control {
namespace {

namespace lie = space_assembly_common::lie_group;

bool configValid(const DifferentialIkConfig &config) noexcept {
  return config.pose_error_gain.allFinite() &&
         (config.pose_error_gain.array() >= 0.0).all() &&
         config.task_velocity_limit.allFinite() &&
         (config.task_velocity_limit.array() > 0.0).all() &&
         std::isfinite(config.nullspace_gain) && config.nullspace_gain >= 0.0 &&
         std::isfinite(config.damping) && config.damping > 0.0;
}

math::Vector6d clampTask(const math::Vector6d &input,
                         const math::Vector6d &limit,
                         bool *saturated) noexcept {
  math::Vector6d output = input;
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

} // namespace

DifferentialIk::DifferentialIk(const DifferentialIkConfig &config) noexcept
    : config_(config), config_valid_(configValid(config_)) {}

bool DifferentialIk::valid() const noexcept { return config_valid_; }

bool DifferentialIk::solve(const DifferentialIkInput &input,
                           DifferentialIkOutput *output) const noexcept {
  if (output == nullptr || !config_valid_ ||
      !input.current_transform.allFinite() ||
      !input.desired_transform.allFinite() ||
      !input.desired_body_twist.allFinite() ||
      !input.body_jacobian.allFinite() || !input.q.allFinite() ||
      !input.q_nominal.allFinite()) {
    return false;
  }

  DifferentialIkOutput candidate;
  const Eigen::Matrix4d error_transform =
      input.current_transform.inverse() * input.desired_transform;
  candidate.pose_error = lie::logTransform(error_transform);
  math::Vector6d task_twist =
      lie::adjoint(error_transform) * input.desired_body_twist +
      config_.pose_error_gain.cwiseProduct(candidate.pose_error);
  task_twist = clampTask(task_twist, config_.task_velocity_limit,
                         &candidate.task_velocity_saturated);

  candidate.command_body_twist = task_twist;
  candidate.minimum_singular_value = -1.0;
  candidate.damping = config_.damping;
  candidate.task_scale = 1.0;
  candidate.near_singularity = false;

  const math::Matrix6d regularized =
      input.body_jacobian * input.body_jacobian.transpose() +
      config_.damping * config_.damping * math::Matrix6d::Identity();
  Eigen::LDLT<math::Matrix6d> decomposition(regularized);
  if (decomposition.info() != Eigen::Success ||
      (decomposition.vectorD().array() <= 0.0).any()) {
    return false;
  }
  const math::Matrix6d regularized_inverse =
      decomposition.solve(math::Matrix6d::Identity());
  if (decomposition.info() != Eigen::Success ||
      !regularized_inverse.allFinite()) {
    return false;
  }
  const math::Matrix7x6d pseudoinverse =
      input.body_jacobian.transpose() * regularized_inverse;
  const math::Matrix7d nullspace =
      math::Matrix7d::Identity() - pseudoinverse * input.body_jacobian;
  const math::Vector7d nullspace_velocity =
      config_.nullspace_gain * (input.q_nominal - input.q);
  candidate.joint_velocity = pseudoinverse * candidate.command_body_twist +
                             nullspace * nullspace_velocity;
  if (!error_transform.allFinite() || !candidate.pose_error.allFinite() ||
      !candidate.command_body_twist.allFinite() || !pseudoinverse.allFinite() ||
      !candidate.joint_velocity.allFinite() ||
      !std::isfinite(candidate.damping) ||
      !std::isfinite(candidate.task_scale)) {
    return false;
  }
  *output = candidate;
  return true;
}

} // namespace space_assembly_control
