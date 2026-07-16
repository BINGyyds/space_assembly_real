#include "space_assembly_control/differential_ik.h"

#include <algorithm>
#include <cmath>

#include <Eigen/SVD>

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
         std::isfinite(config.damping_min) && config.damping_min >= 0.0 &&
         std::isfinite(config.damping_max) &&
         config.damping_max >= config.damping_min &&
         std::isfinite(config.singular_value_threshold) &&
         config.singular_value_threshold > 0.0 &&
         std::isfinite(config.minimum_task_scale) &&
         config.minimum_task_scale > 0.0 && config.minimum_task_scale <= 1.0;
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

  Eigen::JacobiSVD<math::Matrix6x7d> decomposition(
      input.body_jacobian, Eigen::ComputeFullU | Eigen::ComputeFullV);
  const Eigen::Matrix<double, 6, 1> singular_values =
      decomposition.singularValues();
  if (!singular_values.allFinite()) {
    return false;
  }
  candidate.minimum_singular_value = singular_values.minCoeff();
  candidate.near_singularity =
      candidate.minimum_singular_value < config_.singular_value_threshold;
  if (candidate.near_singularity) {
    const double normalized = std::clamp(candidate.minimum_singular_value /
                                             config_.singular_value_threshold,
                                         0.0, 1.0);
    const double proximity = 1.0 - normalized;
    candidate.damping =
        config_.damping_min +
        (config_.damping_max - config_.damping_min) * proximity * proximity;
    candidate.task_scale = config_.minimum_task_scale +
                           (1.0 - config_.minimum_task_scale) * normalized;
  } else {
    candidate.damping = config_.damping_min;
    candidate.task_scale = 1.0;
  }
  candidate.command_body_twist = candidate.task_scale * task_twist;

  Eigen::Matrix<double, 6, 6> damped_inverse =
      Eigen::Matrix<double, 6, 6>::Zero();
  for (Eigen::Index index = 0; index < singular_values.size(); ++index) {
    const double singular_value = singular_values[index];
    const double denominator =
        singular_value * singular_value + candidate.damping * candidate.damping;
    damped_inverse(index, index) =
        denominator > 1.0e-16 ? singular_value / denominator : 0.0;
  }
  const math::Matrix7x6d pseudoinverse = decomposition.matrixV().leftCols<6>() *
                                         damped_inverse *
                                         decomposition.matrixU().transpose();
  const math::Matrix7d nullspace =
      math::Matrix7d::Identity() - pseudoinverse * input.body_jacobian;
  const math::Vector7d nullspace_velocity =
      config_.nullspace_gain * (input.q_nominal - input.q);
  candidate.joint_velocity = pseudoinverse * candidate.command_body_twist +
                             nullspace * nullspace_velocity;
  if (!error_transform.allFinite() || !candidate.pose_error.allFinite() ||
      !candidate.command_body_twist.allFinite() || !pseudoinverse.allFinite() ||
      !candidate.joint_velocity.allFinite() ||
      !std::isfinite(candidate.minimum_singular_value) ||
      !std::isfinite(candidate.damping) ||
      !std::isfinite(candidate.task_scale)) {
    return false;
  }
  *output = candidate;
  return true;
}

} // namespace space_assembly_control
