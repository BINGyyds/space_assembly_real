#include "space_assembly_control/impedance_controller.h"
#include "space_assembly_control/controller_configuration.h"

#include <algorithm>
#include <cmath>

#include <space_assembly_common/geometry.h>

namespace space_assembly_control {

namespace lie = space_assembly_common::lie_group;
namespace transformations = space_assembly_common::transformations;
namespace solver_checks = fixed_size_solver_checks;

namespace {
namespace classical_impedance_algorithm_detail {

constexpr double kClassicalMaximumControlPeriod = 0.005;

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

bool classicalInputAllFinite(const ImpedanceInput &input) noexcept {
  return math::allFinite(input.model) && input.desired_transform.allFinite() &&
         input.desired_body_twist.allFinite() &&
         input.desired_body_acceleration.allFinite() &&
         input.native_stiffness.allFinite() &&
         input.native_damping.allFinite() &&
         input.native_feedforward_wrench.allFinite() &&
         input.q_nominal.allFinite() && std::isfinite(input.dt);
}

bool classicalOutputAllFinite(const ImpedanceOutput &output) noexcept {
  return output.torque.allFinite() && output.error.allFinite() &&
         output.error_dot.allFinite() && output.task_torque.allFinite() &&
         output.nullspace_torque.allFinite() &&
         output.jacobian_dot_q_dot.allFinite();
}

} // namespace classical_impedance_algorithm_detail
} // namespace
using namespace classical_impedance_algorithm_detail;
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
  if (output == nullptr || !config_valid_ || !classicalInputAllFinite(input) ||
      input.dt <= 0.0 || input.dt > kClassicalMaximumControlPeriod) {
    return false;
  }

  ImpedanceOutput candidate;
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

  candidate.error.head<3>() = target_position - position;
  candidate.error.tail<3>() =
      lie::logRotation(target_rotation * rotation.transpose());
  candidate.error_dot = target_twist - current_twist;
  if (!candidate.error.allFinite() || !candidate.error_dot.allFinite() ||
      !candidate.jacobian_dot_q_dot.allFinite()) {
    return false;
  }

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

  const math::Vector6d dynamics_feedforward_wrench =
      task_inertia * (target_acceleration - candidate.jacobian_dot_q_dot);
  const math::Vector6d impedance_wrench =
      input.native_stiffness * candidate.error +
      input.native_damping * candidate.error_dot;
  const math::Vector6d task_wrench =
      dynamics_feedforward_wrench + impedance_wrench +
      input.native_feedforward_wrench;
  candidate.task_torque = input.model.jacobian.transpose() * task_wrench;

  const math::Vector7d posture_error = input.q_nominal - input.model.q;
  const math::Vector7d velocity_error = -input.model.dq;
  const math::Vector7d nullspace_torque_base =
      config_.nullspace.stiffness * posture_error +
      config_.nullspace.damping * velocity_error;
  candidate.nullspace_torque = null_projector * nullspace_torque_base;
  candidate.torque = candidate.task_torque + candidate.nullspace_torque +
                     input.model.coriolis;
  if (!dynamics_feedforward_wrench.allFinite() ||
      !impedance_wrench.allFinite() || !task_wrench.allFinite() ||
      !posture_error.allFinite() || !velocity_error.allFinite() ||
      !nullspace_torque_base.allFinite() ||
      !classicalOutputAllFinite(candidate)) {
    return false;
  }

  state_.previous_jacobian = input.model.jacobian;
  state_.filtered_jacobian_dot = next_filtered_jacobian_dot;
  state_.has_previous_jacobian = true;
  *output = candidate;
  return true;
}

} // namespace space_assembly_control

#include <algorithm>
#include <cmath>

#include <space_assembly_common/geometry.h>

namespace space_assembly_control {

namespace lie = space_assembly_common::lie_group;
namespace solver_checks = fixed_size_solver_checks;

namespace {
namespace se3_impedance_algorithm_detail {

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

} // namespace se3_impedance_algorithm_detail
} // namespace
using namespace se3_impedance_algorithm_detail;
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
      dexp.transpose() * config_.native_apparent_inertia * dexp;
  const math::Matrix6d damping_error =
      dexp.transpose() * input.native_damping * dexp +
      dexp.transpose() * config_.native_apparent_inertia * dexp_dot;
  const math::Vector6d error_acceleration_rhs =
      -damping_error * candidate.error_dot -
      input.native_stiffness * candidate.error;
  math::Vector6d error_ddot_reference;
  if (!inertia_error.allFinite() || !damping_error.allFinite() ||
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
      mass_inverse * body_jacobian.transpose() *
      pseudoinverse_task_inertia;
  candidate.jacobian_dot_q_dot = body_jacobian_dot * input.model.dq;
  if (!dynamic_pseudo_inverse.allFinite() ||
      !candidate.jacobian_dot_q_dot.allFinite()) {
    return false;
  }

  const math::Vector7d motion_torque =
      body_jacobian.transpose() * operational_task_inertia *
      (twist_reference_dot - candidate.jacobian_dot_q_dot);
  candidate.task_torque =
      motion_torque +
      body_jacobian.transpose() * input.native_feedforward_wrench;
  const math::Matrix7d null_projector =
      math::Matrix7d::Identity() -
      body_jacobian.transpose() * dynamic_pseudo_inverse.transpose();
  const math::Vector7d nullspace_torque_base =
      config_.nullspace.stiffness * (input.q_nominal - input.model.q) -
      config_.nullspace.damping * input.model.dq;
  candidate.nullspace_torque = null_projector * nullspace_torque_base;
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

#include <cmath>
#include <memory>
#include <string>

#include <Eigen/Eigenvalues>

namespace space_assembly_control {
namespace {
namespace impedance_algorithm_factory_detail {

constexpr double kMinimumInertiaEigenvalueRatio = 1.0e-10;

std::unique_ptr<ImpedanceAlgorithm> fail(std::string *detail,
                                         const std::string &message) {
  if (detail != nullptr) {
    *detail = message;
  }
  return nullptr;
}

bool finiteNonNegative(const double value) {
  return std::isfinite(value) && value >= 0.0;
}

bool positiveSemidefinite(const math::Matrix6d &matrix) {
  if (!matrix.allFinite() ||
      !matrix.isApprox(matrix.transpose(), 1.0e-12)) {
    return false;
  }
  Eigen::SelfAdjointEigenSolver<math::Matrix6d> solver(
      matrix, Eigen::EigenvaluesOnly);
  if (solver.info() != Eigen::Success || !solver.eigenvalues().allFinite()) {
    return false;
  }
  return solver.eigenvalues().minCoeff() >= 0.0;
}

bool validNullspace(const NullspaceParameters &nullspace,
                    std::string *detail) {
  if (!finiteNonNegative(nullspace.stiffness)) {
    if (detail != nullptr) {
      *detail = "nullspace.stiffness: expected finite non-negative value";
    }
    return false;
  }
  if (!finiteNonNegative(nullspace.damping)) {
    if (detail != nullptr) {
      *detail = "nullspace.damping: expected finite non-negative value";
    }
    return false;
  }
  return true;
}

bool validClassicalConfig(const ClassicalAlgorithmConfig &config,
                          std::string *detail) {
  if (!finiteNonNegative(config.pseudoinverse_damping)) {
    if (detail != nullptr) {
      *detail =
          "pseudoinverse_damping: expected finite non-negative value";
    }
    return false;
  }
  if (!finiteNonNegative(config.jacobian_dot_cutoff_hz)) {
    if (detail != nullptr) {
      *detail =
          "jacobian_dot_cutoff_hz: expected finite non-negative value";
    }
    return false;
  }
  return true;
}

bool validSe3Config(const Se3AlgorithmConfig &config, std::string *detail) {
  if (!finiteNonNegative(config.pseudoinverse_damping)) {
    if (detail != nullptr) {
      *detail =
          "pseudoinverse_damping: expected finite non-negative value";
    }
    return false;
  }
  if (!finiteNonNegative(config.operational_space_damping)) {
    if (detail != nullptr) {
      *detail =
          "operational_space_damping: expected finite non-negative value";
    }
    return false;
  }
  if (!finiteNonNegative(config.jacobian_dot_cutoff_hz)) {
    if (detail != nullptr) {
      *detail =
          "jacobian_dot_cutoff_hz: expected finite non-negative value";
    }
    return false;
  }
  if (!config.native_apparent_inertia.allFinite() ||
      !config.native_apparent_inertia.isApprox(
          config.native_apparent_inertia.transpose(), 1.0e-12)) {
    if (detail != nullptr) {
      *detail = "native_apparent_inertia: expected finite symmetric SPD matrix";
    }
    return false;
  }
  Eigen::SelfAdjointEigenSolver<math::Matrix6d> eigen_solver(
      config.native_apparent_inertia, Eigen::EigenvaluesOnly);
  if (eigen_solver.info() != Eigen::Success ||
      !eigen_solver.eigenvalues().allFinite() ||
      eigen_solver.eigenvalues().minCoeff() <= 0.0 ||
      eigen_solver.eigenvalues().maxCoeff() <= 0.0 ||
      eigen_solver.eigenvalues().minCoeff() /
              eigen_solver.eigenvalues().maxCoeff() <
          kMinimumInertiaEigenvalueRatio) {
    if (detail != nullptr) {
      *detail =
          "native_apparent_inertia: eigen min/max must be at least 1e-10";
    }
    return false;
  }
  math::Matrix6d inverse;
  const math::Matrix6d identity = math::Matrix6d::Identity();
  if (!fixed_size_solver_checks::solvePositiveDefinite(
          config.native_apparent_inertia, identity, &inverse)) {
    if (detail != nullptr) {
      *detail =
          "native_apparent_inertia: matrix must be SPD with min/max >= 1e-10";
    }
    return false;
  }
  return true;
}

} // namespace impedance_algorithm_factory_detail
} // namespace
using namespace impedance_algorithm_factory_detail;
std::unique_ptr<ImpedanceAlgorithm>
makeImpedanceAlgorithm(const AlgorithmProfile &profile, std::string *detail) {
  if (!positiveSemidefinite(profile.nominal_stiffness)) {
    return fail(detail,
                "nominal_stiffness: expected finite symmetric PSD matrix");
  }
  if (!positiveSemidefinite(profile.nominal_damping)) {
    return fail(detail,
                "nominal_damping: expected finite symmetric PSD matrix");
  }
  if (!validNullspace(profile.nullspace, detail)) {
    return nullptr;
  }

  switch (profile.controller_type) {
  case ControllerType::kClassicalImpedance: {
    ClassicalAlgorithmConfig config = profile.classical_config;
    config.nullspace = profile.nullspace;
    if (!validClassicalConfig(config, detail)) {
      return nullptr;
    }
    if (detail != nullptr) {
      detail->clear();
    }
    return std::make_unique<ClassicalImpedanceAlgorithm>(config);
  }
  case ControllerType::kSe3Impedance: {
    Se3AlgorithmConfig config = profile.se3_config;
    config.nullspace = profile.nullspace;
    config.native_apparent_inertia = profile.native_apparent_inertia;
    if (!validSe3Config(config, detail)) {
      return nullptr;
    }
    if (detail != nullptr) {
      detail->clear();
    }
    return std::make_unique<Se3ImpedanceAlgorithm>(config);
  }
  default:
    return fail(detail, "controller_type: unsupported algorithm enum");
  }
}

} // namespace space_assembly_control

#include <cmath>

namespace space_assembly_control {
namespace {
namespace compliance_frame_adapter_detail {

constexpr double kRotationTolerance = 1.0e-6;

bool isValidRotation(const Eigen::Matrix3d &rotation) noexcept {
  if (!rotation.allFinite()) {
    return false;
  }
  const Eigen::Matrix3d orthogonality_error =
      rotation.transpose() * rotation - Eigen::Matrix3d::Identity();
  const double determinant = rotation.determinant();
  return orthogonality_error.allFinite() && std::isfinite(determinant) &&
         orthogonality_error.cwiseAbs().maxCoeff() <= kRotationTolerance &&
         std::abs(determinant - 1.0) <= kRotationTolerance;
}

math::Matrix6d taskRotation(const Eigen::Matrix3d &rotation) noexcept {
  math::Matrix6d result = math::Matrix6d::Zero();
  result.topLeftCorner<3, 3>() = rotation;
  result.bottomRightCorner<3, 3>() = rotation;
  return result;
}

bool adaptWithRotations(const ComplianceFrameInput &input,
                        const Eigen::Matrix3d &gain_rotation,
                        const Eigen::Matrix3d &wrench_rotation,
                        ComplianceFrameOutput *output) noexcept {
  if (output == nullptr ||
      !isValidRotation(input.current_rotation_base_tcp) ||
      !isValidRotation(input.desired_rotation_base_tcp) ||
      !input.nominal_stiffness.allFinite() ||
      !input.nominal_damping.allFinite() ||
      !input.feedforward_wrench_compliance_frame.allFinite()) {
    return false;
  }

  const math::Matrix6d gain_task_rotation = taskRotation(gain_rotation);
  const math::Matrix6d wrench_task_rotation = taskRotation(wrench_rotation);
  ComplianceFrameOutput candidate;
  candidate.native_stiffness = gain_task_rotation * input.nominal_stiffness *
                               gain_task_rotation.transpose();
  candidate.native_damping = gain_task_rotation * input.nominal_damping *
                             gain_task_rotation.transpose();
  candidate.native_feedforward_wrench =
      wrench_task_rotation * input.feedforward_wrench_compliance_frame;
  if (!candidate.native_stiffness.allFinite() ||
      !candidate.native_damping.allFinite() ||
      !candidate.native_feedforward_wrench.allFinite()) {
    return false;
  }
  *output = candidate;
  return true;
}

bool adaptClassicalBase(const ComplianceFrameInput &input,
                        ComplianceFrameOutput *output) noexcept {
  return adaptWithRotations(input, Eigen::Matrix3d::Identity(),
                            Eigen::Matrix3d::Identity(), output);
}

bool adaptClassicalTool(const ComplianceFrameInput &input,
                        ComplianceFrameOutput *output) noexcept {
  return adaptWithRotations(input, input.desired_rotation_base_tcp,
                            input.desired_rotation_base_tcp, output);
}

bool adaptSe3Base(const ComplianceFrameInput &input,
                  ComplianceFrameOutput *output) noexcept {
  const Eigen::Matrix3d current_to_base =
      input.current_rotation_base_tcp.transpose();
  return adaptWithRotations(input, current_to_base, current_to_base, output);
}

bool adaptSe3Tool(const ComplianceFrameInput &input,
                  ComplianceFrameOutput *output) noexcept {
  const Eigen::Matrix3d desired_in_current =
      input.current_rotation_base_tcp.transpose() *
      input.desired_rotation_base_tcp;
  return adaptWithRotations(input, desired_in_current, desired_in_current,
                            output);
}

using AdapterFunction = bool (*)(const ComplianceFrameInput &,
                                 ComplianceFrameOutput *) noexcept;

AdapterFunction selectAdapterFunction(
    const ControllerType controller_type,
    const ComplianceFrame compliance_frame) noexcept {
  switch (controller_type) {
  case ControllerType::kClassicalImpedance:
    switch (compliance_frame) {
    case ComplianceFrame::kBase:
      return &adaptClassicalBase;
    case ComplianceFrame::kTool:
      return &adaptClassicalTool;
    }
    return nullptr;
  case ControllerType::kSe3Impedance:
    switch (compliance_frame) {
    case ComplianceFrame::kBase:
      return &adaptSe3Base;
    case ComplianceFrame::kTool:
      return &adaptSe3Tool;
    }
    return nullptr;
  }
  return nullptr;
}

} // namespace compliance_frame_adapter_detail
} // namespace
using namespace compliance_frame_adapter_detail;
ComplianceFrameAdapter::ComplianceFrameAdapter(
    ControllerType controller_type,
    ComplianceFrame compliance_frame) noexcept
    : adapt_function_(selectAdapterFunction(controller_type,
                                            compliance_frame)) {}

bool ComplianceFrameAdapter::adapt(
    const ComplianceFrameInput &input,
    ComplianceFrameOutput *output) const noexcept {
  return adapt_function_ != nullptr && adapt_function_(input, output);
}

} // namespace space_assembly_control

#include <cmath>

namespace space_assembly_control {

bool buildImpedanceInput(
    const math::ModelData &model, const ImpedanceReference &reference,
    const math::Matrix6d &nominal_stiffness,
    const math::Matrix6d &nominal_damping, const double dt,
    const ComplianceFrameAdapter &adapter, ImpedanceInput *output) noexcept {
  if (output == nullptr || !math::allFinite(model) ||
      !reference.desired_transform.allFinite() ||
      !reference.desired_body_twist.allFinite() ||
      !reference.desired_body_acceleration.allFinite() ||
      !reference.feedforward_wrench_compliance_frame.allFinite() ||
      !reference.q_nominal.allFinite() || !nominal_stiffness.allFinite() ||
      !nominal_damping.allFinite() || !std::isfinite(dt) || dt <= 0.0) {
    return false;
  }

  ComplianceFrameInput frame_input;
  frame_input.current_rotation_base_tcp =
      model.transform.topLeftCorner<3, 3>();
  frame_input.desired_rotation_base_tcp =
      reference.desired_transform.topLeftCorner<3, 3>();
  frame_input.nominal_stiffness = nominal_stiffness;
  frame_input.nominal_damping = nominal_damping;
  frame_input.feedforward_wrench_compliance_frame =
      reference.feedforward_wrench_compliance_frame;
  ComplianceFrameOutput frame_output;
  if (!adapter.adapt(frame_input, &frame_output)) {
    return false;
  }

  ImpedanceInput candidate;
  candidate.model = model;
  candidate.desired_transform = reference.desired_transform;
  candidate.desired_body_twist = reference.desired_body_twist;
  candidate.desired_body_acceleration = reference.desired_body_acceleration;
  candidate.native_stiffness = frame_output.native_stiffness;
  candidate.native_damping = frame_output.native_damping;
  candidate.native_feedforward_wrench =
      frame_output.native_feedforward_wrench;
  candidate.q_nominal = reference.q_nominal;
  candidate.dt = dt;
  *output = candidate;
  return true;
}

bool buildImpedanceInput(
    const math::ModelData &model, const ImpedanceReference &reference,
    const math::Matrix6d &desired_tcp_stiffness,
    const math::Matrix6d &desired_tcp_damping,
    const ControllerType controller_type, const double dt,
    ImpedanceInput *output) noexcept {
  ImpedanceReference desired_tcp_reference = reference;
  desired_tcp_reference.feedforward_wrench_compliance_frame =
      reference.feedforward_wrench_desired_tcp;
  const ComplianceFrameAdapter desired_tcp_adapter(controller_type,
                                                    ComplianceFrame::kTool);
  return buildImpedanceInput(model, desired_tcp_reference,
                             desired_tcp_stiffness, desired_tcp_damping, dt,
                             desired_tcp_adapter, output);
}

} // namespace space_assembly_control
