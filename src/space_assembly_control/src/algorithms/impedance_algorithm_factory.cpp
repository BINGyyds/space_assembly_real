#include "space_assembly_control/impedance_algorithm_factory.h"

#include <cmath>
#include <memory>
#include <string>

#include <Eigen/Eigenvalues>

#include "space_assembly_control/classical_impedance_algorithm.h"
#include "space_assembly_control/impedance_controller_configuration.h"
#include "space_assembly_control/se3_impedance_algorithm.h"

namespace space_assembly_control {
namespace {

constexpr double kMinimumInertiaEigenvalueRatio = 1.0e-10;
constexpr double kRotationTolerance = 1.0e-6;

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
  if (!matrix.allFinite() || !matrix.isApprox(matrix.transpose(), 1.0e-12)) {
    return false;
  }
  Eigen::SelfAdjointEigenSolver<math::Matrix6d> solver(matrix,
                                                       Eigen::EigenvaluesOnly);
  if (solver.info() != Eigen::Success || !solver.eigenvalues().allFinite()) {
    return false;
  }
  return solver.eigenvalues().minCoeff() >= 0.0;
}

bool validNullspace(const NullspaceParameters &nullspace, std::string *detail) {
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
      *detail = "pseudoinverse_damping: expected finite non-negative value";
    }
    return false;
  }
  if (!finiteNonNegative(config.jacobian_dot_cutoff_hz)) {
    if (detail != nullptr) {
      *detail = "jacobian_dot_cutoff_hz: expected finite non-negative value";
    }
    return false;
  }
  return true;
}

bool validSe3Config(const Se3AlgorithmConfig &config, std::string *detail) {
  if (!finiteNonNegative(config.pseudoinverse_damping)) {
    if (detail != nullptr) {
      *detail = "pseudoinverse_damping: expected finite non-negative value";
    }
    return false;
  }
  if (!finiteNonNegative(config.operational_space_damping)) {
    if (detail != nullptr) {
      *detail = "operational_space_damping: expected finite non-negative value";
    }
    return false;
  }
  if (!finiteNonNegative(config.jacobian_dot_cutoff_hz)) {
    if (detail != nullptr) {
      *detail = "jacobian_dot_cutoff_hz: expected finite non-negative value";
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
      *detail = "native_apparent_inertia: eigen min/max must be at least 1e-10";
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

} // namespace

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

  switch (profile.algorithm_type) {
  case ImpedanceAlgorithmType::kClassicalImpedance: {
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
  case ImpedanceAlgorithmType::kSe3Impedance: {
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
    return fail(detail, "algorithm_type: unsupported algorithm enum");
  }
}

bool buildImpedanceInput(const math::ModelData &model,
                         const ImpedanceReference &reference,
                         const math::Matrix6d &desired_tcp_stiffness,
                         const math::Matrix6d &desired_tcp_damping,
                         const ImpedanceAlgorithmType algorithm_type,
                         const double dt, ImpedanceInput *output) noexcept {
  if (output == nullptr || !math::allFinite(model) ||
      !reference.desired_transform.allFinite() ||
      !reference.desired_body_twist.allFinite() ||
      !reference.desired_body_acceleration.allFinite() ||
      !reference.feedforward_wrench_desired_tcp.allFinite() ||
      !reference.q_nominal.allFinite() || !desired_tcp_stiffness.allFinite() ||
      !desired_tcp_damping.allFinite() || !std::isfinite(dt) || dt <= 0.0) {
    return false;
  }

  const Eigen::Matrix3d current_rotation =
      model.transform.topLeftCorner<3, 3>();
  const Eigen::Matrix3d desired_rotation =
      reference.desired_transform.topLeftCorner<3, 3>();
  if (!isValidRotation(current_rotation) ||
      !isValidRotation(desired_rotation)) {
    return false;
  }

  Eigen::Matrix3d native_rotation;
  switch (algorithm_type) {
  case ImpedanceAlgorithmType::kClassicalImpedance:
    native_rotation = desired_rotation;
    break;
  case ImpedanceAlgorithmType::kSe3Impedance:
    native_rotation = current_rotation.transpose() * desired_rotation;
    break;
  default:
    return false;
  }
  const math::Matrix6d task_rotation = taskRotation(native_rotation);

  ImpedanceInput candidate;
  candidate.model = model;
  candidate.desired_transform = reference.desired_transform;
  candidate.desired_body_twist = reference.desired_body_twist;
  candidate.desired_body_acceleration = reference.desired_body_acceleration;
  candidate.native_stiffness =
      task_rotation * desired_tcp_stiffness * task_rotation.transpose();
  candidate.native_damping =
      task_rotation * desired_tcp_damping * task_rotation.transpose();
  candidate.native_feedforward_wrench =
      task_rotation * reference.feedforward_wrench_desired_tcp;
  candidate.q_nominal = reference.q_nominal;
  candidate.dt = dt;
  if (!candidate.native_stiffness.allFinite() ||
      !candidate.native_damping.allFinite() ||
      !candidate.native_feedforward_wrench.allFinite()) {
    return false;
  }
  *output = candidate;
  return true;
}

} // namespace space_assembly_control
