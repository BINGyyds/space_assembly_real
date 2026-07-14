#include "space_assembly_control/impedance_controller.h"

#include <cmath>
#include <memory>
#include <string>

#include <Eigen/Eigenvalues>

#include "space_assembly_control/classical_impedance_algorithm.h"
#include "space_assembly_control/controller_configuration.h"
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
      *detail =
          "native_apparent_inertia: expected finite symmetric SPD matrix";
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

ComplianceFrameAdapter::ComplianceFrameAdapter(
    const ControllerType controller_type,
    const ComplianceFrame compliance_frame) noexcept
    : adapt_function_(selectAdapterFunction(controller_type,
                                            compliance_frame)) {}

bool ComplianceFrameAdapter::adapt(
    const ComplianceFrameInput &input,
    ComplianceFrameOutput *output) const noexcept {
  return adapt_function_ != nullptr && adapt_function_(input, output);
}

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
