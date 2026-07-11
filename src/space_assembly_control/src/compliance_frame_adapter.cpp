#include "space_assembly_control/compliance_frame_adapter.h"

#include <cmath>

namespace space_assembly_control {
namespace {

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

bool isValidControllerType(ControllerType controller_type) noexcept {
  switch (controller_type) {
  case ControllerType::kClassicalImpedance:
  case ControllerType::kSe3Impedance:
    return true;
  }
  return false;
}

bool isValidComplianceFrame(ComplianceFrame compliance_frame) noexcept {
  switch (compliance_frame) {
  case ComplianceFrame::kBase:
  case ComplianceFrame::kTool:
    return true;
  }
  return false;
}

} // namespace

ComplianceFrameAdapter::ComplianceFrameAdapter(
    ControllerType controller_type,
    ComplianceFrame compliance_frame) noexcept
    : controller_type_(controller_type), compliance_frame_(compliance_frame) {}

bool ComplianceFrameAdapter::adapt(
    const ComplianceFrameInput &input,
    ComplianceFrameOutput *output) const noexcept {
  if (output == nullptr || !isValidControllerType(controller_type_) ||
      !isValidComplianceFrame(compliance_frame_) ||
      !isValidRotation(input.current_rotation_base_tcp) ||
      !isValidRotation(input.desired_rotation_base_tcp) ||
      !input.nominal_stiffness.allFinite() ||
      !input.nominal_damping.allFinite() ||
      !input.feedforward_wrench_desired_tool.allFinite()) {
    return false;
  }

  math::Matrix6d gain_rotation = math::Matrix6d::Identity();
  math::Matrix6d wrench_rotation = math::Matrix6d::Identity();
  switch (controller_type_) {
  case ControllerType::kClassicalImpedance:
    wrench_rotation = taskRotation(input.desired_rotation_base_tcp);
    if (compliance_frame_ == ComplianceFrame::kTool) {
      gain_rotation = wrench_rotation;
    }
    break;
  case ControllerType::kSe3Impedance: {
    const Eigen::Matrix3d desired_rotation_current_tcp =
        input.current_rotation_base_tcp.transpose() *
        input.desired_rotation_base_tcp;
    wrench_rotation = taskRotation(desired_rotation_current_tcp);
    gain_rotation =
        compliance_frame_ == ComplianceFrame::kBase
            ? taskRotation(input.current_rotation_base_tcp.transpose())
            : wrench_rotation;
    break;
  }
  }

  ComplianceFrameOutput candidate;
  candidate.native_stiffness = gain_rotation * input.nominal_stiffness *
                               gain_rotation.transpose();
  candidate.native_damping = gain_rotation * input.nominal_damping *
                             gain_rotation.transpose();
  candidate.native_feedforward_wrench =
      wrench_rotation * input.feedforward_wrench_desired_tool;
  if (!candidate.native_stiffness.allFinite() ||
      !candidate.native_damping.allFinite() ||
      !candidate.native_feedforward_wrench.allFinite()) {
    return false;
  }
  *output = candidate;
  return true;
}

} // namespace space_assembly_control
