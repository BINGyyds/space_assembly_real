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

bool adaptWithRotations(const ComplianceFrameInput &input,
                        const Eigen::Matrix3d &gain_rotation,
                        const Eigen::Matrix3d &wrench_rotation,
                        ComplianceFrameOutput *output) noexcept {
  if (output == nullptr ||
      !isValidRotation(input.current_rotation_base_tcp) ||
      !isValidRotation(input.desired_rotation_base_tcp) ||
      !input.nominal_stiffness.allFinite() ||
      !input.nominal_damping.allFinite() ||
      !input.feedforward_wrench_desired_tool.allFinite()) {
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
      wrench_task_rotation * input.feedforward_wrench_desired_tool;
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
                            input.desired_rotation_base_tcp, output);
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
  return adaptWithRotations(
      input, current_to_base,
      current_to_base * input.desired_rotation_base_tcp, output);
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
