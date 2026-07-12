#include "space_assembly_control/impedance_input_builder.h"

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
      !reference.feedforward_wrench_desired_tool.allFinite() ||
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
  frame_input.feedforward_wrench_desired_tool =
      reference.feedforward_wrench_desired_tool;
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

} // namespace space_assembly_control
