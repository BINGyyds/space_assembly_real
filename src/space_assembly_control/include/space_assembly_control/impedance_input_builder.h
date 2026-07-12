#pragma once

#include <Eigen/Core>

#include "space_assembly_control/compliance_frame_adapter.h"
#include "space_assembly_control/impedance_algorithm.h"

namespace space_assembly_control {

struct ImpedanceReference {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Eigen::Matrix4d desired_transform = Eigen::Matrix4d::Identity();
  math::Vector6d desired_body_twist = math::Vector6d::Zero();
  math::Vector6d desired_body_acceleration = math::Vector6d::Zero();
  math::Vector6d feedforward_wrench_desired_tool = math::Vector6d::Zero();
  math::Vector7d q_nominal = math::Vector7d::Zero();
};

bool buildImpedanceInput(
    const math::ModelData &model, const ImpedanceReference &reference,
    const math::Matrix6d &nominal_stiffness,
    const math::Matrix6d &nominal_damping, double dt,
    const ComplianceFrameAdapter &adapter, ImpedanceInput *output) noexcept;

} // namespace space_assembly_control
