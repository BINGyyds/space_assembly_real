#pragma once

#include <Eigen/Core>

#include "space_assembly_control/controller_types.h"

namespace space_assembly_control {

struct ComplianceFrameInput {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Eigen::Matrix3d current_rotation_base_tcp = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d desired_rotation_base_tcp = Eigen::Matrix3d::Identity();
  math::Matrix6d nominal_stiffness = math::Matrix6d::Identity();
  math::Matrix6d nominal_damping = math::Matrix6d::Identity();
  math::Vector6d feedforward_wrench_desired_tool = math::Vector6d::Zero();
};

struct ComplianceFrameOutput {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  math::Matrix6d native_stiffness = math::Matrix6d::Identity();
  math::Matrix6d native_damping = math::Matrix6d::Identity();
  math::Vector6d native_feedforward_wrench = math::Vector6d::Zero();
};

class ComplianceFrameAdapter {
public:
  ComplianceFrameAdapter(ControllerType controller_type,
                         ComplianceFrame compliance_frame) noexcept;

  bool adapt(const ComplianceFrameInput &input,
             ComplianceFrameOutput *output) const noexcept;

private:
  using AdaptFunction = bool (*)(const ComplianceFrameInput &,
                                 ComplianceFrameOutput *) noexcept;

  const AdaptFunction adapt_function_;
};

} // namespace space_assembly_control
