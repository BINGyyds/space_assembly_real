#pragma once

#include <cstdint>

#include <Eigen/Core>

#include <space_assembly_common/lie_group.h>

namespace space_assembly_control {

namespace math {

using Vector6d = space_assembly_common::lie_group::Vector6d;
using Matrix6d = space_assembly_common::lie_group::Matrix6d;
using Matrix6x7d = Eigen::Matrix<double, 6, 7>;

} // namespace math

enum class ControllerType : std::uint8_t {
  kClassicalImpedance = 0,
  kSe3Impedance = 1,
};

enum class ComplianceFrame : std::uint8_t {
  kBase = 0,
  kTool = 1,
};

} // namespace space_assembly_control
