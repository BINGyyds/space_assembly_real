#pragma once

#include <cstddef>

#include <Eigen/Core>
#include <space_assembly_common/geometry.h>

namespace space_assembly_control {
namespace math {

constexpr std::size_t kJointDof = 7;
constexpr std::size_t kTaskDof = space_assembly_common::lie_group::kTaskDof;

using Vector7d = Eigen::Matrix<double, 7, 1>;
using Vector6d = space_assembly_common::lie_group::Vector6d;
using Matrix6d = space_assembly_common::lie_group::Matrix6d;
using Matrix6x7d = Eigen::Matrix<double, 6, 7>;
using Matrix7x6d = Eigen::Matrix<double, 7, 6>;

/** @brief 关节位置导纳每周期使用的实际 attachment 运动学状态。 */
struct KinematicData {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Matrix6x7d attachment_body_jacobian = Matrix6x7d::Zero();
  Vector6d attachment_body_twist = Vector6d::Zero();
  Eigen::Matrix4d transform_base_attachment = Eigen::Matrix4d::Identity();
};

bool allFinite(const Vector7d &values) noexcept;
bool allFinite(const KinematicData &data) noexcept;

} // namespace math
} // namespace space_assembly_control
