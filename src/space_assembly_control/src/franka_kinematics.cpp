#include "space_assembly_control/franka_kinematics.h"

#include <cmath>

#include <space_assembly_common/geometry.h>

namespace space_assembly_control {
namespace math {

namespace lie = space_assembly_common::lie_group;
namespace tcp_frame = space_assembly_common::tcp_frame;

Vector7d arrayToVector7(const std::array<double, 7> &values) {
  return Eigen::Map<const Vector7d>(values.data());
}

Matrix6x7d arrayToMatrix6x7(const std::array<double, 42> &values) {
  return Eigen::Map<const Matrix6x7d>(values.data());
}

Eigen::Matrix4d arrayToMatrix4(const std::array<double, 16> &values) {
  return Eigen::Map<const Eigen::Matrix<double, 4, 4, Eigen::ColMajor>>(
      values.data());
}

KinematicData
buildAttachmentKinematicData(const franka::RobotState &robot_state,
                             franka_hw::FrankaModelHandle &model_handle,
                             const Eigen::Matrix4d &transform_ee_attachment) {
  const Matrix6x7d ee_body_jacobian = arrayToMatrix6x7(
      model_handle.getBodyJacobian(franka::Frame::kEndEffector));
  const Vector6d ee_body_twist =
      ee_body_jacobian * arrayToVector7(robot_state.dq);
  const Matrix6d adjoint_attachment_ee =
      lie::adjoint(transform_ee_attachment.inverse());

  KinematicData data;
  data.transform_base_attachment = tcp_frame::transformBaseTcp(
      arrayToMatrix4(robot_state.O_T_EE), transform_ee_attachment);
  data.attachment_body_jacobian = adjoint_attachment_ee * ee_body_jacobian;
  data.attachment_body_twist = adjoint_attachment_ee * ee_body_twist;
  return data;
}

bool allFinite(const Vector7d &values) noexcept {
  for (Eigen::Index index = 0; index < values.size(); ++index) {
    if (!std::isfinite(values[index])) {
      return false;
    }
  }
  return true;
}

bool allFinite(const KinematicData &data) noexcept {
  return data.attachment_body_jacobian.allFinite() &&
         data.attachment_body_twist.allFinite() &&
         data.transform_base_attachment.allFinite();
}

} // namespace math
} // namespace space_assembly_control
