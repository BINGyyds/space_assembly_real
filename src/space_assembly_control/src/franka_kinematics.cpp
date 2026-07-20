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

KinematicData buildKinematicData(const franka::RobotState &robot_state,
                                 franka_hw::FrankaModelHandle &model_handle) {
  KinematicData data;
  data.body_jacobian = arrayToMatrix6x7(
      model_handle.getBodyJacobian(franka::Frame::kEndEffector));
  data.body_twist = data.body_jacobian * arrayToVector7(robot_state.dq);
  data.transform = arrayToMatrix4(robot_state.O_T_EE);
  return data;
}

KinematicData
transformKinematicDataToTcp(const KinematicData &ee_data,
                            const Eigen::Matrix4d &transform_ee_tcp) {
  KinematicData tcp_data = ee_data;
  const Matrix6d adjoint_tcp_ee = lie::adjoint(transform_ee_tcp.inverse());
  tcp_data.transform =
      tcp_frame::transformBaseTcp(ee_data.transform, transform_ee_tcp);
  tcp_data.body_jacobian = adjoint_tcp_ee * ee_data.body_jacobian;
  tcp_data.body_twist = adjoint_tcp_ee * ee_data.body_twist;
  return tcp_data;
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
  return data.body_jacobian.allFinite() && data.body_twist.allFinite() &&
         data.transform.allFinite();
}

} // namespace math
} // namespace space_assembly_control
