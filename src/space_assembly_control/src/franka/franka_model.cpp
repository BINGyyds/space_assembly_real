#include "space_assembly_control/franka_model.h"

#include <algorithm>
#include <cmath>

#include <space_assembly_common/geometry.h>

namespace space_assembly_control {
namespace math {

namespace lie = space_assembly_common::lie_group;
namespace tcp_frame = space_assembly_common::tcp_frame;

Vector7d arrayToVector7(const std::array<double, 7> &values) {
  return Eigen::Map<const Vector7d>(values.data());
}

Matrix7d arrayToMatrix7(const std::array<double, 49> &values) {
  return Eigen::Map<const Matrix7d>(values.data());
}

Matrix6x7d arrayToMatrix6x7(const std::array<double, 42> &values) {
  return Eigen::Map<const Matrix6x7d>(values.data());
}

Eigen::Matrix4d arrayToMatrix4(const std::array<double, 16> &values) {
  return Eigen::Map<const Eigen::Matrix<double, 4, 4, Eigen::ColMajor>>(
      values.data());
}

std::array<double, 7> vectorToArray7(const Vector7d &values) {
  std::array<double, 7> output{};
  for (std::size_t index = 0; index < output.size(); ++index) {
    output[index] = values[static_cast<Eigen::Index>(index)];
  }
  return output;
}

ModelData buildModelData(const franka::RobotState &robot_state,
                         franka_hw::FrankaModelHandle &model_handle) {
  ModelData data;
  data.q = arrayToVector7(robot_state.q);
  data.dq = arrayToVector7(robot_state.dq);
  data.tau_ext = arrayToVector7(robot_state.tau_ext_hat_filtered);
  data.tau_commanded = arrayToVector7(robot_state.tau_J_d);
  data.mass = arrayToMatrix7(model_handle.getMass());
  data.coriolis = arrayToVector7(model_handle.getCoriolis());
  data.jacobian = arrayToMatrix6x7(
      model_handle.getZeroJacobian(franka::Frame::kEndEffector));
  data.body_jacobian = arrayToMatrix6x7(
      model_handle.getBodyJacobian(franka::Frame::kEndEffector));
  data.transform =
      arrayToMatrix4(model_handle.getPose(franka::Frame::kEndEffector));
  data.twist = data.jacobian * data.dq;
  data.body_twist = data.body_jacobian * data.dq;
  data.robot_mode_move = robot_state.robot_mode == franka::RobotMode::kMove;
  data.has_robot_error = static_cast<bool>(robot_state.current_errors);
  data.control_command_success_rate = robot_state.control_command_success_rate;
  return data;
}

KinematicData buildKinematicData(const franka::RobotState &robot_state,
                                 franka_hw::FrankaModelHandle &model_handle) {
  KinematicData data;
  data.q = arrayToVector7(robot_state.q);
  data.dq = arrayToVector7(robot_state.dq);
  data.q_commanded = arrayToVector7(robot_state.q_d);
  data.tau_ext = arrayToVector7(robot_state.tau_ext_hat_filtered);
  data.body_jacobian = arrayToMatrix6x7(
      model_handle.getBodyJacobian(franka::Frame::kEndEffector));
  data.transform = arrayToMatrix4(robot_state.O_T_EE);
  data.body_twist = data.body_jacobian * data.dq;
  data.robot_mode_move = robot_state.robot_mode == franka::RobotMode::kMove;
  data.has_robot_error = static_cast<bool>(robot_state.current_errors);
  data.control_command_success_rate = robot_state.control_command_success_rate;
  return data;
}

ModelData transformModelDataToTcp(const ModelData &ee_model_data,
                                  const Eigen::Matrix4d &transform_ee_tcp) {
  ModelData tcp_model_data = ee_model_data;
  const Eigen::Matrix4d transform_tcp_ee = transform_ee_tcp.inverse();
  const Matrix6d adjoint_tcp_ee = lie::adjoint(transform_tcp_ee);
  const Eigen::Vector3d position_base_ee =
      ee_model_data.transform.block<3, 1>(0, 3);

  tcp_model_data.transform =
      tcp_frame::transformBaseTcp(ee_model_data.transform, transform_ee_tcp);
  const Eigen::Vector3d position_base_tcp =
      tcp_model_data.transform.block<3, 1>(0, 3);
  const Eigen::Vector3d offset_base = position_base_tcp - position_base_ee;
  tcp_model_data.jacobian = ee_model_data.jacobian;
  tcp_model_data.jacobian.topRows<3>() =
      ee_model_data.jacobian.topRows<3>() -
      lie::skew(offset_base) * ee_model_data.jacobian.bottomRows<3>();
  tcp_model_data.body_jacobian = adjoint_tcp_ee * ee_model_data.body_jacobian;
  tcp_model_data.twist = tcp_model_data.jacobian * tcp_model_data.dq;
  tcp_model_data.body_twist = tcp_model_data.body_jacobian * tcp_model_data.dq;
  return tcp_model_data;
}

KinematicData
transformKinematicDataToTcp(const KinematicData &ee_data,
                            const Eigen::Matrix4d &transform_ee_tcp) {
  KinematicData tcp_data = ee_data;
  const Matrix6d adjoint_tcp_ee = lie::adjoint(transform_ee_tcp.inverse());
  tcp_data.transform =
      tcp_frame::transformBaseTcp(ee_data.transform, transform_ee_tcp);
  tcp_data.body_jacobian = adjoint_tcp_ee * ee_data.body_jacobian;
  tcp_data.body_twist = tcp_data.body_jacobian * tcp_data.dq;
  return tcp_data;
}

Vector7d saturateTorqueRate(const Vector7d &desired, const Vector7d &previous,
                            double max_delta_torque) {
  if (max_delta_torque <= 0.0) {
    return desired;
  }

  Vector7d output = desired;
  for (Eigen::Index index = 0; index < output.size(); ++index) {
    const double delta = desired[index] - previous[index];
    output[index] =
        previous[index] +
        std::max(-max_delta_torque, std::min(delta, max_delta_torque));
  }
  return output;
}

Vector7d clampAbs(const Vector7d &values, double limit) {
  if (limit <= 0.0) {
    return values;
  }

  Vector7d output = values;
  for (Eigen::Index index = 0; index < output.size(); ++index) {
    output[index] = std::max(-limit, std::min(limit, output[index]));
  }
  return output;
}

bool allFinite(const Vector7d &values) {
  for (Eigen::Index index = 0; index < values.size(); ++index) {
    if (!std::isfinite(values[index])) {
      return false;
    }
  }
  return true;
}

bool allFinite(const ModelData &data) noexcept {
  return data.q.allFinite() && data.dq.allFinite() &&
         data.coriolis.allFinite() && data.tau_ext.allFinite() &&
         data.tau_commanded.allFinite() && data.mass.allFinite() &&
         data.jacobian.allFinite() && data.body_jacobian.allFinite() &&
         data.transform.allFinite() && data.twist.allFinite() &&
         data.body_twist.allFinite() &&
         std::isfinite(data.control_command_success_rate);
}

bool allFinite(const KinematicData &data) noexcept {
  return data.q.allFinite() && data.dq.allFinite() &&
         data.q_commanded.allFinite() && data.tau_ext.allFinite() &&
         data.body_jacobian.allFinite() && data.transform.allFinite() &&
         data.body_twist.allFinite() &&
         std::isfinite(data.control_command_success_rate);
}

} // namespace math
} // namespace space_assembly_control
