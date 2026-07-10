#include "space_assembly_common/transformations.h"

#include <algorithm>
#include <cmath>

namespace space_assembly_common {
namespace transformations {

/**
 * @brief 将 FrankaState::O_T_EE 数组转换为 Eigen 齐次变换矩阵。
 * @param values Franka state 中按列主序存储的 4x4 末端位姿数组。
 * @return Eigen 4x4 齐次变换矩阵，表示 O_T_EE。
 */
Eigen::Matrix4d
transformFromFrankaArray(const franka_msgs::FrankaState::_O_T_EE_type &values) {
  return Eigen::Map<const Eigen::Matrix<double, 4, 4, Eigen::ColMajor>>(
      values.data());
}

/**
 * @brief 将 Eigen 齐次变换转换为 ROS Pose。
 * @param transform Eigen 4x4 齐次变换矩阵。
 * @return ROS Pose，位置来自矩阵平移项，姿态四元数已归一化并统一到 w >= 0。
 */
geometry_msgs::Pose poseFromTransform(const Eigen::Matrix4d &transform) {
  geometry_msgs::Pose pose;
  const Eigen::Matrix3d rotation = transform.block<3, 3>(0, 0);
  Eigen::Quaterniond quaternion(rotation);
  if (quaternion.norm() < 1.0e-9) {
    quaternion = Eigen::Quaterniond::Identity();
  } else {
    quaternion.normalize();
  }
  if (quaternion.w() < 0.0) {
    quaternion.coeffs() *= -1.0;
  }

  pose.position.x = transform(0, 3);
  pose.position.y = transform(1, 3);
  pose.position.z = transform(2, 3);
  pose.orientation.x = quaternion.x();
  pose.orientation.y = quaternion.y();
  pose.orientation.z = quaternion.z();
  pose.orientation.w = quaternion.w();
  return pose;
}

/**
 * @brief 将 ROS Pose 转换为 Eigen 齐次变换矩阵。
 * @param pose ROS Pose 消息字段。
 * @return Eigen 4x4 齐次变换矩阵，四元数会先归一化。
 */
Eigen::Matrix4d transformFromPose(const geometry_msgs::Pose &pose) {
  Eigen::Quaterniond quaternion(pose.orientation.w, pose.orientation.x,
                                pose.orientation.y, pose.orientation.z);
  if (quaternion.norm() < 1.0e-9) {
    quaternion = Eigen::Quaterniond::Identity();
  } else {
    quaternion.normalize();
  }

  Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
  transform.block<3, 3>(0, 0) = quaternion.toRotationMatrix();
  transform(0, 3) = pose.position.x;
  transform(1, 3) = pose.position.y;
  transform(2, 3) = pose.position.z;
  return transform;
}

/**
 * @brief 将 ROS Twist 转换为内部 6 维向量。
 * @param twist ROS Twist 消息字段。
 * @return 顺序为 [linear_x, linear_y, linear_z, angular_x, angular_y,
 * angular_z] 的向量。
 */
lie_group::Vector6d vectorFromTwist(const geometry_msgs::Twist &twist) {
  lie_group::Vector6d output = lie_group::Vector6d::Zero();
  output << twist.linear.x, twist.linear.y, twist.linear.z, twist.angular.x,
      twist.angular.y, twist.angular.z;
  return output;
}

/**
 * @brief 将 ROS Accel 转换为内部 6 维向量。
 * @param acceleration ROS Accel 消息字段。
 * @return 顺序为 [linear_x, linear_y, linear_z, angular_x, angular_y,
 * angular_z] 的向量。
 */
lie_group::Vector6d vectorFromAccel(const geometry_msgs::Accel &acceleration) {
  lie_group::Vector6d output = lie_group::Vector6d::Zero();
  output << acceleration.linear.x, acceleration.linear.y, acceleration.linear.z,
      acceleration.angular.x, acceleration.angular.y, acceleration.angular.z;
  return output;
}

/**
 * @brief 将 ROS Wrench 转换为内部 6 维向量。
 * @param wrench ROS Wrench 消息字段。
 * @return 顺序为 [force_x, force_y, force_z, torque_x, torque_y, torque_z]
 * 的向量。
 */
lie_group::Vector6d vectorFromWrench(const geometry_msgs::Wrench &wrench) {
  lie_group::Vector6d output = lie_group::Vector6d::Zero();
  output << wrench.force.x, wrench.force.y, wrench.force.z, wrench.torque.x,
      wrench.torque.y, wrench.torque.z;
  return output;
}

/**
 * @brief 从 WrenchStamped 中读取三维力。
 * @param message 原始六维力消息。
 * @return message.header.frame_id 对应坐标系下的三维力。
 */
Eigen::Vector3d
forceFromWrenchStamped(const geometry_msgs::WrenchStamped &message) {
  return Eigen::Vector3d(message.wrench.force.x, message.wrench.force.y,
                         message.wrench.force.z);
}

/**
 * @brief 从 WrenchStamped 中读取三维力矩。
 * @param message 原始六维力消息。
 * @return message.header.frame_id 对应坐标系下的三维力矩。
 */
Eigen::Vector3d
torqueFromWrenchStamped(const geometry_msgs::WrenchStamped &message) {
  return Eigen::Vector3d(message.wrench.torque.x, message.wrench.torque.y,
                         message.wrench.torque.z);
}

Eigen::Matrix4d interpolateTransform(const Eigen::Matrix4d &start,
                                     const Eigen::Matrix4d &end, double alpha) {
  const double clipped_alpha = std::max(0.0, std::min(1.0, alpha));

  Eigen::Quaterniond q_start(start.block<3, 3>(0, 0));
  Eigen::Quaterniond q_end(end.block<3, 3>(0, 0));
  if (q_start.norm() < 1.0e-9) {
    q_start = Eigen::Quaterniond::Identity();
  } else {
    q_start.normalize();
  }
  if (q_end.norm() < 1.0e-9) {
    q_end = Eigen::Quaterniond::Identity();
  } else {
    q_end.normalize();
  }
  if (q_start.dot(q_end) < 0.0) {
    q_end.coeffs() *= -1.0;
  }

  Eigen::Matrix4d output = Eigen::Matrix4d::Identity();
  output.block<3, 3>(0, 0) =
      q_start.slerp(clipped_alpha, q_end).toRotationMatrix();
  output.block<3, 1>(0, 3) = (1.0 - clipped_alpha) * start.block<3, 1>(0, 3) +
                             clipped_alpha * end.block<3, 1>(0, 3);
  return output;
}

Eigen::Vector3d rollPitchYawZyx(const Eigen::Matrix3d &rotation) {
  const double sin_pitch = std::max(-1.0, std::min(1.0, -rotation(2, 0)));
  const double pitch = std::asin(sin_pitch);
  const double cos_pitch = std::cos(pitch);

  double roll = 0.0;
  double yaw = 0.0;
  if (std::abs(cos_pitch) > 1.0e-9) {
    roll = std::atan2(rotation(2, 1), rotation(2, 2));
    yaw = std::atan2(rotation(1, 0), rotation(0, 0));
  } else {
    roll = std::atan2(-rotation(1, 2), rotation(1, 1));
  }
  return Eigen::Vector3d(roll, pitch, yaw);
}

lie_group::Vector6d
bodyGeometricTwistFromWorld(const Eigen::Matrix4d &transform_world_body,
                            const lie_group::Vector6d &world_twist) {
  const Eigen::Matrix3d rotation = transform_world_body.block<3, 3>(0, 0);
  lie_group::Vector6d body_twist;
  body_twist.head<3>() = rotation.transpose() * world_twist.head<3>();
  body_twist.tail<3>() = rotation.transpose() * world_twist.tail<3>();
  return body_twist;
}

lie_group::Vector6d
worldGeometricTwistFromBody(const Eigen::Matrix4d &transform_world_body,
                            const lie_group::Vector6d &body_twist) {
  const Eigen::Matrix3d rotation = transform_world_body.block<3, 3>(0, 0);
  lie_group::Vector6d world_twist;
  world_twist.head<3>() = rotation * body_twist.head<3>();
  world_twist.tail<3>() = rotation * body_twist.tail<3>();
  return world_twist;
}

lie_group::Vector6d worldGeometricAccelerationFromBody(
    const Eigen::Matrix4d &transform_world_body,
    const lie_group::Vector6d &body_twist,
    const lie_group::Vector6d &body_acceleration) {
  const Eigen::Matrix3d rotation = transform_world_body.block<3, 3>(0, 0);
  lie_group::Vector6d world_acceleration;
  world_acceleration.head<3>() =
      rotation * (body_acceleration.head<3>() +
                  body_twist.tail<3>().cross(body_twist.head<3>()));
  world_acceleration.tail<3>() = rotation * body_acceleration.tail<3>();
  return world_acceleration;
}

} // namespace transformations
} // namespace space_assembly_common
