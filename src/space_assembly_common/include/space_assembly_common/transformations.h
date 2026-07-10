#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <franka_msgs/FrankaState.h>
#include <geometry_msgs/Accel.h>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/Wrench.h>
#include <geometry_msgs/WrenchStamped.h>

#include "space_assembly_common/lie_group.h"

namespace space_assembly_common {
namespace transformations {

/**
 * @brief 将 FrankaState::O_T_EE 数组转换为 Eigen 齐次变换矩阵。
 * @param values Franka state 中按列主序存储的 4x4 末端位姿数组。
 * @return Eigen 4x4 齐次变换矩阵。
 */
Eigen::Matrix4d
transformFromFrankaArray(const franka_msgs::FrankaState::_O_T_EE_type &values);

/**
 * @brief 将 Eigen 齐次变换转换为 ROS Pose。
 * @param transform Eigen 4x4 齐次变换矩阵。
 * @return ROS Pose，四元数已归一化。
 */
geometry_msgs::Pose poseFromTransform(const Eigen::Matrix4d &transform);

/**
 * @brief 将 ROS Pose 转为 Eigen 齐次变换矩阵。
 * @param pose ROS Pose 消息字段。
 * @return Eigen 4x4 齐次变换矩阵。
 */
Eigen::Matrix4d transformFromPose(const geometry_msgs::Pose &pose);

/**
 * @brief 将 ROS Twist 转为内部 6 维向量。
 * @param twist ROS Twist 消息字段。
 * @return 顺序为 [linear, angular] 的 6 维向量。
 */
lie_group::Vector6d vectorFromTwist(const geometry_msgs::Twist &twist);

/**
 * @brief 将 ROS Accel 转为内部 6 维向量。
 * @param acceleration ROS Accel 消息字段。
 * @return 顺序为 [linear, angular] 的 6 维向量。
 */
lie_group::Vector6d vectorFromAccel(const geometry_msgs::Accel &acceleration);

/**
 * @brief 将 ROS Wrench 转为内部 6 维向量。
 * @param wrench ROS Wrench 消息字段。
 * @return 顺序为 [force, torque] 的 6 维向量。
 */
lie_group::Vector6d vectorFromWrench(const geometry_msgs::Wrench &wrench);

/**
 * @brief 从 WrenchStamped 中取出三维力。
 * @param message 原始六维力消息。
 * @return 消息 frame 下的三维力。
 */
Eigen::Vector3d
forceFromWrenchStamped(const geometry_msgs::WrenchStamped &message);

/**
 * @brief 从 WrenchStamped 中取出三维力矩。
 * @param message 原始六维力消息。
 * @return 消息 frame 下的三维力矩。
 */
Eigen::Vector3d
torqueFromWrenchStamped(const geometry_msgs::WrenchStamped &message);

/**
 * @brief 对两个齐次变换做几何插值。
 * @param start 起点齐次变换。
 * @param end 终点齐次变换。
 * @param alpha 插值比例，函数内部裁剪到 [0, 1]。
 * @return 平移线性插值、姿态球面插值后的齐次变换。
 */
Eigen::Matrix4d interpolateTransform(const Eigen::Matrix4d &start,
                                     const Eigen::Matrix4d &end, double alpha);

/**
 * @brief 将旋转矩阵转换为 ZYX 欧拉角。
 * @param rotation 旋转矩阵，满足 R = Rz(yaw) * Ry(pitch) * Rx(roll)。
 * @return [roll, pitch, yaw]，单位 rad。
 */
Eigen::Vector3d rollPitchYawZyx(const Eigen::Matrix3d &rotation);

/**
 * @brief 将 world/base 表达的 TCP 几何速度转换到 TCP body frame。
 * @param transform_world_body TCP 在 world/base 下的位姿。
 * @param world_twist [TCP 原点线速度, 角速度]，均表达在 world/base 下。
 * @return [TCP 原点线速度, 角速度]，均表达在 TCP body frame 下。
 */
lie_group::Vector6d
bodyGeometricTwistFromWorld(const Eigen::Matrix4d &transform_world_body,
                            const lie_group::Vector6d &world_twist);

/**
 * @brief 将 TCP body frame 表达的几何速度转换到 world/base frame。
 * @param transform_world_body TCP 在 world/base 下的位姿。
 * @param body_twist [TCP 原点线速度, 角速度]，均表达在 TCP body frame 下。
 * @return [TCP 原点线速度, 角速度]，均表达在 world/base 下。
 */
lie_group::Vector6d
worldGeometricTwistFromBody(const Eigen::Matrix4d &transform_world_body,
                            const lie_group::Vector6d &body_twist);

/**
 * @brief 将 TCP body frame 表达的几何加速度转换到 world/base frame。
 * @param transform_world_body TCP 在 world/base 下的位姿。
 * @param body_twist [TCP 原点线速度, 角速度]，均表达在 TCP body frame 下。
 * @param body_acceleration [body 线加速度, body 角加速度]；线加速度采用
 *        a_body = R^T * p_ddot - omega_body x v_body 的约定。
 * @return [TCP 原点线加速度, 角加速度]，均表达在 world/base 下。
 */
lie_group::Vector6d worldGeometricAccelerationFromBody(
    const Eigen::Matrix4d &transform_world_body,
    const lie_group::Vector6d &body_twist,
    const lie_group::Vector6d &body_acceleration);

} // namespace transformations
} // namespace space_assembly_common
