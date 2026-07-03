#pragma once

#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <franka_msgs/FrankaState.h>
#include <geometry_msgs/Accel.h>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/Wrench.h>
#include <geometry_msgs/WrenchStamped.h>
#include <ros/node_handle.h>

#include "space_assembly_common/lie_group.h"

namespace space_assembly_common {
namespace transformations {

/**
 * @brief 将 FrankaState::O_T_EE 数组转换为 Eigen 齐次变换矩阵。
 * @param values Franka state 中按列主序存储的 4x4 末端位姿数组。
 * @return Eigen 4x4 齐次变换矩阵。
 */
Eigen::Matrix4d transformFromFrankaArray(const franka_msgs::FrankaState::_O_T_EE_type& values);

/**
 * @brief 将 Eigen 齐次变换转换为 ROS Pose。
 * @param transform Eigen 4x4 齐次变换矩阵。
 * @return ROS Pose，四元数已归一化。
 */
geometry_msgs::Pose poseFromTransform(const Eigen::Matrix4d& transform);

/**
 * @brief 将 ROS Pose 转为 Eigen 齐次变换矩阵。
 * @param pose ROS Pose 消息字段。
 * @return Eigen 4x4 齐次变换矩阵。
 */
Eigen::Matrix4d transformFromPose(const geometry_msgs::Pose& pose);

/**
 * @brief 将 ROS Twist 转为内部 6 维向量。
 * @param twist ROS Twist 消息字段。
 * @return 顺序为 [linear, angular] 的 6 维向量。
 */
lie_group::Vector6d vectorFromTwist(const geometry_msgs::Twist& twist);

/**
 * @brief 将 ROS Accel 转为内部 6 维向量。
 * @param acceleration ROS Accel 消息字段。
 * @return 顺序为 [linear, angular] 的 6 维向量。
 */
lie_group::Vector6d vectorFromAccel(const geometry_msgs::Accel& acceleration);

/**
 * @brief 将 ROS Wrench 转为内部 6 维向量。
 * @param wrench ROS Wrench 消息字段。
 * @return 顺序为 [force, torque] 的 6 维向量。
 */
lie_group::Vector6d vectorFromWrench(const geometry_msgs::Wrench& wrench);

/**
 * @brief 从 WrenchStamped 中取出三维力。
 * @param message 原始六维力消息。
 * @return 消息 frame 下的三维力。
 */
Eigen::Vector3d forceFromWrenchStamped(const geometry_msgs::WrenchStamped& message);

/**
 * @brief 从 WrenchStamped 中取出三维力矩。
 * @param message 原始六维力消息。
 * @return 消息 frame 下的三维力矩。
 */
Eigen::Vector3d torqueFromWrenchStamped(const geometry_msgs::WrenchStamped& message);

/**
 * @brief 将 Eigen 三维向量转换为 std::vector。
 * @param value 输入 Eigen 三维向量。
 * @return 三元素数组。
 */
std::vector<double> vectorToStd(const Eigen::Vector3d& value);

/**
 * @brief 将 3x3 矩阵按行主序展开。
 * @param matrix 输入 3x3 矩阵。
 * @return row-major 顺序的 9 个数。
 */
std::vector<double> matrixToRowMajorStd(const Eigen::Matrix3d& matrix);

/**
 * @brief 读取固定长度数组参数。
 * @param node_handle 参数所在 NodeHandle。
 * @param name 参数名。
 * @param default_value 参数不存在时使用的默认值，同时用于长度检查。
 * @param value 输出参数值。
 * @return 参数不存在或长度正确时返回 true，长度不匹配时返回 false。
 */
bool readVectorParam(const ros::NodeHandle& node_handle,
                     const std::string& name,
                     const std::vector<double>& default_value,
                     std::vector<double>* value);

/**
 * @brief 读取 3 维向量参数。
 * @param node_handle 参数所在 NodeHandle。
 * @param name 参数名。
 * @param default_value 参数不存在时使用的默认值。
 * @param value 输出 Eigen 三维向量。
 * @return 参数读取和长度检查成功返回 true。
 */
bool readVector3Param(const ros::NodeHandle& node_handle,
                      const std::string& name,
                      const Eigen::Vector3d& default_value,
                      Eigen::Vector3d* value);

/**
 * @brief 读取 3x3 矩阵参数。
 * @param node_handle 参数所在 NodeHandle。
 * @param name 参数名。
 * @param default_value 参数不存在时使用的默认矩阵。
 * @param value 输出 Eigen 3x3 矩阵。
 * @return 参数读取和长度检查成功返回 true。
 */
bool readMatrix3Param(const ros::NodeHandle& node_handle,
                      const std::string& name,
                      const Eigen::Matrix3d& default_value,
                      Eigen::Matrix3d* value);

}  // 命名空间 transformations
}  // 命名空间 space_assembly_common
