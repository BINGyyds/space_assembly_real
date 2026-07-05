#pragma once

#include <string>
#include <vector>

#include <Eigen/Core>
#include <ros/node_handle.h>

#include "space_assembly_common/lie_group.h"

namespace space_assembly_common {
namespace ros_params {

/**
 * @brief 读取固定长度 double 数组参数。
 * @param node_handle 参数所在 NodeHandle。
 * @param name 参数名。
 * @param default_value 参数不存在时使用的默认值，同时决定期望长度。
 * @param value 输出数组。
 * @return 参数不存在或长度正确时返回 true，长度错误时返回 false。
 */
bool readVectorParam(const ros::NodeHandle &node_handle, const std::string &name,
                     const std::vector<double> &default_value, std::vector<double> *value);

/**
 * @brief 读取三维向量参数。
 * @param node_handle 参数所在 NodeHandle。
 * @param name 参数名。
 * @param default_value 参数不存在时使用的默认三维向量。
 * @param value 输出 Eigen 三维向量。
 * @return 参数读取成功且长度为 3 时返回 true。
 */
bool readVector3Param(const ros::NodeHandle &node_handle, const std::string &name, const Eigen::Vector3d &default_value,
                      Eigen::Vector3d *value);

/**
 * @brief 读取 3x3 矩阵参数。
 * @param node_handle 参数所在 NodeHandle。
 * @param name 参数名。
 * @param default_value 参数不存在时使用的默认矩阵。
 * @param value 输出 Eigen 3x3 矩阵。
 * @return 参数读取成功且长度为 9 时返回 true。
 */
bool readMatrix3Param(const ros::NodeHandle &node_handle, const std::string &name, const Eigen::Matrix3d &default_value,
                      Eigen::Matrix3d *value);

/**
 * @brief 读取六维任务空间向量参数。
 * @param node_handle 参数所在 NodeHandle。
 * @param name 参数名。
 * @param default_value 参数不存在时使用的默认六维向量。
 * @param value 输出六维向量，顺序为 [x, y, z, rx, ry, rz]。
 * @return 参数读取成功且长度为 6 时返回 true。
 */
bool readVector6Param(const ros::NodeHandle &node_handle, const std::string &name,
                      const lie_group::Vector6d &default_value, lie_group::Vector6d *value);

} // namespace ros_params
} // namespace space_assembly_common
