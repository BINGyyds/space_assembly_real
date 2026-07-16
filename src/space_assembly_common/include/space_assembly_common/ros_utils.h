#pragma once

#include "space_assembly_common/geometry.h"

// ROS 公共接口名与少量固定长度参数读取工具。
#include <string>

#include <ros/node_handle.h>
#include <xmlrpcpp/XmlRpcValue.h>

namespace space_assembly_common {

/** 由同一已校验命名空间派生的公共业务接口。 */
struct InterfaceNames {
  std::string trajectory;
  std::string controller_status;
  std::string controller_cancel;
  std::string controller_diagnostics;
  std::string admittance_diagnostics;
  std::string planner_command;
  std::string planner_status;
  std::string raw_wrench;
  std::string contact_wrench;
  std::string contact_state;
  std::string trajectory_error;
  std::string hardware_safety_status;
  std::string benchmark_status;
  std::string benchmark_cancel;
};

/**
 * 事务式生成全部公共接口。允许一个可选的尾部斜杠；其余命名空间必须是非根绝对路径，
 * 函数不会替调用者归一化其他写法。
 */
bool makeInterfaceNames(const std::string &interface_namespace,
                        InterfaceNames *names, std::string *detail);

// maintenance.yaml 的根结构由所有维护入口共同校验，避免坏分支潜伏。
bool validateMaintenanceConfigEnvelope(
    const XmlRpc::XmlRpcValue &maintenance_config, std::string *detail);

// 只允许从固定参数根一次性读取完整 maintenance.yaml。
bool loadFixedMaintenanceConfig(const ros::NodeHandle &maintenance_nh,
                                XmlRpc::XmlRpcValue *maintenance_config,
                                std::string *detail);

}  // namespace space_assembly_common

#include <string>
#include <vector>

#include <Eigen/Core>
#include <ros/node_handle.h>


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
