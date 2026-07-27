#pragma once

#include <string>

#include <xmlrpcpp/XmlRpcValue.h>

#include "space_assembly_control/admittance_algorithm.h"
#include "space_assembly_control/control_types.h"
#include "space_assembly_control/joint_reference.h"
#include "space_assembly_control/trajectory_command.h"

namespace ros {
class NodeHandle;
}

namespace space_assembly_control {

/** @brief 导纳虚拟 TCP 到关节速度的固定阻尼微分 IK 参数。 */
struct DifferentialIkConfig {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  math::Vector6d tracking_error_gain = math::Vector6d::Ones();
  double damping = 0.02;
};

/** @brief 关节位置导纳插件在启动时解析得到的参数快照。 */
struct AdmittanceControllerConfiguration {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  AdmittanceAlgorithmConfig algorithm;
  DifferentialIkConfig ik;
  JointReferenceLimiterConfig joint_reference;
  TrajectoryValidationLimits trajectory_validation;
  double wrench_fresh_timeout = 0.2;
};

/**
 * @brief 严格解析 control/admittance 配置。
 *
 * 未知字段、数组长度错误和非法数值均拒绝启动，
 * 不在运行时静默裁剪配置。
 */
bool parseAdmittanceControllerConfiguration(
    const XmlRpc::XmlRpcValue &root, AdmittanceAlgorithmType algorithm_type,
    AdmittanceControllerConfiguration *output, std::string *detail);

/** @brief 从固定参数命名空间一次性读取并解析导纳控制配置。 */
bool loadAdmittanceControllerConfiguration(
    const ros::NodeHandle &controller_nh,
    AdmittanceAlgorithmType algorithm_type,
    AdmittanceControllerConfiguration *output, std::string *detail);

} // namespace space_assembly_control
