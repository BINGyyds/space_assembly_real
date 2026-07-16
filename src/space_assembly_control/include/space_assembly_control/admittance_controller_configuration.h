#pragma once

#include <string>

#include <xmlrpcpp/XmlRpcValue.h>

#include "space_assembly_control/differential_ik.h"
#include "space_assembly_control/joint_reference_limiter.h"
#include "space_assembly_control/se3_admittance_dynamics.h"

namespace ros {
class NodeHandle;
}

namespace space_assembly_control {

/** @brief 关节位置导纳插件在启动时解析得到的完整参数快照。 */
struct AdmittanceControllerConfiguration {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  AdmittanceDynamicsConfig dynamics;
  DifferentialIkConfig ik;
  JointReferenceLimiterConfig joint_reference;
  double wrench_fresh_timeout = 0.2;
  double wrench_freeze_timeout = 1.0;
  double command_timeout = 0.25;
  double status_publish_rate = 50.0;
  bool diagnostics_enabled = true;
  double diagnostics_publish_rate = 100.0;
};

/**
 * @brief 严格解析 control/controllers/admittance 配置。
 *
 * 未知字段、数组长度错误、非法数值和相互矛盾的超时参数均拒绝启动，
 * 不在运行时静默裁剪配置。
 */
bool parseAdmittanceControllerConfiguration(
    const XmlRpc::XmlRpcValue &root, AdmittanceControllerConfiguration *output,
    std::string *detail);

/** @brief 从固定参数命名空间一次性读取并解析导纳控制配置。 */
bool loadAdmittanceControllerConfiguration(
    const ros::NodeHandle &controller_nh,
    AdmittanceControllerConfiguration *output, std::string *detail);

} // namespace space_assembly_control
