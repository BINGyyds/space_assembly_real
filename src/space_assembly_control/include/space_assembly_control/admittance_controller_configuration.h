#pragma once

#include <string>

#include <xmlrpcpp/XmlRpcValue.h>

#include "space_assembly_control/franka_model.h"
#include "space_assembly_control/joint_reference_limiter.h"
#include "space_assembly_control/se3_admittance_algorithm.h"

namespace ros {
class NodeHandle;
}

namespace space_assembly_control {

/** @brief 导纳虚拟 TCP 到关节速度的固定阻尼微分 IK 参数。 */
struct DifferentialIkConfig {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  math::Vector6d pose_error_gain = math::Vector6d::Ones();
  math::Vector6d task_velocity_limit = math::Vector6d::Ones();
  double nullspace_gain = 0.0;
  double damping = 0.02;
};

/** @brief 关节位置导纳插件在启动时解析得到的完整参数快照。 */
struct AdmittanceControllerConfiguration {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Se3AdmittanceConfig dynamics;
  DifferentialIkConfig ik;
  JointReferenceLimiterConfig joint_reference;
  double wrench_fresh_timeout = 0.2;
  double command_timeout = 0.25;
  double status_publish_rate = 50.0;
  bool diagnostics_enabled = false;
  double diagnostics_publish_rate = 50.0;
};

/**
 * @brief 严格解析 control/admittance 配置。
 *
 * 未知字段、数组长度错误、非法数值和相互矛盾的超时参数均拒绝启动，
 * 不在运行时静默裁剪配置。
 */
bool parseAdmittanceControllerConfiguration(
    const XmlRpc::XmlRpcValue &root, AdmittanceMode mode,
    AdmittanceControllerConfiguration *output, std::string *detail);

/** @brief 从固定参数命名空间一次性读取并解析导纳控制配置。 */
bool loadAdmittanceControllerConfiguration(
    const ros::NodeHandle &controller_nh, AdmittanceMode mode,
    AdmittanceControllerConfiguration *output, std::string *detail);

} // namespace space_assembly_control
