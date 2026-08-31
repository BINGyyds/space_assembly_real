#pragma once

#include <string>

#include <xmlrpcpp/XmlRpcValue.h>

#include "space_assembly_control/admittance_algorithm.h"
#include "space_assembly_control/axial_contact_support.h"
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
  AxialContactSupportConfig axial_contact_support;
  double wrench_fresh_timeout = 0.2;
};

/** @brief 直接笛卡尔力矩阻抗控制器的启动参数快照。 */
struct ImpedanceControllerConfiguration {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  math::Matrix6d stiffness = math::Matrix6d::Identity();
  math::Matrix6d damping = math::Matrix6d::Identity();
  double nullspace_stiffness = 1.0;
  double nullspace_damping = 0.5;
  double pseudoinverse_damping = 0.02;
  math::Vector7d absolute_torque_limit = math::Vector7d::Zero();
  math::Vector7d max_torque_rate = math::Vector7d::Zero();
  double freeze_period = 0.005;
  TrajectoryValidationLimits trajectory_validation;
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

/** @brief 严格解析 control/impedance 配置。 */
bool parseImpedanceControllerConfiguration(
    const XmlRpc::XmlRpcValue &root, ImpedanceControllerConfiguration *output,
    std::string *detail);

/** @brief 从固定参数命名空间读取直接力矩阻抗配置。 */
bool loadImpedanceControllerConfiguration(
    const ros::NodeHandle &controller_nh,
    ImpedanceControllerConfiguration *output, std::string *detail);

} // namespace space_assembly_control
