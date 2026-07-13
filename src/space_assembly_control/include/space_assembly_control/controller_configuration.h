#pragma once

#include <cstdint>
#include <string>

#include <xmlrpcpp/XmlRpcValue.h>

#include "space_assembly_control/controller_safety.h"
#include "space_assembly_control/impedance_controller.h"

namespace ros {
class NodeHandle;
}

namespace space_assembly_control {

inline constexpr double kMaxPositionErrorHardCap = 0.05;
inline constexpr double kMaxOrientationErrorHardCap = 0.35;
inline constexpr double kPseudoinverseDamping = 1.0e-4;
inline constexpr double kOperationalSpaceDamping = 1.0e-4;
inline constexpr double kDefaultJacobianDotCutoffHz = 10.0;

struct AlgorithmProfile {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  ControllerType controller_type = ControllerType::kClassicalImpedance;
  math::Matrix6d nominal_stiffness = math::Matrix6d::Identity();
  math::Matrix6d nominal_damping = math::Matrix6d::Identity();
  NullspaceParameters nullspace;
  math::Matrix6d native_apparent_inertia = math::Matrix6d::Identity();
  ClassicalAlgorithmConfig classical_config;
  Se3AlgorithmConfig se3_config;
};

struct ControllerRuntimeConfiguration {
  double command_timeout = 0.25;
  double status_publish_rate = 50.0;
  double no_reference_joint_stiffness = 20.0;
  double no_reference_joint_damping = 5.0;
  bool diagnostics_enabled = false;
  double diagnostics_publish_rate = 100.0;
  double max_position_error = kMaxPositionErrorHardCap;
  double max_orientation_error = kMaxOrientationErrorHardCap;
};

struct SafetyProfileIdentity {
  int schema_version = 0;
  std::string profile_id;
  std::int32_t profile_version = 0;
  bool approved = false;
};

struct ResolvedControllerConfiguration {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  AlgorithmProfile algorithm_profile;
  ComplianceFrame compliance_frame = ComplianceFrame::kBase;
  ControllerRuntimeConfiguration runtime;
  TorqueSafetyLimits torque_safety_limits;
  SafetyProfileIdentity safety;
};

// 解析启动时取得的 controller leaf、safety root 与可选 control/filters
// 快照。只有全部字段通过严格校验后才提交 output。
bool parseControllerConfiguration(
    const XmlRpc::XmlRpcValue &controller,
    const XmlRpc::XmlRpcValue &safety,
    const std::string &controller_leaf,
    const std::string &force_frame,
    const XmlRpc::XmlRpcValue *filters,
    ResolvedControllerConfiguration *output, std::string *detail);

// 严格解析完整 control.yaml 快照；两个控制器分支都必须有效，避免未选分支
// 中的拼写错误长期潜伏到下一次实验。
bool parseControlRootConfiguration(
    const XmlRpc::XmlRpcValue &control,
    const XmlRpc::XmlRpcValue &safety,
    const std::string &controller_leaf,
    const std::string &force_frame,
    ResolvedControllerConfiguration *output, std::string *detail);

// 单一正式加载入口：一次读取完整 control root，再从同一快照选择启动控制器。
bool loadControllerConfiguration(
    const ros::NodeHandle &controller_nh,
    const ros::NodeHandle &safety_nh,
    const std::string &force_frame,
    ResolvedControllerConfiguration *output, std::string *detail);

bool validateAbsoluteControllerNamespace(const std::string &value,
                                         std::string *detail);

}  // namespace space_assembly_control
