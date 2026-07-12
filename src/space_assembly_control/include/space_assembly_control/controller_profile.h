#pragma once

#include <cstdint>
#include <string>

#include <xmlrpcpp/XmlRpcValue.h>

#include "space_assembly_control/impedance_algorithm.h"

namespace ros {
class NodeHandle;
}

namespace space_assembly_control {

enum class ConfigSource : std::uint8_t {
  kCodeDefault = 0,
  kCanonical = 1,
  kLegacy = 2,
  kExplicitScalar = 3,
};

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

struct ResolvedControllerConfiguration {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  AlgorithmProfile algorithm_profile;
  ComplianceFrame compliance_frame = ComplianceFrame::kBase;
  int schema_version = 0;
  std::string profile_name;
  ConfigSource control_frame_source = ConfigSource::kCodeDefault;
};

bool parseControllerConfiguration(
    const XmlRpc::XmlRpcValue &controller,
    const XmlRpc::XmlRpcValue &advanced,
    const XmlRpc::XmlRpcValue *scalar_overrides,
    ResolvedControllerConfiguration *configuration, std::string *detail);

bool loadControllerConfiguration(
    const ros::NodeHandle &controller_config_nh,
    const ros::NodeHandle &advanced_config_nh,
    const ros::NodeHandle &override_nh,
    ResolvedControllerConfiguration *configuration, std::string *detail);

} // namespace space_assembly_control
