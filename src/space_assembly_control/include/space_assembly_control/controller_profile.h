#pragma once

#include <string>

#include <space_assembly_common/config_resolution.h>
#include <xmlrpcpp/XmlRpcValue.h>

#include "space_assembly_control/impedance_algorithm.h"

namespace ros {
class NodeHandle;
}

namespace space_assembly_control {

using ConfigSource = space_assembly_common::ConfigSource;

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

// Applies one explicitly selected legacy impedance file above a canonical
// configuration. Physical wrench scaling and other safety exceptions are
// validated separately before this conversion. Output is transactional.
bool applyLegacyImpedanceConfiguration(
    const XmlRpc::XmlRpcValue &legacy_controller,
    ResolvedControllerConfiguration *configuration, std::string *detail);

bool loadControllerConfiguration(
    const ros::NodeHandle &controller_config_nh,
    const ros::NodeHandle &advanced_config_nh,
    const ros::NodeHandle &override_nh,
    ResolvedControllerConfiguration *configuration, std::string *detail);

} // namespace space_assembly_control
