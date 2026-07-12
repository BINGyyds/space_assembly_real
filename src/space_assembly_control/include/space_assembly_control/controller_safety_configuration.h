#pragma once

#include <string>

#include <space_assembly_common/config_resolution.h>
#include <xmlrpcpp/XmlRpcValue.h>

#include "space_assembly_control/torque_safety_guard.h"

namespace space_assembly_control {

struct ResolvedControllerSafetyConfiguration {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  TorqueSafetyLimits limits;
  space_assembly_common::ResolvedParameter absolute_torque_limit;
  space_assembly_common::ResolvedParameter max_torque_rate;
};

// Resolves immutable robot-profile limits, an optional explicit legacy
// controller/impedance pair, then optional launch scalar overrides. Every
// selected torque limit must remain within the compiled approved hard caps.
// Legacy collision fields are ignored and measured-wrench feedback remains a
// fail-closed safety exception. Output is transactional.
bool resolveControllerSafetyConfiguration(
    const XmlRpc::XmlRpcValue &robot_profile,
    const XmlRpc::XmlRpcValue *legacy_controller,
    const XmlRpc::XmlRpcValue *legacy_impedance,
    const XmlRpc::XmlRpcValue *scalar_overrides,
    ResolvedControllerSafetyConfiguration *configuration,
    std::string *warning, std::string *detail);

}  // namespace space_assembly_control
