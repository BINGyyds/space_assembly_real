#pragma once

#include <string>
#include <vector>

#include <xmlrpcpp/XmlRpcValue.h>

#include "space_assembly_common/config_resolution.h"

namespace space_assembly_control {

inline constexpr double kMaxPositionErrorHardCap = 0.05;
inline constexpr double kMaxOrientationErrorHardCap = 0.35;

struct ResolvedControllerRuntimeConfiguration {
  double command_timeout = 0.25;
  double status_publish_rate = 50.0;
  double no_reference_joint_stiffness = 20.0;
  double no_reference_joint_damping = 5.0;
  bool diagnostics_enabled = false;
  double diagnostics_publish_rate = 100.0;
  double max_position_error = kMaxPositionErrorHardCap;
  double max_orientation_error = kMaxOrientationErrorHardCap;
  std::vector<space_assembly_common::ResolvedParameter> parameters;
};

// Strictly resolves code defaults, an explicitly selected legacy controller /
// impedance file and explicit scalar overrides. Every present runtime key is
// type-checked and allowlisted before precedence is applied. Values above the
// immutable trajectory-error caps fail even when a higher-priority source
// would otherwise hide them. Output and warning are transactional.
bool resolveControllerRuntimeConfiguration(
    const XmlRpc::XmlRpcValue *legacy_controller,
    const XmlRpc::XmlRpcValue *legacy_impedance,
    const XmlRpc::XmlRpcValue *scalar_overrides,
    ResolvedControllerRuntimeConfiguration *configuration,
    std::string *warning, std::string *detail);

}  // namespace space_assembly_control
