#include "space_assembly_common/interface_names.h"

#include <utility>

#include "space_assembly_common/robot_profile.h"

namespace space_assembly_common {
namespace {

bool fail(std::string *detail, const std::string &message) {
  if (detail != nullptr) {
    *detail = message;
  }
  return false;
}

std::string joinInterface(const std::string &root, const char *relative_name) {
  return root + "/" + relative_name;
}

}  // namespace

bool makeInterfaceNames(const std::string &interface_namespace,
                        InterfaceNames *names, std::string *detail) {
  if (names == nullptr) {
    return fail(detail, "interface_names output pointer is null");
  }

  std::string canonical_namespace = interface_namespace;
  if (canonical_namespace.size() > 1 &&
      canonical_namespace.back() == '/') {
    canonical_namespace.pop_back();
  }

  std::string namespace_detail;
  if (!validateAbsoluteRobotConfigNamespace(canonical_namespace,
                                            &namespace_detail)) {
    return fail(detail, "interface_namespace '" + interface_namespace +
                            "': " + namespace_detail);
  }

  InterfaceNames candidate;
  candidate.trajectory =
      joinInterface(canonical_namespace, "control/trajectory");
  candidate.controller_status =
      joinInterface(canonical_namespace, "control/status");
  candidate.controller_cancel =
      joinInterface(canonical_namespace, "control/cancel");
  candidate.controller_diagnostics =
      joinInterface(canonical_namespace, "control/diagnostics");
  candidate.planner_command =
      joinInterface(canonical_namespace, "planner/command");
  candidate.planner_status =
      joinInterface(canonical_namespace, "planner/status");
  candidate.raw_wrench =
      joinInterface(canonical_namespace, "ft_sensor/raw");
  candidate.contact_wrench =
      joinInterface(canonical_namespace, "ft_sensor/contact_wrench");
  candidate.contact_state =
      joinInterface(canonical_namespace, "data/contact_state");
  candidate.trajectory_error =
      joinInterface(canonical_namespace, "data/trajectory_error");
  candidate.hardware_safety_status =
      joinInterface(canonical_namespace, "hardware/safety_status");

  *names = std::move(candidate);
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

}  // namespace space_assembly_common
