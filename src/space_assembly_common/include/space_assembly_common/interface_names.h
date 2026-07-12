#pragma once

#include <string>

namespace space_assembly_common {

/**
 * @brief Canonical public business interfaces rooted at one validated namespace.
 */
struct InterfaceNames {
  std::string trajectory;
  std::string controller_status;
  std::string controller_cancel;
  std::string controller_diagnostics;
  std::string planner_command;
  std::string planner_status;
  std::string raw_wrench;
  std::string contact_wrench;
  std::string contact_state;
  std::string trajectory_error;
  std::string hardware_safety_status;
};

/**
 * @brief Resolve all public business interfaces transactionally.
 *
 * Exactly one optional trailing slash is accepted. The remaining namespace is
 * validated as an absolute, non-root namespace without normalization.
 */
bool makeInterfaceNames(const std::string &interface_namespace,
                        InterfaceNames *names, std::string *detail);

}  // namespace space_assembly_common
