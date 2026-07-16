#include "space_assembly_control/controller_configuration.h"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <sstream>
#include <string>
#include <utility>

#include <ros/node_handle.h>

namespace space_assembly_control {
namespace {

using XmlValue = XmlRpc::XmlRpcValue;

bool fail(std::string *detail, const std::string &message) {
  if (detail != nullptr) {
    *detail = message;
  }
  return false;
}

bool asciiLetter(unsigned char character) noexcept {
  return (character >= 'A' && character <= 'Z') ||
         (character >= 'a' && character <= 'z');
}

bool asciiDigit(unsigned char character) noexcept {
  return character >= '0' && character <= '9';
}

bool validIdentifier(const std::string &value) noexcept {
  if (value.empty()) {
    return false;
  }
  for (std::size_t index = 0; index < value.size(); ++index) {
    const unsigned char character = static_cast<unsigned char>(value[index]);
    if ((index == 0U && !asciiLetter(character)) ||
        (index > 0U && !asciiLetter(character) && !asciiDigit(character) &&
         character != '_')) {
      return false;
    }
  }
  return true;
}

bool hasOnlyKeys(const XmlValue &value,
                 std::initializer_list<const char *> allowed,
                 const std::string &path, std::string *detail) {
  if (value.getType() != XmlValue::TypeStruct) {
    return fail(detail, path + ": expected struct");
  }
  for (auto iterator = value.begin(); iterator != value.end(); ++iterator) {
    bool known = false;
    for (const char *key : allowed) {
      if (iterator->first == key) {
        known = true;
        break;
      }
    }
    if (!known) {
      return fail(detail, path + "." + iterator->first + ": unknown key");
    }
  }
  return true;
}

bool requireMember(const XmlValue &value, const std::string &key,
                   const std::string &path, std::string *detail) {
  return value.hasMember(key) || fail(detail, path + ": missing required key");
}

bool parseNumber(const XmlValue &value, const std::string &path, double *output,
                 std::string *detail) {
  if (output == nullptr) {
    return fail(detail, path + ": internal output is null");
  }
  double candidate = 0.0;
  if (value.getType() == XmlValue::TypeInt) {
    candidate = static_cast<int>(value);
  } else if (value.getType() == XmlValue::TypeDouble) {
    candidate = static_cast<double>(value);
  } else {
    return fail(detail, path + ": expected numeric value");
  }
  if (!std::isfinite(candidate)) {
    return fail(detail, path + ": value must be finite");
  }
  *output = candidate;
  return true;
}

bool parseNonnegative(const XmlValue &value, const std::string &path,
                      double *output, std::string *detail) {
  double candidate = 0.0;
  if (!parseNumber(value, path, &candidate, detail)) {
    return false;
  }
  if (candidate < 0.0) {
    return fail(detail, path + ": value must be nonnegative");
  }
  *output = candidate;
  return true;
}

bool parsePositive(const XmlValue &value, const std::string &path,
                   double *output, std::string *detail) {
  double candidate = 0.0;
  if (!parseNumber(value, path, &candidate, detail)) {
    return false;
  }
  if (candidate <= 0.0) {
    return fail(detail, path + ": value must be positive");
  }
  *output = candidate;
  return true;
}

bool parseDiagonal6(const XmlValue &value, const std::string &path,
                    bool positive, math::Matrix6d *output,
                    std::string *detail) {
  if (output == nullptr) {
    return fail(detail, path + ": internal output is null");
  }
  if (value.getType() != XmlValue::TypeArray || value.size() != 6) {
    return fail(detail, path + ": expected numeric array of length 6");
  }
  math::Matrix6d candidate = math::Matrix6d::Zero();
  for (int index = 0; index < 6; ++index) {
    double parsed = 0.0;
    const std::string element_path = path + "[" + std::to_string(index) + "]";
    const bool valid =
        positive
            ? parsePositive(value[index], element_path, &parsed, detail)
            : parseNonnegative(value[index], element_path, &parsed, detail);
    if (!valid) {
      return false;
    }
    candidate(index, index) = parsed;
  }
  *output = candidate;
  return true;
}

bool parseVector7WithinCap(const XmlValue &value, const std::string &path,
                           const math::Vector7d &hard_cap,
                           math::Vector7d *output, std::string *detail) {
  if (output == nullptr) {
    return fail(detail, path + ": internal output is null");
  }
  if (value.getType() != XmlValue::TypeArray || value.size() != 7) {
    return fail(detail, path + ": expected numeric array of length 7");
  }
  math::Vector7d candidate = math::Vector7d::Zero();
  for (int index = 0; index < 7; ++index) {
    double parsed = 0.0;
    const std::string element_path = path + "[" + std::to_string(index) + "]";
    if (!parsePositive(value[index], element_path, &parsed, detail)) {
      return false;
    }
    if (parsed > hard_cap[index]) {
      std::ostringstream message;
      message << element_path << ": value " << parsed
              << " exceeds compiled hard cap " << hard_cap[index]
              << " (startup is rejected; values are never clipped)";
      return fail(detail, message.str());
    }
    candidate[index] = parsed;
  }
  *output = candidate;
  return true;
}

bool parseControllerLeaf(const XmlValue &controller,
                         const std::string &controller_leaf,
                         double jacobian_dot_cutoff_hz,
                         AlgorithmProfile *output, std::string *detail) {
  if (output == nullptr) {
    return fail(detail, "controller: internal output is null");
  }
  ControllerType selected_type = ControllerType::kClassicalImpedance;
  if (controller_leaf == "classical") {
    selected_type = ControllerType::kClassicalImpedance;
  } else if (controller_leaf == "se3") {
    selected_type = ControllerType::kSe3Impedance;
  } else {
    return fail(detail, "controller leaf must be exactly classical or se3");
  }

  for (const char *key : {"algorithm", "stiffness", "damping", "nullspace"}) {
    if (!requireMember(controller, key, std::string("controller.") + key,
                       detail)) {
      return false;
    }
  }
  if (controller["algorithm"].getType() != XmlValue::TypeString) {
    return fail(detail, "controller.algorithm: expected string");
  }
  const std::string algorithm =
      static_cast<std::string>(controller["algorithm"]);
  if (algorithm != controller_leaf) {
    return fail(detail, "controller.algorithm must exactly match the "
                        "selected controller leaf");
  }
  if (controller_leaf == "classical") {
    if (!hasOnlyKeys(controller,
                     {"algorithm", "stiffness", "damping", "nullspace"},
                     "controller", detail)) {
      return false;
    }
  } else if (!hasOnlyKeys(controller,
                          {"algorithm", "stiffness", "damping", "nullspace",
                           "apparent_inertia"},
                          "controller", detail)) {
    return false;
  }

  AlgorithmProfile candidate;
  candidate.controller_type = selected_type;
  if (!parseDiagonal6(controller["stiffness"], "controller.stiffness", false,
                      &candidate.nominal_stiffness, detail) ||
      !parseDiagonal6(controller["damping"], "controller.damping", false,
                      &candidate.nominal_damping, detail)) {
    return false;
  }

  const XmlValue &nullspace = controller["nullspace"];
  if (!hasOnlyKeys(nullspace, {"stiffness", "damping"}, "controller.nullspace",
                   detail) ||
      !requireMember(nullspace, "stiffness", "controller.nullspace.stiffness",
                     detail) ||
      !requireMember(nullspace, "damping", "controller.nullspace.damping",
                     detail) ||
      !parseNonnegative(nullspace["stiffness"],
                        "controller.nullspace.stiffness",
                        &candidate.nullspace.stiffness, detail) ||
      !parseNonnegative(nullspace["damping"], "controller.nullspace.damping",
                        &candidate.nullspace.damping, detail)) {
    return false;
  }

  candidate.native_apparent_inertia = math::Matrix6d::Identity();
  if (selected_type == ControllerType::kSe3Impedance) {
    if (!requireMember(controller, "apparent_inertia",
                       "controller.apparent_inertia", detail) ||
        !parseDiagonal6(controller["apparent_inertia"],
                        "controller.apparent_inertia", true,
                        &candidate.native_apparent_inertia, detail)) {
      return false;
    }
  }

  candidate.classical_config.nullspace = candidate.nullspace;
  candidate.classical_config.pseudoinverse_damping = kPseudoinverseDamping;
  candidate.classical_config.jacobian_dot_cutoff_hz = jacobian_dot_cutoff_hz;
  candidate.se3_config.nullspace = candidate.nullspace;
  candidate.se3_config.native_apparent_inertia =
      candidate.native_apparent_inertia;
  candidate.se3_config.pseudoinverse_damping = kPseudoinverseDamping;
  candidate.se3_config.operational_space_damping = kOperationalSpaceDamping;
  candidate.se3_config.jacobian_dot_cutoff_hz = jacobian_dot_cutoff_hz;
  *output = std::move(candidate);
  return true;
}

bool parseFilters(const XmlValue *filters, double *cutoff,
                  std::string *detail) {
  if (cutoff == nullptr) {
    return fail(detail, "filters: internal output is null");
  }
  double candidate = kDefaultJacobianDotCutoffHz;
  if (filters == nullptr || filters->getType() == XmlValue::TypeInvalid) {
    *cutoff = candidate;
    return true;
  }
  if (!hasOnlyKeys(*filters, {"jacobian_dot_cutoff_hz"}, "filters", detail)) {
    return false;
  }
  if (filters->hasMember("jacobian_dot_cutoff_hz") &&
      !parseNonnegative((*filters)["jacobian_dot_cutoff_hz"],
                        "filters.jacobian_dot_cutoff_hz", &candidate, detail)) {
    return false;
  }
  *cutoff = candidate;
  return true;
}

bool parseDiagnostics(const XmlValue &diagnostics,
                      ControllerRuntimeConfiguration *runtime,
                      std::string *detail) {
  if (runtime == nullptr) {
    return fail(detail, "diagnostics: internal runtime output is null");
  }
  if (!hasOnlyKeys(diagnostics, {"enabled", "publish_rate"},
                   "control.diagnostics", detail) ||
      !requireMember(diagnostics, "enabled", "control.diagnostics.enabled",
                     detail) ||
      !requireMember(diagnostics, "publish_rate",
                     "control.diagnostics.publish_rate", detail)) {
    return false;
  }
  if (diagnostics["enabled"].getType() != XmlValue::TypeBoolean) {
    return fail(detail, "control.diagnostics.enabled: expected boolean");
  }
  double publish_rate = 0.0;
  if (!parsePositive(diagnostics["publish_rate"],
                     "control.diagnostics.publish_rate", &publish_rate,
                     detail)) {
    return false;
  }
  runtime->diagnostics_enabled = static_cast<bool>(diagnostics["enabled"]);
  runtime->diagnostics_publish_rate = publish_rate;
  return true;
}

bool parseSafetyRoot(const XmlValue &safety,
                     ResolvedControllerConfiguration *output,
                     std::string *detail) {
  if (output == nullptr) {
    return fail(detail, "safety: internal output is null");
  }
  if (!hasOnlyKeys(safety,
                   {"schema_version", "profile_id", "profile_version",
                    "approved", "software_torque_limits",
                    "trajectory_error_limits", "collision"},
                   "safety", detail)) {
    return false;
  }
  for (const char *key :
       {"schema_version", "profile_id", "profile_version", "approved",
        "software_torque_limits", "trajectory_error_limits"}) {
    if (!requireMember(safety, key, std::string("safety.") + key, detail)) {
      return false;
    }
  }
  if (safety["schema_version"].getType() != XmlValue::TypeInt ||
      static_cast<int>(safety["schema_version"]) != 1) {
    return fail(detail, "safety.schema_version: expected integer 1");
  }
  if (safety["profile_id"].getType() != XmlValue::TypeString) {
    return fail(detail, "safety.profile_id: expected identifier string");
  }
  const std::string profile_id = static_cast<std::string>(safety["profile_id"]);
  if (!validIdentifier(profile_id)) {
    return fail(detail, "safety.profile_id: expected "
                        "[A-Za-z][A-Za-z0-9_]*");
  }
  if (safety["profile_version"].getType() != XmlValue::TypeInt) {
    return fail(detail, "safety.profile_version: expected positive integer");
  }
  const int profile_version = static_cast<int>(safety["profile_version"]);
  if (profile_version <= 0) {
    return fail(detail, "safety.profile_version: expected positive integer");
  }
  if (safety["approved"].getType() != XmlValue::TypeBoolean ||
      !static_cast<bool>(safety["approved"])) {
    return fail(detail, "safety.approved: expected true");
  }
  if (safety.hasMember("collision") &&
      safety["collision"].getType() != XmlValue::TypeStruct) {
    return fail(detail, "safety.collision: expected struct");
  }

  const XmlValue &torque = safety["software_torque_limits"];
  if (!hasOnlyKeys(torque, {"absolute_torque_limit", "max_torque_rate"},
                   "safety.software_torque_limits", detail) ||
      !requireMember(torque, "absolute_torque_limit",
                     "safety.software_torque_limits.absolute_torque_limit",
                     detail) ||
      !requireMember(torque, "max_torque_rate",
                     "safety.software_torque_limits.max_torque_rate", detail)) {
    return false;
  }
  const TorqueSafetyHardLimits &hard_caps = approvedTorqueSafetyHardLimits();
  TorqueSafetyLimits limits;
  if (!parseVector7WithinCap(
          torque["absolute_torque_limit"],
          "safety.software_torque_limits.absolute_torque_limit",
          hard_caps.absolute, &limits.absolute, detail) ||
      !parseVector7WithinCap(torque["max_torque_rate"],
                             "safety.software_torque_limits.max_torque_rate",
                             hard_caps.rate, &limits.rate, detail)) {
    return false;
  }

  const XmlValue &trajectory = safety["trajectory_error_limits"];
  if (!hasOnlyKeys(trajectory, {"max_position_error", "max_orientation_error"},
                   "safety.trajectory_error_limits", detail) ||
      !requireMember(trajectory, "max_position_error",
                     "safety.trajectory_error_limits.max_position_error",
                     detail) ||
      !requireMember(trajectory, "max_orientation_error",
                     "safety.trajectory_error_limits.max_orientation_error",
                     detail)) {
    return false;
  }
  double max_position_error = 0.0;
  double max_orientation_error = 0.0;
  if (!parsePositive(trajectory["max_position_error"],
                     "safety.trajectory_error_limits.max_position_error",
                     &max_position_error, detail) ||
      !parsePositive(trajectory["max_orientation_error"],
                     "safety.trajectory_error_limits.max_orientation_error",
                     &max_orientation_error, detail)) {
    return false;
  }
  if (max_position_error > kMaxPositionErrorHardCap) {
    return fail(detail,
                "safety.trajectory_error_limits.max_position_error exceeds "
                "compiled hard cap 0.05 (values are never clipped)");
  }
  if (max_orientation_error > kMaxOrientationErrorHardCap) {
    return fail(detail,
                "safety.trajectory_error_limits.max_orientation_error "
                "exceeds compiled hard cap 0.35 (values are never clipped)");
  }

  output->torque_safety_limits = limits;
  output->runtime.max_position_error = max_position_error;
  output->runtime.max_orientation_error = max_orientation_error;
  output->safety.schema_version = 1;
  output->safety.profile_id = profile_id;
  output->safety.profile_version = static_cast<std::int32_t>(profile_version);
  output->safety.approved = true;
  return true;
}

bool controllerSelectionFromNamespace(const std::string &controller_namespace,
                                      std::string *control_root,
                                      std::string *controller_leaf,
                                      std::string *detail) {
  if (control_root == nullptr || controller_leaf == nullptr) {
    return fail(detail, "controller namespace: internal output is null");
  }
  std::string namespace_detail;
  if (!validateAbsoluteControllerNamespace(controller_namespace,
                                           &namespace_detail)) {
    return fail(detail, "controller namespace: " + namespace_detail);
  }
  const std::string marker = "/controllers/";
  const std::size_t marker_position = controller_namespace.rfind(marker);
  if (marker_position == std::string::npos ||
      marker_position + marker.size() >= controller_namespace.size() ||
      controller_namespace.find('/', marker_position + marker.size()) !=
          std::string::npos) {
    return fail(detail,
                "controller namespace must end in /controllers/classical "
                "or /controllers/se3");
  }
  const std::string leaf =
      controller_namespace.substr(marker_position + marker.size());
  if (leaf != "classical" && leaf != "se3") {
    return fail(detail, "controller namespace leaf must be classical or se3");
  }
  const std::string root = controller_namespace.substr(0U, marker_position);
  if (root.empty()) {
    return fail(detail, "controller namespace control root is empty");
  }
  *control_root = root;
  *controller_leaf = leaf;
  return true;
}

} // namespace

bool parseControllerConfiguration(const XmlRpc::XmlRpcValue &controller,
                                  const XmlRpc::XmlRpcValue &safety,
                                  const std::string &controller_leaf,
                                  const XmlRpc::XmlRpcValue *filters,
                                  ResolvedControllerConfiguration *output,
                                  std::string *detail) {
  if (output == nullptr) {
    return fail(detail, "controller configuration output is null");
  }

  ResolvedControllerConfiguration candidate;

  double jacobian_dot_cutoff_hz = kDefaultJacobianDotCutoffHz;
  if (!parseFilters(filters, &jacobian_dot_cutoff_hz, detail) ||
      !parseControllerLeaf(controller, controller_leaf, jacobian_dot_cutoff_hz,
                           &candidate.algorithm_profile, detail) ||
      !parseSafetyRoot(safety, &candidate, detail)) {
    return false;
  }

  *output = std::move(candidate);
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

bool parseControlRootConfiguration(const XmlRpc::XmlRpcValue &control,
                                   const XmlRpc::XmlRpcValue &safety,
                                   const std::string &controller_leaf,
                                   ResolvedControllerConfiguration *output,
                                   std::string *detail) {
  if (output == nullptr) {
    return fail(detail, "control configuration output is null");
  }
  if (!hasOnlyKeys(control,
                   {"schema_version", "controllers", "filters", "diagnostics"},
                   "control", detail)) {
    return false;
  }
  for (const char *key :
       {"schema_version", "controllers", "filters", "diagnostics"}) {
    if (!requireMember(control, key, std::string("control.") + key, detail)) {
      return false;
    }
  }
  if (control["schema_version"].getType() != XmlValue::TypeInt ||
      static_cast<int>(control["schema_version"]) != 1) {
    return fail(detail, "control.schema_version: expected integer 1");
  }

  const XmlValue &controllers = control["controllers"];
  if (!hasOnlyKeys(controllers, {"classical", "se3", "admittance"},
                   "control.controllers", detail) ||
      !requireMember(controllers, "classical", "control.controllers.classical",
                     detail) ||
      !requireMember(controllers, "se3", "control.controllers.se3", detail)) {
    return false;
  }
  if (controller_leaf != "classical" && controller_leaf != "se3") {
    return fail(detail, "controller leaf must be exactly classical or se3");
  }

  const XmlValue &filters = control["filters"];
  if (!hasOnlyKeys(filters, {"jacobian_dot_cutoff_hz"}, "control.filters",
                   detail) ||
      !requireMember(filters, "jacobian_dot_cutoff_hz",
                     "control.filters.jacobian_dot_cutoff_hz", detail)) {
    return false;
  }
  double cutoff_hz = 0.0;
  AlgorithmProfile classical_profile;
  AlgorithmProfile se3_profile;
  if (!parseFilters(&filters, &cutoff_hz, detail) ||
      !parseControllerLeaf(controllers["classical"], "classical", cutoff_hz,
                           &classical_profile, detail) ||
      !parseControllerLeaf(controllers["se3"], "se3", cutoff_hz, &se3_profile,
                           detail)) {
    return false;
  }

  ResolvedControllerConfiguration candidate;
  if (!parseControllerConfiguration(controllers[controller_leaf], safety,
                                    controller_leaf, &filters, &candidate,
                                    detail) ||
      !parseDiagnostics(control["diagnostics"], &candidate.runtime, detail)) {
    return false;
  }
  *output = std::move(candidate);
  return true;
}

bool loadControllerConfiguration(const ros::NodeHandle &controller_nh,
                                 const ros::NodeHandle &safety_nh,
                                 ResolvedControllerConfiguration *output,
                                 std::string *detail) {
  if (output == nullptr) {
    return fail(detail, "controller configuration output is null");
  }

  std::string control_root;
  std::string controller_leaf;
  if (!controllerSelectionFromNamespace(controller_nh.getNamespace(),
                                        &control_root, &controller_leaf,
                                        detail)) {
    return false;
  }
  std::string safety_namespace_detail;
  if (!validateAbsoluteControllerNamespace(safety_nh.getNamespace(),
                                           &safety_namespace_detail)) {
    return fail(detail, "safety namespace: " + safety_namespace_detail);
  }

  XmlValue control;
  XmlValue safety;
  ros::NodeHandle control_nh(control_root);
  if (!control_nh.getParam("", control)) {
    return fail(detail, "control namespace root is missing: " + control_root);
  }
  if (!safety_nh.getParam("", safety)) {
    return fail(detail, "safety namespace root is missing: " +
                            safety_nh.getNamespace());
  }

  std::string parse_detail;
  ResolvedControllerConfiguration candidate;
  if (!parseControlRootConfiguration(control, safety, controller_leaf,
                                     &candidate, &parse_detail)) {
    return fail(detail, "control '" + control_root + "', safety '" +
                            safety_nh.getNamespace() + "': " + parse_detail);
  }

  *output = std::move(candidate);
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

bool validateAbsoluteControllerNamespace(const std::string &value,
                                         std::string *detail) {
  if (value.size() <= 1U || value.front() != '/' || value.back() == '/') {
    return fail(detail, "namespace must be absolute, non-root, and have no "
                        "trailing slash");
  }
  std::size_t segment_begin = 1U;
  while (segment_begin < value.size()) {
    const std::size_t separator = value.find('/', segment_begin);
    const std::size_t segment_end =
        separator == std::string::npos ? value.size() : separator;
    const std::string segment =
        value.substr(segment_begin, segment_end - segment_begin);
    if (!validIdentifier(segment)) {
      return fail(detail, "namespace segment '" + segment +
                              "' is not a valid ROS identifier");
    }
    if (separator == std::string::npos) {
      break;
    }
    segment_begin = separator + 1U;
  }
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

} // namespace space_assembly_control
