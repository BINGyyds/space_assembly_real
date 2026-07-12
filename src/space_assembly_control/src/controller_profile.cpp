#include "space_assembly_control/controller_profile.h"

#include <algorithm>
#include <cmath>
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

bool hasOnlyKeys(const XmlValue &value,
                 const std::initializer_list<const char *> allowed,
                 const std::string &prefix, std::string *detail) {
  for (auto iterator = value.begin(); iterator != value.end(); ++iterator) {
    const bool recognized =
        std::any_of(allowed.begin(), allowed.end(), [&](const char *key) {
          return iterator->first == key;
        });
    if (!recognized) {
      return fail(detail, prefix + iterator->first + ": unknown key");
    }
  }
  return true;
}

bool requireMember(const XmlValue &value, const std::string &key,
                   const std::string &path, std::string *detail) {
  if (!value.hasMember(key)) {
    return fail(detail, path + ": missing required key");
  }
  return true;
}

bool parseSchemaVersion(const XmlValue &root, const std::string &path,
                        int *schema_version, std::string *detail) {
  if (!requireMember(root, "schema_version", path, detail)) {
    return false;
  }
  const XmlValue &value = root["schema_version"];
  if (value.getType() != XmlValue::TypeInt) {
    return fail(detail, path + ": expected integer 1");
  }
  const int parsed = static_cast<int>(value);
  if (parsed != 1) {
    return fail(detail, path + ": unsupported schema version (expected 1)");
  }
  *schema_version = parsed;
  return true;
}

bool parseNumber(const XmlValue &value, const std::string &path,
                 const bool strictly_positive, double *output,
                 std::string *detail) {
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
  if ((strictly_positive && candidate <= 0.0) ||
      (!strictly_positive && candidate < 0.0)) {
    return fail(detail, path +
                            (strictly_positive
                                 ? ": value must be strictly positive"
                                 : ": value must be non-negative"));
  }
  *output = candidate;
  return true;
}

bool parseDiagonal(const XmlValue &value, const std::string &path,
                   const bool strictly_positive, math::Matrix6d *output,
                   std::string *detail) {
  if (value.getType() != XmlValue::TypeArray) {
    return fail(detail, path + ": expected array of exactly six numbers");
  }
  if (value.size() != 6) {
    return fail(detail, path + ": expected array length 6");
  }
  math::Vector6d diagonal;
  for (int index = 0; index < 6; ++index) {
    std::ostringstream element_path;
    element_path << path << '[' << index << ']';
    if (!parseNumber(value[index], element_path.str(), strictly_positive,
                     &diagonal[index], detail)) {
      return false;
    }
  }
  *output = diagonal.asDiagonal();
  return true;
}

bool parseFrame(const XmlValue &value, const std::string &path,
                const bool allow_empty, ComplianceFrame *output,
                bool *was_empty, std::string *detail) {
  if (value.getType() != XmlValue::TypeString) {
    return fail(detail, path + ": expected exact string base|tool");
  }
  const std::string frame = static_cast<std::string>(value);
  if (allow_empty && frame.empty()) {
    *was_empty = true;
    return true;
  }
  *was_empty = false;
  if (frame == "base") {
    *output = ComplianceFrame::kBase;
    return true;
  }
  if (frame == "tool") {
    *output = ComplianceFrame::kTool;
    return true;
  }
  return fail(detail, path + ": expected exact lowercase base|tool");
}

bool parseAdvanced(const XmlValue &advanced, AlgorithmProfile *profile,
                   std::string *detail) {
  if (advanced.getType() != XmlValue::TypeStruct) {
    return fail(detail, "advanced: expected struct");
  }
  if (!hasOnlyKeys(advanced,
                   {"schema_version", "pseudoinverse_damping",
                    "operational_space_damping", "jacobian_dot_cutoff_hz"},
                   "advanced.", detail)) {
    return false;
  }
  int schema_version = 0;
  if (!parseSchemaVersion(advanced, "advanced.schema_version",
                          &schema_version, detail)) {
    return false;
  }

  double pseudoinverse_damping = 0.0;
  double operational_space_damping = 0.0;
  double jacobian_dot_cutoff_hz = 0.0;
  for (const char *key : {"pseudoinverse_damping",
                          "operational_space_damping",
                          "jacobian_dot_cutoff_hz"}) {
    const std::string path = std::string("advanced.") + key;
    if (!requireMember(advanced, key, path, detail)) {
      return false;
    }
  }
  if (!parseNumber(advanced["pseudoinverse_damping"],
                   "advanced.pseudoinverse_damping", false,
                   &pseudoinverse_damping, detail) ||
      !parseNumber(advanced["operational_space_damping"],
                   "advanced.operational_space_damping", false,
                   &operational_space_damping, detail) ||
      !parseNumber(advanced["jacobian_dot_cutoff_hz"],
                   "advanced.jacobian_dot_cutoff_hz", false,
                   &jacobian_dot_cutoff_hz, detail)) {
    return false;
  }

  profile->classical_config.pseudoinverse_damping = pseudoinverse_damping;
  profile->classical_config.jacobian_dot_cutoff_hz =
      jacobian_dot_cutoff_hz;
  profile->se3_config.pseudoinverse_damping = pseudoinverse_damping;
  profile->se3_config.operational_space_damping =
      operational_space_damping;
  profile->se3_config.jacobian_dot_cutoff_hz = jacobian_dot_cutoff_hz;
  return true;
}

bool parseOverrides(const XmlValue *overrides,
                    ResolvedControllerConfiguration *candidate,
                    std::string *detail) {
  if (overrides == nullptr || overrides->getType() == XmlValue::TypeInvalid) {
    return true;
  }
  if (overrides->getType() != XmlValue::TypeStruct) {
    return fail(detail, "overrides: expected struct or null");
  }
  // Non-strategy override sections are validated by the dedicated safety and
  // runtime resolvers during the same transactional startup. They are allowed
  // here only so one isolated override root can be shared without overlaying
  // the canonical controller profile.
  if (!hasOnlyKeys(*overrides,
                   {"control_frame", "controller", "diagnostics", "safety",
                    "external_wrench_feedback"},
                   "overrides.", detail)) {
    return false;
  }
  if (!overrides->hasMember("control_frame")) {
    return true;
  }
  ComplianceFrame overridden_frame = candidate->compliance_frame;
  bool was_empty = false;
  if (!parseFrame((*overrides)["control_frame"],
                  "overrides.control_frame", true, &overridden_frame,
                  &was_empty, detail)) {
    return false;
  }
  if (!was_empty) {
    candidate->compliance_frame = overridden_frame;
    candidate->control_frame_source = ConfigSource::kExplicitScalar;
  }
  return true;
}

} // namespace

bool parseControllerConfiguration(
    const XmlRpc::XmlRpcValue &controller,
    const XmlRpc::XmlRpcValue &advanced,
    const XmlRpc::XmlRpcValue *scalar_overrides,
    ResolvedControllerConfiguration *configuration, std::string *detail) {
  if (configuration == nullptr) {
    return fail(detail, "output: configuration pointer is null");
  }
  if (controller.getType() != XmlValue::TypeStruct) {
    return fail(detail, "controller: expected struct");
  }
  if (!hasOnlyKeys(controller,
                   {"schema_version", "profile_name", "algorithm",
                    "control_frame", "stiffness", "damping", "nullspace",
                    "apparent_inertia"},
                   "controller.", detail)) {
    return false;
  }

  ResolvedControllerConfiguration candidate;
  if (!parseSchemaVersion(controller, "schema_version",
                          &candidate.schema_version, detail)) {
    return false;
  }
  for (const char *key : {"profile_name", "algorithm", "control_frame",
                          "stiffness", "damping", "nullspace"}) {
    if (!requireMember(controller, key, key, detail)) {
      return false;
    }
  }

  if (controller["profile_name"].getType() != XmlValue::TypeString) {
    return fail(detail, "profile_name: expected non-empty string");
  }
  candidate.profile_name =
      static_cast<std::string>(controller["profile_name"]);
  if (candidate.profile_name.empty()) {
    return fail(detail, "profile_name: value must be non-empty");
  }

  if (controller["algorithm"].getType() != XmlValue::TypeString) {
    return fail(detail, "algorithm: expected exact string classical|se3");
  }
  const std::string algorithm =
      static_cast<std::string>(controller["algorithm"]);
  if (algorithm == "classical") {
    candidate.algorithm_profile.controller_type =
        ControllerType::kClassicalImpedance;
    if (controller.hasMember("apparent_inertia")) {
      return fail(detail,
                  "apparent_inertia: forbidden for classical algorithm");
    }
  } else if (algorithm == "se3") {
    candidate.algorithm_profile.controller_type = ControllerType::kSe3Impedance;
  } else {
    return fail(detail,
                "algorithm: expected exact lowercase classical|se3");
  }

  bool was_empty = false;
  if (!parseFrame(controller["control_frame"], "control_frame", false,
                  &candidate.compliance_frame, &was_empty, detail)) {
    return false;
  }
  candidate.control_frame_source = ConfigSource::kCanonical;

  if (!parseDiagonal(controller["stiffness"], "stiffness", false,
                     &candidate.algorithm_profile.nominal_stiffness,
                     detail) ||
      !parseDiagonal(controller["damping"], "damping", false,
                     &candidate.algorithm_profile.nominal_damping, detail)) {
    return false;
  }

  const XmlValue &nullspace = controller["nullspace"];
  if (nullspace.getType() != XmlValue::TypeStruct) {
    return fail(detail, "nullspace: expected struct");
  }
  if (!hasOnlyKeys(nullspace, {"stiffness", "damping"}, "nullspace.",
                   detail)) {
    return false;
  }
  for (const char *key : {"stiffness", "damping"}) {
    const std::string path = std::string("nullspace.") + key;
    if (!requireMember(nullspace, key, path, detail)) {
      return false;
    }
  }
  if (!parseNumber(nullspace["stiffness"], "nullspace.stiffness", false,
                   &candidate.algorithm_profile.nullspace.stiffness,
                   detail) ||
      !parseNumber(nullspace["damping"], "nullspace.damping", false,
                   &candidate.algorithm_profile.nullspace.damping, detail)) {
    return false;
  }

  if (candidate.algorithm_profile.controller_type ==
      ControllerType::kSe3Impedance) {
    if (controller.hasMember("apparent_inertia")) {
      if (!parseDiagonal(controller["apparent_inertia"],
                         "apparent_inertia", true,
                         &candidate.algorithm_profile.native_apparent_inertia,
                         detail)) {
        return false;
      }
      const auto diagonal =
          candidate.algorithm_profile.native_apparent_inertia.diagonal();
      if (diagonal.maxCoeff() <= 0.0 ||
          diagonal.minCoeff() / diagonal.maxCoeff() < 1.0e-10) {
        return fail(detail,
                    "apparent_inertia: min/max ratio must be at least 1e-10");
      }
    } else {
      candidate.algorithm_profile.native_apparent_inertia.setIdentity();
    }
  }

  candidate.algorithm_profile.classical_config.nullspace =
      candidate.algorithm_profile.nullspace;
  candidate.algorithm_profile.se3_config.nullspace =
      candidate.algorithm_profile.nullspace;
  candidate.algorithm_profile.se3_config.native_apparent_inertia =
      candidate.algorithm_profile.native_apparent_inertia;
  if (!parseAdvanced(advanced, &candidate.algorithm_profile, detail) ||
      !parseOverrides(scalar_overrides, &candidate, detail)) {
    return false;
  }

  *configuration = std::move(candidate);
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

bool applyLegacyImpedanceConfiguration(
    const XmlRpc::XmlRpcValue &legacy_controller,
    ResolvedControllerConfiguration *configuration, std::string *detail) {
  if (configuration == nullptr) {
    return fail(detail, "legacy output: configuration pointer is null");
  }
  if (legacy_controller.getType() != XmlValue::TypeStruct ||
      !hasOnlyKeys(legacy_controller, {"algorithm"}, "legacy.", detail) ||
      !requireMember(legacy_controller, "algorithm", "legacy.algorithm",
                     detail)) {
    return false;
  }
  const XmlValue &algorithm = legacy_controller["algorithm"];
  if (algorithm.getType() != XmlValue::TypeStruct ||
      !hasOnlyKeys(algorithm, {"impedance"}, "legacy.algorithm.", detail) ||
      !requireMember(algorithm, "impedance",
                     "legacy.algorithm.impedance", detail)) {
    return false;
  }
  const XmlValue &impedance = algorithm["impedance"];
  if (impedance.getType() != XmlValue::TypeStruct ||
      !hasOnlyKeys(impedance, {"type", "parameters"},
                   "legacy.algorithm.impedance.", detail) ||
      !requireMember(impedance, "type", "legacy.algorithm.impedance.type",
                     detail) ||
      !requireMember(impedance, "parameters",
                     "legacy.algorithm.impedance.parameters", detail)) {
    return false;
  }
  if (impedance["type"].getType() != XmlValue::TypeString) {
    return fail(detail,
                "legacy.algorithm.impedance.type: expected classical|se3");
  }
  const std::string type = static_cast<std::string>(impedance["type"]);
  if (type != "classical" && type != "se3") {
    return fail(detail,
                "legacy.algorithm.impedance.type: expected classical|se3");
  }

  const XmlValue &parameters = impedance["parameters"];
  if (parameters.getType() != XmlValue::TypeStruct ||
      !hasOnlyKeys(parameters,
                   {"apparent_inertia", "stiffness", "damping",
                    "nullspace_stiffness", "nullspace_damping",
                    "pseudoinverse_damping",
                    "operational_space_damping",
                    "jacobian_dot_filter_cutoff_hz",
                    "wrench_feedforward_scale",
                    "translational_error_clip",
                    "rotational_error_clip"},
                   "legacy.algorithm.impedance.parameters.", detail)) {
    return false;
  }
  for (const char *key : {"stiffness", "damping", "nullspace_stiffness",
                          "nullspace_damping", "pseudoinverse_damping",
                          "jacobian_dot_filter_cutoff_hz",
                          "wrench_feedforward_scale",
                          "translational_error_clip",
                          "rotational_error_clip"}) {
    if (!requireMember(parameters, key,
                       std::string("legacy.algorithm.impedance.parameters.") +
                           key,
                       detail)) {
      return false;
    }
  }

  ResolvedControllerConfiguration candidate = *configuration;
  candidate.algorithm_profile.controller_type =
      type == "classical" ? ControllerType::kClassicalImpedance
                          : ControllerType::kSe3Impedance;
  if (!parseDiagonal(parameters["stiffness"],
                     "legacy.algorithm.impedance.parameters.stiffness",
                     false,
                     &candidate.algorithm_profile.nominal_stiffness,
                     detail) ||
      !parseDiagonal(parameters["damping"],
                     "legacy.algorithm.impedance.parameters.damping", false,
                     &candidate.algorithm_profile.nominal_damping, detail) ||
      !parseNumber(parameters["nullspace_stiffness"],
                   "legacy.algorithm.impedance.parameters."
                   "nullspace_stiffness",
                   false, &candidate.algorithm_profile.nullspace.stiffness,
                   detail) ||
      !parseNumber(parameters["nullspace_damping"],
                   "legacy.algorithm.impedance.parameters.nullspace_damping",
                   false, &candidate.algorithm_profile.nullspace.damping,
                   detail)) {
    return false;
  }

  double pseudoinverse_damping = 0.0;
  double jacobian_dot_cutoff_hz = 0.0;
  double wrench_feedforward_scale = 0.0;
  double translational_error_clip = 0.0;
  double rotational_error_clip = 0.0;
  if (!parseNumber(parameters["pseudoinverse_damping"],
                   "legacy.algorithm.impedance.parameters."
                   "pseudoinverse_damping",
                   false, &pseudoinverse_damping, detail) ||
      !parseNumber(parameters["jacobian_dot_filter_cutoff_hz"],
                   "legacy.algorithm.impedance.parameters."
                   "jacobian_dot_filter_cutoff_hz",
                   false, &jacobian_dot_cutoff_hz, detail) ||
      !parseNumber(parameters["wrench_feedforward_scale"],
                   "legacy.algorithm.impedance.parameters."
                   "wrench_feedforward_scale",
                   true, &wrench_feedforward_scale, detail) ||
      !parseNumber(parameters["translational_error_clip"],
                   "legacy.algorithm.impedance.parameters."
                   "translational_error_clip",
                   true, &translational_error_clip, detail) ||
      !parseNumber(parameters["rotational_error_clip"],
                   "legacy.algorithm.impedance.parameters."
                   "rotational_error_clip",
                   true, &rotational_error_clip, detail)) {
    return false;
  }
  if (wrench_feedforward_scale != 1.0) {
    return fail(detail,
                "legacy.algorithm.impedance.parameters."
                "wrench_feedforward_scale: non-unit scale is unsupported");
  }

  candidate.algorithm_profile.classical_config.pseudoinverse_damping =
      pseudoinverse_damping;
  candidate.algorithm_profile.classical_config.jacobian_dot_cutoff_hz =
      jacobian_dot_cutoff_hz;
  candidate.algorithm_profile.se3_config.pseudoinverse_damping =
      pseudoinverse_damping;
  candidate.algorithm_profile.se3_config.jacobian_dot_cutoff_hz =
      jacobian_dot_cutoff_hz;
  candidate.algorithm_profile.classical_config.nullspace =
      candidate.algorithm_profile.nullspace;
  candidate.algorithm_profile.se3_config.nullspace =
      candidate.algorithm_profile.nullspace;

  if (type == "classical") {
    if (parameters.hasMember("apparent_inertia") ||
        parameters.hasMember("operational_space_damping")) {
      return fail(detail,
                  "legacy classical impedance forbids SE(3)-only inertia or "
                  "operational-space damping");
    }
    candidate.algorithm_profile.native_apparent_inertia.setIdentity();
  } else {
    if (!requireMember(parameters, "apparent_inertia",
                       "legacy.algorithm.impedance.parameters."
                       "apparent_inertia",
                       detail) ||
        !requireMember(parameters, "operational_space_damping",
                       "legacy.algorithm.impedance.parameters."
                       "operational_space_damping",
                       detail) ||
        !parseDiagonal(parameters["apparent_inertia"],
                       "legacy.algorithm.impedance.parameters."
                       "apparent_inertia",
                       true,
                       &candidate.algorithm_profile.native_apparent_inertia,
                       detail)) {
      return false;
    }
    double operational_space_damping = 0.0;
    if (!parseNumber(parameters["operational_space_damping"],
                     "legacy.algorithm.impedance.parameters."
                     "operational_space_damping",
                     false, &operational_space_damping, detail)) {
      return false;
    }
    const auto diagonal =
        candidate.algorithm_profile.native_apparent_inertia.diagonal();
    if (diagonal.minCoeff() / diagonal.maxCoeff() < 1.0e-10) {
      return fail(detail,
                  "legacy apparent_inertia: min/max ratio must be at least "
                  "1e-10");
    }
    candidate.algorithm_profile.se3_config.operational_space_damping =
        operational_space_damping;
    candidate.algorithm_profile.se3_config.native_apparent_inertia =
        candidate.algorithm_profile.native_apparent_inertia;
  }

  *configuration = std::move(candidate);
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

bool loadControllerConfiguration(
    const ros::NodeHandle &controller_config_nh,
    const ros::NodeHandle &advanced_config_nh,
    const ros::NodeHandle &override_nh,
    ResolvedControllerConfiguration *configuration, std::string *detail) {
  const std::string context =
      "controller namespace '" + controller_config_nh.getNamespace() +
      "', advanced namespace '" + advanced_config_nh.getNamespace() + "': ";
  if (configuration == nullptr) {
    return fail(detail, context + "output: configuration pointer is null");
  }

  XmlValue controller;
  XmlValue advanced;
  XmlValue overrides;
  if (!controller_config_nh.getParam("", controller)) {
    return fail(detail, context + "controller: namespace root is missing");
  }
  if (!advanced_config_nh.getParam("", advanced)) {
    return fail(detail, context + "advanced: namespace root is missing");
  }
  const XmlValue *overrides_ptr =
      override_nh.getParam("", overrides) ? &overrides : nullptr;
  std::string parse_detail;
  ResolvedControllerConfiguration candidate;
  if (!parseControllerConfiguration(controller, advanced, overrides_ptr,
                                    &candidate, &parse_detail)) {
    return fail(detail, context + parse_detail);
  }
  *configuration = std::move(candidate);
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

} // namespace space_assembly_control
