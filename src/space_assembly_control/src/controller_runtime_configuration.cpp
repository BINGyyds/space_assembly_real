#include "space_assembly_control/controller_runtime_configuration.h"

#include <cmath>
#include <initializer_list>
#include <optional>
#include <sstream>
#include <string>
#include <utility>

namespace space_assembly_control {
namespace {

using XmlValue = XmlRpc::XmlRpcValue;
using Candidate = space_assembly_common::ConfigCandidate;

struct RuntimeCandidates {
  std::optional<Candidate> command_timeout;
  std::optional<Candidate> status_publish_rate;
  std::optional<Candidate> no_reference_joint_stiffness;
  std::optional<Candidate> no_reference_joint_damping;
  std::optional<Candidate> diagnostics_enabled;
  std::optional<Candidate> diagnostics_publish_rate;
  std::optional<Candidate> max_position_error;
  std::optional<Candidate> max_orientation_error;
};

bool fail(std::string *detail, const std::string &message) {
  if (detail != nullptr) {
    *detail = message;
  }
  return false;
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
      known = known || iterator->first == key;
    }
    if (!known) {
      return fail(detail, path + "." + iterator->first +
                              ": unknown configuration key");
    }
  }
  return true;
}

bool parseNumber(const XmlValue &value, const std::string &path,
                 bool allow_zero, double hard_cap, double *output,
                 std::string *detail) {
  double candidate = 0.0;
  if (value.getType() == XmlValue::TypeInt) {
    candidate = static_cast<int>(value);
  } else if (value.getType() == XmlValue::TypeDouble) {
    candidate = static_cast<double>(value);
  } else {
    return fail(detail, path + ": expected numeric value");
  }
  if (!std::isfinite(candidate) ||
      (allow_zero ? candidate < 0.0 : candidate <= 0.0)) {
    return fail(detail, path + (allow_zero
                                    ? ": value must be finite and nonnegative"
                                    : ": value must be finite and positive"));
  }
  if (hard_cap > 0.0 && candidate > hard_cap) {
    std::ostringstream message;
    message << path << '=' << candidate << " exceeds immutable hard cap "
            << hard_cap << "; values are rejected, never clipped";
    return fail(detail, message.str());
  }
  *output = candidate;
  return true;
}

bool parseBoolean(const XmlValue &value, const std::string &path,
                  bool *output, std::string *detail) {
  if (value.getType() != XmlValue::TypeBoolean) {
    return fail(detail, path + ": expected boolean");
  }
  *output = static_cast<bool>(value);
  return true;
}

bool readNumber(const XmlValue &section, const char *key,
                const std::string &path, bool allow_zero, double hard_cap,
                std::optional<Candidate> *output, std::string *detail) {
  if (!section.hasMember(key)) {
    return true;
  }
  double value = 0.0;
  const std::string source_key = path + "." + key;
  if (!parseNumber(section[key], source_key, allow_zero, hard_cap, &value,
                   detail)) {
    return false;
  }
  *output = Candidate{value, source_key};
  return true;
}

bool readBoolean(const XmlValue &section, const char *key,
                 const std::string &path,
                 std::optional<Candidate> *output, std::string *detail) {
  if (!section.hasMember(key)) {
    return true;
  }
  bool value = false;
  const std::string source_key = path + "." + key;
  if (!parseBoolean(section[key], source_key, &value, detail)) {
    return false;
  }
  *output = Candidate{value, source_key};
  return true;
}

bool parseControllerSection(const XmlValue &root, const std::string &root_path,
                            RuntimeCandidates *output, std::string *detail) {
  if (!root.hasMember("controller")) {
    return true;
  }
  const XmlValue &section = root["controller"];
  const std::string path = root_path + ".controller";
  return hasOnlyKeys(section,
                     {"command_timeout", "status_publish_rate",
                      "no_reference_joint_stiffness",
                      "no_reference_joint_damping"},
                     path, detail) &&
         readNumber(section, "command_timeout", path, false, 0.0,
                    &output->command_timeout, detail) &&
         readNumber(section, "status_publish_rate", path, false, 0.0,
                    &output->status_publish_rate, detail) &&
         readNumber(section, "no_reference_joint_stiffness", path, true,
                    0.0, &output->no_reference_joint_stiffness, detail) &&
         readNumber(section, "no_reference_joint_damping", path, true, 0.0,
                    &output->no_reference_joint_damping, detail);
}

bool parseDiagnosticsSection(const XmlValue &root,
                             const std::string &root_path,
                             RuntimeCandidates *output,
                             std::string *detail) {
  if (!root.hasMember("diagnostics")) {
    return true;
  }
  const XmlValue &section = root["diagnostics"];
  const std::string path = root_path + ".diagnostics";
  return hasOnlyKeys(section, {"enabled", "publish_rate"}, path, detail) &&
         readBoolean(section, "enabled", path,
                     &output->diagnostics_enabled, detail) &&
         readNumber(section, "publish_rate", path, false, 0.0,
                    &output->diagnostics_publish_rate, detail);
}

bool parseSafetySection(const XmlValue &root, const std::string &root_path,
                        RuntimeCandidates *output, std::string *detail) {
  if (!root.hasMember("safety")) {
    return true;
  }
  const XmlValue &section = root["safety"];
  const std::string path = root_path + ".safety";
  return hasOnlyKeys(section,
                     {"absolute_torque_limit", "max_torque_rate",
                      "max_delta_torque", "max_position_error",
                      "max_orientation_error"},
                     path, detail) &&
         readNumber(section, "max_position_error", path, false,
                    kMaxPositionErrorHardCap,
                    &output->max_position_error, detail) &&
         readNumber(section, "max_orientation_error", path, false,
                    kMaxOrientationErrorHardCap,
                    &output->max_orientation_error, detail);
}

bool validateExternalFeedback(const XmlValue &root,
                              const std::string &root_path,
                              std::string *detail) {
  if (!root.hasMember("external_wrench_feedback")) {
    return true;
  }
  const XmlValue &section = root["external_wrench_feedback"];
  const std::string path = root_path + ".external_wrench_feedback";
  if (!hasOnlyKeys(section, {"enabled"}, path, detail) ||
      !section.hasMember("enabled")) {
    return fail(detail, path + ".enabled: missing required key");
  }
  bool enabled = false;
  if (!parseBoolean(section["enabled"], path + ".enabled", &enabled,
                    detail)) {
    return false;
  }
  return !enabled ||
         fail(detail, path +
                          ".enabled=true is unsupported; measured-wrench "
                          "torque feedback cannot be enabled");
}

bool parseLegacyController(const XmlValue *root,
                           RuntimeCandidates *output,
                           std::string *detail) {
  if (root == nullptr) {
    return true;
  }
  if (!hasOnlyKeys(*root,
                   {"type", "controller", "diagnostics", "safety",
                    "external_wrench_feedback", "collision_behavior"},
                   "legacy_controller", detail)) {
    return false;
  }
  if (root->hasMember("type")) {
    if ((*root)["type"].getType() != XmlValue::TypeString ||
        static_cast<std::string>((*root)["type"]) !=
            "space_assembly_control/Controller") {
      return fail(detail,
                  "legacy_controller.type: expected exact controller plugin "
                  "space_assembly_control/Controller");
    }
  }
  if (root->hasMember("collision_behavior") &&
      !hasOnlyKeys((*root)["collision_behavior"],
                   {"configure", "torque_threshold", "force_threshold"},
                   "legacy_controller.collision_behavior", detail)) {
    return false;
  }
  return parseControllerSection(*root, "legacy_controller", output, detail) &&
         parseDiagnosticsSection(*root, "legacy_controller", output,
                                 detail) &&
         parseSafetySection(*root, "legacy_controller", output, detail) &&
         validateExternalFeedback(*root, "legacy_controller", detail);
}

bool parseLegacyImpedance(const XmlValue *root,
                          RuntimeCandidates *output,
                          std::string *detail) {
  if (root == nullptr) {
    return true;
  }
  if (root->getType() != XmlValue::TypeStruct ||
      !root->hasMember("algorithm") ||
      (*root)["algorithm"].getType() != XmlValue::TypeStruct ||
      !(*root)["algorithm"].hasMember("impedance") ||
      (*root)["algorithm"]["impedance"].getType() != XmlValue::TypeStruct ||
      !(*root)["algorithm"]["impedance"].hasMember("parameters") ||
      (*root)["algorithm"]["impedance"]["parameters"].getType() !=
          XmlValue::TypeStruct) {
    return fail(detail,
                "legacy_impedance.algorithm.impedance.parameters: expected "
                "struct");
  }
  const XmlValue &parameters =
      (*root)["algorithm"]["impedance"]["parameters"];
  return readNumber(parameters, "translational_error_clip",
                    "legacy_impedance.algorithm.impedance.parameters",
                    false, kMaxPositionErrorHardCap,
                    &output->max_position_error, detail) &&
         readNumber(parameters, "rotational_error_clip",
                    "legacy_impedance.algorithm.impedance.parameters",
                    false, kMaxOrientationErrorHardCap,
                    &output->max_orientation_error, detail);
}

bool parseOverrides(const XmlValue *root, RuntimeCandidates *output,
                    std::string *detail) {
  if (root == nullptr) {
    return true;
  }
  if (!hasOnlyKeys(*root,
                   {"control_frame", "controller", "diagnostics", "safety",
                    "external_wrench_feedback"},
                   "overrides", detail)) {
    return false;
  }
  if (root->hasMember("control_frame") &&
      (*root)["control_frame"].getType() != XmlValue::TypeString) {
    return fail(detail, "overrides.control_frame: expected string");
  }
  return parseControllerSection(*root, "overrides", output, detail) &&
         parseDiagnosticsSection(*root, "overrides", output, detail) &&
         parseSafetySection(*root, "overrides", output, detail) &&
         validateExternalFeedback(*root, "overrides", detail);
}

void appendWarning(const std::string &addition, std::string *warning) {
  if (addition.empty()) {
    return;
  }
  if (!warning->empty()) {
    *warning += "; ";
  }
  *warning += addition;
}

template <typename Value>
bool resolveField(
    const std::string &name, Value code_default,
    const std::optional<Candidate> &legacy,
    const std::optional<Candidate> &explicit_scalar,
    space_assembly_common::ConflictWarningRegistry *registry,
    Value *output, std::vector<space_assembly_common::ResolvedParameter> *trace,
    std::string *warning, std::string *detail) {
  space_assembly_common::ParameterResolutionRequest request;
  request.name = name;
  request.code_default = Candidate{code_default, "code_default." + name};
  request.legacy = legacy;
  request.explicit_scalar = explicit_scalar;
  space_assembly_common::ResolvedConfigValue resolved;
  std::string field_warning;
  if (!space_assembly_common::resolveParameter(
          request, registry, &resolved, &field_warning, detail)) {
    return false;
  }
  const Value *value = std::get_if<Value>(&resolved.value);
  if (value == nullptr) {
    return fail(detail, name + ": internal resolved type mismatch");
  }
  *output = *value;
  trace->push_back(std::move(resolved.parameter));
  appendWarning(field_warning, warning);
  return true;
}

void preferImpedanceLegacy(const std::string &name,
                           const std::optional<Candidate> &impedance,
                           std::optional<Candidate> *controller,
                           std::string *warning) {
  if (!impedance.has_value()) {
    return;
  }
  if (controller->has_value() &&
      (*controller)->value != impedance->value) {
    appendWarning("configuration conflict for `" + name +
                      "`: selected legacy impedance `" +
                      impedance->source_key +
                      "`; ignored legacy controller `" +
                      (*controller)->source_key + "`",
                  warning);
  }
  *controller = impedance;
}

}  // namespace

bool resolveControllerRuntimeConfiguration(
    const XmlRpc::XmlRpcValue *legacy_controller,
    const XmlRpc::XmlRpcValue *legacy_impedance,
    const XmlRpc::XmlRpcValue *scalar_overrides,
    ResolvedControllerRuntimeConfiguration *configuration,
    std::string *warning, std::string *detail) {
  if (configuration == nullptr) {
    return fail(detail, "controller runtime configuration output is null");
  }

  RuntimeCandidates legacy;
  RuntimeCandidates impedance;
  RuntimeCandidates explicit_scalar;
  if (!parseLegacyController(legacy_controller, &legacy, detail) ||
      !parseLegacyImpedance(legacy_impedance, &impedance, detail) ||
      !parseOverrides(scalar_overrides, &explicit_scalar, detail)) {
    return false;
  }

  std::string candidate_warning;
  preferImpedanceLegacy("safety.max_position_error",
                        impedance.max_position_error,
                        &legacy.max_position_error, &candidate_warning);
  preferImpedanceLegacy("safety.max_orientation_error",
                        impedance.max_orientation_error,
                        &legacy.max_orientation_error, &candidate_warning);

  ResolvedControllerRuntimeConfiguration candidate;
  candidate.parameters.reserve(8U);
  space_assembly_common::ConflictWarningRegistry registry;
  if (!resolveField("controller.command_timeout", 0.25,
                    legacy.command_timeout,
                    explicit_scalar.command_timeout, &registry,
                    &candidate.command_timeout, &candidate.parameters,
                    &candidate_warning, detail) ||
      !resolveField("controller.status_publish_rate", 50.0,
                    legacy.status_publish_rate,
                    explicit_scalar.status_publish_rate, &registry,
                    &candidate.status_publish_rate, &candidate.parameters,
                    &candidate_warning, detail) ||
      !resolveField("controller.no_reference_joint_stiffness", 20.0,
                    legacy.no_reference_joint_stiffness,
                    explicit_scalar.no_reference_joint_stiffness, &registry,
                    &candidate.no_reference_joint_stiffness,
                    &candidate.parameters, &candidate_warning, detail) ||
      !resolveField("controller.no_reference_joint_damping", 5.0,
                    legacy.no_reference_joint_damping,
                    explicit_scalar.no_reference_joint_damping, &registry,
                    &candidate.no_reference_joint_damping,
                    &candidate.parameters, &candidate_warning, detail) ||
      !resolveField("diagnostics.enabled", false,
                    legacy.diagnostics_enabled,
                    explicit_scalar.diagnostics_enabled, &registry,
                    &candidate.diagnostics_enabled, &candidate.parameters,
                    &candidate_warning, detail) ||
      !resolveField("diagnostics.publish_rate", 100.0,
                    legacy.diagnostics_publish_rate,
                    explicit_scalar.diagnostics_publish_rate, &registry,
                    &candidate.diagnostics_publish_rate,
                    &candidate.parameters, &candidate_warning, detail) ||
      !resolveField("safety.max_position_error",
                    kMaxPositionErrorHardCap, legacy.max_position_error,
                    explicit_scalar.max_position_error, &registry,
                    &candidate.max_position_error, &candidate.parameters,
                    &candidate_warning, detail) ||
      !resolveField("safety.max_orientation_error",
                    kMaxOrientationErrorHardCap,
                    legacy.max_orientation_error,
                    explicit_scalar.max_orientation_error, &registry,
                    &candidate.max_orientation_error, &candidate.parameters,
                    &candidate_warning, detail)) {
    return false;
  }

  *configuration = std::move(candidate);
  if (warning != nullptr) {
    *warning = std::move(candidate_warning);
  }
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

}  // namespace space_assembly_control
