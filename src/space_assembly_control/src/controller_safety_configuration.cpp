#include "space_assembly_control/controller_safety_configuration.h"

#include <array>
#include <cmath>
#include <cstddef>
#include <sstream>
#include <string>
#include <utility>

namespace space_assembly_control {
namespace {

using XmlValue = XmlRpc::XmlRpcValue;
using Source = space_assembly_common::ConfigSource;

bool fail(std::string *detail, const std::string &message) {
  if (detail != nullptr) {
    *detail = message;
  }
  return false;
}

bool parseNumber(const XmlValue &value, const std::string &path,
                 double *output, std::string *detail) {
  double candidate = 0.0;
  if (value.getType() == XmlValue::TypeInt) {
    candidate = static_cast<int>(value);
  } else if (value.getType() == XmlValue::TypeDouble) {
    candidate = static_cast<double>(value);
  } else {
    return fail(detail, path + ": expected numeric value");
  }
  if (!std::isfinite(candidate) || candidate <= 0.0) {
    return fail(detail, path + ": value must be finite and positive");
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

bool parseArray7(const XmlValue &value, const std::string &path,
                 std::array<double, 7> *output, std::string *detail) {
  if (value.getType() != XmlValue::TypeArray || value.size() != 7) {
    return fail(detail, path + ": expected numeric array length 7");
  }
  std::array<double, 7> candidate{};
  for (int index = 0; index < 7; ++index) {
    std::ostringstream element_path;
    element_path << path << '[' << index << ']';
    if (!parseNumber(value[index], element_path.str(),
                     &candidate[static_cast<std::size_t>(index)], detail)) {
      return false;
    }
  }
  *output = candidate;
  return true;
}

bool parseArrayPair(const XmlValue &parent, const std::string &parent_path,
                    const char *absolute_key, const char *rate_key,
                    std::array<double, 7> *absolute,
                    std::array<double, 7> *rate, std::string *detail) {
  if (parent.getType() != XmlValue::TypeStruct ||
      !parent.hasMember(absolute_key) || !parent.hasMember(rate_key)) {
    return fail(detail, parent_path + ": both " + absolute_key + " and " +
                            rate_key + " are required");
  }
  return parseArray7(parent[absolute_key],
                     parent_path + "." + absolute_key, absolute, detail) &&
         parseArray7(parent[rate_key], parent_path + "." + rate_key, rate,
                     detail);
}

bool parseSafetyExceptions(const XmlValue *controller,
                           const XmlValue *impedance,
                           const XmlValue *overrides,
                           std::string *detail) {
  space_assembly_common::LegacySafetyConfig legacy;
  if (controller != nullptr) {
    if (controller->getType() != XmlValue::TypeStruct) {
      return fail(detail, "legacy_controller: expected struct");
    }
    if (controller->hasMember("external_wrench_feedback")) {
      const XmlValue &feedback = (*controller)["external_wrench_feedback"];
      bool enabled = false;
      if (feedback.getType() != XmlValue::TypeStruct ||
          !feedback.hasMember("enabled") ||
          !parseBoolean(feedback["enabled"],
                        "legacy_controller.external_wrench_feedback.enabled",
                        &enabled, detail)) {
        return false;
      }
      legacy.measured_wrench_feedback_enabled = enabled;
      legacy.measured_wrench_feedback_enabled_key =
          "legacy_controller.external_wrench_feedback.enabled";
    }
    if (controller->hasMember("collision_behavior")) {
      const XmlValue &collision = (*controller)["collision_behavior"];
      if (collision.getType() != XmlValue::TypeStruct) {
        return fail(detail,
                    "legacy_controller.collision_behavior: expected struct");
      }
      if (collision.hasMember("configure")) {
        bool configure = false;
        if (!parseBoolean(collision["configure"],
                          "legacy_controller.collision_behavior.configure",
                          &configure, detail)) {
          return false;
        }
        legacy.collision_configure = configure;
      }
      if (collision.hasMember("torque_threshold")) {
        double threshold = 0.0;
        if (!parseNumber(
                collision["torque_threshold"],
                "legacy_controller.collision_behavior.torque_threshold",
                &threshold, detail)) {
          return false;
        }
        legacy.collision_torque_threshold = threshold;
      }
      if (collision.hasMember("force_threshold")) {
        double threshold = 0.0;
        if (!parseNumber(
                collision["force_threshold"],
                "legacy_controller.collision_behavior.force_threshold",
                &threshold, detail)) {
          return false;
        }
        legacy.collision_force_threshold = threshold;
      }
    }
  }

  if (impedance != nullptr) {
    if (impedance->getType() != XmlValue::TypeStruct) {
      return fail(detail, "legacy_impedance: expected struct");
    }
    if (impedance->hasMember("algorithm")) {
      const XmlValue &algorithm = (*impedance)["algorithm"];
      if (algorithm.getType() != XmlValue::TypeStruct ||
          !algorithm.hasMember("impedance") ||
          algorithm["impedance"].getType() != XmlValue::TypeStruct ||
          !algorithm["impedance"].hasMember("parameters") ||
          algorithm["impedance"]["parameters"].getType() !=
              XmlValue::TypeStruct) {
        return fail(detail,
                    "legacy_impedance.algorithm.impedance.parameters: "
                    "expected struct");
      }
      const XmlValue &parameters =
          algorithm["impedance"]["parameters"];
      if (parameters.hasMember("wrench_feedforward_scale")) {
        double scale = 0.0;
        if (!parseNumber(parameters["wrench_feedforward_scale"],
                         "legacy_impedance.wrench_feedforward_scale", &scale,
                         detail)) {
          return false;
        }
        legacy.wrench_feedforward_scale = scale;
        legacy.wrench_feedforward_scale_key =
            "legacy_impedance.wrench_feedforward_scale";
      }
    }
  }

  space_assembly_common::LegacySafetyResolution ignored;
  if (!space_assembly_common::resolveLegacySafetyConfig(legacy, &ignored,
                                                        detail)) {
    return false;
  }

  if (overrides != nullptr) {
    if (overrides->getType() != XmlValue::TypeStruct) {
      return fail(detail, "scalar_overrides: expected struct");
    }
    if (overrides->hasMember("external_wrench_feedback")) {
      const XmlValue &feedback = (*overrides)["external_wrench_feedback"];
      bool enabled = false;
      if (feedback.getType() != XmlValue::TypeStruct ||
          !feedback.hasMember("enabled") ||
          !parseBoolean(feedback["enabled"],
                        "overrides.external_wrench_feedback.enabled",
                        &enabled, detail)) {
        return false;
      }
      space_assembly_common::LegacySafetyConfig explicit_safety;
      explicit_safety.measured_wrench_feedback_enabled = enabled;
      explicit_safety.measured_wrench_feedback_enabled_key =
          "overrides.external_wrench_feedback.enabled";
      if (!space_assembly_common::resolveLegacySafetyConfig(
              explicit_safety, &ignored, detail)) {
        return false;
      }
    }
  }
  return true;
}

bool withinHardCaps(const std::array<double, 7> &absolute,
                    const std::array<double, 7> &rate,
                    const std::string &source, std::string *detail) {
  for (std::size_t index = 0; index < absolute.size(); ++index) {
    if (absolute[index] >
        space_assembly_common::kAbsoluteTorqueHardCaps[index]) {
      std::ostringstream message;
      message << source << ".absolute_torque_limit[" << index << "]="
              << absolute[index] << " exceeds immutable hard cap "
              << space_assembly_common::kAbsoluteTorqueHardCaps[index]
              << "; values are rejected, never clipped";
      return fail(detail, message.str());
    }
    if (rate[index] > space_assembly_common::kTorqueRateHardCaps[index]) {
      std::ostringstream message;
      message << source << ".max_torque_rate[" << index << "]="
              << rate[index] << " exceeds immutable hard cap "
              << space_assembly_common::kTorqueRateHardCaps[index]
              << "; values are rejected, never clipped";
      return fail(detail, message.str());
    }
  }
  return true;
}

}  // namespace

bool resolveControllerSafetyConfiguration(
    const XmlRpc::XmlRpcValue &robot_profile,
    const XmlRpc::XmlRpcValue *legacy_controller,
    const XmlRpc::XmlRpcValue *legacy_impedance,
    const XmlRpc::XmlRpcValue *scalar_overrides,
    ResolvedControllerSafetyConfiguration *configuration,
    std::string *warning, std::string *detail) {
  if (configuration == nullptr) {
    return fail(detail, "controller safety output is null");
  }
  if (robot_profile.getType() != XmlValue::TypeStruct ||
      !robot_profile.hasMember("software_torque_limits")) {
    return fail(detail,
                "robot_profile.software_torque_limits: missing required "
                "canonical limits");
  }

  std::array<double, 7> canonical_absolute{};
  std::array<double, 7> canonical_rate{};
  if (!parseArrayPair(robot_profile["software_torque_limits"],
                      "robot_profile.software_torque_limits",
                      "absolute_torque_limit", "max_torque_rate",
                      &canonical_absolute, &canonical_rate, detail) ||
      !withinHardCaps(canonical_absolute, canonical_rate, "robot_profile",
                      detail) ||
      !parseSafetyExceptions(legacy_controller, legacy_impedance,
                             scalar_overrides, detail)) {
    return false;
  }

  std::array<double, 7> selected_absolute = canonical_absolute;
  std::array<double, 7> selected_rate = canonical_rate;
  Source selected_source = Source::kCanonical;
  std::string absolute_key =
      "robot_profile.software_torque_limits.absolute_torque_limit";
  std::string rate_key =
      "robot_profile.software_torque_limits.max_torque_rate";
  bool legacy_selected = false;

  if (legacy_controller != nullptr &&
      legacy_controller->hasMember("safety")) {
    const XmlValue &safety = (*legacy_controller)["safety"];
    if (safety.getType() != XmlValue::TypeStruct) {
      return fail(detail, "legacy_controller.safety: expected struct");
    }
    const bool has_absolute = safety.hasMember("absolute_torque_limit");
    const bool has_rate = safety.hasMember("max_torque_rate");
    const bool has_delta = safety.hasMember("max_delta_torque");
    if (has_absolute || has_rate || has_delta) {
      if (!has_absolute || (has_rate == has_delta)) {
        return fail(detail,
                    "legacy_controller.safety: require absolute_torque_limit "
                    "and exactly one max_torque_rate|max_delta_torque");
      }
      if (safety["absolute_torque_limit"].getType() ==
              XmlValue::TypeArray &&
          has_rate) {
        if (!parseArrayPair(safety, "legacy_controller.safety",
                            "absolute_torque_limit", "max_torque_rate",
                            &selected_absolute, &selected_rate, detail)) {
          return false;
        }
      } else if ((safety["absolute_torque_limit"].getType() ==
                      XmlValue::TypeInt ||
                  safety["absolute_torque_limit"].getType() ==
                      XmlValue::TypeDouble) &&
                 has_delta) {
        space_assembly_common::LegacyTorqueRequest request;
        if (!parseNumber(safety["absolute_torque_limit"],
                         "legacy_controller.safety.absolute_torque_limit",
                         &request.absolute_torque_limit, detail) ||
            !parseNumber(safety["max_delta_torque"],
                         "legacy_controller.safety.max_delta_torque",
                         &request.max_delta_torque, detail)) {
          return false;
        }
        request.absolute_torque_limit_key =
            "legacy_controller.safety.absolute_torque_limit";
        request.max_delta_torque_key =
            "legacy_controller.safety.max_delta_torque";
        space_assembly_common::ResolvedTorqueLimits converted;
        if (!space_assembly_common::resolveLegacyTorqueLimits(
                request, &converted, detail)) {
          return false;
        }
        selected_absolute = converted.absolute_torque_limit;
        selected_rate = converted.max_torque_rate;
      } else {
        return fail(detail,
                    "legacy_controller.safety: array limits require "
                    "max_torque_rate; scalar limits require "
                    "max_delta_torque");
      }
      if (!withinHardCaps(selected_absolute, selected_rate,
                          "legacy_controller.safety", detail)) {
        return false;
      }
      selected_source = Source::kLegacy;
      absolute_key = "legacy_controller.safety.absolute_torque_limit";
      rate_key = has_rate ? "legacy_controller.safety.max_torque_rate"
                          : "legacy_controller.safety.max_delta_torque";
      legacy_selected = true;
    }
  }

  if (scalar_overrides != nullptr && scalar_overrides->hasMember("safety")) {
    const XmlValue &override_safety = (*scalar_overrides)["safety"];
    if (override_safety.getType() != XmlValue::TypeStruct) {
      return fail(detail, "overrides.safety: expected struct");
    }
    const bool has_absolute =
        override_safety.hasMember("absolute_torque_limit");
    const bool has_rate = override_safety.hasMember("max_torque_rate");
    const bool has_legacy_delta =
        override_safety.hasMember("max_delta_torque");
    if (has_absolute || has_rate || has_legacy_delta) {
      if (has_legacy_delta) {
        return fail(detail,
                    "overrides.safety.max_delta_torque is legacy-only; "
                    "explicit overrides require both seven-element "
                    "absolute_torque_limit and max_torque_rate arrays");
      }
      if (!parseArrayPair(override_safety, "overrides.safety",
                          "absolute_torque_limit", "max_torque_rate",
                          &selected_absolute, &selected_rate, detail) ||
          !withinHardCaps(selected_absolute, selected_rate,
                          "overrides.safety", detail)) {
        return false;
      }
      selected_source = Source::kExplicitScalar;
      absolute_key = "overrides.safety.absolute_torque_limit";
      rate_key = "overrides.safety.max_torque_rate";
    }
  }

  ResolvedControllerSafetyConfiguration candidate;
  for (std::size_t index = 0; index < selected_absolute.size(); ++index) {
    candidate.limits.absolute[static_cast<Eigen::Index>(index)] =
        selected_absolute[index];
    candidate.limits.rate[static_cast<Eigen::Index>(index)] =
        selected_rate[index];
  }
  if (!TorqueSafetyGuard(candidate.limits).valid()) {
    return fail(detail,
                "resolved torque limits violate the controller hard caps");
  }
  candidate.absolute_torque_limit = {
      "safety.absolute_torque_limit", absolute_key, selected_source};
  candidate.max_torque_rate = {
      "safety.max_torque_rate", rate_key, selected_source};

  std::string candidate_warning;
  const bool selected_conflicts_with_canonical =
      selected_absolute != canonical_absolute || selected_rate != canonical_rate;
  if (selected_source != Source::kCanonical &&
      selected_conflicts_with_canonical) {
    candidate_warning =
        std::string("controller torque limits selected from ") +
        space_assembly_common::configSourceName(selected_source) +
        "; conflicting canonical robot-profile limits were ignored";
    if (legacy_selected && selected_source == Source::kExplicitScalar) {
      candidate_warning += "; lower-priority legacy limits were also ignored";
    }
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
