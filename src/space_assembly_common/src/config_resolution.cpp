#include "space_assembly_common/config_resolution.h"

#include <array>
#include <cmath>
#include <cstddef>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace space_assembly_common {
namespace {

bool fail(std::string *detail, const std::string &message) {
  if (detail != nullptr) {
    *detail = message;
  }
  return false;
}

bool validConfigValue(const ConfigValue &value) noexcept {
  if (const double *number = std::get_if<double>(&value)) {
    return std::isfinite(*number);
  }
  return true;
}

bool validateCandidate(const ConfigCandidate &candidate,
                       std::size_t expected_value_index,
                       const std::string &path, std::string *detail) {
  if (candidate.source_key.empty()) {
    return fail(detail, path + ".source_key must be non-empty");
  }
  if (candidate.value.index() != expected_value_index) {
    return fail(detail, path +
                            ".value type must match code_default.value type");
  }
  if (!validConfigValue(candidate.value)) {
    return fail(detail, path + ".value must be finite");
  }
  return true;
}

bool validateOptionalCandidate(const std::optional<ConfigCandidate> &candidate,
                               std::size_t expected_value_index,
                               const std::string &path,
                               std::string *detail) {
  return !candidate.has_value() ||
         validateCandidate(*candidate, expected_value_index, path, detail);
}

ResolvedParameter legacyParameter(const std::string &name,
                                  const std::string &source_key) {
  return {name, source_key, ConfigSource::kLegacy};
}

bool requireKeyWhenPresent(bool present, const std::string &source_key,
                           const std::string &field_name,
                           std::string *detail) {
  return !present || !source_key.empty() ||
         fail(detail, field_name + " source key must be non-empty");
}

}  // namespace

bool ConflictWarningRegistry::markFirst(const std::string &key) {
  return emitted_keys_.insert(key).second;
}

std::size_t ConflictWarningRegistry::size() const noexcept {
  return emitted_keys_.size();
}

const char *configSourceName(ConfigSource source) noexcept {
  switch (source) {
  case ConfigSource::kCodeDefault:
    return "code_default";
  case ConfigSource::kCanonical:
    return "canonical";
  case ConfigSource::kLegacy:
    return "legacy";
  case ConfigSource::kExplicitScalar:
    return "explicit_scalar";
  }
  return "invalid";
}

bool resolveParameter(const ParameterResolutionRequest &request,
                      ConflictWarningRegistry *warning_registry,
                      ResolvedConfigValue *resolved, std::string *warning,
                      std::string *detail) {
  if (resolved == nullptr) {
    return fail(detail, "resolved configuration output is null");
  }
  if (request.name.empty()) {
    return fail(detail, "resolved parameter name must be non-empty");
  }
  if (request.code_default.source_key.empty()) {
    return fail(detail, "code_default.source_key must be non-empty");
  }
  if (!validConfigValue(request.code_default.value)) {
    return fail(detail, "code_default.value must be finite");
  }
  const std::size_t expected_value_index = request.code_default.value.index();
  if (!validateOptionalCandidate(request.canonical, expected_value_index,
                                 "canonical", detail) ||
      !validateOptionalCandidate(request.legacy, expected_value_index,
                                 "legacy", detail) ||
      !validateOptionalCandidate(request.explicit_scalar,
                                 expected_value_index, "explicit_scalar",
                                 detail)) {
    return false;
  }

  const ConfigCandidate *selected = &request.code_default;
  ConfigSource selected_source = ConfigSource::kCodeDefault;
  if (request.canonical.has_value()) {
    selected = &*request.canonical;
    selected_source = ConfigSource::kCanonical;
  }
  if (request.legacy.has_value()) {
    selected = &*request.legacy;
    selected_source = ConfigSource::kLegacy;
  }
  if (request.explicit_scalar.has_value()) {
    selected = &*request.explicit_scalar;
    selected_source = ConfigSource::kExplicitScalar;
  }

  struct ConfiguredSource {
    const ConfigCandidate *candidate;
    ConfigSource source;
  };
  std::vector<ConfiguredSource> configured_sources;
  if (request.canonical.has_value()) {
    configured_sources.push_back(
        {&*request.canonical, ConfigSource::kCanonical});
  }
  if (request.legacy.has_value()) {
    configured_sources.push_back({&*request.legacy, ConfigSource::kLegacy});
  }
  if (request.explicit_scalar.has_value()) {
    configured_sources.push_back(
        {&*request.explicit_scalar, ConfigSource::kExplicitScalar});
  }

  std::vector<ConfiguredSource> conflicting_sources;
  for (const ConfiguredSource &configured : configured_sources) {
    if (configured.candidate != selected &&
        configured.candidate->value != selected->value) {
      conflicting_sources.push_back(configured);
    }
  }

  ResolvedConfigValue candidate;
  candidate.value = selected->value;
  candidate.parameter = {request.name, selected->source_key, selected_source};

  std::string candidate_warning;
  if (!conflicting_sources.empty()) {
    const bool emit = warning_registry == nullptr ||
                      warning_registry->markFirst(request.name);
    if (emit) {
      std::ostringstream message;
      message << "configuration conflict for `" << request.name
              << "`: selected " << configSourceName(selected_source) << " `"
              << selected->source_key << "`; ignored conflicting ";
      for (std::size_t index = 0; index < conflicting_sources.size(); ++index) {
        if (index > 0U) {
          message << ", ";
        }
        message << configSourceName(conflicting_sources[index].source) << " `"
                << conflicting_sources[index].candidate->source_key << '`';
      }
      candidate_warning = message.str();
    }
  }

  *resolved = std::move(candidate);
  if (warning != nullptr) {
    *warning = std::move(candidate_warning);
  }
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

bool resolveLegacyTorqueLimits(const LegacyTorqueRequest &request,
                               ResolvedTorqueLimits *resolved,
                               std::string *detail) {
  if (resolved == nullptr) {
    return fail(detail, "resolved legacy torque output is null");
  }
  if (request.max_delta_torque_key.empty() ||
      request.absolute_torque_limit_key.empty()) {
    return fail(detail, "legacy torque source keys must be non-empty");
  }
  if (!std::isfinite(request.absolute_torque_limit) ||
      !(request.absolute_torque_limit > 0.0)) {
    return fail(detail,
                request.absolute_torque_limit_key +
                    ": scalar absolute torque limit must be finite and "
                    "positive");
  }
  if (!std::isfinite(request.max_delta_torque) ||
      !(request.max_delta_torque > 0.0)) {
    return fail(detail,
                request.max_delta_torque_key +
                    ": max_delta_torque must be finite and positive");
  }

  const double converted_rate =
      request.max_delta_torque / kLegacyControlPeriodSeconds;
  if (!std::isfinite(converted_rate)) {
    return fail(detail, request.max_delta_torque_key +
                            ": converted max_torque_rate must be finite");
  }

  ResolvedTorqueLimits candidate;
  candidate.absolute_torque_limit.fill(request.absolute_torque_limit);
  candidate.max_torque_rate.fill(converted_rate);
  candidate.absolute_torque_limit_parameter = legacyParameter(
      "safety.absolute_torque_limit", request.absolute_torque_limit_key);
  candidate.max_torque_rate_parameter = legacyParameter(
      "safety.max_torque_rate", request.max_delta_torque_key);

  for (std::size_t index = 0; index < kAbsoluteTorqueHardCaps.size(); ++index) {
    if (candidate.absolute_torque_limit[index] >
        kAbsoluteTorqueHardCaps[index]) {
      std::ostringstream message;
      message << request.absolute_torque_limit_key
              << ": expanded absolute_torque_limit[" << index << "]="
              << candidate.absolute_torque_limit[index]
              << " exceeds immutable hard cap "
              << kAbsoluteTorqueHardCaps[index]
              << "; legacy values are rejected, never clipped";
      return fail(detail, message.str());
    }
  }
  for (std::size_t index = 0; index < kTorqueRateHardCaps.size(); ++index) {
    if (candidate.max_torque_rate[index] > kTorqueRateHardCaps[index]) {
      std::ostringstream message;
      message << request.max_delta_torque_key << ": max_delta_torque "
              << request.max_delta_torque << " Nm per 1 ms converts to "
              << candidate.max_torque_rate[index]
              << " Nm/s at max_torque_rate[" << index
              << "], exceeding immutable hard cap "
              << kTorqueRateHardCaps[index]
              << "; legacy values are rejected, never clipped";
      return fail(detail, message.str());
    }
  }

  *resolved = std::move(candidate);
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

bool resolveLegacySafetyConfig(const LegacySafetyConfig &config,
                               LegacySafetyResolution *resolved,
                               std::string *detail) {
  if (resolved == nullptr) {
    return fail(detail, "resolved legacy safety output is null");
  }
  if (!requireKeyWhenPresent(config.collision_configure.has_value(),
                             config.collision_configure_key,
                             "collision configure", detail) ||
      !requireKeyWhenPresent(config.collision_torque_threshold.has_value(),
                             config.collision_torque_threshold_key,
                             "collision torque threshold", detail) ||
      !requireKeyWhenPresent(config.collision_force_threshold.has_value(),
                             config.collision_force_threshold_key,
                             "collision force threshold", detail) ||
      !requireKeyWhenPresent(config.wrench_feedforward_scale.has_value(),
                             config.wrench_feedforward_scale_key,
                             "wrench feedforward scale", detail) ||
      !requireKeyWhenPresent(
          config.measured_wrench_feedback_enabled.has_value(),
          config.measured_wrench_feedback_enabled_key,
          "measured-wrench feedback enabled", detail)) {
    return false;
  }

  LegacySafetyResolution candidate;
  if (config.collision_configure.has_value()) {
    candidate.ignored_collision_parameters.push_back(legacyParameter(
        "collision.configure", config.collision_configure_key));
  }
  if (config.collision_torque_threshold.has_value()) {
    candidate.ignored_collision_parameters.push_back(legacyParameter(
        "collision.torque_threshold",
        config.collision_torque_threshold_key));
  }
  if (config.collision_force_threshold.has_value()) {
    candidate.ignored_collision_parameters.push_back(legacyParameter(
        "collision.force_threshold", config.collision_force_threshold_key));
  }

  if (config.wrench_feedforward_scale.has_value()) {
    const double scale = *config.wrench_feedforward_scale;
    if (!std::isfinite(scale) || scale != 1.0) {
      return fail(
          detail,
          config.wrench_feedforward_scale_key +
              ": non-unit legacy wrench scale is unsupported; remove this "
              "key because native feedforward wrench is already a physical "
              "command");
    }
    candidate.accepted_noop_parameters.push_back(legacyParameter(
        "wrench_feedforward_scale", config.wrench_feedforward_scale_key));
  }

  if (config.measured_wrench_feedback_enabled.has_value()) {
    if (*config.measured_wrench_feedback_enabled) {
      return fail(
          detail,
          config.measured_wrench_feedback_enabled_key +
              ": external_wrench_feedback.enabled=true is unsupported; "
              "remove this legacy measured-wrench torque-feedback key");
    }
    candidate.accepted_noop_parameters.push_back(legacyParameter(
        "external_wrench_feedback.enabled",
        config.measured_wrench_feedback_enabled_key));
  }

  *resolved = std::move(candidate);
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

}  // namespace space_assembly_common
