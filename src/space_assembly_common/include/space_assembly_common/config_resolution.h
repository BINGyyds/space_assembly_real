#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <set>
#include <string>
#include <variant>
#include <vector>

namespace space_assembly_common {

enum class ConfigSource : std::uint8_t {
  kCodeDefault = 0,
  kCanonical = 1,
  kLegacy = 2,
  kExplicitScalar = 3,
};

struct ResolvedParameter {
  std::string name;
  std::string source_key;
  ConfigSource source = ConfigSource::kCodeDefault;
};

using ConfigValue =
    std::variant<bool, std::int64_t, double, std::string>;

struct ConfigCandidate {
  ConfigValue value = false;
  std::string source_key;
};

struct ParameterResolutionRequest {
  std::string name;
  ConfigCandidate code_default;
  std::optional<ConfigCandidate> canonical;
  std::optional<ConfigCandidate> legacy;
  std::optional<ConfigCandidate> explicit_scalar;
};

struct ResolvedConfigValue {
  ConfigValue value = false;
  ResolvedParameter parameter;
};

class ConflictWarningRegistry {
 public:
  bool markFirst(const std::string &key);
  std::size_t size() const noexcept;

 private:
  std::set<std::string> emitted_keys_;
};

const char *configSourceName(ConfigSource source) noexcept;

// Selects explicit scalar > legacy > canonical > code default. All candidates
// must have the same ConfigValue alternative. A conflicting lower-priority
// value emits at most one warning per parameter name and registry lifetime.
// Output and warning are unchanged on failure.
bool resolveParameter(const ParameterResolutionRequest &request,
                      ConflictWarningRegistry *warning_registry,
                      ResolvedConfigValue *resolved, std::string *warning,
                      std::string *detail);

inline constexpr double kLegacyControlPeriodSeconds = 0.001;
inline constexpr std::array<double, 7> kAbsoluteTorqueHardCaps = {
    87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0};
inline constexpr std::array<double, 7> kTorqueRateHardCaps = {
    1000.0, 1000.0, 1000.0, 1000.0, 1000.0, 1000.0, 1000.0};

struct LegacyTorqueRequest {
  double max_delta_torque = 0.0;
  double absolute_torque_limit = 0.0;
  std::string max_delta_torque_key = "legacy.max_delta_torque";
  std::string absolute_torque_limit_key =
      "legacy.absolute_torque_limit";
};

struct ResolvedTorqueLimits {
  std::array<double, 7> absolute_torque_limit{};
  std::array<double, 7> max_torque_rate{};
  ResolvedParameter absolute_torque_limit_parameter;
  ResolvedParameter max_torque_rate_parameter;
};

// Interprets max_delta_torque as Nm per 1 ms, expands the scalar absolute
// limit to seven joints, then rejects (never clips) any approved hard-cap
// violation. Output is transactional.
bool resolveLegacyTorqueLimits(const LegacyTorqueRequest &request,
                               ResolvedTorqueLimits *resolved,
                               std::string *detail);

struct LegacySafetyConfig {
  std::optional<bool> collision_configure;
  std::optional<double> collision_torque_threshold;
  std::optional<double> collision_force_threshold;
  std::optional<double> wrench_feedforward_scale;
  std::optional<bool> measured_wrench_feedback_enabled;

  std::string collision_configure_key =
      "legacy.collision_behavior.configure";
  std::string collision_torque_threshold_key =
      "legacy.collision_behavior.torque_threshold";
  std::string collision_force_threshold_key =
      "legacy.collision_behavior.force_threshold";
  std::string wrench_feedforward_scale_key =
      "legacy.wrench_feedforward_scale";
  std::string measured_wrench_feedback_enabled_key =
      "legacy.external_wrench_feedback.enabled";
};

struct LegacySafetyResolution {
  // Collision fields are provenance-only: there is deliberately no collision
  // value or array in this result, so they cannot override an approved profile.
  std::vector<ResolvedParameter> ignored_collision_parameters;
  std::vector<ResolvedParameter> accepted_noop_parameters;
};

// Ignores old collision configure/scalars, accepts only a unit legacy wrench
// scale, and rejects measured-wrench torque feedback when enabled. Output is
// transactional and failure details contain migration guidance.
bool resolveLegacySafetyConfig(const LegacySafetyConfig &config,
                               LegacySafetyResolution *resolved,
                               std::string *detail);

}  // namespace space_assembly_common
