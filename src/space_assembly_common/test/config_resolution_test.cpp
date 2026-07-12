#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <type_traits>
#include <utility>

#include <gtest/gtest.h>

#include <space_assembly_common/config_resolution.h>

namespace common = space_assembly_common;

namespace {

common::ConfigCandidate candidate(common::ConfigValue value,
                                  std::string source_key) {
  common::ConfigCandidate result;
  result.value = std::move(value);
  result.source_key = std::move(source_key);
  return result;
}

common::ParameterResolutionRequest baseRequest() {
  common::ParameterResolutionRequest request;
  request.name = "control_frame";
  request.code_default = candidate(std::string("base"), "code.control_frame");
  return request;
}

common::ResolvedConfigValue valueSentinel() {
  common::ResolvedConfigValue value;
  value.value = std::string("sentinel");
  value.parameter.name = "sentinel_name";
  value.parameter.source_key = "sentinel_key";
  value.parameter.source = common::ConfigSource::kExplicitScalar;
  return value;
}

void expectValueSentinel(const common::ResolvedConfigValue &value) {
  ASSERT_TRUE(std::holds_alternative<std::string>(value.value));
  EXPECT_EQ("sentinel", std::get<std::string>(value.value));
  EXPECT_EQ("sentinel_name", value.parameter.name);
  EXPECT_EQ("sentinel_key", value.parameter.source_key);
  EXPECT_EQ(common::ConfigSource::kExplicitScalar, value.parameter.source);
}

common::ResolvedTorqueLimits torqueSentinel() {
  common::ResolvedTorqueLimits limits;
  limits.absolute_torque_limit.fill(77.0);
  limits.max_torque_rate.fill(78.0);
  limits.absolute_torque_limit_parameter = {
      "sentinel_absolute", "sentinel.absolute", common::ConfigSource::kCanonical};
  limits.max_torque_rate_parameter = {
      "sentinel_rate", "sentinel.rate", common::ConfigSource::kCanonical};
  return limits;
}

void expectTorqueSentinel(const common::ResolvedTorqueLimits &limits) {
  EXPECT_EQ((std::array<double, 7>{77.0, 77.0, 77.0, 77.0, 77.0, 77.0,
                                   77.0}),
            limits.absolute_torque_limit);
  EXPECT_EQ((std::array<double, 7>{78.0, 78.0, 78.0, 78.0, 78.0, 78.0,
                                   78.0}),
            limits.max_torque_rate);
  EXPECT_EQ("sentinel_absolute", limits.absolute_torque_limit_parameter.name);
  EXPECT_EQ("sentinel.absolute",
            limits.absolute_torque_limit_parameter.source_key);
  EXPECT_EQ(common::ConfigSource::kCanonical,
            limits.absolute_torque_limit_parameter.source);
  EXPECT_EQ("sentinel_rate", limits.max_torque_rate_parameter.name);
  EXPECT_EQ("sentinel.rate", limits.max_torque_rate_parameter.source_key);
  EXPECT_EQ(common::ConfigSource::kCanonical,
            limits.max_torque_rate_parameter.source);
}

common::LegacySafetyResolution safetySentinel() {
  common::LegacySafetyResolution resolution;
  resolution.ignored_collision_parameters.push_back(
      {"sentinel", "sentinel.ignored", common::ConfigSource::kCanonical});
  resolution.accepted_noop_parameters.push_back(
      {"sentinel", "sentinel.noop", common::ConfigSource::kCanonical});
  return resolution;
}

void expectSafetySentinel(const common::LegacySafetyResolution &resolution) {
  ASSERT_EQ(1U, resolution.ignored_collision_parameters.size());
  EXPECT_EQ("sentinel",
            resolution.ignored_collision_parameters.front().name);
  EXPECT_EQ("sentinel.ignored",
            resolution.ignored_collision_parameters.front().source_key);
  EXPECT_EQ(common::ConfigSource::kCanonical,
            resolution.ignored_collision_parameters.front().source);
  ASSERT_EQ(1U, resolution.accepted_noop_parameters.size());
  EXPECT_EQ("sentinel", resolution.accepted_noop_parameters.front().name);
  EXPECT_EQ("sentinel.noop",
            resolution.accepted_noop_parameters.front().source_key);
}

static_assert(static_cast<std::uint8_t>(common::ConfigSource::kCodeDefault) ==
              0U);
static_assert(static_cast<std::uint8_t>(common::ConfigSource::kCanonical) ==
              1U);
static_assert(static_cast<std::uint8_t>(common::ConfigSource::kLegacy) == 2U);
static_assert(
    static_cast<std::uint8_t>(common::ConfigSource::kExplicitScalar) == 3U);
static_assert(std::is_same_v<decltype(common::ResolvedParameter::name),
                             std::string>);
static_assert(std::is_same_v<decltype(common::ResolvedParameter::source_key),
                             std::string>);
static_assert(std::is_same_v<decltype(common::ResolvedParameter::source),
                             common::ConfigSource>);

TEST(ConfigResolution, ReportsStableSourceNames) {
  EXPECT_STREQ("code_default",
               common::configSourceName(common::ConfigSource::kCodeDefault));
  EXPECT_STREQ("canonical",
               common::configSourceName(common::ConfigSource::kCanonical));
  EXPECT_STREQ("legacy",
               common::configSourceName(common::ConfigSource::kLegacy));
  EXPECT_STREQ(
      "explicit_scalar",
      common::configSourceName(common::ConfigSource::kExplicitScalar));
}

TEST(ConfigResolution, SelectsCodeDefaultWithProvenance) {
  const common::ParameterResolutionRequest request = baseRequest();
  common::ResolvedConfigValue resolved;
  std::string warning = "sentinel";
  std::string detail = "sentinel";

  ASSERT_TRUE(common::resolveParameter(request, nullptr, &resolved, &warning,
                                       &detail))
      << detail;
  EXPECT_TRUE(detail.empty());
  EXPECT_TRUE(warning.empty());
  ASSERT_TRUE(std::holds_alternative<std::string>(resolved.value));
  EXPECT_EQ("base", std::get<std::string>(resolved.value));
  EXPECT_EQ("control_frame", resolved.parameter.name);
  EXPECT_EQ("code.control_frame", resolved.parameter.source_key);
  EXPECT_EQ(common::ConfigSource::kCodeDefault, resolved.parameter.source);
}

TEST(ConfigResolution, UsesCanonicalOverCodeDefault) {
  auto request = baseRequest();
  request.canonical = candidate(std::string("tool"),
                                "/profiles/controller/control_frame");
  common::ResolvedConfigValue resolved;
  std::string warning;
  std::string detail;

  ASSERT_TRUE(common::resolveParameter(request, nullptr, &resolved, &warning,
                                       &detail))
      << detail;
  EXPECT_EQ("tool", std::get<std::string>(resolved.value));
  EXPECT_EQ("/profiles/controller/control_frame",
            resolved.parameter.source_key);
  EXPECT_EQ(common::ConfigSource::kCanonical, resolved.parameter.source);
  EXPECT_TRUE(warning.empty());
}

TEST(ConfigResolution, UsesExplicitLegacyOverCanonicalAndCodeDefault) {
  auto request = baseRequest();
  request.canonical = candidate(std::string("tool"), "canonical.frame");
  request.legacy = candidate(std::string("base"), "legacy.frame");
  common::ResolvedConfigValue resolved;
  std::string warning;
  std::string detail;

  ASSERT_TRUE(common::resolveParameter(request, nullptr, &resolved, &warning,
                                       &detail))
      << detail;
  EXPECT_EQ("base", std::get<std::string>(resolved.value));
  EXPECT_EQ("legacy.frame", resolved.parameter.source_key);
  EXPECT_EQ(common::ConfigSource::kLegacy, resolved.parameter.source);
  EXPECT_NE(std::string::npos, warning.find("canonical.frame"));
}

TEST(ConfigResolution, UsesExplicitScalarAboveEveryOtherSource) {
  auto request = baseRequest();
  request.canonical = candidate(std::string("tool"), "canonical.frame");
  request.legacy = candidate(std::string("base"), "legacy.frame");
  request.explicit_scalar =
      candidate(std::string("sensor"), "launch.control_frame");
  common::ResolvedConfigValue resolved;
  std::string warning;
  std::string detail;

  ASSERT_TRUE(common::resolveParameter(request, nullptr, &resolved, &warning,
                                       &detail))
      << detail;
  EXPECT_EQ("sensor", std::get<std::string>(resolved.value));
  EXPECT_EQ("control_frame", resolved.parameter.name);
  EXPECT_EQ("launch.control_frame", resolved.parameter.source_key);
  EXPECT_EQ(common::ConfigSource::kExplicitScalar, resolved.parameter.source);
  EXPECT_NE(std::string::npos, warning.find("legacy.frame"));
  EXPECT_NE(std::string::npos, warning.find("canonical.frame"));
  EXPECT_EQ(std::string::npos, warning.find("code.control_frame"));
}

TEST(ConfigResolution, EqualValuesDoNotProduceConflictWarnings) {
  auto request = baseRequest();
  request.canonical = candidate(std::string("base"), "canonical.frame");
  request.legacy = candidate(std::string("base"), "legacy.frame");
  request.explicit_scalar =
      candidate(std::string("base"), "launch.control_frame");
  common::ResolvedConfigValue resolved;
  std::string warning = "sentinel";
  std::string detail;

  ASSERT_TRUE(common::resolveParameter(request, nullptr, &resolved, &warning,
                                       &detail))
      << detail;
  EXPECT_TRUE(warning.empty());
}

TEST(ConfigResolution, EmitsEachParameterConflictOnlyOncePerRegistry) {
  auto request = baseRequest();
  request.canonical = candidate(std::string("tool"), "canonical.frame");
  request.legacy = candidate(std::string("base"), "legacy.frame");
  request.explicit_scalar =
      candidate(std::string("sensor"), "launch.control_frame");
  common::ConflictWarningRegistry registry;
  common::ResolvedConfigValue resolved;
  std::string warning;
  std::string detail;

  ASSERT_TRUE(common::resolveParameter(request, &registry, &resolved, &warning,
                                       &detail))
      << detail;
  EXPECT_FALSE(warning.empty());
  EXPECT_EQ(1U, registry.size());

  warning = "sentinel";
  ASSERT_TRUE(common::resolveParameter(request, &registry, &resolved, &warning,
                                       &detail))
      << detail;
  EXPECT_TRUE(warning.empty());
  EXPECT_EQ(1U, registry.size());

  request.name = "another_parameter";
  ASSERT_TRUE(common::resolveParameter(request, &registry, &resolved, &warning,
                                       &detail))
      << detail;
  EXPECT_FALSE(warning.empty());
  EXPECT_EQ(2U, registry.size());
}

TEST(ConfigResolution, RejectsMalformedRequestsTransactionally) {
  auto expect_failure = [](const common::ParameterResolutionRequest &request) {
    common::ConflictWarningRegistry registry;
    common::ResolvedConfigValue resolved = valueSentinel();
    std::string warning = "sentinel_warning";
    std::string detail;
    EXPECT_FALSE(common::resolveParameter(request, &registry, &resolved,
                                          &warning, &detail));
    EXPECT_FALSE(detail.empty());
    EXPECT_EQ("sentinel_warning", warning);
    EXPECT_EQ(0U, registry.size());
    expectValueSentinel(resolved);
  };

  auto request = baseRequest();
  request.name.clear();
  expect_failure(request);
  request = baseRequest();
  request.code_default.source_key.clear();
  expect_failure(request);
  request = baseRequest();
  request.canonical = candidate(std::string("tool"), "");
  expect_failure(request);
  request = baseRequest();
  request.canonical = candidate(std::int64_t{1}, "canonical.frame");
  expect_failure(request);
  request = baseRequest();
  request.code_default = candidate(
      std::numeric_limits<double>::quiet_NaN(), "code.invalid");
  expect_failure(request);

  std::string detail;
  EXPECT_FALSE(common::resolveParameter(baseRequest(), nullptr, nullptr,
                                        nullptr, &detail));
  EXPECT_FALSE(detail.empty());
}

TEST(ConfigResolution, ResolvesLegacyTorqueUnitsAndProvenanceAtCaps) {
  common::LegacyTorqueRequest request;
  request.max_delta_torque = 1.0;
  request.absolute_torque_limit = 12.0;
  request.max_delta_torque_key = "legacy.controller.max_delta_torque";
  request.absolute_torque_limit_key =
      "legacy.controller.absolute_torque_limit";
  common::ResolvedTorqueLimits resolved;
  std::string detail = "sentinel";

  ASSERT_TRUE(
      common::resolveLegacyTorqueLimits(request, &resolved, &detail))
      << detail;
  EXPECT_TRUE(detail.empty());
  EXPECT_EQ((std::array<double, 7>{12.0, 12.0, 12.0, 12.0, 12.0, 12.0,
                                   12.0}),
            resolved.absolute_torque_limit);
  EXPECT_EQ((std::array<double, 7>{1000.0, 1000.0, 1000.0, 1000.0, 1000.0,
                                   1000.0, 1000.0}),
            resolved.max_torque_rate);
  EXPECT_EQ("safety.absolute_torque_limit",
            resolved.absolute_torque_limit_parameter.name);
  EXPECT_EQ("legacy.controller.absolute_torque_limit",
            resolved.absolute_torque_limit_parameter.source_key);
  EXPECT_EQ(common::ConfigSource::kLegacy,
            resolved.absolute_torque_limit_parameter.source);
  EXPECT_EQ("safety.max_torque_rate",
            resolved.max_torque_rate_parameter.name);
  EXPECT_EQ("legacy.controller.max_delta_torque",
            resolved.max_torque_rate_parameter.source_key);
  EXPECT_EQ(common::ConfigSource::kLegacy,
            resolved.max_torque_rate_parameter.source);
}

TEST(ConfigResolution, ConvertsFractionalLegacyDeltaByOneMillisecond) {
  common::LegacyTorqueRequest request;
  request.max_delta_torque = 0.5;
  request.absolute_torque_limit = 10.0;
  common::ResolvedTorqueLimits resolved;
  std::string detail;

  ASSERT_TRUE(
      common::resolveLegacyTorqueLimits(request, &resolved, &detail))
      << detail;
  for (const double rate : resolved.max_torque_rate) {
    EXPECT_DOUBLE_EQ(500.0, rate);
  }
}

TEST(ConfigResolution, RejectsShippedLegacyMaxDeltaAfterConversionWithoutClip) {
  common::LegacyTorqueRequest request;
  request.max_delta_torque = 10.0;
  request.absolute_torque_limit = 10.0;
  common::ResolvedTorqueLimits resolved = torqueSentinel();
  std::string detail;

  EXPECT_FALSE(
      common::resolveLegacyTorqueLimits(request, &resolved, &detail));
  EXPECT_NE(std::string::npos, detail.find("10000"));
  EXPECT_NE(std::string::npos, detail.find("1000"));
  expectTorqueSentinel(resolved);
}

TEST(ConfigResolution, RejectsShippedScalarSixtyAtPerJointHardCapWithoutClip) {
  common::LegacyTorqueRequest request;
  request.max_delta_torque = 0.5;
  request.absolute_torque_limit = 60.0;
  common::ResolvedTorqueLimits resolved = torqueSentinel();
  std::string detail;

  EXPECT_FALSE(
      common::resolveLegacyTorqueLimits(request, &resolved, &detail));
  EXPECT_NE(std::string::npos, detail.find("absolute_torque_limit[4]"));
  EXPECT_NE(std::string::npos, detail.find("60"));
  EXPECT_NE(std::string::npos, detail.find("12"));
  expectTorqueSentinel(resolved);
}

TEST(ConfigResolution, RejectsInvalidLegacyTorqueInputsTransactionally) {
  for (double invalid : {0.0, -1.0,
                         std::numeric_limits<double>::quiet_NaN(),
                         std::numeric_limits<double>::infinity(),
                         -std::numeric_limits<double>::infinity()}) {
    common::LegacyTorqueRequest bad_delta;
    bad_delta.max_delta_torque = invalid;
    bad_delta.absolute_torque_limit = 10.0;
    common::ResolvedTorqueLimits resolved = torqueSentinel();
    std::string detail;
    EXPECT_FALSE(
        common::resolveLegacyTorqueLimits(bad_delta, &resolved, &detail));
    EXPECT_FALSE(detail.empty());
    expectTorqueSentinel(resolved);

    common::LegacyTorqueRequest bad_absolute;
    bad_absolute.max_delta_torque = 0.5;
    bad_absolute.absolute_torque_limit = invalid;
    resolved = torqueSentinel();
    EXPECT_FALSE(common::resolveLegacyTorqueLimits(bad_absolute, &resolved,
                                                   &detail));
    EXPECT_FALSE(detail.empty());
    expectTorqueSentinel(resolved);
  }

  common::LegacyTorqueRequest empty_key;
  empty_key.max_delta_torque = 0.5;
  empty_key.absolute_torque_limit = 10.0;
  empty_key.max_delta_torque_key.clear();
  common::ResolvedTorqueLimits resolved = torqueSentinel();
  std::string detail;
  EXPECT_FALSE(
      common::resolveLegacyTorqueLimits(empty_key, &resolved, &detail));
  expectTorqueSentinel(resolved);
  EXPECT_FALSE(common::resolveLegacyTorqueLimits(empty_key, nullptr, &detail));
}

TEST(ConfigResolution, IgnoresAllLegacyCollisionBypassAndScalarFields) {
  common::LegacySafetyConfig config;
  config.collision_configure = false;
  config.collision_torque_threshold = 80.0;
  config.collision_force_threshold = 80.0;
  common::LegacySafetyResolution resolved;
  std::string detail = "sentinel";

  ASSERT_TRUE(
      common::resolveLegacySafetyConfig(config, &resolved, &detail))
      << detail;
  EXPECT_TRUE(detail.empty());
  ASSERT_EQ(3U, resolved.ignored_collision_parameters.size());
  EXPECT_EQ("collision.configure",
            resolved.ignored_collision_parameters[0].name);
  EXPECT_EQ("collision.torque_threshold",
            resolved.ignored_collision_parameters[1].name);
  EXPECT_EQ("collision.force_threshold",
            resolved.ignored_collision_parameters[2].name);
  for (const auto &parameter : resolved.ignored_collision_parameters) {
    EXPECT_EQ(common::ConfigSource::kLegacy, parameter.source);
  }
  EXPECT_TRUE(resolved.accepted_noop_parameters.empty());

  config.collision_configure = true;
  ASSERT_TRUE(
      common::resolveLegacySafetyConfig(config, &resolved, &detail))
      << detail;
  EXPECT_EQ(3U, resolved.ignored_collision_parameters.size());
}

TEST(ConfigResolution, AcceptsOnlyUnitLegacyWrenchScaleWithProvenance) {
  common::LegacySafetyConfig config;
  config.wrench_feedforward_scale = 1.0;
  config.wrench_feedforward_scale_key =
      "legacy.algorithm.wrench_feedforward_scale";
  common::LegacySafetyResolution resolved;
  std::string detail;

  ASSERT_TRUE(
      common::resolveLegacySafetyConfig(config, &resolved, &detail))
      << detail;
  ASSERT_EQ(1U, resolved.accepted_noop_parameters.size());
  EXPECT_EQ("wrench_feedforward_scale",
            resolved.accepted_noop_parameters.front().name);
  EXPECT_EQ("legacy.algorithm.wrench_feedforward_scale",
            resolved.accepted_noop_parameters.front().source_key);
  EXPECT_EQ(common::ConfigSource::kLegacy,
            resolved.accepted_noop_parameters.front().source);

  for (double invalid : {0.0, -1.0, 0.999,
                         std::nextafter(
                             1.0, std::numeric_limits<double>::infinity()),
                         std::numeric_limits<double>::quiet_NaN(),
                         std::numeric_limits<double>::infinity()}) {
    config.wrench_feedforward_scale = invalid;
    resolved = safetySentinel();
    EXPECT_FALSE(
        common::resolveLegacySafetyConfig(config, &resolved, &detail));
    EXPECT_NE(std::string::npos, detail.find("remove"));
    EXPECT_NE(std::string::npos, detail.find("physical"));
    expectSafetySentinel(resolved);
  }
}

TEST(ConfigResolution, RejectsEnabledMeasuredWrenchFeedbackAndAcceptsFalse) {
  common::LegacySafetyConfig config;
  config.measured_wrench_feedback_enabled = true;
  common::LegacySafetyResolution resolved = safetySentinel();
  std::string detail;

  EXPECT_FALSE(
      common::resolveLegacySafetyConfig(config, &resolved, &detail));
  EXPECT_NE(std::string::npos,
            detail.find("external_wrench_feedback.enabled"));
  EXPECT_NE(std::string::npos, detail.find("remove"));
  expectSafetySentinel(resolved);

  config.measured_wrench_feedback_enabled = false;
  ASSERT_TRUE(
      common::resolveLegacySafetyConfig(config, &resolved, &detail))
      << detail;
  ASSERT_EQ(1U, resolved.accepted_noop_parameters.size());
  EXPECT_EQ("external_wrench_feedback.enabled",
            resolved.accepted_noop_parameters.front().name);
}

TEST(ConfigResolution, RejectsMalformedLegacySafetyKeysTransactionally) {
  common::LegacySafetyConfig config;
  config.collision_configure = false;
  config.collision_configure_key.clear();
  common::LegacySafetyResolution resolved = safetySentinel();
  std::string detail;
  EXPECT_FALSE(
      common::resolveLegacySafetyConfig(config, &resolved, &detail));
  EXPECT_FALSE(detail.empty());
  expectSafetySentinel(resolved);
  EXPECT_FALSE(common::resolveLegacySafetyConfig(config, nullptr, &detail));
}

}  // namespace
