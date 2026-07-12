#include "space_assembly_control/controller_profile.h"
#include "space_assembly_control/classical_impedance_algorithm.h"
#include "space_assembly_control/impedance_algorithm_factory.h"
#include "space_assembly_control/se3_impedance_algorithm.h"

#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include <Eigen/Eigenvalues>
#include <gtest/gtest.h>

#ifdef SPACE_ASSEMBLY_CONTROL_STANDALONE_TEST
#include <ros/node_handle.h>
#endif

namespace control = space_assembly_control;

namespace {

XmlRpc::XmlRpcValue six(const double value) {
  XmlRpc::XmlRpcValue values;
  values.setSize(6);
  for (int index = 0; index < 6; ++index) {
    values[index] = value;
  }
  return values;
}

XmlRpc::XmlRpcValue values(const int size, const double value) {
  XmlRpc::XmlRpcValue result;
  result.setSize(size);
  for (int index = 0; index < size; ++index) {
    result[index] = value;
  }
  return result;
}

XmlRpc::XmlRpcValue emptyStruct() {
  int offset = 0;
  return XmlRpc::XmlRpcValue(
      std::string("<value><struct></struct></value>"), &offset);
}

XmlRpc::XmlRpcValue canonicalProfile(
    const std::string &algorithm = "classical",
    const std::string &control_frame = "base",
    const std::string &omit = std::string(),
    const bool include_apparent_inertia = false) {
  XmlRpc::XmlRpcValue profile;
  if (omit != "schema_version") {
    profile["schema_version"] = 1;
  }
  if (omit != "profile_name") {
    profile["profile_name"] = "nominal";
  }
  if (omit != "algorithm") {
    profile["algorithm"] = algorithm;
  }
  if (omit != "control_frame") {
    profile["control_frame"] = control_frame;
  }
  if (omit != "stiffness") {
    profile["stiffness"] = six(100.0);
  }
  if (omit != "damping") {
    profile["damping"] = six(10.0);
  }
  if (omit != "nullspace") {
    if (omit != "nullspace.stiffness") {
      profile["nullspace"]["stiffness"] = 2.0;
    }
    if (omit != "nullspace.damping") {
      profile["nullspace"]["damping"] = 0.5;
    }
  }
  if (include_apparent_inertia) {
    profile["apparent_inertia"] = six(1.0);
  }
  return profile;
}

XmlRpc::XmlRpcValue advancedNumerics(
    const std::string &omit = std::string()) {
  XmlRpc::XmlRpcValue advanced;
  if (omit != "schema_version") {
    advanced["schema_version"] = 1;
  }
  if (omit != "pseudoinverse_damping") {
    advanced["pseudoinverse_damping"] = 1.0e-4;
  }
  if (omit != "operational_space_damping") {
    advanced["operational_space_damping"] = 2.0e-4;
  }
  if (omit != "jacobian_dot_cutoff_hz") {
    advanced["jacobian_dot_cutoff_hz"] = 10.0;
  }
  return advanced;
}

XmlRpc::XmlRpcValue legacyImpedance(const std::string &type = "classical") {
  XmlRpc::XmlRpcValue legacy;
  legacy["algorithm"]["impedance"]["type"] = type;
  XmlRpc::XmlRpcValue &parameters =
      legacy["algorithm"]["impedance"]["parameters"];
  parameters["stiffness"] = six(200.0);
  parameters["damping"] = six(20.0);
  parameters["nullspace_stiffness"] = 3.0;
  parameters["nullspace_damping"] = 0.75;
  parameters["pseudoinverse_damping"] = 3.0e-4;
  parameters["jacobian_dot_filter_cutoff_hz"] = 8.0;
  parameters["wrench_feedforward_scale"] = 1.0;
  parameters["translational_error_clip"] = 0.2;
  parameters["rotational_error_clip"] = 0.1;
  if (type == "se3") {
    parameters["apparent_inertia"] = six(2.0);
    parameters["operational_space_damping"] = 4.0e-4;
  }
  return legacy;
}

void expectParseFailure(const XmlRpc::XmlRpcValue &controller,
                        const XmlRpc::XmlRpcValue &advanced,
                        const XmlRpc::XmlRpcValue *overrides,
                        const std::string &offending_key) {
  control::ResolvedControllerConfiguration resolved;
  resolved.schema_version = 77;
  resolved.profile_name = "sentinel";
  resolved.compliance_frame = control::ComplianceFrame::kTool;
  resolved.control_frame_source = control::ConfigSource::kLegacy;
  resolved.algorithm_profile.nominal_stiffness.setConstant(23.0);
  std::string detail;

  EXPECT_FALSE(control::parseControllerConfiguration(
      controller, advanced, overrides, &resolved, &detail));
  EXPECT_NE(detail.find(offending_key), std::string::npos) << detail;
  EXPECT_EQ(resolved.schema_version, 77);
  EXPECT_EQ(resolved.profile_name, "sentinel");
  EXPECT_EQ(resolved.compliance_frame, control::ComplianceFrame::kTool);
  EXPECT_EQ(resolved.control_frame_source, control::ConfigSource::kLegacy);
  EXPECT_TRUE(resolved.algorithm_profile.nominal_stiffness.isConstant(23.0));
}

static_assert(static_cast<std::uint8_t>(control::ConfigSource::kCodeDefault) ==
              0);
static_assert(static_cast<std::uint8_t>(control::ConfigSource::kCanonical) ==
              1);
static_assert(static_cast<std::uint8_t>(control::ConfigSource::kLegacy) == 2);
static_assert(
    static_cast<std::uint8_t>(control::ConfigSource::kExplicitScalar) == 3);

static_assert(std::is_same_v<
              decltype(control::makeImpedanceAlgorithm(
                  std::declval<const control::AlgorithmProfile &>(),
                  std::declval<std::string *>())),
              std::unique_ptr<control::ImpedanceAlgorithm>>);
static_assert(!std::is_invocable_v<
              decltype(control::makeImpedanceAlgorithm),
              const control::AlgorithmProfile &, control::ComplianceFrame,
              std::string *>);

TEST(ControllerProfile, ParsesCanonicalClassicalProfile) {
  const XmlRpc::XmlRpcValue controller = canonicalProfile();
  const XmlRpc::XmlRpcValue advanced = advancedNumerics();
  control::ResolvedControllerConfiguration resolved;
  std::string detail;

  ASSERT_TRUE(control::parseControllerConfiguration(
      controller, advanced, nullptr, &resolved, &detail))
      << detail;
  EXPECT_EQ(resolved.schema_version, 1);
  EXPECT_EQ(resolved.profile_name, "nominal");
  EXPECT_EQ(resolved.algorithm_profile.controller_type,
            control::ControllerType::kClassicalImpedance);
  EXPECT_EQ(resolved.compliance_frame, control::ComplianceFrame::kBase);
  EXPECT_EQ(resolved.control_frame_source, control::ConfigSource::kCanonical);
  EXPECT_TRUE(resolved.algorithm_profile.nominal_stiffness.isApprox(
      control::math::Matrix6d::Identity() * 100.0));
  EXPECT_TRUE(resolved.algorithm_profile.nominal_damping.isApprox(
      control::math::Matrix6d::Identity() * 10.0));
  EXPECT_DOUBLE_EQ(resolved.algorithm_profile.nullspace.stiffness, 2.0);
  EXPECT_DOUBLE_EQ(resolved.algorithm_profile.nullspace.damping, 0.5);
  EXPECT_DOUBLE_EQ(
      resolved.algorithm_profile.classical_config.pseudoinverse_damping,
      1.0e-4);
  EXPECT_DOUBLE_EQ(
      resolved.algorithm_profile.classical_config.jacobian_dot_cutoff_hz,
      10.0);
  EXPECT_DOUBLE_EQ(
      resolved.algorithm_profile.se3_config.operational_space_damping,
      2.0e-4);
  EXPECT_TRUE(resolved.algorithm_profile.native_apparent_inertia.isIdentity());
  EXPECT_TRUE(detail.empty());
}

TEST(ControllerProfile, AcceptsEveryAlgorithmAndControlFrameString) {
  const XmlRpc::XmlRpcValue advanced = advancedNumerics();
  for (const auto &entry :
       std::vector<std::pair<std::string, control::ControllerType>>{
           {"classical", control::ControllerType::kClassicalImpedance},
           {"se3", control::ControllerType::kSe3Impedance}}) {
    for (const auto &frame :
         std::vector<std::pair<std::string, control::ComplianceFrame>>{
             {"base", control::ComplianceFrame::kBase},
             {"tool", control::ComplianceFrame::kTool}}) {
      SCOPED_TRACE(entry.first + "/" + frame.first);
      const XmlRpc::XmlRpcValue controller = canonicalProfile(
          entry.first, frame.first, std::string(), entry.first == "se3");
      control::ResolvedControllerConfiguration resolved;
      std::string detail;
      ASSERT_TRUE(control::parseControllerConfiguration(
          controller, advanced, nullptr, &resolved, &detail))
          << detail;
      EXPECT_EQ(resolved.algorithm_profile.controller_type, entry.second);
      EXPECT_EQ(resolved.compliance_frame, frame.second);
    }
  }
}

TEST(ControllerProfile, ExplicitLegacyClassicalImpedanceOverridesAlgorithm) {
  control::ResolvedControllerConfiguration resolved;
  std::string detail;
  ASSERT_TRUE(control::parseControllerConfiguration(
      canonicalProfile("se3", "tool", std::string(), true),
      advancedNumerics(), nullptr, &resolved, &detail)) << detail;

  ASSERT_TRUE(control::applyLegacyImpedanceConfiguration(
      legacyImpedance("classical"), &resolved, &detail)) << detail;
  EXPECT_EQ(control::ControllerType::kClassicalImpedance,
            resolved.algorithm_profile.controller_type);
  EXPECT_EQ(control::ComplianceFrame::kTool, resolved.compliance_frame);
  EXPECT_EQ(control::ConfigSource::kCanonical,
            resolved.control_frame_source);
  EXPECT_TRUE(resolved.algorithm_profile.nominal_stiffness.isApprox(
      control::math::Matrix6d::Identity() * 200.0));
  EXPECT_DOUBLE_EQ(3.0,
                   resolved.algorithm_profile.nullspace.stiffness);
  EXPECT_DOUBLE_EQ(
      3.0e-4,
      resolved.algorithm_profile.classical_config.pseudoinverse_damping);
  EXPECT_DOUBLE_EQ(
      8.0,
      resolved.algorithm_profile.classical_config.jacobian_dot_cutoff_hz);
}

TEST(ControllerProfile, ExplicitLegacySe3ImpedancePreservesFrameSelection) {
  control::ResolvedControllerConfiguration resolved;
  std::string detail;
  ASSERT_TRUE(control::parseControllerConfiguration(
      canonicalProfile(), advancedNumerics(), nullptr, &resolved, &detail))
      << detail;
  ASSERT_TRUE(control::applyLegacyImpedanceConfiguration(
      legacyImpedance("se3"), &resolved, &detail)) << detail;
  EXPECT_EQ(control::ControllerType::kSe3Impedance,
            resolved.algorithm_profile.controller_type);
  EXPECT_EQ(control::ComplianceFrame::kBase, resolved.compliance_frame);
  EXPECT_TRUE(resolved.algorithm_profile.native_apparent_inertia.isApprox(
      control::math::Matrix6d::Identity() * 2.0));
  EXPECT_DOUBLE_EQ(
      4.0e-4,
      resolved.algorithm_profile.se3_config.operational_space_damping);
}

TEST(ControllerProfile, LegacyConversionRejectsMalformedInputTransactionally) {
  control::ResolvedControllerConfiguration resolved;
  std::string detail;
  ASSERT_TRUE(control::parseControllerConfiguration(
      canonicalProfile(), advancedNumerics(), nullptr, &resolved, &detail))
      << detail;
  const control::ResolvedControllerConfiguration sentinel = resolved;

  XmlRpc::XmlRpcValue legacy = legacyImpedance();
  legacy["algorithm"]["impedance"]["parameters"]["stiffness"] = six(-1.0);
  EXPECT_FALSE(control::applyLegacyImpedanceConfiguration(
      legacy, &resolved, &detail));
  EXPECT_FALSE(detail.empty());
  EXPECT_EQ(sentinel.algorithm_profile.controller_type,
            resolved.algorithm_profile.controller_type);
  EXPECT_TRUE(sentinel.algorithm_profile.nominal_stiffness.isApprox(
      resolved.algorithm_profile.nominal_stiffness));

  EXPECT_FALSE(control::applyLegacyImpedanceConfiguration(
      legacyImpedance(), nullptr, &detail));
}

TEST(ControllerProfile, AcceptsIntegerAndDoubleNumericValues) {
  XmlRpc::XmlRpcValue controller = canonicalProfile();
  controller["stiffness"] = six(2.5);
  controller["stiffness"][0] = 0;
  controller["damping"] = six(3.5);
  controller["damping"][1] = 4;
  controller["nullspace"]["stiffness"] = 2;
  controller["nullspace"]["damping"] = 0;
  XmlRpc::XmlRpcValue advanced = advancedNumerics();
  advanced["pseudoinverse_damping"] = 0;
  advanced["operational_space_damping"] = 1;
  advanced["jacobian_dot_cutoff_hz"] = 10;
  control::ResolvedControllerConfiguration resolved;
  std::string detail;

  ASSERT_TRUE(control::parseControllerConfiguration(
      controller, advanced, nullptr, &resolved, &detail))
      << detail;
  EXPECT_DOUBLE_EQ(resolved.algorithm_profile.nominal_stiffness(0, 0), 0.0);
  EXPECT_DOUBLE_EQ(resolved.algorithm_profile.nominal_stiffness(1, 1), 2.5);
  EXPECT_DOUBLE_EQ(resolved.algorithm_profile.nominal_damping(1, 1), 4.0);
  EXPECT_DOUBLE_EQ(resolved.algorithm_profile.nullspace.stiffness, 2.0);
  EXPECT_DOUBLE_EQ(
      resolved.algorithm_profile.classical_config.pseudoinverse_damping, 0.0);
}

TEST(ControllerProfile, Se3ApparentInertiaIsOptionalAndDefaultsToIdentity) {
  const XmlRpc::XmlRpcValue controller = canonicalProfile("se3");
  const XmlRpc::XmlRpcValue advanced = advancedNumerics();
  control::ResolvedControllerConfiguration resolved;
  std::string detail;

  ASSERT_TRUE(control::parseControllerConfiguration(
      controller, advanced, nullptr, &resolved, &detail))
      << detail;
  EXPECT_TRUE(resolved.algorithm_profile.native_apparent_inertia.isIdentity());
}

TEST(ControllerProfile, Se3ApparentInertiaParsesExactlySixValues) {
  XmlRpc::XmlRpcValue controller = canonicalProfile("se3");
  controller["apparent_inertia"] = six(2.0);
  controller["apparent_inertia"][0] = 1;
  const XmlRpc::XmlRpcValue advanced = advancedNumerics();
  control::ResolvedControllerConfiguration resolved;
  std::string detail;

  ASSERT_TRUE(control::parseControllerConfiguration(
      controller, advanced, nullptr, &resolved, &detail))
      << detail;
  control::math::Matrix6d expected = control::math::Matrix6d::Identity() * 2.0;
  expected(0, 0) = 1.0;
  EXPECT_TRUE(resolved.algorithm_profile.native_apparent_inertia.isApprox(
      expected));
}

TEST(ControllerProfile, RejectsEveryMissingCanonicalKey) {
  const XmlRpc::XmlRpcValue advanced = advancedNumerics();
  for (const std::string &key :
       {"schema_version", "profile_name", "algorithm", "control_frame",
        "stiffness", "damping", "nullspace", "nullspace.stiffness",
        "nullspace.damping"}) {
    SCOPED_TRACE(key);
    expectParseFailure(canonicalProfile("classical", "base", key), advanced,
                       nullptr, key);
  }
}

TEST(ControllerProfile, RejectsWrongCanonicalRootAndMetadataTypes) {
  const XmlRpc::XmlRpcValue advanced = advancedNumerics();
  expectParseFailure(XmlRpc::XmlRpcValue(1), advanced, nullptr, "controller");

  XmlRpc::XmlRpcValue controller = canonicalProfile();
  controller["schema_version"] = 1.0;
  expectParseFailure(controller, advanced, nullptr, "schema_version");
  controller = canonicalProfile();
  controller["schema_version"] = 2;
  expectParseFailure(controller, advanced, nullptr, "schema_version");
  controller = canonicalProfile();
  controller["profile_name"] = 7;
  expectParseFailure(controller, advanced, nullptr, "profile_name");
  controller = canonicalProfile();
  controller["profile_name"] = "";
  expectParseFailure(controller, advanced, nullptr, "profile_name");
  controller = canonicalProfile();
  controller["algorithm"] = 7;
  expectParseFailure(controller, advanced, nullptr, "algorithm");
  controller = canonicalProfile();
  controller["control_frame"] = true;
  expectParseFailure(controller, advanced, nullptr, "control_frame");
  controller = canonicalProfile();
  controller["nullspace"] = six(1.0);
  expectParseFailure(controller, advanced, nullptr, "nullspace");
}

TEST(ControllerProfile, RejectsUnknownAndCaseVariedCanonicalValues) {
  const XmlRpc::XmlRpcValue advanced = advancedNumerics();
  for (const std::string &algorithm : {"Classical", "SE3", "other", ""}) {
    SCOPED_TRACE(algorithm);
    expectParseFailure(canonicalProfile(algorithm), advanced, nullptr,
                       "algorithm");
  }
  for (const std::string &frame : {"Base", "TOOL", "world", ""}) {
    SCOPED_TRACE(frame);
    expectParseFailure(canonicalProfile("classical", frame), advanced,
                       nullptr, "control_frame");
  }
}

TEST(ControllerProfile, RejectsUnknownControllerAndNullspaceKeys) {
  const XmlRpc::XmlRpcValue advanced = advancedNumerics();
  XmlRpc::XmlRpcValue controller = canonicalProfile();
  controller["stifness"] = six(1.0);
  expectParseFailure(controller, advanced, nullptr, "stifness");

  controller = canonicalProfile();
  controller["nullspace"]["gain"] = 1.0;
  expectParseFailure(controller, advanced, nullptr, "nullspace.gain");
}

TEST(ControllerProfile, RejectsWrongGainLengthsAndElementTypes) {
  const XmlRpc::XmlRpcValue advanced = advancedNumerics();
  for (const std::string &key : {"stiffness", "damping"}) {
    for (const int size : {0, 5, 7}) {
      SCOPED_TRACE(key + "/" + std::to_string(size));
      XmlRpc::XmlRpcValue controller = canonicalProfile();
      controller[key] = values(size, 1.0);
      expectParseFailure(controller, advanced, nullptr, key);
    }
    XmlRpc::XmlRpcValue controller = canonicalProfile();
    controller[key] = 1.0;
    expectParseFailure(controller, advanced, nullptr, key);
    controller = canonicalProfile();
    controller[key][2] = true;
    expectParseFailure(controller, advanced, nullptr, key + "[2]");
    controller = canonicalProfile();
    controller[key][3] = "one";
    expectParseFailure(controller, advanced, nullptr, key + "[3]");
  }
}

TEST(ControllerProfile, RejectsNonfiniteAndNegativeGains) {
  const XmlRpc::XmlRpcValue advanced = advancedNumerics();
  for (const std::string &key : {"stiffness", "damping"}) {
    for (const double invalid :
         {std::numeric_limits<double>::quiet_NaN(),
          std::numeric_limits<double>::infinity(), -1.0}) {
      SCOPED_TRACE(key);
      XmlRpc::XmlRpcValue controller = canonicalProfile();
      controller[key][4] = invalid;
      expectParseFailure(controller, advanced, nullptr, key + "[4]");
    }
  }
}

TEST(ControllerProfile, RejectsInvalidNullspaceValuesAndTypes) {
  const XmlRpc::XmlRpcValue advanced = advancedNumerics();
  for (const std::string &key : {"stiffness", "damping"}) {
    for (const XmlRpc::XmlRpcValue &invalid :
         {XmlRpc::XmlRpcValue(true), XmlRpc::XmlRpcValue("bad"),
          XmlRpc::XmlRpcValue(-1.0),
          XmlRpc::XmlRpcValue(
              std::numeric_limits<double>::quiet_NaN()),
          XmlRpc::XmlRpcValue(std::numeric_limits<double>::infinity())}) {
      SCOPED_TRACE(key);
      XmlRpc::XmlRpcValue controller = canonicalProfile();
      controller["nullspace"][key] = invalid;
      expectParseFailure(controller, advanced, nullptr,
                         "nullspace." + key);
    }
  }
}

TEST(ControllerProfile, RejectsClassicalApparentInertiaAsDeadConfig) {
  const XmlRpc::XmlRpcValue controller =
      canonicalProfile("classical", "base", std::string(), true);
  expectParseFailure(controller, advancedNumerics(), nullptr,
                     "apparent_inertia");
}

TEST(ControllerProfile, RejectsInvalidSe3ApparentInertia) {
  const XmlRpc::XmlRpcValue advanced = advancedNumerics();
  for (const int size : {0, 5, 7}) {
    XmlRpc::XmlRpcValue controller = canonicalProfile("se3");
    controller["apparent_inertia"] = values(size, 1.0);
    expectParseFailure(controller, advanced, nullptr, "apparent_inertia");
  }
  XmlRpc::XmlRpcValue controller = canonicalProfile("se3");
  controller["apparent_inertia"] = true;
  expectParseFailure(controller, advanced, nullptr, "apparent_inertia");
  for (const XmlRpc::XmlRpcValue &invalid :
       {XmlRpc::XmlRpcValue(false), XmlRpc::XmlRpcValue("one"),
        XmlRpc::XmlRpcValue(0.0), XmlRpc::XmlRpcValue(-1.0),
        XmlRpc::XmlRpcValue(std::numeric_limits<double>::quiet_NaN()),
        XmlRpc::XmlRpcValue(std::numeric_limits<double>::infinity())}) {
    controller = canonicalProfile("se3");
    controller["apparent_inertia"] = six(1.0);
    controller["apparent_inertia"][2] = invalid;
    expectParseFailure(controller, advanced, nullptr,
                       "apparent_inertia[2]");
  }
  controller = canonicalProfile("se3");
  controller["apparent_inertia"] = six(1.0);
  controller["apparent_inertia"][5] = 9.0e-11;
  expectParseFailure(controller, advanced, nullptr, "apparent_inertia");
}

TEST(ControllerProfile, AcceptsSe3InertiaAtConditioningBoundary) {
  XmlRpc::XmlRpcValue controller = canonicalProfile("se3");
  controller["apparent_inertia"] = six(1.0);
  controller["apparent_inertia"][5] = 1.0e-10;
  control::ResolvedControllerConfiguration resolved;
  std::string detail;
  EXPECT_TRUE(control::parseControllerConfiguration(
      controller, advancedNumerics(), nullptr, &resolved, &detail))
      << detail;
}

TEST(ControllerProfile, RejectsEveryMissingAdvancedKey) {
  const XmlRpc::XmlRpcValue controller = canonicalProfile();
  for (const std::string &key :
       {"schema_version", "pseudoinverse_damping",
        "operational_space_damping", "jacobian_dot_cutoff_hz"}) {
    SCOPED_TRACE(key);
    expectParseFailure(controller, advancedNumerics(key), nullptr,
                       "advanced." + key);
  }
}

TEST(ControllerProfile, RejectsWrongAdvancedTypesAndValues) {
  const XmlRpc::XmlRpcValue controller = canonicalProfile();
  expectParseFailure(controller, XmlRpc::XmlRpcValue("bad"), nullptr,
                     "advanced");
  XmlRpc::XmlRpcValue advanced = advancedNumerics();
  advanced["schema_version"] = 1.0;
  expectParseFailure(controller, advanced, nullptr,
                     "advanced.schema_version");
  advanced = advancedNumerics();
  advanced["schema_version"] = 2;
  expectParseFailure(controller, advanced, nullptr,
                     "advanced.schema_version");
  for (const std::string &key :
       {"pseudoinverse_damping", "operational_space_damping",
        "jacobian_dot_cutoff_hz"}) {
    for (const XmlRpc::XmlRpcValue &invalid :
         {XmlRpc::XmlRpcValue(true), XmlRpc::XmlRpcValue("bad"),
          XmlRpc::XmlRpcValue(-1.0),
          XmlRpc::XmlRpcValue(
              std::numeric_limits<double>::quiet_NaN()),
          XmlRpc::XmlRpcValue(std::numeric_limits<double>::infinity())}) {
      SCOPED_TRACE(key);
      advanced = advancedNumerics();
      advanced[key] = invalid;
      expectParseFailure(controller, advanced, nullptr, "advanced." + key);
    }
  }
}

TEST(ControllerProfile, RejectsUnknownAdvancedKey) {
  XmlRpc::XmlRpcValue advanced = advancedNumerics();
  advanced["jacobian_cutoff_hz"] = 10.0;
  expectParseFailure(canonicalProfile(), advanced, nullptr,
                     "advanced.jacobian_cutoff_hz");
}

TEST(ControllerProfile, ExplicitScalarControlFrameWins) {
  const XmlRpc::XmlRpcValue controller = canonicalProfile();
  const XmlRpc::XmlRpcValue advanced = advancedNumerics();
  XmlRpc::XmlRpcValue overrides;
  overrides["control_frame"] = "tool";
  control::ResolvedControllerConfiguration resolved;
  std::string detail;

  ASSERT_TRUE(control::parseControllerConfiguration(
      controller, advanced, &overrides, &resolved, &detail))
      << detail;
  EXPECT_EQ(resolved.compliance_frame, control::ComplianceFrame::kTool);
  EXPECT_EQ(resolved.control_frame_source,
            control::ConfigSource::kExplicitScalar);

  const XmlRpc::XmlRpcValue tool_controller =
      canonicalProfile("classical", "tool");
  overrides["control_frame"] = "base";
  ASSERT_TRUE(control::parseControllerConfiguration(
      tool_controller, advanced, &overrides, &resolved, &detail))
      << detail;
  EXPECT_EQ(resolved.compliance_frame, control::ComplianceFrame::kBase);
  EXPECT_EQ(resolved.control_frame_source,
            control::ConfigSource::kExplicitScalar);
}

TEST(ControllerProfile, SharedOverrideRootLeavesSafetyToDedicatedResolver) {
  XmlRpc::XmlRpcValue overrides;
  overrides["control_frame"] = "tool";
  overrides["external_wrench_feedback"]["enabled"] = false;
  overrides["safety"]["max_position_error"] = 0.1;
  overrides["controller"]["command_timeout"] = 0.2;
  overrides["diagnostics"]["enabled"] = false;
  control::ResolvedControllerConfiguration resolved;
  std::string detail;
  ASSERT_TRUE(control::parseControllerConfiguration(
      canonicalProfile(), advancedNumerics(), &overrides, &resolved,
      &detail)) << detail;
  EXPECT_EQ(control::ComplianceFrame::kTool, resolved.compliance_frame);
  EXPECT_EQ(control::ConfigSource::kExplicitScalar,
            resolved.control_frame_source);
}

TEST(ControllerProfile, EmptyScalarFormsPreserveCanonicalProvenance) {
  const XmlRpc::XmlRpcValue controller = canonicalProfile("classical", "tool");
  const XmlRpc::XmlRpcValue advanced = advancedNumerics();
  const XmlRpc::XmlRpcValue invalid;
  const XmlRpc::XmlRpcValue empty = emptyStruct();
  XmlRpc::XmlRpcValue empty_string;
  empty_string["control_frame"] = "";

  const XmlRpc::XmlRpcValue *override_forms[] = {
      nullptr, &invalid, &empty, &empty_string};
  ASSERT_EQ(empty.getType(), XmlRpc::XmlRpcValue::TypeStruct);
  for (const XmlRpc::XmlRpcValue *overrides : override_forms) {
    control::ResolvedControllerConfiguration resolved;
    std::string detail;
    ASSERT_TRUE(control::parseControllerConfiguration(
        controller, advanced, overrides, &resolved, &detail))
        << detail;
    EXPECT_EQ(resolved.compliance_frame, control::ComplianceFrame::kTool);
    EXPECT_EQ(resolved.control_frame_source,
              control::ConfigSource::kCanonical);
  }
}

TEST(ControllerProfile, RejectsInvalidScalarOverrides) {
  const XmlRpc::XmlRpcValue controller = canonicalProfile();
  const XmlRpc::XmlRpcValue advanced = advancedNumerics();
  const XmlRpc::XmlRpcValue scalar_root(1);
  expectParseFailure(controller, advanced, &scalar_root, "overrides");
  for (const XmlRpc::XmlRpcValue &invalid :
       {XmlRpc::XmlRpcValue(true), XmlRpc::XmlRpcValue(1),
        XmlRpc::XmlRpcValue(1.0)}) {
    XmlRpc::XmlRpcValue overrides;
    overrides["control_frame"] = invalid;
    expectParseFailure(controller, advanced, &overrides,
                       "overrides.control_frame");
  }
  for (const std::string &frame : {"Base", "TOOL", "world", "se3"}) {
    XmlRpc::XmlRpcValue overrides;
    overrides["control_frame"] = frame;
    expectParseFailure(controller, advanced, &overrides,
                       "overrides.control_frame");
  }
  XmlRpc::XmlRpcValue overrides;
  overrides["frame"] = "tool";
  expectParseFailure(controller, advanced, &overrides, "overrides.frame");
}

TEST(ControllerProfile, RejectsNullOutputWithoutTouchingDetailContract) {
  std::string detail;
  EXPECT_FALSE(control::parseControllerConfiguration(
      canonicalProfile(), advancedNumerics(), nullptr, nullptr, &detail));
  EXPECT_NE(detail.find("output"), std::string::npos);
}

#ifdef SPACE_ASSEMBLY_CONTROL_STANDALONE_TEST
TEST(ControllerProfileLoad, ReadsAllNamespaceRoots) {
  XmlRpc::XmlRpcValue overrides;
  overrides["control_frame"] = "tool";
  const ros::NodeHandle controller_nh("/profiles/nominal",
                                      canonicalProfile());
  const ros::NodeHandle advanced_nh("/advanced/controller_numerics",
                                    advancedNumerics());
  const ros::NodeHandle override_nh("/controller/overrides", overrides);
  control::ResolvedControllerConfiguration resolved;
  std::string detail;

  ASSERT_TRUE(control::loadControllerConfiguration(
      controller_nh, advanced_nh, override_nh, &resolved, &detail))
      << detail;
  EXPECT_EQ(resolved.profile_name, "nominal");
  EXPECT_EQ(resolved.compliance_frame, control::ComplianceFrame::kTool);
  EXPECT_EQ(resolved.control_frame_source,
            control::ConfigSource::kExplicitScalar);
}

TEST(ControllerProfileLoad, MissingOverrideNamespaceIsEmpty) {
  const ros::NodeHandle controller_nh("/profiles/nominal",
                                      canonicalProfile("classical", "tool"));
  const ros::NodeHandle advanced_nh("/advanced/controller_numerics",
                                    advancedNumerics());
  const ros::NodeHandle missing_override_nh("/controller/overrides");
  control::ResolvedControllerConfiguration resolved;
  std::string detail;

  ASSERT_TRUE(control::loadControllerConfiguration(
      controller_nh, advanced_nh, missing_override_nh, &resolved, &detail))
      << detail;
  EXPECT_EQ(resolved.compliance_frame, control::ComplianceFrame::kTool);
  EXPECT_EQ(resolved.control_frame_source, control::ConfigSource::kCanonical);
}

TEST(ControllerProfileLoad, MissingRequiredRootsHaveBothNamespacesAndNoOutput) {
  const ros::NodeHandle missing_controller_nh("/profiles/missing");
  const ros::NodeHandle controller_nh("/profiles/nominal",
                                      canonicalProfile());
  const ros::NodeHandle missing_advanced_nh("/advanced/missing");
  const ros::NodeHandle advanced_nh("/advanced/controller_numerics",
                                    advancedNumerics());
  const ros::NodeHandle override_nh("/controller/overrides");

  auto expect_failure = [&](const ros::NodeHandle &controller,
                            const ros::NodeHandle &advanced,
                            const std::string &controller_namespace,
                            const std::string &advanced_namespace,
                            const std::string &offending_key) {
    control::ResolvedControllerConfiguration resolved;
    resolved.schema_version = 77;
    resolved.profile_name = "sentinel";
    std::string detail;
    EXPECT_FALSE(control::loadControllerConfiguration(
        controller, advanced, override_nh, &resolved, &detail));
    EXPECT_NE(detail.find(controller_namespace), std::string::npos) << detail;
    EXPECT_NE(detail.find(advanced_namespace), std::string::npos) << detail;
    EXPECT_NE(detail.find(offending_key), std::string::npos) << detail;
    EXPECT_EQ(resolved.schema_version, 77);
    EXPECT_EQ(resolved.profile_name, "sentinel");
  };

  expect_failure(missing_controller_nh, advanced_nh, "/profiles/missing",
                 "/advanced/controller_numerics", "controller");
  expect_failure(controller_nh, missing_advanced_nh, "/profiles/nominal",
                 "/advanced/missing", "advanced");
}

TEST(ControllerProfileLoad, ParseDetailIsPrefixedWithBothNamespaces) {
  XmlRpc::XmlRpcValue controller = canonicalProfile();
  controller["stifness"] = six(1.0);
  const ros::NodeHandle controller_nh("/profiles/invalid", controller);
  const ros::NodeHandle advanced_nh("/advanced/controller_numerics",
                                    advancedNumerics());
  const ros::NodeHandle override_nh("/controller/overrides");
  control::ResolvedControllerConfiguration resolved;
  resolved.profile_name = "sentinel";
  std::string detail;

  EXPECT_FALSE(control::loadControllerConfiguration(
      controller_nh, advanced_nh, override_nh, &resolved, &detail));
  EXPECT_NE(detail.find("/profiles/invalid"), std::string::npos) << detail;
  EXPECT_NE(detail.find("/advanced/controller_numerics"), std::string::npos)
      << detail;
  EXPECT_NE(detail.find("stifness"), std::string::npos) << detail;
  EXPECT_EQ(resolved.profile_name, "sentinel");
}
#endif

TEST(ImpedanceAlgorithmFactory, ReturnsExactlyRequestedConcreteType) {
  control::AlgorithmProfile profile;
  std::string detail;

  profile.controller_type = control::ControllerType::kClassicalImpedance;
  const auto classical = control::makeImpedanceAlgorithm(profile, &detail);
  ASSERT_NE(classical, nullptr) << detail;
  EXPECT_EQ(classical->type(), control::ControllerType::kClassicalImpedance);
  EXPECT_NE(dynamic_cast<control::ClassicalImpedanceAlgorithm *>(
                classical.get()),
            nullptr);
  EXPECT_EQ(dynamic_cast<control::Se3ImpedanceAlgorithm *>(classical.get()),
            nullptr);

  profile.controller_type = control::ControllerType::kSe3Impedance;
  const auto se3 = control::makeImpedanceAlgorithm(profile, &detail);
  ASSERT_NE(se3, nullptr) << detail;
  EXPECT_EQ(se3->type(), control::ControllerType::kSe3Impedance);
  EXPECT_NE(dynamic_cast<control::Se3ImpedanceAlgorithm *>(se3.get()),
            nullptr);
  EXPECT_EQ(dynamic_cast<control::ClassicalImpedanceAlgorithm *>(se3.get()),
            nullptr);
}

TEST(ImpedanceAlgorithmFactory, InvalidEnumNeverFallsBack) {
  control::AlgorithmProfile profile;
  profile.controller_type = static_cast<control::ControllerType>(255);
  std::string detail;
  EXPECT_EQ(control::makeImpedanceAlgorithm(profile, &detail), nullptr);
  EXPECT_NE(detail.find("controller_type"), std::string::npos) << detail;
}

TEST(ImpedanceAlgorithmFactory, RejectsInvalidNominalMatrices) {
  auto expect_invalid = [](const control::AlgorithmProfile &profile,
                           const std::string &key) {
    std::string detail;
    EXPECT_EQ(control::makeImpedanceAlgorithm(profile, &detail), nullptr);
    EXPECT_NE(detail.find(key), std::string::npos) << detail;
  };
  control::AlgorithmProfile profile;
  profile.nominal_stiffness(0, 0) =
      std::numeric_limits<double>::quiet_NaN();
  expect_invalid(profile, "nominal_stiffness");
  profile = {};
  profile.nominal_stiffness(0, 1) = 0.1;
  expect_invalid(profile, "nominal_stiffness");
  profile = {};
  profile.nominal_stiffness(0, 0) = -1.0;
  expect_invalid(profile, "nominal_stiffness");
  profile = {};
  profile.nominal_stiffness(0, 0) = -1.0e-14;
  expect_invalid(profile, "nominal_stiffness");
  profile = {};
  profile.nominal_damping(0, 0) =
      std::numeric_limits<double>::infinity();
  expect_invalid(profile, "nominal_damping");
  profile = {};
  profile.nominal_damping(1, 2) = 0.1;
  expect_invalid(profile, "nominal_damping");
  profile = {};
  profile.nominal_damping(5, 5) = -1.0;
  expect_invalid(profile, "nominal_damping");

  profile = {};
  profile.nominal_stiffness.setZero();
  profile.nominal_damping.setZero();
  std::string detail;
  EXPECT_NE(control::makeImpedanceAlgorithm(profile, &detail), nullptr)
      << detail;
}

TEST(ImpedanceAlgorithmFactory, ValidatesEverySelectedClassicalScalar) {
  auto expect_invalid = [](const control::AlgorithmProfile &profile,
                           const std::string &key) {
    std::string detail;
    EXPECT_EQ(control::makeImpedanceAlgorithm(profile, &detail), nullptr);
    EXPECT_NE(detail.find(key), std::string::npos) << detail;
  };
  control::AlgorithmProfile profile;
  profile.nullspace.stiffness = -1.0;
  expect_invalid(profile, "nullspace.stiffness");
  profile = {};
  profile.nullspace.damping =
      std::numeric_limits<double>::quiet_NaN();
  expect_invalid(profile, "nullspace.damping");
  profile = {};
  profile.classical_config.pseudoinverse_damping = -1.0;
  expect_invalid(profile, "pseudoinverse_damping");
  profile = {};
  profile.classical_config.jacobian_dot_cutoff_hz =
      std::numeric_limits<double>::infinity();
  expect_invalid(profile, "jacobian_dot_cutoff_hz");
}

TEST(ImpedanceAlgorithmFactory, CopiesTopLevelNullspaceIntoClassicalConfig) {
  control::AlgorithmProfile profile;
  profile.nullspace = {};
  profile.classical_config.nullspace.stiffness = -1.0;
  std::string detail;
  EXPECT_NE(control::makeImpedanceAlgorithm(profile, &detail), nullptr)
      << detail;
}

TEST(ImpedanceAlgorithmFactory, ValidatesEverySelectedSe3Scalar) {
  auto expect_invalid = [](const control::AlgorithmProfile &profile,
                           const std::string &key) {
    std::string detail;
    EXPECT_EQ(control::makeImpedanceAlgorithm(profile, &detail), nullptr);
    EXPECT_NE(detail.find(key), std::string::npos) << detail;
  };
  control::AlgorithmProfile profile;
  profile.controller_type = control::ControllerType::kSe3Impedance;
  profile.nullspace.stiffness =
      std::numeric_limits<double>::infinity();
  expect_invalid(profile, "nullspace.stiffness");
  profile = {};
  profile.controller_type = control::ControllerType::kSe3Impedance;
  profile.nullspace.damping = -1.0;
  expect_invalid(profile, "nullspace.damping");
  profile = {};
  profile.controller_type = control::ControllerType::kSe3Impedance;
  profile.se3_config.pseudoinverse_damping = -1.0;
  expect_invalid(profile, "pseudoinverse_damping");
  profile = {};
  profile.controller_type = control::ControllerType::kSe3Impedance;
  profile.se3_config.operational_space_damping =
      std::numeric_limits<double>::quiet_NaN();
  expect_invalid(profile, "operational_space_damping");
  profile = {};
  profile.controller_type = control::ControllerType::kSe3Impedance;
  profile.se3_config.jacobian_dot_cutoff_hz = -1.0;
  expect_invalid(profile, "jacobian_dot_cutoff_hz");
}

TEST(ImpedanceAlgorithmFactory, CopiesTopLevelInertiaAndNullspaceIntoSe3Config) {
  control::AlgorithmProfile profile;
  profile.controller_type = control::ControllerType::kSe3Impedance;
  profile.native_apparent_inertia.setIdentity();
  profile.nullspace = {};
  profile.se3_config.native_apparent_inertia(0, 0) = -1.0;
  profile.se3_config.nullspace.damping = -1.0;
  std::string detail;
  EXPECT_NE(control::makeImpedanceAlgorithm(profile, &detail), nullptr)
      << detail;
}

TEST(ImpedanceAlgorithmFactory, RejectsInvalidSe3InertiaBeforeConstruction) {
  auto expect_invalid = [](const control::AlgorithmProfile &profile) {
    std::string detail;
    EXPECT_EQ(control::makeImpedanceAlgorithm(profile, &detail), nullptr);
    EXPECT_NE(detail.find("native_apparent_inertia"), std::string::npos)
        << detail;
  };
  control::AlgorithmProfile profile;
  profile.controller_type = control::ControllerType::kSe3Impedance;
  profile.native_apparent_inertia(0, 0) =
      std::numeric_limits<double>::infinity();
  expect_invalid(profile);
  profile = {};
  profile.controller_type = control::ControllerType::kSe3Impedance;
  profile.native_apparent_inertia(0, 1) = 0.1;
  expect_invalid(profile);
  profile = {};
  profile.controller_type = control::ControllerType::kSe3Impedance;
  profile.native_apparent_inertia(0, 0) = -1.0;
  expect_invalid(profile);
  profile = {};
  profile.controller_type = control::ControllerType::kSe3Impedance;
  profile.native_apparent_inertia(5, 5) = 9.0e-11;
  expect_invalid(profile);
}

TEST(ImpedanceAlgorithmFactory,
     RejectsCoupledSe3InertiaWithIllConditionedEigenSpectrum) {
  control::AlgorithmProfile profile;
  profile.controller_type = control::ControllerType::kSe3Impedance;
  constexpr double minimum_eigenvalue = 8.0e-11;
  constexpr double diagonal = 0.5 * (1.0 + minimum_eigenvalue);
  constexpr double coupling = 0.5 * (1.0 - minimum_eigenvalue);
  profile.native_apparent_inertia.setIdentity();
  profile.native_apparent_inertia(0, 0) = diagonal;
  profile.native_apparent_inertia(0, 1) = coupling;
  profile.native_apparent_inertia(1, 0) = coupling;
  profile.native_apparent_inertia(1, 1) = diagonal;

  const Eigen::SelfAdjointEigenSolver<control::math::Matrix6d> solver(
      profile.native_apparent_inertia, Eigen::EigenvaluesOnly);
  ASSERT_EQ(solver.info(), Eigen::Success);
  ASSERT_GT(solver.eigenvalues().minCoeff(), 0.0);
  ASSERT_LT(solver.eigenvalues().minCoeff() /
                solver.eigenvalues().maxCoeff(),
            1.0e-10);

  std::string detail;
  EXPECT_EQ(control::makeImpedanceAlgorithm(profile, &detail), nullptr);
  EXPECT_NE(detail.find("native_apparent_inertia"), std::string::npos)
      << detail;
}

TEST(ImpedanceAlgorithmFactory,
     AcceptsCoupledSe3InertiaAboveEigenConditioningBoundary) {
  control::AlgorithmProfile profile;
  profile.controller_type = control::ControllerType::kSe3Impedance;
  constexpr double minimum_diagonal = 1.01e-10;
  constexpr double coupling = 1.0e-11;
  profile.native_apparent_inertia.setIdentity();
  profile.native_apparent_inertia(0, 0) = minimum_diagonal;
  profile.native_apparent_inertia(0, 1) = coupling;
  profile.native_apparent_inertia(1, 0) = coupling;

  const Eigen::SelfAdjointEigenSolver<control::math::Matrix6d> solver(
      profile.native_apparent_inertia, Eigen::EigenvaluesOnly);
  ASSERT_EQ(solver.info(), Eigen::Success);
  ASSERT_GT(solver.eigenvalues().minCoeff(), 0.0);
  ASSERT_GE(solver.eigenvalues().minCoeff() /
                solver.eigenvalues().maxCoeff(),
            1.0e-10);

  std::string detail;
  EXPECT_NE(control::makeImpedanceAlgorithm(profile, &detail), nullptr)
      << detail;
  EXPECT_TRUE(detail.empty());
}

TEST(ImpedanceAlgorithmFactory, ValidatesOnlyRequestedConcreteScalarConfig) {
  control::AlgorithmProfile profile;
  profile.controller_type = control::ControllerType::kClassicalImpedance;
  profile.se3_config.operational_space_damping = -1.0;
  std::string detail;
  EXPECT_NE(control::makeImpedanceAlgorithm(profile, &detail), nullptr)
      << detail;

  profile = {};
  profile.controller_type = control::ControllerType::kSe3Impedance;
  profile.classical_config.pseudoinverse_damping = -1.0;
  EXPECT_NE(control::makeImpedanceAlgorithm(profile, &detail), nullptr)
      << detail;
}

} // namespace
