#include <space_assembly_control/controller_runtime.h>
#include <space_assembly_common/interface_names.h>
#include <space_assembly_common/robot_profile.h>

#include <gtest/gtest.h>

#include <type_traits>
#include <utility>

namespace control = space_assembly_control;

template <typename T, typename = void>
struct HasAmbiguousExternalWrench : std::false_type {};

template <typename T>
struct HasAmbiguousExternalWrench<
    T, std::void_t<decltype(std::declval<T &>().external_wrench)>>
    : std::true_type {};

template <typename T, typename = void>
struct HasRuntimeControllerSwitch : std::false_type {};

template <typename T>
struct HasRuntimeControllerSwitch<
    T, std::void_t<decltype(std::declval<T &>().setControllerType(
           control::ControllerType::kClassicalImpedance))>> : std::true_type {};

template <typename T, typename = void>
struct HasRuntimeFrameSwitch : std::false_type {};

template <typename T>
struct HasRuntimeFrameSwitch<
    T, std::void_t<decltype(std::declval<T &>().setComplianceFrame(
           control::ComplianceFrame::kBase))>> : std::true_type {};

using SelectionReturn = decltype(
    std::declval<control::ControllerRuntime &>().selectReferenceAtSteadyTime(
        std::declval<const control::TrajectorySteadyClock::time_point &>(),
        std::declval<const control::math::ModelData &>()));

static_assert(
    std::is_same<SelectionReturn, control::ReferenceSelectionResult>::value,
    "runtime selection must expose explicit lifecycle result");
static_assert(
    !HasAmbiguousExternalWrench<control::ControllerRuntime::DesiredState>::value,
    "runtime desired state must not expose ambiguous external_wrench data");
static_assert(!HasRuntimeControllerSwitch<control::ControllerRuntime>::value,
              "runtime controller switching API is forbidden");
static_assert(!HasRuntimeFrameSwitch<control::ControllerRuntime>::value,
              "runtime compliance-frame switching API is forbidden");

using RuntimeInitReturn = decltype(
    std::declval<control::ControllerRuntime &>().init(
        std::declval<ros::NodeHandle &>(),
        std::declval<ros::NodeHandle &>(),
        std::declval<const space_assembly_common::RobotKinematicsProfile &>(),
        std::declval<const space_assembly_common::InterfaceNames &>(),
        std::declval<const control::ControllerIdentity &>(),
        std::declval<const control::ResolvedControllerRuntimeConfiguration
                         &>()));
static_assert(std::is_same<RuntimeInitReturn, bool>::value,
              "runtime init must receive separate config/public handles, the "
              "immutable robot profile/interface map, fixed identity, and a "
              "strictly resolved runtime configuration");

TEST(ControllerRuntimeApi, DesiredStateNamesFeedforwardCommandAndItsFrame) {
  control::ControllerRuntime::DesiredState desired;
  desired.feedforward_wrench_desired_tool << 1.0, -2.0, 3.0, -4.0, 5.0,
      -6.0;

  EXPECT_EQ(desired.feedforward_wrench_desired_tool[0], 1.0);
  EXPECT_EQ(desired.feedforward_wrench_desired_tool[5], -6.0);
}

TEST(ControllerRuntimeApi, IdentityCarriesOnlyFixedStartupSelection) {
  control::ControllerIdentity identity;
  identity.controller_type = control::ControllerType::kSe3Impedance;
  identity.compliance_frame = control::ComplianceFrame::kTool;
  identity.control_frame_source = control::ConfigSource::kExplicitScalar;
  identity.controller_profile_name = "se3_default";

  EXPECT_EQ(identity.controller_type,
            control::ControllerType::kSe3Impedance);
  EXPECT_EQ(identity.compliance_frame, control::ComplianceFrame::kTool);
  EXPECT_EQ(identity.control_frame_source,
            control::ConfigSource::kExplicitScalar);
  EXPECT_EQ(identity.controller_profile_name, "se3_default");
}

TEST(ControllerRuntimeApi, ExposesCancelAndExplicitHoldOperations) {
  control::ControllerRuntime runtime;

  EXPECT_TRUE(runtime.trajectoryTopic().empty());
  EXPECT_TRUE(runtime.statusTopic().empty());
  EXPECT_TRUE(runtime.cancelTopic().empty());
  EXPECT_FALSE(runtime.clearActiveReference());

  control::math::ModelData model;
  model.q = control::math::Vector7d::Constant(0.25);
  runtime.captureHoldTarget(model);
  EXPECT_TRUE(runtime.computeHoldTorque(model).isZero());
}
