#include <space_assembly_control/controller_runtime.h>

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

TEST(ControllerRuntimeApi, DesiredStateNamesFeedforwardCommandAndItsFrame) {
  control::ControllerRuntime::DesiredState desired;
  desired.feedforward_wrench_desired_tool << 1.0, -2.0, 3.0, -4.0, 5.0,
      -6.0;

  EXPECT_EQ(desired.feedforward_wrench_desired_tool[0], 1.0);
  EXPECT_EQ(desired.feedforward_wrench_desired_tool[5], -6.0);
}

TEST(ControllerRuntimeApi, ExposesCancelAndExplicitHoldOperations) {
  control::ControllerRuntime runtime;

  EXPECT_EQ(runtime.cancelTopic(), "/space_assembly/control/cancel");
  EXPECT_FALSE(runtime.clearActiveReference());

  control::math::ModelData model;
  model.q = control::math::Vector7d::Constant(0.25);
  runtime.captureHoldTarget(model);
  EXPECT_TRUE(runtime.computeHoldTorque(model).isZero());
}
