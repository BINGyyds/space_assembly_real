#include <space_assembly_control/controller_runtime.h>

#include <gtest/gtest.h>

#include <type_traits>
#include <utility>

namespace control = space_assembly_control;

using SelectionReturn = decltype(
    std::declval<control::ControllerRuntime &>().selectReferenceAtSteadyTime(
        std::declval<const control::TrajectorySteadyClock::time_point &>(),
        std::declval<const control::math::ModelData &>()));

static_assert(
    std::is_same<SelectionReturn, control::ReferenceSelectionResult>::value,
    "runtime selection must expose explicit lifecycle result");

TEST(ControllerRuntimeApi, ExposesCancelAndExplicitHoldOperations) {
  control::ControllerRuntime runtime;

  EXPECT_EQ(runtime.cancelTopic(), "/space_assembly/control/cancel");
  EXPECT_FALSE(runtime.clearActiveReference());

  control::math::ModelData model;
  model.q = control::math::Vector7d::Constant(0.25);
  runtime.captureHoldTarget(model);
  EXPECT_TRUE(runtime.computeHoldTorque(model).isZero());
}

