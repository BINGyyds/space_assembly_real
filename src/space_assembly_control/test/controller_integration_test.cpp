#include <limits>

#include <gtest/gtest.h>

#include <space_assembly_control/controller_core.h>

namespace control = space_assembly_control;

namespace {

control::TorqueSafetyLimits testLimits() {
  control::TorqueSafetyLimits limits;
  limits.absolute = control::math::Vector7d::Constant(10.0);
  limits.rate = control::math::Vector7d::Constant(1000.0);
  limits.max_period = 0.005;
  limits.rate_period_cap = 0.002;
  return limits;
}

} // namespace

TEST(ControllerIntegration, StartHoldTrackAndCancelUseOneFiniteOutput) {
  control::ControllerCore core(testLimits());
  ASSERT_TRUE(core.restart(control::math::Vector7d::Zero()));

  auto decision = core.decide(control::ReferenceEvent::kNone,
                              control::ControllerFaultCode::kNone, true,
                              0.001);
  control::math::Vector7d candidate =
      control::math::Vector7d::Constant(0.1);
  auto output = core.finalizeCommand(core.apply(decision, &candidate, 0.001));
  ASSERT_TRUE(output.write_command);
  EXPECT_TRUE(output.command.allFinite());
  EXPECT_EQ(output.state, control::ControllerState::kHold);

  decision = core.decide(control::ReferenceEvent::kFreshTrajectory,
                         control::ControllerFaultCode::kNone, true, 0.001);
  candidate = control::math::Vector7d::Constant(0.2);
  output = core.finalizeCommand(core.apply(decision, &candidate, 0.001));
  ASSERT_TRUE(output.write_command);
  EXPECT_TRUE(output.command.allFinite());
  EXPECT_EQ(output.state, control::ControllerState::kTracking);

  decision = core.decide(control::ReferenceEvent::kCancelled,
                         control::ControllerFaultCode::kNone, true, 0.001);
  candidate.setZero();
  output = core.finalizeCommand(core.apply(decision, &candidate, 0.001));
  ASSERT_TRUE(output.write_command);
  EXPECT_TRUE(output.command.allFinite());
  EXPECT_EQ(output.state, control::ControllerState::kHold);
  EXPECT_TRUE(output.clear_active_reference);
}

TEST(ControllerIntegration, HealthFaultCodesRemainDistinctHardFaults) {
  const control::ControllerFaultCode health_faults[] = {
      control::ControllerFaultCode::kInvalidModel,
      control::ControllerFaultCode::kRobotError,
      control::ControllerFaultCode::kLowCommandSuccessRate};
  for (const auto fault : health_faults) {
    control::ControllerCore core(testLimits());
    ASSERT_TRUE(core.restart(control::math::Vector7d::Zero()));
    const auto decision = core.latchHardFault(fault);
    const auto output =
        core.finalizeCommand(core.apply(decision, nullptr, 0.001));
    EXPECT_EQ(output.state, control::ControllerState::kHardFault);
    EXPECT_EQ(output.fault, fault);
    EXPECT_TRUE(output.stop_requested);
    ASSERT_TRUE(output.write_command);
    EXPECT_TRUE(output.command.allFinite());
  }
}

TEST(ControllerIntegration, AlgorithmFailureUsesFiniteFaultHoldCommand) {
  control::ControllerCore core(testLimits());
  ASSERT_TRUE(core.restart(control::math::Vector7d::Zero()));
  core.decide(control::ReferenceEvent::kFreshTrajectory,
              control::ControllerFaultCode::kNone, true, 0.001);
  const auto decision = core.latchAlgorithmFailure(true);
  const control::math::Vector7d hold =
      control::math::Vector7d::Constant(0.05);
  const auto output =
      core.finalizeCommand(core.apply(decision, &hold, 0.001));
  EXPECT_EQ(output.state, control::ControllerState::kFaultHold);
  EXPECT_EQ(output.fault, control::ControllerFaultCode::kAlgorithmFailure);
  EXPECT_TRUE(output.write_command);
  EXPECT_TRUE(output.command.allFinite());
}

TEST(ControllerIntegration, InvalidFinalCommandLatchesHardFaultWithoutWrite) {
  control::ControllerCore core(testLimits());
  ASSERT_TRUE(core.restart(control::math::Vector7d::Zero()));
  control::ControllerCoreOutput invalid;
  invalid.write_command = true;
  invalid.command[0] = std::numeric_limits<double>::quiet_NaN();

  const auto output = core.finalizeCommand(invalid);
  EXPECT_EQ(output.state, control::ControllerState::kHardFault);
  EXPECT_EQ(output.fault,
            control::ControllerFaultCode::kTorqueSafetyFailure);
  EXPECT_TRUE(output.stop_requested);
  EXPECT_FALSE(output.write_command);
  EXPECT_TRUE(output.command.isZero());
}

TEST(ControllerIntegration, SaturationFaultReappliesOneFiniteHoldCommand) {
  auto limits = testLimits();
  limits.absolute = control::math::Vector7d::Constant(1.0);
  control::ControllerCore core(limits);
  ASSERT_TRUE(core.restart(control::math::Vector7d::Zero()));
  const control::math::Vector7d candidate =
      control::math::Vector7d::Constant(2.0);

  control::ControllerCoreOutput output;
  for (int cycle = 0; cycle < 20; ++cycle) {
    const auto decision = core.decide(control::ReferenceEvent::kNone,
                                      control::ControllerFaultCode::kNone,
                                      true, 0.005);
    output = core.finalizeCommand(core.apply(decision, &candidate, 0.005));
  }
  EXPECT_EQ(output.state, control::ControllerState::kFaultHold);
  EXPECT_EQ(output.fault,
            control::ControllerFaultCode::kPersistentSaturation);
  EXPECT_FALSE(output.write_command);
  EXPECT_TRUE(output.reapply_hold_candidate);

  const control::math::Vector7d hold = control::math::Vector7d::Zero();
  output = core.finalizeCommand(core.applyFaultHoldCandidate(hold, 0.005));
  EXPECT_TRUE(output.write_command);
  EXPECT_TRUE(output.command.allFinite());
  EXPECT_EQ(output.state, control::ControllerState::kFaultHold);
}

TEST(ControllerIntegration, TenThousandCoreCyclesDoNotAllocateEigenHeap) {
  control::ControllerCore core(testLimits());
  const control::math::Vector7d candidate = control::math::Vector7d::Zero();
  ASSERT_TRUE(core.restart(candidate));
  control::ControllerCoreOutput output;
  bool all_cycles_writable_and_finite = true;

  Eigen::internal::set_is_malloc_allowed(false);
  for (int cycle = 0; cycle < 10000; ++cycle) {
    const auto decision = core.decide(control::ReferenceEvent::kNone,
                                      control::ControllerFaultCode::kNone,
                                      true, 0.001);
    output = core.finalizeCommand(core.apply(decision, &candidate, 0.001));
    all_cycles_writable_and_finite =
        output.write_command && output.command.allFinite() &&
        all_cycles_writable_and_finite;
  }
  Eigen::internal::set_is_malloc_allowed(true);

  EXPECT_TRUE(all_cycles_writable_and_finite);
  EXPECT_EQ(output.state, control::ControllerState::kHold);
}
