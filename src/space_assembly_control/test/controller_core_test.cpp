#include <space_assembly_control/controller_core.h>

#include <gtest/gtest.h>

#include <limits>

namespace control = space_assembly_control;

namespace {

control::TorqueSafetyLimits testLimits() {
  control::TorqueSafetyLimits limits;
  limits.absolute =
      (control::math::Vector7d() << 60.0, 60.0, 60.0, 60.0, 10.0, 10.0,
       10.0)
          .finished();
  limits.rate = control::math::Vector7d::Constant(800.0);
  limits.max_period = 0.005;
  limits.rate_period_cap = 0.002;
  return limits;
}

} // namespace

TEST(ControllerCore, RestartInitializesHoldAndTrustedHandoff) {
  control::ControllerCore core(testLimits());
  ASSERT_TRUE(core.restart(control::math::Vector7d::Zero()));
  const auto decision = core.decide(control::ReferenceEvent::kNone,
                                    control::ControllerFaultCode::kNone, true,
                                    0.001);
  const control::math::Vector7d hold =
      control::math::Vector7d::Constant(0.2);
  const auto output = core.apply(decision, &hold, 0.001);
  EXPECT_TRUE(output.write_command);
  EXPECT_TRUE(output.command.isApprox(hold));
  EXPECT_EQ(output.state, control::ControllerState::kHold);
  EXPECT_EQ(output.fault, control::ControllerFaultCode::kNone);
  EXPECT_FALSE(output.stop_requested);
}

TEST(ControllerCore, FreshTrajectoryRequestsOnlyTrackingCandidateAndReset) {
  control::ControllerCore core(testLimits());
  ASSERT_TRUE(core.restart(control::math::Vector7d::Zero()));
  const auto decision = core.decide(
      control::ReferenceEvent::kFreshTrajectory,
      control::ControllerFaultCode::kNone, true, 0.001);
  EXPECT_EQ(decision.state, control::ControllerState::kTracking);
  EXPECT_EQ(decision.candidate, control::ControllerCandidate::kTracking);
  EXPECT_TRUE(decision.reset_algorithm);
  EXPECT_FALSE(decision.capture_hold_target);
}

TEST(ControllerCore, HealthyAlgorithmFailureCapturesFaultHoldImmediately) {
  control::ControllerCore core(testLimits());
  ASSERT_TRUE(core.restart(control::math::Vector7d::Zero()));
  core.decide(control::ReferenceEvent::kFreshTrajectory,
              control::ControllerFaultCode::kNone, true, 0.001);
  const auto fallback = core.latchAlgorithmFailure(true);
  EXPECT_EQ(fallback.state, control::ControllerState::kFaultHold);
  EXPECT_EQ(fallback.fault, control::ControllerFaultCode::kAlgorithmFailure);
  EXPECT_EQ(fallback.candidate, control::ControllerCandidate::kHold);
  EXPECT_TRUE(fallback.capture_hold_target);
  EXPECT_TRUE(fallback.clear_active_reference);

  const control::math::Vector7d hold = control::math::Vector7d::Zero();
  const auto output = core.apply(fallback, &hold, 0.001);
  EXPECT_TRUE(output.write_command);
  EXPECT_EQ(output.state, control::ControllerState::kFaultHold);
}

TEST(ControllerCore, UnhealthyAlgorithmFailureEscalatesToHardFault) {
  control::ControllerCore core(testLimits());
  ASSERT_TRUE(core.restart(control::math::Vector7d::Constant(1.0)));
  const auto fallback = core.latchAlgorithmFailure(false);
  const auto output = core.apply(fallback, nullptr, 0.001);
  EXPECT_EQ(output.state, control::ControllerState::kHardFault);
  EXPECT_EQ(output.fault, control::ControllerFaultCode::kInvalidModel);
  EXPECT_TRUE(output.stop_requested);
  EXPECT_TRUE(output.write_command);
  EXPECT_TRUE(output.command.isApprox(control::math::Vector7d::Zero()));
}

TEST(ControllerCore, HardFaultDoesNotReadModelCandidate) {
  control::ControllerCore core(testLimits());
  ASSERT_TRUE(core.restart(control::math::Vector7d::Constant(1.0)));
  const auto decision = core.decide(control::ReferenceEvent::kNone,
                                    control::ControllerFaultCode::kNone, false,
                                    0.001);
  const auto output = core.apply(decision, nullptr, 0.001);
  EXPECT_EQ(decision.candidate,
            control::ControllerCandidate::kEmergencyZero);
  EXPECT_TRUE(output.write_command);
  EXPECT_TRUE(output.command.isApprox(control::math::Vector7d::Zero()));
  EXPECT_TRUE(output.stop_requested);
}

TEST(ControllerCore, InvalidHandoffHardFaultDoesNotWriteUntrustedCommand) {
  control::ControllerCore core(testLimits());
  control::math::Vector7d invalid_handoff = control::math::Vector7d::Zero();
  invalid_handoff[0] = 1000.0;
  EXPECT_FALSE(core.restart(invalid_handoff));
  const auto decision = core.decide(control::ReferenceEvent::kNone,
                                    control::ControllerFaultCode::kNone, true,
                                    0.001);
  const auto output = core.apply(decision, nullptr, 0.001);
  EXPECT_EQ(output.state, control::ControllerState::kHardFault);
  EXPECT_EQ(output.fault, control::ControllerFaultCode::kInvalidHandoff);
  EXPECT_FALSE(output.write_command);
  EXPECT_TRUE(output.stop_requested);
}

TEST(ControllerCore, NormalGuardFailureUsesEmergencyZeroInSameCycle) {
  control::ControllerCore core(testLimits());
  ASSERT_TRUE(core.restart(control::math::Vector7d::Constant(1.0)));
  const auto decision = core.decide(control::ReferenceEvent::kNone,
                                    control::ControllerFaultCode::kNone, true,
                                    0.001);
  control::math::Vector7d invalid = control::math::Vector7d::Zero();
  invalid[0] = std::numeric_limits<double>::quiet_NaN();
  const auto output = core.apply(decision, &invalid, 0.001);
  EXPECT_EQ(output.state, control::ControllerState::kHardFault);
  EXPECT_EQ(output.fault,
            control::ControllerFaultCode::kTorqueSafetyFailure);
  EXPECT_TRUE(output.write_command);
  EXPECT_TRUE(output.command.isApprox(control::math::Vector7d::Zero()));
  EXPECT_TRUE(output.stop_requested);
}

TEST(ControllerCore, ReferenceFaultUsesHealthyHoldCandidate) {
  control::ControllerCore core(testLimits());
  ASSERT_TRUE(core.restart(control::math::Vector7d::Zero()));
  core.decide(control::ReferenceEvent::kFreshTrajectory,
              control::ControllerFaultCode::kNone, true, 0.001);
  const auto decision = core.decide(
      control::ReferenceEvent::kReferenceFault,
      control::ControllerFaultCode::kInvalidReference, true, 0.001);
  EXPECT_EQ(decision.state, control::ControllerState::kFaultHold);
  EXPECT_EQ(decision.candidate, control::ControllerCandidate::kHold);
  EXPECT_TRUE(decision.capture_hold_target);
  EXPECT_TRUE(decision.clear_active_reference);
}

TEST(ControllerCore, AbsoluteSaturationForOneHundredMillisecondsFaults) {
  auto limits = testLimits();
  limits.absolute = control::math::Vector7d::Constant(1.0);
  control::ControllerCore core(limits);
  ASSERT_TRUE(core.restart(control::math::Vector7d::Zero()));
  const control::math::Vector7d desired =
      control::math::Vector7d::Constant(2.0);

  control::ControllerCoreOutput output;
  for (int cycle = 0; cycle < 20; ++cycle) {
    const auto decision = core.decide(control::ReferenceEvent::kNone,
                                      control::ControllerFaultCode::kNone, true,
                                      0.005);
    output = core.apply(decision, &desired, 0.005);
  }
  EXPECT_EQ(output.state, control::ControllerState::kFaultHold);
  EXPECT_EQ(output.fault,
            control::ControllerFaultCode::kPersistentSaturation);
  EXPECT_FALSE(output.write_command);
  EXPECT_TRUE(output.reapply_hold_candidate);
  EXPECT_TRUE(output.absolute_saturated);
  EXPECT_NEAR(output.absolute_saturation_duration, 0.100, 1.0e-12);
  EXPECT_TRUE(output.capture_hold_target);
  EXPECT_TRUE(output.clear_active_reference);
}

TEST(ControllerCore, RateSaturationForFiveHundredMillisecondsFaults) {
  auto limits = testLimits();
  limits.rate = control::math::Vector7d::Constant(10.0);
  control::ControllerCore core(limits);
  ASSERT_TRUE(core.restart(control::math::Vector7d::Zero()));
  core.decide(control::ReferenceEvent::kFreshTrajectory,
              control::ControllerFaultCode::kNone, true, 0.005);
  control::math::Vector7d desired = control::math::Vector7d::Zero();
  desired[0] = 50.0;

  control::ControllerCoreOutput output;
  for (int cycle = 0; cycle < 99; ++cycle) {
    const auto decision = core.decide(control::ReferenceEvent::kNone,
                                      control::ControllerFaultCode::kNone, true,
                                      0.005);
    output = core.apply(decision, &desired, 0.005);
  }
  ASSERT_TRUE(output.write_command);
  const double before_threshold = output.command[0];

  const auto threshold_decision = core.decide(
      control::ReferenceEvent::kNone, control::ControllerFaultCode::kNone,
      true, 0.005);
  output = core.apply(threshold_decision, &desired, 0.005);
  EXPECT_EQ(output.state, control::ControllerState::kFaultHold);
  EXPECT_EQ(output.fault,
            control::ControllerFaultCode::kPersistentSaturation);
  EXPECT_FALSE(output.write_command);
  EXPECT_TRUE(output.reapply_hold_candidate);
  EXPECT_TRUE(output.capture_hold_target);
  EXPECT_TRUE(output.clear_active_reference);
  EXPECT_TRUE(output.rate_saturated);
  EXPECT_NEAR(output.rate_saturation_duration, 0.500, 1.0e-12);

  control::math::Vector7d newly_captured_hold =
      control::math::Vector7d::Zero();
  newly_captured_hold[0] = -50.0;
  const auto hold_output =
      core.applyFaultHoldCandidate(newly_captured_hold, 0.005);
  EXPECT_TRUE(hold_output.write_command);
  EXPECT_EQ(hold_output.state, control::ControllerState::kFaultHold);
  EXPECT_FALSE(hold_output.reapply_hold_candidate);
  EXPECT_NEAR(hold_output.command[0], before_threshold - 0.02, 1.0e-12);
  EXPECT_TRUE(hold_output.command[0] < before_threshold);
}

TEST(ControllerCore, RestartDoesNotRequestAlgorithmResetUntilFreshReference) {
  control::ControllerCore core(testLimits());
  ASSERT_TRUE(core.restart(control::math::Vector7d::Zero()));

  const auto hold = core.decide(control::ReferenceEvent::kNone,
                                control::ControllerFaultCode::kNone, true,
                                0.001);
  EXPECT_FALSE(hold.reset_algorithm);

  const auto tracking = core.decide(
      control::ReferenceEvent::kFreshTrajectory,
      control::ControllerFaultCode::kNone, true, 0.001);
  EXPECT_TRUE(tracking.reset_algorithm);
}

TEST(ControllerCore, ConsecutiveSaturationDurationResetsWhenClear) {
  auto limits = testLimits();
  limits.absolute = control::math::Vector7d::Constant(1.0);
  control::ControllerCore core(limits);
  ASSERT_TRUE(core.restart(control::math::Vector7d::Zero()));
  const control::math::Vector7d saturated =
      control::math::Vector7d::Constant(2.0);
  const control::math::Vector7d clear = control::math::Vector7d::Zero();
  auto decision = core.decide(control::ReferenceEvent::kNone,
                              control::ControllerFaultCode::kNone, true, 0.005);
  auto output = core.apply(decision, &saturated, 0.005);
  EXPECT_NEAR(output.absolute_saturation_duration, 0.005, 1.0e-12);

  decision = core.decide(control::ReferenceEvent::kNone,
                         control::ControllerFaultCode::kNone, true, 0.005);
  output = core.apply(decision, &clear, 0.005);
  EXPECT_DOUBLE_EQ(output.absolute_saturation_duration, 0.0);
}
