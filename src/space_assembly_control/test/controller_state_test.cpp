#include <space_assembly_control/controller_state_machine.h>

#include <gtest/gtest.h>

#include <limits>

namespace control = space_assembly_control;

TEST(ControllerStateMachine, StartsInHoldWithoutFault) {
  control::ControllerStateMachine machine;
  EXPECT_EQ(machine.state(), control::ControllerState::kHold);
  EXPECT_EQ(machine.fault(), control::ControllerFaultCode::kNone);
}

TEST(ControllerStateMachine, FreshReferenceTracksAndReferenceFaultLatches) {
  control::ControllerStateMachine machine;
  const auto tracking = machine.transition(
      control::ReferenceEvent::kFreshTrajectory, true, 0.001);
  EXPECT_EQ(tracking.state, control::ControllerState::kTracking);
  EXPECT_TRUE(tracking.reset_algorithm);
  EXPECT_FALSE(tracking.capture_hold_target);

  const auto fault = machine.transition(control::ReferenceEvent::kReferenceFault,
                                        true, 0.001);
  EXPECT_EQ(fault.state, control::ControllerState::kFaultHold);
  EXPECT_EQ(fault.fault, control::ControllerFaultCode::kInvalidReference);
  EXPECT_TRUE(fault.capture_hold_target);
  EXPECT_TRUE(fault.clear_active_reference);
}

TEST(ControllerStateMachine, PreemptIsTransactionalWhileTracking) {
  control::ControllerStateMachine machine;
  machine.transition(control::ReferenceEvent::kFreshTrajectory, true, 0.001);
  const auto preempt =
      machine.transition(control::ReferenceEvent::kPreempt, true, 0.001);
  EXPECT_EQ(preempt.state, control::ControllerState::kTracking);
  EXPECT_EQ(preempt.fault, control::ControllerFaultCode::kNone);
  EXPECT_FALSE(preempt.reset_algorithm);
  EXPECT_FALSE(preempt.capture_hold_target);
  EXPECT_FALSE(preempt.clear_active_reference);
}

TEST(ControllerStateMachine, InvalidPreemptFromHoldFaultsHandoff) {
  control::ControllerStateMachine machine;
  const auto result =
      machine.transition(control::ReferenceEvent::kPreempt, true, 0.001);
  EXPECT_EQ(result.state, control::ControllerState::kFaultHold);
  EXPECT_EQ(result.fault, control::ControllerFaultCode::kInvalidHandoff);
  EXPECT_TRUE(result.capture_hold_target);
  EXPECT_TRUE(result.clear_active_reference);
}

TEST(ControllerStateMachine, CompletionAndCancelCaptureCurrentPosition) {
  control::ControllerStateMachine completed_machine;
  completed_machine.transition(control::ReferenceEvent::kFreshTrajectory, true,
                               0.001);
  const auto completed = completed_machine.transition(
      control::ReferenceEvent::kCompleted, true, 0.001);
  EXPECT_EQ(completed.state, control::ControllerState::kHold);
  EXPECT_TRUE(completed.capture_hold_target);
  EXPECT_TRUE(completed.clear_active_reference);

  control::ControllerStateMachine cancelled_machine;
  cancelled_machine.transition(control::ReferenceEvent::kFreshTrajectory, true,
                               0.001);
  const auto cancelled = cancelled_machine.transition(
      control::ReferenceEvent::kCancelled, true, 0.001);
  EXPECT_EQ(cancelled.state, control::ControllerState::kHold);
  EXPECT_TRUE(cancelled.capture_hold_target);
  EXPECT_TRUE(cancelled.clear_active_reference);
}

TEST(ControllerStateMachine, TrackingHoldExpiresAfterThirtySteadySeconds) {
  control::ControllerStateMachine machine;
  machine.transition(control::ReferenceEvent::kFreshTrajectory, true, 0.001);
  const auto terminal = machine.transition(
      control::ReferenceEvent::kHoldRequested, true, 0.001);
  EXPECT_EQ(terminal.state, control::ControllerState::kTrackingHold);

  const auto before_expiry =
      machine.transition(control::ReferenceEvent::kNone, true, 29.998);
  EXPECT_EQ(before_expiry.state, control::ControllerState::kTrackingHold);

  const auto expired =
      machine.transition(control::ReferenceEvent::kNone, true, 0.001);
  EXPECT_EQ(expired.state, control::ControllerState::kHold);
  EXPECT_TRUE(expired.capture_hold_target);
  EXPECT_TRUE(expired.clear_active_reference);
}

TEST(ControllerStateMachine, FreshReferenceLeavesTrackingHoldWithoutReset) {
  control::ControllerStateMachine machine;
  machine.transition(control::ReferenceEvent::kFreshTrajectory, true, 0.001);
  machine.transition(control::ReferenceEvent::kHoldRequested, true, 0.001);
  const auto preempt =
      machine.transition(control::ReferenceEvent::kPreempt, true, 0.001);
  EXPECT_EQ(preempt.state, control::ControllerState::kTracking);
  EXPECT_FALSE(preempt.reset_algorithm);
}

TEST(ControllerStateMachine, TerminalHoldForcesMotionAndWrenchToZero) {
  control::ReferenceDesiredState desired;
  desired.body_twist = decltype(desired.body_twist)::Ones();
  desired.body_acceleration =
      decltype(desired.body_acceleration)::Constant(2.0);
  desired.feedforward_wrench_desired_tool =
      decltype(desired.feedforward_wrench_desired_tool)::Constant(3.0);
  control::forceTrackingHoldEndpoint(&desired);
  EXPECT_TRUE(desired.body_twist.isZero());
  EXPECT_TRUE(desired.body_acceleration.isZero());
  EXPECT_TRUE(desired.feedforward_wrench_desired_tool.isZero());
}

TEST(ControllerStateMachine, FaultsRemainLatchedUntilRestart) {
  control::ControllerStateMachine machine;
  machine.transition(control::ReferenceEvent::kFreshTrajectory, true, 0.001);
  machine.transition(control::ReferenceEvent::kReferenceFault, true, 0.001);
  EXPECT_FALSE(machine.onFreshTrajectory());
  EXPECT_EQ(machine.state(), control::ControllerState::kFaultHold);
  EXPECT_EQ(machine.fault(), control::ControllerFaultCode::kInvalidReference);

  machine.latchHardFault(control::ControllerFaultCode::kInvalidModel);
  EXPECT_EQ(machine.state(), control::ControllerState::kHardFault);
  EXPECT_EQ(machine.fault(), control::ControllerFaultCode::kInvalidModel);
  EXPECT_FALSE(machine.onFreshTrajectory());

  machine.reset();
  EXPECT_EQ(machine.state(), control::ControllerState::kHold);
  EXPECT_EQ(machine.fault(), control::ControllerFaultCode::kNone);
  EXPECT_TRUE(machine.onFreshTrajectory());
}

TEST(ControllerStateMachine, UnhealthyModelAndInvalidPeriodAreHardFaults) {
  control::ControllerStateMachine invalid_model;
  const auto model_result = invalid_model.transition(
      control::ReferenceEvent::kFreshTrajectory, false, 0.001);
  EXPECT_EQ(model_result.state, control::ControllerState::kHardFault);
  EXPECT_EQ(model_result.fault, control::ControllerFaultCode::kInvalidModel);

  control::ControllerStateMachine invalid_period;
  const auto period_result = invalid_period.transition(
      control::ReferenceEvent::kNone, true,
      std::numeric_limits<double>::quiet_NaN());
  EXPECT_EQ(period_result.state, control::ControllerState::kHardFault);
  EXPECT_EQ(period_result.fault, control::ControllerFaultCode::kInvalidPeriod);
}

TEST(ReferenceDesiredState, FiniteHelperChecksEveryField) {
  control::ReferenceDesiredState desired;
  EXPECT_TRUE(control::allFinite(desired));

  desired.transform(0, 0) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(control::allFinite(desired));
  desired = control::ReferenceDesiredState{};
  desired.body_twist[0] = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(control::allFinite(desired));
  desired = control::ReferenceDesiredState{};
  desired.body_acceleration[0] =
      std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(control::allFinite(desired));
  desired = control::ReferenceDesiredState{};
  desired.feedforward_wrench_desired_tool[0] =
      std::numeric_limits<double>::infinity();
  EXPECT_FALSE(control::allFinite(desired));
  desired = control::ReferenceDesiredState{};
  desired.q_nominal[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(control::allFinite(desired));
  desired = control::ReferenceDesiredState{};
  desired.trajectory_elapsed_time =
      std::numeric_limits<double>::infinity();
  EXPECT_FALSE(control::allFinite(desired));
}
