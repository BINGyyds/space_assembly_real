#include <limits>

#include <gtest/gtest.h>

#include <space_assembly_control/controller_status_publish_gate.h>

namespace control = space_assembly_control;

TEST(ControllerStatusPublishGate, OrdinaryStatusUsesAccumulatedControlPeriod) {
  control::ControllerStatusPublishGate gate;
  gate.reset();

  EXPECT_FALSE(gate.shouldAttempt(false, 0.049, 0.1));
  EXPECT_FALSE(gate.shouldAttempt(false, 0.050, 0.1));
  EXPECT_TRUE(gate.shouldAttempt(false, 0.001, 0.1));
  gate.recordPublished(false);
  EXPECT_FALSE(gate.shouldAttempt(false, 0.099, 0.1));
  EXPECT_TRUE(gate.shouldAttempt(false, 0.001, 0.1));
}

TEST(ControllerStatusPublishGate,
     FrozenRosTimeCannotThrottleFirstHardFaultAfterOrdinaryPublish) {
  control::ControllerStatusPublishGate gate;
  gate.reset();

  // This seam intentionally has no ROS-time input: both publishes may carry
  // the same non-zero header stamp without affecting the decision.
  ASSERT_TRUE(gate.shouldAttempt(false, 0.1, 0.1));
  gate.recordPublished(false);
  EXPECT_TRUE(gate.shouldAttempt(true, 0.001, 0.1));
}

TEST(ControllerStatusPublishGate, FailedHardFaultPublishRetriesEveryCycle) {
  control::ControllerStatusPublishGate gate;
  gate.reset();

  EXPECT_TRUE(gate.shouldAttempt(true, 0.001, 0.1));
  EXPECT_TRUE(gate.shouldAttempt(true, 0.001, 0.1));
  gate.recordPublished(true);
  EXPECT_FALSE(gate.shouldAttempt(true, 0.099, 0.1));
  EXPECT_TRUE(gate.shouldAttempt(true, 0.001, 0.1));
}

TEST(ControllerStatusPublishGate, IgnoresInvalidControlPeriods) {
  control::ControllerStatusPublishGate gate;
  gate.reset();
  const double nan = std::numeric_limits<double>::quiet_NaN();

  EXPECT_FALSE(gate.shouldAttempt(false, 0.0, 0.1));
  EXPECT_FALSE(gate.shouldAttempt(false, -0.001, 0.1));
  EXPECT_FALSE(gate.shouldAttempt(false, nan, 0.1));
  EXPECT_FALSE(gate.shouldAttempt(false, 0.099, 0.1));
  EXPECT_TRUE(gate.shouldAttempt(false, 0.001, 0.1));
}

TEST(ControllerStatusPublishGate,
     PublishedHardFaultRetriesEveryInvalidPeriodCycle) {
  control::ControllerStatusPublishGate gate;
  gate.reset();
  gate.recordPublished(true);
  const double nan = std::numeric_limits<double>::quiet_NaN();

  EXPECT_TRUE(gate.shouldAttempt(true, 0.0, 0.1));
  gate.recordPublished(true);
  EXPECT_TRUE(gate.shouldAttempt(true, -0.001, 0.1));
  gate.recordPublished(true);
  EXPECT_TRUE(gate.shouldAttempt(true, nan, 0.1));
  gate.recordPublished(true);
  EXPECT_TRUE(gate.shouldAttempt(true, 0.0, 0.1));
}
