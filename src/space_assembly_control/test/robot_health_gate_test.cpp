#include <limits>

#include <gtest/gtest.h>

#include <space_assembly_control/franka_model.h>
#include <space_assembly_control/robot_health_gate.h>

namespace control = space_assembly_control;

namespace {

control::RobotHealthData healthyRobot() {
  control::RobotHealthData data;
  data.robot_mode_move = true;
  data.has_robot_error = false;
  data.control_command_success_rate = 1.0;
  return data;
}

void expectOnlyFiniteModelAccepted(const control::math::ModelData &invalid) {
  EXPECT_FALSE(control::math::allFinite(invalid));
}

} // namespace

TEST(FrankaModelHealth, DefaultsCommandSuccessRateToOne) {
  const control::math::ModelData model;
  EXPECT_DOUBLE_EQ(model.control_command_success_rate, 1.0);
  EXPECT_TRUE(control::math::allFinite(model));
}

TEST(FrankaModelHealth, RejectsEveryNonFiniteModelField) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double infinity = std::numeric_limits<double>::infinity();
  control::math::ModelData model;

  model.q[0] = nan;
  expectOnlyFiniteModelAccepted(model);
  model = control::math::ModelData{};
  model.dq[0] = infinity;
  expectOnlyFiniteModelAccepted(model);
  model = control::math::ModelData{};
  model.coriolis[0] = nan;
  expectOnlyFiniteModelAccepted(model);
  model = control::math::ModelData{};
  model.tau_ext[0] = infinity;
  expectOnlyFiniteModelAccepted(model);
  model = control::math::ModelData{};
  model.tau_commanded[0] = nan;
  expectOnlyFiniteModelAccepted(model);
  model = control::math::ModelData{};
  model.mass(0, 0) = infinity;
  expectOnlyFiniteModelAccepted(model);
  model = control::math::ModelData{};
  model.jacobian(0, 0) = nan;
  expectOnlyFiniteModelAccepted(model);
  model = control::math::ModelData{};
  model.body_jacobian(0, 0) = infinity;
  expectOnlyFiniteModelAccepted(model);
  model = control::math::ModelData{};
  model.transform(0, 0) = nan;
  expectOnlyFiniteModelAccepted(model);
  model = control::math::ModelData{};
  model.twist[0] = infinity;
  expectOnlyFiniteModelAccepted(model);
  model = control::math::ModelData{};
  model.body_twist[0] = nan;
  expectOnlyFiniteModelAccepted(model);
  model = control::math::ModelData{};
  model.control_command_success_rate = infinity;
  expectOnlyFiniteModelAccepted(model);
}

TEST(RobotHealthGate, ResetStartsHealthy) {
  control::RobotHealthGate gate;
  gate.reset();
  EXPECT_EQ(gate.fault(), control::RobotHealthFault::kNone);
}

TEST(RobotHealthGate, InvalidPeriodAndSuccessRateFaultImmediately) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double infinity = std::numeric_limits<double>::infinity();

  for (const double invalid_dt : {0.0, -0.001, nan, infinity}) {
    control::RobotHealthGate gate;
    EXPECT_EQ(gate.update(healthyRobot(), invalid_dt),
              control::RobotHealthFault::kInvalidData);
  }

  for (const double invalid_rate : {nan, infinity, -infinity}) {
    control::RobotHealthGate gate;
    auto data = healthyRobot();
    data.control_command_success_rate = invalid_rate;
    EXPECT_EQ(gate.update(data, 0.001),
              control::RobotHealthFault::kInvalidData);
  }
}

TEST(RobotHealthGate, RobotModeAndCurrentErrorsFaultImmediately) {
  control::RobotHealthGate gate;
  auto data = healthyRobot();
  data.robot_mode_move = false;
  EXPECT_EQ(gate.update(data, 0.001),
            control::RobotHealthFault::kRobotError);

  gate.reset();
  data = healthyRobot();
  data.has_robot_error = true;
  EXPECT_EQ(gate.update(data, 0.001),
            control::RobotHealthFault::kRobotError);
}

TEST(RobotHealthGate, LowSuccessFaultsAtExactlyOneHundredMilliseconds) {
  control::RobotHealthGate gate;
  auto data = healthyRobot();
  data.control_command_success_rate = 0.949;

  EXPECT_EQ(gate.update(data, 0.099), control::RobotHealthFault::kNone);
  EXPECT_EQ(gate.update(data, 0.001),
            control::RobotHealthFault::kLowCommandSuccessRate);
}

TEST(RobotHealthGate, NinetyNineAndOneHundredOneMillisecondBoundaries) {
  auto data = healthyRobot();
  data.control_command_success_rate = 0.0;

  control::RobotHealthGate before_threshold;
  for (int cycle = 0; cycle < 99; ++cycle) {
    ASSERT_EQ(before_threshold.update(data, 0.001),
              control::RobotHealthFault::kNone);
  }
  EXPECT_EQ(before_threshold.fault(), control::RobotHealthFault::kNone);

  control::RobotHealthGate after_threshold;
  EXPECT_EQ(after_threshold.update(data, 0.101),
            control::RobotHealthFault::kLowCommandSuccessRate);
}

TEST(RobotHealthGate, HealthySampleResetsLowSuccessAccumulator) {
  control::RobotHealthGate gate;
  auto data = healthyRobot();
  data.control_command_success_rate = 0.94;
  EXPECT_EQ(gate.update(data, 0.099), control::RobotHealthFault::kNone);

  data.control_command_success_rate = 0.95;
  EXPECT_EQ(gate.update(data, 0.001), control::RobotHealthFault::kNone);

  data.control_command_success_rate = 0.94;
  EXPECT_EQ(gate.update(data, 0.099), control::RobotHealthFault::kNone);
  EXPECT_EQ(gate.update(data, 0.001),
            control::RobotHealthFault::kLowCommandSuccessRate);
}

TEST(RobotHealthGate, FaultRemainsLatchedUntilReset) {
  control::RobotHealthGate gate;
  auto data = healthyRobot();
  data.has_robot_error = true;
  ASSERT_EQ(gate.update(data, 0.001),
            control::RobotHealthFault::kRobotError);

  EXPECT_EQ(gate.update(healthyRobot(), 0.001),
            control::RobotHealthFault::kRobotError);
  gate.reset();
  EXPECT_EQ(gate.update(healthyRobot(), 0.001),
            control::RobotHealthFault::kNone);
}

TEST(RobotHealthGate, InvalidDataTakesPriorityOverRobotError) {
  control::RobotHealthGate gate;
  auto data = healthyRobot();
  data.robot_mode_move = false;
  data.control_command_success_rate =
      std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(gate.update(data, 0.001),
            control::RobotHealthFault::kInvalidData);
}
