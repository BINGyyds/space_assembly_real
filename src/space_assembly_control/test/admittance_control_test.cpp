#include <chrono>
#include <utility>

#include <gtest/gtest.h>

#include "space_assembly_control/admittance_algorithm.h"
#include "space_assembly_control/franka_kinematics.h"
#include "space_assembly_control/joint_reference.h"
#include "space_assembly_control/trajectory_command.h"

namespace {

using space_assembly_control::AdmittanceAlgorithm;
using space_assembly_control::AdmittanceAlgorithmConfig;
using space_assembly_control::AdmittanceAlgorithmType;
using space_assembly_control::AdmittanceInput;
using space_assembly_control::AdmittanceOutput;
using space_assembly_control::JointReferenceLimiter;
using space_assembly_control::JointReferenceLimiterConfig;
using space_assembly_control::JointReferenceLimiterInput;
using space_assembly_control::JointReferenceLimiterOutput;
using space_assembly_control::TrajectoryCommandMailbox;
using space_assembly_control::TrajectorySteadyClock;
using space_assembly_control::ValidatedTrajectoryCommand;
namespace math = space_assembly_control::math;

AdmittanceAlgorithmConfig singleAxisConfig() {
  AdmittanceAlgorithmConfig config;
  config.type = AdmittanceAlgorithmType::kDecoupled;
  config.virtual_inertia.setIdentity();
  config.damping.setIdentity();
  config.stiffness.setIdentity();
  config.select.setZero();
  config.select[0] = 1.0;
  config.wrench_sign.setOnes();
  config.wrench_reference.setZero();
  config.wrench_deadzone.setZero();
  config.wrench_filter_cutoff_hz = 20.0;
  config.integration_max_step = 0.001;
  config.freeze_period = 0.02;
  return config;
}

TEST(AdmittanceAlgorithmTest, AppliesFilteredWrenchBeforeSemiImplicitStep) {
  AdmittanceAlgorithm algorithm(singleAxisConfig());
  ASSERT_TRUE(algorithm.valid());

  AdmittanceInput input;
  input.measured_wrench_nominal_frame[0] = 10.0;
  input.wrench_valid = true;
  input.dt = 0.001;

  AdmittanceOutput output;
  ASSERT_TRUE(algorithm.update(input, &output));

  EXPECT_NEAR(output.admitted_transform(0, 3),
              1.1808862170182367e-06, 1.0e-15);
  EXPECT_NEAR(output.admitted_body_twist[0],
              1.1808862170182366e-03, 1.0e-15);
  EXPECT_TRUE((output.admitted_transform.block<3, 3>(0, 0)
                   .isIdentity(1.0e-15)));
  EXPECT_TRUE(output.admitted_body_twist.tail<5>().isZero(1.0e-15));
}

TEST(AdmittanceAlgorithmTest, FreezePeriodKeepsTheLastIntegratedState) {
  AdmittanceAlgorithm algorithm(singleAxisConfig());
  AdmittanceInput input;
  input.measured_wrench_nominal_frame[0] = 10.0;
  input.wrench_valid = true;
  input.dt = 0.001;

  AdmittanceOutput integrated;
  ASSERT_TRUE(algorithm.update(input, &integrated));

  input.measured_wrench_nominal_frame[0] = -100.0;
  input.dt = 0.021;
  AdmittanceOutput frozen;
  ASSERT_TRUE(algorithm.update(input, &frozen));

  EXPECT_TRUE(frozen.admitted_transform.isApprox(
      integrated.admitted_transform, 1.0e-15));
  EXPECT_TRUE(frozen.admitted_body_twist.isApprox(
      integrated.admitted_body_twist, 1.0e-15));
}

TEST(JointReferenceLimiterTest, IntegratesAndClampsThePositionReference) {
  JointReferenceLimiterConfig config;
  config.position_lower = math::Vector7d::Constant(-0.1);
  config.position_upper = math::Vector7d::Constant(0.1);
  JointReferenceLimiter limiter(config);
  ASSERT_TRUE(limiter.valid());
  ASSERT_TRUE(limiter.reset(math::Vector7d::Zero()));

  JointReferenceLimiterInput input;
  input.desired_velocity = math::Vector7d::Ones();
  input.dt = 0.2;
  JointReferenceLimiterOutput output;
  ASSERT_TRUE(limiter.update(input, &output));
  EXPECT_TRUE(output.position.isApprox(
      math::Vector7d::Constant(0.1), 1.0e-15));

  input.desired_velocity = math::Vector7d::Constant(-2.0);
  ASSERT_TRUE(limiter.update(input, &output));
  EXPECT_TRUE(output.position.isApprox(
      math::Vector7d::Constant(-0.1), 1.0e-15));
}

TEST(TrajectoryCommandMailboxTest, FutureCommandDoesNotPreemptActiveCommand) {
  const TrajectorySteadyClock::time_point now{};
  TrajectoryCommandMailbox mailbox;

  ValidatedTrajectoryCommand first;
  first.generation = 1;
  first.scheduled_start_steady = now;
  first.valid = true;
  ASSERT_TRUE(mailbox.submit(std::move(first)));
  const auto first_ready = mailbox.latestReady(now);
  ASSERT_TRUE(first_ready);
  ASSERT_TRUE(mailbox.accept(first_ready));
  ASSERT_NE(mailbox.active(), nullptr);
  EXPECT_EQ(mailbox.active()->generation, 1U);

  ValidatedTrajectoryCommand future;
  future.generation = 2;
  future.scheduled_start_steady = now + std::chrono::seconds(1);
  future.valid = true;
  ASSERT_TRUE(mailbox.submit(std::move(future)));
  EXPECT_FALSE(mailbox.latestReady(now));
  ASSERT_NE(mailbox.active(), nullptr);
  EXPECT_EQ(mailbox.active()->generation, 1U);

  const auto future_ready =
      mailbox.latestReady(now + std::chrono::seconds(1));
  ASSERT_TRUE(future_ready);
  ASSERT_TRUE(mailbox.accept(future_ready));
  ASSERT_NE(mailbox.active(), nullptr);
  EXPECT_EQ(mailbox.active()->generation, 2U);
}

TEST(FrankaKinematicsTest, TransformsEeStateToTheFixedTcpFrame) {
  math::KinematicData ee_data;
  ee_data.body_twist[5] = 1.0;
  ee_data.body_jacobian(5, 0) = 1.0;

  Eigen::Matrix4d transform_ee_tcp = Eigen::Matrix4d::Identity();
  transform_ee_tcp(0, 3) = 0.1;
  const math::KinematicData tcp_data =
      math::transformKinematicDataToTcp(ee_data, transform_ee_tcp);

  EXPECT_TRUE(tcp_data.transform.isApprox(transform_ee_tcp, 1.0e-15));
  EXPECT_NEAR(tcp_data.body_twist[1], 0.1, 1.0e-15);
  EXPECT_NEAR(tcp_data.body_twist[5], 1.0, 1.0e-15);
  EXPECT_NEAR(tcp_data.body_jacobian(1, 0), 0.1, 1.0e-15);
  EXPECT_NEAR(tcp_data.body_jacobian(5, 0), 1.0, 1.0e-15);
}

} // namespace

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
