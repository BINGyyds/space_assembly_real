#include <chrono>
#include <cmath>
#include <limits>
#include <string>

#include <gtest/gtest.h>

#include "space_assembly_control/trajectory_command_validator.h"

namespace control = space_assembly_control;

namespace {

using Clock = control::TrajectorySteadyClock;

space_assembly_msgs::ReferenceTrajectory validTrajectory() {
  space_assembly_msgs::ReferenceTrajectory trajectory;
  trajectory.header.frame_id = "panda_link0";
  trajectory.header.stamp = ros::Time{};
  trajectory.trajectory_id = "valid";
  trajectory.hold_last_point = true;

  space_assembly_msgs::ReferenceTrajectoryPoint first;
  first.time_from_start = ros::Duration(0.0);
  first.pose.orientation.w = 1.0;
  first.body_twist.linear.x = 0.1;
  first.body_twist.angular.z = 0.2;
  first.body_acceleration.linear.y = 0.3;
  first.body_acceleration.angular.x = 0.4;
  first.has_wrench = true;
  first.wrench.force.z = 2.0;
  first.wrench.torque.y = 1.0;

  auto second = first;
  second.time_from_start = ros::Duration(1.0);
  second.pose.position.x = 0.02;
  trajectory.points = {first, second};
  return trajectory;
}

control::TrajectoryValidationLimits testLimits() {
  return control::TrajectoryValidationLimits{};
}

bool validate(const space_assembly_msgs::ReferenceTrajectory &trajectory,
              control::ValidatedTrajectoryCommand *output = nullptr,
              std::string *detail = nullptr,
              const ros::Time &ros_now = ros::Time(100, 0),
              const Clock::time_point &steady_now =
                  Clock::time_point(std::chrono::seconds(200))) {
  return control::validateTrajectory(trajectory, "panda_link0", testLimits(),
                                     ros_now, steady_now, output, detail);
}

TEST(TrajectoryCommandValidator, ProvidesConservativeDefaults) {
  const control::TrajectoryValidationLimits limits;
  EXPECT_EQ(limits.max_points, 25000U);
  EXPECT_DOUBLE_EQ(limits.max_duration, 120.0);
  EXPECT_DOUBLE_EQ(limits.max_past_start, 0.5);
  EXPECT_DOUBLE_EQ(limits.max_future_start, 5.0);
  EXPECT_DOUBLE_EQ(limits.max_linear_twist, 0.5);
  EXPECT_DOUBLE_EQ(limits.max_angular_twist, 1.5);
  EXPECT_DOUBLE_EQ(limits.max_linear_acceleration, 2.0);
  EXPECT_DOUBLE_EQ(limits.max_angular_acceleration, 5.0);
  EXPECT_DOUBLE_EQ(limits.max_force, 100.0);
  EXPECT_DOUBLE_EQ(limits.max_torque, 10.0);
  EXPECT_DOUBLE_EQ(limits.quaternion_norm_tolerance, 1.0e-6);
}

TEST(TrajectoryCommandValidator, ProvidesConservativeContinuityDefaults) {
  const control::TrajectoryContinuityLimits limits;
  EXPECT_DOUBLE_EQ(limits.max_position_jump, 0.05);
  EXPECT_DOUBLE_EQ(limits.max_orientation_jump, 0.20);
  EXPECT_DOUBLE_EQ(limits.max_linear_twist_jump, 0.20);
  EXPECT_DOUBLE_EQ(limits.max_angular_twist_jump, 0.50);
}

TEST(TrajectoryCommandValidator, AcceptsValidTrajectoryTransactionally) {
  const auto steady_now = Clock::time_point(std::chrono::seconds(200));
  control::ValidatedTrajectoryCommand output;
  std::string detail = "unchanged";

  ASSERT_TRUE(control::validateTrajectory(
      validTrajectory(), "panda_link0", testLimits(), ros::Time(100, 0),
      steady_now, &output, &detail));

  EXPECT_TRUE(output.valid);
  EXPECT_EQ(output.generation, 0U);
  EXPECT_EQ(output.trajectory.trajectory_id, "valid");
  EXPECT_EQ(output.receipt_steady, steady_now);
  EXPECT_EQ(output.scheduled_start_steady, steady_now);
  EXPECT_FALSE(output.trajectory.header.stamp.isZero());
  EXPECT_EQ(detail, "ok");
}

TEST(TrajectoryCommandValidator, RejectsWrongFrameAndNonFinitePoint) {
  auto trajectory = validTrajectory();
  trajectory.header.frame_id = "wrong_frame";
  EXPECT_FALSE(validate(trajectory));

  trajectory = validTrajectory();
  trajectory.points[0].pose.position.x =
      std::numeric_limits<double>::infinity();
  EXPECT_FALSE(validate(trajectory));
}

TEST(TrajectoryCommandValidator, RejectsEmptyPointsAndEmptyExpectedFrame) {
  auto trajectory = validTrajectory();
  trajectory.points.clear();
  EXPECT_FALSE(validate(trajectory));
  EXPECT_FALSE(control::validateTrajectory(
      validTrajectory(), "", testLimits(), ros::Time(100, 0),
      Clock::time_point{}, nullptr, nullptr));
}

TEST(TrajectoryCommandValidator, InvalidInputDoesNotMutateOutput) {
  control::ValidatedTrajectoryCommand output;
  output.valid = true;
  output.generation = 91;
  output.trajectory.trajectory_id = "active";
  output.receipt_steady = Clock::time_point(std::chrono::seconds(17));

  auto trajectory = validTrajectory();
  trajectory.header.frame_id = "wrong_frame";
  std::string detail;
  EXPECT_FALSE(validate(trajectory, &output, &detail));
  EXPECT_TRUE(output.valid);
  EXPECT_EQ(output.generation, 91U);
  EXPECT_EQ(output.trajectory.trajectory_id, "active");
  EXPECT_EQ(output.receipt_steady,
            Clock::time_point(std::chrono::seconds(17)));
  EXPECT_FALSE(detail.empty());
}

TEST(TrajectoryCommandValidator, RequiresUnitFiniteQuaternion) {
  auto trajectory = validTrajectory();
  trajectory.points[0].pose.orientation.w = 1.0 + 2.0e-6;
  EXPECT_FALSE(validate(trajectory));

  trajectory = validTrajectory();
  trajectory.points[0].pose.orientation.z =
      std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(validate(trajectory));

  trajectory = validTrajectory();
  trajectory.points[0].pose.orientation.w = 1.0 + 0.25e-6;
  EXPECT_TRUE(validate(trajectory));
}

TEST(TrajectoryCommandValidator, RequiresNonnegativeStrictlyIncreasingTimes) {
  auto trajectory = validTrajectory();
  trajectory.points.front().time_from_start = ros::Duration(-0.001);
  EXPECT_FALSE(validate(trajectory));

  trajectory = validTrajectory();
  trajectory.points.back().time_from_start = ros::Duration(0.0);
  EXPECT_FALSE(validate(trajectory));

  trajectory = validTrajectory();
  trajectory.points.back().time_from_start = ros::Duration(0.999);
  EXPECT_TRUE(validate(trajectory));
}

TEST(TrajectoryCommandValidator, EnforcesPointCountAndDurationBounds) {
  auto trajectory = validTrajectory();
  auto limits = testLimits();
  limits.max_points = 1;
  EXPECT_FALSE(control::validateTrajectory(
      trajectory, "panda_link0", limits, ros::Time(100, 0),
      Clock::time_point{}, nullptr, nullptr));

  limits = testLimits();
  limits.max_duration = 0.5;
  EXPECT_FALSE(control::validateTrajectory(
      trajectory, "panda_link0", limits, ros::Time(100, 0),
      Clock::time_point{}, nullptr, nullptr));
}

TEST(TrajectoryCommandValidator, EnforcesTwistAccelerationAndWrenchBounds) {
  auto trajectory = validTrajectory();
  trajectory.points[0].body_twist.linear.x = 0.51;
  EXPECT_FALSE(validate(trajectory));

  trajectory = validTrajectory();
  trajectory.points[0].body_twist.angular.y = 1.51;
  EXPECT_FALSE(validate(trajectory));

  trajectory = validTrajectory();
  trajectory.points[0].body_acceleration.linear.z = 2.01;
  EXPECT_FALSE(validate(trajectory));

  trajectory = validTrajectory();
  trajectory.points[0].body_acceleration.angular.x = 5.01;
  EXPECT_FALSE(validate(trajectory));

  trajectory = validTrajectory();
  trajectory.points[0].wrench.force.x = 100.01;
  EXPECT_FALSE(validate(trajectory));

  trajectory = validTrajectory();
  trajectory.points[0].wrench.torque.z = 10.01;
  EXPECT_FALSE(validate(trajectory));
}

TEST(TrajectoryCommandValidator, RejectsHiddenNonFiniteOptionalFields) {
  auto trajectory = validTrajectory();
  trajectory.points[0].has_wrench = false;
  trajectory.points[0].wrench.force.x =
      std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(validate(trajectory));

  trajectory = validTrajectory();
  trajectory.points[0].body_acceleration.angular.z =
      std::numeric_limits<double>::infinity();
  EXPECT_FALSE(validate(trajectory));
}

TEST(TrajectoryCommandValidator, ConvertsRosStampToBoundedSteadyStartOnce) {
  const ros::Time ros_now(100, 0);
  const auto steady_now = Clock::time_point(std::chrono::seconds(200));
  auto trajectory = validTrajectory();
  trajectory.header.stamp = ros_now + ros::Duration(2.0);
  control::ValidatedTrajectoryCommand output;

  ASSERT_TRUE(control::validateTrajectory(
      trajectory, "panda_link0", testLimits(), ros_now, steady_now, &output,
      nullptr));
  EXPECT_EQ(output.receipt_steady, steady_now);
  EXPECT_EQ(output.scheduled_start_steady,
            steady_now + std::chrono::seconds(2));

  trajectory.header.stamp = ros_now - ros::Duration(0.5);
  EXPECT_TRUE(control::validateTrajectory(
      trajectory, "panda_link0", testLimits(), ros_now, steady_now, &output,
      nullptr));
  trajectory.header.stamp = ros_now + ros::Duration(5.0);
  EXPECT_TRUE(control::validateTrajectory(
      trajectory, "panda_link0", testLimits(), ros_now, steady_now, &output,
      nullptr));

  trajectory.header.stamp = ros_now - ros::Duration(0.500001);
  EXPECT_FALSE(control::validateTrajectory(
      trajectory, "panda_link0", testLimits(), ros_now, steady_now, nullptr,
      nullptr));
  trajectory.header.stamp = ros_now + ros::Duration(5.000001);
  EXPECT_FALSE(control::validateTrajectory(
      trajectory, "panda_link0", testLimits(), ros_now, steady_now, nullptr,
      nullptr));
}

TEST(TrajectoryCommandValidator, RejectsInvalidLimitConfiguration) {
  auto limits = testLimits();
  limits.max_linear_twist = -1.0;
  EXPECT_FALSE(control::validateTrajectory(
      validTrajectory(), "panda_link0", limits, ros::Time(100, 0),
      Clock::time_point{}, nullptr, nullptr));

  limits = testLimits();
  limits.max_duration = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(control::validateTrajectory(
      validTrajectory(), "panda_link0", limits, ros::Time(100, 0),
      Clock::time_point{}, nullptr, nullptr));
}

TEST(TrajectoryCommandValidator, ChecksCandidateAgainstActualTcpContinuity) {
  control::ValidatedTrajectoryCommand candidate;
  ASSERT_TRUE(validate(validTrajectory(), &candidate));
  geometry_msgs::Pose current_pose;
  current_pose.orientation.w = 1.0;
  geometry_msgs::Twist current_twist;
  current_twist.linear.x = 0.1;
  current_twist.angular.z = 0.2;
  std::string detail;

  EXPECT_TRUE(control::isTrajectoryStartContinuous(
      candidate, current_pose, current_twist,
      control::TrajectoryContinuityLimits{}, &detail));
  EXPECT_EQ(detail, "ok");

  candidate.trajectory.points.front().pose.position.x = 0.051;
  EXPECT_FALSE(control::isTrajectoryStartContinuous(
      candidate, current_pose, current_twist,
      control::TrajectoryContinuityLimits{}, nullptr));

  candidate.trajectory.points.front().pose.position.x = 0.0;
  candidate.trajectory.points.front().pose.orientation.z = std::sin(0.105);
  candidate.trajectory.points.front().pose.orientation.w = std::cos(0.105);
  EXPECT_FALSE(control::isTrajectoryStartContinuous(
      candidate, current_pose, current_twist,
      control::TrajectoryContinuityLimits{}, nullptr));

  candidate.trajectory.points.front().pose.orientation.z = 0.0;
  candidate.trajectory.points.front().pose.orientation.w = 1.0;
  candidate.trajectory.points.front().body_twist.linear.x = 0.301;
  EXPECT_FALSE(control::isTrajectoryStartContinuous(
      candidate, current_pose, current_twist,
      control::TrajectoryContinuityLimits{}, nullptr));

  candidate.trajectory.points.front().body_twist.linear.x = 0.1;
  candidate.trajectory.points.front().body_twist.angular.z = 0.701;
  EXPECT_FALSE(control::isTrajectoryStartContinuous(
      candidate, current_pose, current_twist,
      control::TrajectoryContinuityLimits{}, nullptr));
}

TEST(TrajectoryCommandValidator, ElapsedSamplingUsesOnlySteadyDeadline) {
  control::ValidatedTrajectoryCommand candidate;
  ASSERT_TRUE(control::validateTrajectory(
      validTrajectory(), "panda_link0", testLimits(), ros::Time(100, 0),
      Clock::time_point(std::chrono::seconds(200)), &candidate, nullptr));
  candidate.scheduled_start_steady =
      Clock::time_point(std::chrono::seconds(202));

  EXPECT_DOUBLE_EQ(control::trajectoryElapsedTime(
                       candidate,
                       Clock::time_point(std::chrono::seconds(201))),
                   0.0);
  EXPECT_DOUBLE_EQ(control::trajectoryElapsedTime(
                       candidate,
                       Clock::time_point(std::chrono::seconds(203))),
                   1.0);
  EXPECT_DOUBLE_EQ(control::trajectoryElapsedTime(
                       candidate,
                       Clock::time_point(std::chrono::seconds(205))),
                   3.0);
}

} // namespace
