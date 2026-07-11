#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>

#include <geometry_msgs/Pose.h>
#include <geometry_msgs/Twist.h>
#include <ros/time.h>
#include <space_assembly_msgs/ReferenceTrajectory.h>

namespace space_assembly_control {

using TrajectorySteadyClock = std::chrono::steady_clock;

struct TrajectoryValidationLimits {
  std::size_t max_points = 25000;
  double max_duration = 120.0;
  double max_past_start = 0.5;
  double max_future_start = 5.0;
  double max_linear_twist = 0.5;
  double max_angular_twist = 1.5;
  double max_linear_acceleration = 2.0;
  double max_angular_acceleration = 5.0;
  double max_force = 100.0;
  double max_torque = 10.0;
  double quaternion_norm_tolerance = 1.0e-6;
};

struct TrajectoryContinuityLimits {
  double max_position_jump = 0.05;
  double max_orientation_jump = 0.20;
  double max_linear_twist_jump = 0.20;
  double max_angular_twist_jump = 0.50;
};

struct ValidatedTrajectoryCommand {
  space_assembly_msgs::ReferenceTrajectory trajectory;
  std::uint64_t generation = 0;
  TrajectorySteadyClock::time_point receipt_steady{};
  TrajectorySteadyClock::time_point scheduled_start_steady{};
  bool valid = false;
};

bool validateTrajectory(
    const space_assembly_msgs::ReferenceTrajectory &message,
    const std::string &expected_frame,
    const TrajectoryValidationLimits &limits, const ros::Time &ros_now,
    const TrajectorySteadyClock::time_point &steady_now,
    ValidatedTrajectoryCommand *output, std::string *detail);

bool isTrajectoryStartContinuous(
    const ValidatedTrajectoryCommand &candidate,
    const geometry_msgs::Pose &current_pose,
    const geometry_msgs::Twist &current_body_twist,
    const TrajectoryContinuityLimits &limits, std::string *detail);

double trajectoryElapsedTime(
    const ValidatedTrajectoryCommand &command,
    const TrajectorySteadyClock::time_point &steady_now) noexcept;

} // namespace space_assembly_control
