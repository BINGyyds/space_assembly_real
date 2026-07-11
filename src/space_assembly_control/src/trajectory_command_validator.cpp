#include "space_assembly_control/trajectory_command_validator.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace space_assembly_control {
namespace {

void setDetail(std::string *detail, const char *value) {
  if (detail != nullptr) {
    *detail = value;
  }
}

bool finite(double value) { return std::isfinite(value); }

template <typename Vector3Like>
bool finiteVector(const Vector3Like &value) {
  return finite(value.x) && finite(value.y) && finite(value.z);
}

template <typename Vector3Like>
double vectorNorm(const Vector3Like &value) {
  return std::hypot(std::hypot(value.x, value.y), value.z);
}

bool finiteQuaternion(const geometry_msgs::Quaternion &value) {
  return finite(value.x) && finite(value.y) && finite(value.z) &&
         finite(value.w);
}

double quaternionNorm(const geometry_msgs::Quaternion &value) {
  return std::hypot(std::hypot(value.x, value.y),
                    std::hypot(value.z, value.w));
}

bool nonnegativeFinite(double value) {
  return finite(value) && value >= 0.0;
}

bool validLimits(const TrajectoryValidationLimits &limits) {
  return limits.max_points > 0 && nonnegativeFinite(limits.max_duration) &&
         nonnegativeFinite(limits.max_past_start) &&
         nonnegativeFinite(limits.max_future_start) &&
         nonnegativeFinite(limits.max_linear_twist) &&
         nonnegativeFinite(limits.max_angular_twist) &&
         nonnegativeFinite(limits.max_linear_acceleration) &&
         nonnegativeFinite(limits.max_angular_acceleration) &&
         nonnegativeFinite(limits.max_force) &&
         nonnegativeFinite(limits.max_torque) &&
         nonnegativeFinite(limits.quaternion_norm_tolerance);
}

bool validLimits(const TrajectoryContinuityLimits &limits) {
  return nonnegativeFinite(limits.max_position_jump) &&
         nonnegativeFinite(limits.max_orientation_jump) &&
         nonnegativeFinite(limits.max_linear_twist_jump) &&
         nonnegativeFinite(limits.max_angular_twist_jump);
}

template <typename LeftVector3Like, typename RightVector3Like>
double differenceNorm(const LeftVector3Like &left,
                      const RightVector3Like &right) {
  return std::hypot(std::hypot(left.x - right.x, left.y - right.y),
                    left.z - right.z);
}

bool validatePoint(
    const space_assembly_msgs::ReferenceTrajectoryPoint &point,
    const TrajectoryValidationLimits &limits, double previous_time,
    bool first_point, double *point_time, std::string *detail) {
  const double time = point.time_from_start.toSec();
  if (!finite(time) || time < 0.0 || (!first_point && time <= previous_time)) {
    setDetail(detail, "point_times_must_be_finite_nonnegative_and_strict");
    return false;
  }
  if (!finiteVector(point.pose.position) ||
      !finiteQuaternion(point.pose.orientation)) {
    setDetail(detail, "pose_must_be_finite");
    return false;
  }
  const double orientation_norm = quaternionNorm(point.pose.orientation);
  if (!finite(orientation_norm) ||
      std::abs(orientation_norm - 1.0) >
          limits.quaternion_norm_tolerance) {
    setDetail(detail, "quaternion_must_be_unit_length");
    return false;
  }
  if (!finiteVector(point.body_twist.linear) ||
      !finiteVector(point.body_twist.angular) ||
      !finiteVector(point.body_acceleration.linear) ||
      !finiteVector(point.body_acceleration.angular) ||
      !finiteVector(point.wrench.force) ||
      !finiteVector(point.wrench.torque)) {
    setDetail(detail, "kinematics_and_wrench_must_be_finite");
    return false;
  }
  if (vectorNorm(point.body_twist.linear) > limits.max_linear_twist ||
      vectorNorm(point.body_twist.angular) > limits.max_angular_twist) {
    setDetail(detail, "twist_limit_exceeded");
    return false;
  }
  if (vectorNorm(point.body_acceleration.linear) >
          limits.max_linear_acceleration ||
      vectorNorm(point.body_acceleration.angular) >
          limits.max_angular_acceleration) {
    setDetail(detail, "acceleration_limit_exceeded");
    return false;
  }
  if (vectorNorm(point.wrench.force) > limits.max_force ||
      vectorNorm(point.wrench.torque) > limits.max_torque) {
    setDetail(detail, "wrench_limit_exceeded");
    return false;
  }
  *point_time = time;
  return true;
}

} // namespace

bool validateTrajectory(
    const space_assembly_msgs::ReferenceTrajectory &message,
    const std::string &expected_frame,
    const TrajectoryValidationLimits &limits, const ros::Time &ros_now,
    const TrajectorySteadyClock::time_point &steady_now,
    ValidatedTrajectoryCommand *output, std::string *detail) {
  if (!validLimits(limits)) {
    setDetail(detail, "invalid_validation_limits");
    return false;
  }
  if (expected_frame.empty() || message.header.frame_id != expected_frame) {
    setDetail(detail, "unexpected_base_frame");
    return false;
  }
  if (message.points.empty()) {
    setDetail(detail, "trajectory_has_no_points");
    return false;
  }
  if (message.points.size() > limits.max_points) {
    setDetail(detail, "trajectory_point_limit_exceeded");
    return false;
  }

  double previous_time = 0.0;
  for (std::size_t index = 0; index < message.points.size(); ++index) {
    double point_time = 0.0;
    if (!validatePoint(message.points[index], limits, previous_time,
                       index == 0, &point_time, detail)) {
      return false;
    }
    previous_time = point_time;
  }
  if (previous_time > limits.max_duration) {
    setDetail(detail, "trajectory_duration_limit_exceeded");
    return false;
  }

  double start_offset = 0.0;
  if (!message.header.stamp.isZero()) {
    start_offset = (message.header.stamp - ros_now).toSec();
  }
  if (!finite(start_offset)) {
    setDetail(detail, "trajectory_start_must_be_finite");
    return false;
  }
  if (start_offset < -limits.max_past_start) {
    setDetail(detail, "trajectory_start_too_old");
    return false;
  }
  if (start_offset > limits.max_future_start) {
    setDetail(detail, "trajectory_start_too_far_in_future");
    return false;
  }

  if (output != nullptr) {
    ValidatedTrajectoryCommand candidate;
    candidate.trajectory = message;
    // The source ROS stamp has already been converted to a steady-clock
    // deadline. Keep only a nonzero synthetic origin for the existing sampler.
    candidate.trajectory.header.stamp = ros::Time(1, 0);
    candidate.receipt_steady = steady_now;
    candidate.scheduled_start_steady =
        steady_now + std::chrono::duration_cast<TrajectorySteadyClock::duration>(
                         std::chrono::duration<double>(start_offset));
    candidate.valid = true;
    *output = std::move(candidate);
  }
  setDetail(detail, "ok");
  return true;
}

bool isTrajectoryStartContinuous(
    const ValidatedTrajectoryCommand &candidate,
    const geometry_msgs::Pose &current_pose,
    const geometry_msgs::Twist &current_body_twist,
    const TrajectoryContinuityLimits &limits, std::string *detail) {
  if (!validLimits(limits)) {
    setDetail(detail, "invalid_continuity_limits");
    return false;
  }
  if (!candidate.valid || candidate.trajectory.points.empty()) {
    setDetail(detail, "invalid_candidate");
    return false;
  }
  const auto &start = candidate.trajectory.points.front();
  if (!finiteVector(current_pose.position) ||
      !finiteQuaternion(current_pose.orientation) ||
      !finiteVector(current_body_twist.linear) ||
      !finiteVector(current_body_twist.angular) ||
      !finiteVector(start.pose.position) ||
      !finiteQuaternion(start.pose.orientation) ||
      !finiteVector(start.body_twist.linear) ||
      !finiteVector(start.body_twist.angular)) {
    setDetail(detail, "continuity_state_must_be_finite");
    return false;
  }
  if (differenceNorm(start.pose.position, current_pose.position) >
      limits.max_position_jump) {
    setDetail(detail, "position_jump_limit_exceeded");
    return false;
  }

  const double start_norm = quaternionNorm(start.pose.orientation);
  const double current_norm = quaternionNorm(current_pose.orientation);
  if (!finite(start_norm) || !finite(current_norm) || start_norm <= 0.0 ||
      current_norm <= 0.0) {
    setDetail(detail, "continuity_quaternion_is_invalid");
    return false;
  }
  double quaternion_dot =
      (start.pose.orientation.x * current_pose.orientation.x +
       start.pose.orientation.y * current_pose.orientation.y +
       start.pose.orientation.z * current_pose.orientation.z +
       start.pose.orientation.w * current_pose.orientation.w) /
      (start_norm * current_norm);
  quaternion_dot = std::min(1.0, std::abs(quaternion_dot));
  const double orientation_jump = 2.0 * std::acos(quaternion_dot);
  if (!finite(orientation_jump) ||
      orientation_jump > limits.max_orientation_jump) {
    setDetail(detail, "orientation_jump_limit_exceeded");
    return false;
  }
  if (differenceNorm(start.body_twist.linear, current_body_twist.linear) >
      limits.max_linear_twist_jump) {
    setDetail(detail, "linear_twist_jump_limit_exceeded");
    return false;
  }
  if (differenceNorm(start.body_twist.angular, current_body_twist.angular) >
      limits.max_angular_twist_jump) {
    setDetail(detail, "angular_twist_jump_limit_exceeded");
    return false;
  }

  setDetail(detail, "ok");
  return true;
}

double trajectoryElapsedTime(
    const ValidatedTrajectoryCommand &command,
    const TrajectorySteadyClock::time_point &steady_now) noexcept {
  const double elapsed =
      std::chrono::duration<double>(steady_now - command.scheduled_start_steady)
          .count();
  return std::max(0.0, elapsed);
}

} // namespace space_assembly_control
