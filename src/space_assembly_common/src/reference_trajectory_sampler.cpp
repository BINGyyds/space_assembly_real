#include "space_assembly_common/reference_trajectory_sampler.h"

#include <algorithm>
#include <iterator>

#include "space_assembly_common/transformations.h"

namespace space_assembly_common {
namespace reference_trajectory {
namespace {

template <typename VectorType>
bool interpolateOptional(bool has_start, const VectorType &start, bool has_end,
                         const VectorType &end, double alpha,
                         VectorType *output) {
  if (has_start && has_end) {
    *output = (1.0 - alpha) * start + alpha * end;
    return true;
  }
  if (alpha < 0.5 && has_start) {
    *output = start;
    return true;
  }
  if (has_end) {
    *output = end;
    return true;
  }
  if (has_start) {
    *output = start;
    return true;
  }
  *output = VectorType::Zero();
  return false;
}

ReferenceTrajectorySample
pointFromMessage(const space_assembly_msgs::ReferenceTrajectoryPoint &point) {
  ReferenceTrajectorySample sample;
  sample.elapsed = point.time_from_start.toSec();
  sample.transform = transformations::transformFromPose(point.pose);
  sample.body_twist = transformations::vectorFromTwist(point.body_twist);
  sample.body_acceleration =
      transformations::vectorFromAccel(point.body_acceleration);
  sample.has_feedforward_wrench = point.has_wrench;
  if (sample.has_feedforward_wrench) {
    sample.feedforward_wrench_desired_tool =
        transformations::vectorFromWrench(point.wrench);
  }
  return sample;
}

} // namespace

bool sample(const space_assembly_msgs::ReferenceTrajectory &trajectory,
            const ros::Time &time, double command_timeout,
            ReferenceTrajectorySample *output) {
  if (output == nullptr || trajectory.points.empty()) {
    return false;
  }

  const double elapsed =
      trajectory.header.stamp.isZero()
          ? 0.0
          : std::max(0.0, (time - trajectory.header.stamp).toSec());
  const auto &points = trajectory.points;
  const double first_time = points.front().time_from_start.toSec();
  const double last_time = points.back().time_from_start.toSec();

  if (elapsed <= first_time) {
    *output = pointFromMessage(points.front());
    output->elapsed = 0.0;
    return true;
  }
  if (elapsed >= last_time) {
    if (!trajectory.hold_last_point &&
        (command_timeout <= 0.0 || elapsed - last_time > command_timeout)) {
      return false;
    }
    *output = pointFromMessage(points.back());
    output->elapsed = elapsed;
    return true;
  }

  const auto upper =
      std::lower_bound(points.begin(), points.end(), elapsed,
                       [](const auto &point, double seconds) {
                         return point.time_from_start.toSec() < seconds;
                       });
  const auto lower = std::prev(upper);
  const double lower_time = lower->time_from_start.toSec();
  const double upper_time = upper->time_from_start.toSec();
  const double alpha = upper_time - lower_time > 1.0e-9
                           ? (elapsed - lower_time) / (upper_time - lower_time)
                           : 1.0;

  const ReferenceTrajectorySample lower_sample = pointFromMessage(*lower);
  const ReferenceTrajectorySample upper_sample = pointFromMessage(*upper);
  ReferenceTrajectorySample result;
  result.elapsed = elapsed;
  result.transform = transformations::interpolateTransform(
      lower_sample.transform, upper_sample.transform, alpha);
  result.body_twist =
      (1.0 - alpha) * lower_sample.body_twist + alpha * upper_sample.body_twist;
  result.body_acceleration = (1.0 - alpha) * lower_sample.body_acceleration +
                             alpha * upper_sample.body_acceleration;
  result.has_feedforward_wrench = interpolateOptional(
      lower_sample.has_feedforward_wrench,
      lower_sample.feedforward_wrench_desired_tool,
      upper_sample.has_feedforward_wrench,
      upper_sample.feedforward_wrench_desired_tool, alpha,
      &result.feedforward_wrench_desired_tool);
  *output = result;
  return true;
}

} // namespace reference_trajectory
} // namespace space_assembly_common
