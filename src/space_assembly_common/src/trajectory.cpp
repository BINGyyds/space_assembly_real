#include "space_assembly_common/trajectory.h"

// 参考轨迹采样实现。
#include <algorithm>
#include <iterator>

namespace space_assembly_common {
namespace reference_trajectory {
namespace {

ReferenceTrajectorySample
pointFromMessage(const space_assembly_msgs::ReferenceTrajectoryPoint &point) {
  ReferenceTrajectorySample sample;
  sample.elapsed = point.time_from_start.toSec();
  sample.transform = transformations::transformFromPose(point.pose);
  sample.body_twist = transformations::vectorFromTwist(point.body_twist);
  sample.body_acceleration =
      transformations::vectorFromAccel(point.body_acceleration);
  sample.axial_contact_support = point.axial_contact_support;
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
  // 仅在相邻点均允许时启用，进入撤离区间后立即关闭补偿。
  result.axial_contact_support =
      lower_sample.axial_contact_support && upper_sample.axial_contact_support;
  *output = result;
  return true;
}

} // namespace reference_trajectory
} // namespace space_assembly_common
