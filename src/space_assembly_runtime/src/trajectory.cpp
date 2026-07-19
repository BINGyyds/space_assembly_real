#include "space_assembly_runtime/trajectory.h"

// 解耦轨迹实现

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace space_assembly_runtime {

namespace lie = space_assembly_common::lie_group;

namespace decoupled_trajectory_detail {

double clampUnit(double value) { return std::max(0.0, std::min(1.0, value)); }

} // namespace decoupled_trajectory_detail

DecoupledTrajectory::DecoupledTrajectory(
    const TransformVector &waypoints,
    const std::vector<double> &segment_durations) {
  if (waypoints.size() < 2) {
    throw std::runtime_error(
        "DecoupledTrajectory requires at least two waypoints");
  }
  if (segment_durations.size() != waypoints.size() - 1) {
    throw std::runtime_error(
        "DecoupledTrajectory segment duration count mismatch");
  }

  segments_.reserve(segment_durations.size());
  double segment_start_time = 0.0;
  for (std::size_t index = 0; index < segment_durations.size(); ++index) {
    if (!std::isfinite(segment_durations[index]) ||
        segment_durations[index] <= 0.0) {
      throw std::runtime_error(
          "DecoupledTrajectory segment duration must be finite and positive");
    }

    Segment segment;
    segment.start = waypoints[index];
    segment.goal = waypoints[index + 1];
    segment.position_delta =
        segment.goal.block<3, 1>(0, 3) - segment.start.block<3, 1>(0, 3);
    segment.duration = segment_durations[index];
    segment.start_time = segment_start_time;

    const Eigen::Matrix3d rotation_start = segment.start.block<3, 3>(0, 0);
    const Eigen::Matrix3d rotation_goal = segment.goal.block<3, 3>(0, 0);
    const Eigen::Vector3d rotation_vector =
        lie::logRotation(rotation_start.transpose() * rotation_goal);
    segment.rotation_angle = rotation_vector.norm();
    if (segment.rotation_angle > 1.0e-12) {
      segment.rotation_axis = rotation_vector / segment.rotation_angle;
    }

    segments_.push_back(segment);
    segment_start_time += segment.duration;
  }
  total_duration_ = segment_start_time;
}

double DecoupledTrajectory::duration() const { return total_duration_; }

DecoupledTrajectorySample DecoupledTrajectory::sample(double time) const {
  using namespace decoupled_trajectory_detail;

  if (segments_.empty()) {
    throw std::runtime_error("DecoupledTrajectory has no segments");
  }

  const double clamped_time = std::max(0.0, std::min(time, total_duration_));
  const Segment *active_segment = &segments_.back();
  for (const auto &segment : segments_) {
    if (clamped_time <= segment.start_time + segment.duration + 1.0e-12) {
      active_segment = &segment;
      break;
    }
  }

  const double local_time =
      std::max(0.0, clamped_time - active_segment->start_time);
  const double tau = clampUnit(local_time / active_segment->duration);
  const double tau2 = tau * tau;
  const double tau3 = tau2 * tau;
  const double tau4 = tau3 * tau;
  const double tau5 = tau4 * tau;
  const double alpha = 10.0 * tau3 - 15.0 * tau4 + 6.0 * tau5;
  const double alpha_dot =
      (30.0 * tau2 - 60.0 * tau3 + 30.0 * tau4) / active_segment->duration;
  const double alpha_ddot =
      (60.0 * tau - 180.0 * tau2 + 120.0 * tau3) /
      (active_segment->duration * active_segment->duration);

  DecoupledTrajectorySample sample;
  sample.transform = Eigen::Matrix4d::Identity();

  const Eigen::Vector3d position_start =
      active_segment->start.block<3, 1>(0, 3);
  const Eigen::Matrix3d rotation_start =
      active_segment->start.block<3, 3>(0, 0);
  const Eigen::Vector3d position =
      position_start + alpha * active_segment->position_delta;
  const Eigen::Matrix3d rotation =
      rotation_start *
      lie::expRotation(active_segment->rotation_axis *
                       (alpha * active_segment->rotation_angle));

  sample.transform.block<3, 3>(0, 0) = rotation;
  sample.transform.block<3, 1>(0, 3) = position;

  const Eigen::Vector3d linear_velocity =
      alpha_dot * active_segment->position_delta;
  const Eigen::Vector3d linear_acceleration =
      alpha_ddot * active_segment->position_delta;
  const Eigen::Vector3d angular_velocity_body =
      active_segment->rotation_axis *
      (alpha_dot * active_segment->rotation_angle);
  const Eigen::Vector3d angular_acceleration_body =
      active_segment->rotation_axis *
      (alpha_ddot * active_segment->rotation_angle);

  sample.body_twist.head<3>() = rotation.transpose() * linear_velocity;
  sample.body_twist.tail<3>() = angular_velocity_body;
  sample.body_acceleration.head<3>() =
      rotation.transpose() * linear_acceleration -
      angular_velocity_body.cross(sample.body_twist.head<3>());
  sample.body_acceleration.tail<3>() = angular_acceleration_body;
  sample.finished = time >= total_duration_;
  return sample;
}

} // namespace space_assembly_runtime
// 轨迹基元公共实现

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <geometry_msgs/Accel.h>
#include <geometry_msgs/Twist.h>
#include <space_assembly_common/geometry.h>

namespace space_assembly_runtime {
namespace trajectory_internal {

namespace lie = space_assembly_common::lie_group;
namespace transformations = space_assembly_common::transformations;

std::string resolveMode(const space_assembly_msgs::TrajectoryCommand &command,
                        const YAML::Node &profile) {
  if (command.mode ==
      space_assembly_msgs::TrajectoryCommand::MODE_HOLD_CURRENT_TCP) {
    return "hold_current_tcp";
  }
  if (command.mode ==
      space_assembly_msgs::TrajectoryCommand::MODE_SINGLE_CARTESIAN) {
    return "single_cartesian";
  }
  if (command.mode ==
      space_assembly_msgs::TrajectoryCommand::MODE_MULTI_CARTESIAN) {
    return "multi_cartesian";
  }
  if (!profile || !profile["mode"]) {
    throw std::runtime_error("profile command requires a profile with `mode`");
  }
  return profile["mode"].as<std::string>();
}

bool resolveHoldLastPoint(const CartesianTrajectoryBuilderConfig &config,
                          const space_assembly_msgs::TrajectoryCommand &command,
                          const YAML::Node &profile) {
  return profile["hold_last_point"]
             ? profile["hold_last_point"].as<bool>()
             : command.hold_last_point || config.hold_last_point;
}

double yamlDoubleOrDefault(const YAML::Node &node, const std::string &name,
                           double default_value) {
  return node[name] ? node[name].as<double>() : default_value;
}

std::string yamlStringOrDefault(const YAML::Node &node, const std::string &name,
                                const std::string &default_value) {
  return node[name] ? node[name].as<std::string>() : default_value;
}

bool yamlBoolOrDefault(const YAML::Node &node, const std::string &name,
                       bool default_value) {
  return node[name] ? node[name].as<bool>() : default_value;
}

Eigen::Vector3d yamlVector3(const YAML::Node &node,
                            const std::string &field_name) {
  if (!node.IsSequence() || node.size() != 3) {
    throw std::runtime_error(field_name + " must contain 3 values");
  }
  return Eigen::Vector3d(node[0].as<double>(), node[1].as<double>(),
                         node[2].as<double>());
}

double resolveTrajectoryDt(const CartesianTrajectoryBuilderConfig &config,
                           const YAML::Node &profile,
                           const YAML::Node &primitive) {
  const double value =
      primitive && primitive["trajectory_dt"]
          ? primitive["trajectory_dt"].as<double>()
          : (profile["trajectory_dt"] ? profile["trajectory_dt"].as<double>()
                                      : config.trajectory_dt);
  if (!std::isfinite(value) || value <= 0.0) {
    throw std::runtime_error("trajectory_dt must be finite and positive");
  }
  return std::max(1.0e-4, value);
}

void checkDelta(const CartesianTrajectoryBuilderConfig &config,
                const lie::Vector6d &delta_body) {
  if (config.max_translation_delta > 0.0 &&
      delta_body.head<3>().norm() > config.max_translation_delta) {
    throw std::runtime_error("translation delta exceeds max_translation_delta");
  }
  if (config.max_rotation_delta > 0.0 &&
      delta_body.tail<3>().norm() > config.max_rotation_delta) {
    throw std::runtime_error("rotation delta exceeds max_rotation_delta");
  }
}

space_assembly_msgs::ReferenceTrajectoryPoint
makeTrajectoryPoint(double time_from_start,
                    const DecoupledTrajectorySample &sample) {
  space_assembly_msgs::ReferenceTrajectoryPoint point;
  point.time_from_start = ros::Duration(time_from_start);
  point.pose = transformations::poseFromTransform(sample.transform);
  point.body_twist.linear.x = sample.body_twist[0];
  point.body_twist.linear.y = sample.body_twist[1];
  point.body_twist.linear.z = sample.body_twist[2];
  point.body_twist.angular.x = sample.body_twist[3];
  point.body_twist.angular.y = sample.body_twist[4];
  point.body_twist.angular.z = sample.body_twist[5];
  point.body_acceleration.linear.x = sample.body_acceleration[0];
  point.body_acceleration.linear.y = sample.body_acceleration[1];
  point.body_acceleration.linear.z = sample.body_acceleration[2];
  point.body_acceleration.angular.x = sample.body_acceleration[3];
  point.body_acceleration.angular.y = sample.body_acceleration[4];
  point.body_acceleration.angular.z = sample.body_acceleration[5];
  return point;
}

Eigen::Matrix3d rotationFromRollPitchYaw(const Eigen::Vector3d &rpy) {
  return (Eigen::AngleAxisd(rpy.z(), Eigen::Vector3d::UnitZ()) *
          Eigen::AngleAxisd(rpy.y(), Eigen::Vector3d::UnitY()) *
          Eigen::AngleAxisd(rpy.x(), Eigen::Vector3d::UnitX()))
      .toRotationMatrix();
}

Eigen::Vector3d
angularVelocityFromFiniteDifference(const Eigen::Matrix3d &rotation_prev,
                                    const Eigen::Matrix3d &rotation_current,
                                    const Eigen::Matrix3d &rotation_next,
                                    double dt) {
  if (dt <= 1.0e-12) {
    return Eigen::Vector3d::Zero();
  }
  const Eigen::Matrix3d rotation_dot = (rotation_next - rotation_prev) / dt;
  const Eigen::Matrix3d omega_hat = rotation_dot * rotation_current.transpose();
  const Eigen::Matrix3d skew = 0.5 * (omega_hat - omega_hat.transpose());
  return Eigen::Vector3d(skew(2, 1), skew(0, 2), skew(1, 0));
}

double quinticBlend(double normalized_time) {
  const double tau = std::clamp(normalized_time, 0.0, 1.0);
  const double tau2 = tau * tau;
  const double tau3 = tau2 * tau;
  return 10.0 * tau3 - 15.0 * tau3 * tau + 6.0 * tau3 * tau2;
}

} // namespace trajectory_internal
} // namespace space_assembly_runtime
// 笛卡尔轨迹基元实现

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include <Eigen/Geometry>
#include <space_assembly_common/geometry.h>

namespace space_assembly_runtime {
namespace trajectory_internal {
namespace cartesian_trajectory_primitive_detail {

namespace lie = space_assembly_common::lie_group;
namespace transformations = space_assembly_common::transformations;

Eigen::Quaterniond normalizedQuaternion(Eigen::Quaterniond quaternion,
                                        const std::string &field_name) {
  if (quaternion.norm() <= 1.0e-12) {
    throw std::runtime_error(field_name + " has zero quaternion norm");
  }
  quaternion.normalize();
  if (quaternion.w() < 0.0) {
    quaternion.coeffs() *= -1.0;
  }
  return quaternion;
}

Eigen::Matrix4d makeTransform(const Eigen::Vector3d &position,
                              const Eigen::Quaterniond &orientation) {
  Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
  transform.block<3, 3>(0, 0) = orientation.toRotationMatrix();
  transform.block<3, 1>(0, 3) = position;
  return transform;
}

bool prependCurrentPose(const CartesianTrajectoryBuilderConfig &config,
                        const YAML::Node &profile) {
  return profile["prepend_current_pose"]
             ? profile["prepend_current_pose"].as<bool>()
             : config.prepend_current_pose_to_target_commands;
}

std::vector<double>
segmentDurations(const CartesianTrajectoryBuilderConfig &config,
                 const YAML::Node &profile, std::size_t waypoint_count) {
  const std::size_t segment_count = waypoint_count - 1;
  std::vector<double> durations;
  if (profile["segment_durations"]) {
    const YAML::Node values = profile["segment_durations"];
    if (values.IsSequence()) {
      for (const auto &value : values) {
        durations.push_back(value.as<double>());
      }
    } else {
      durations.push_back(values.as<double>());
    }
  } else {
    durations = config.default_segment_durations;
  }
  if (durations.size() == 1 && segment_count > 1) {
    durations.assign(segment_count, durations.front());
  }
  if (durations.size() != segment_count) {
    throw std::runtime_error(
        "segment_durations must be scalar or match segment count");
  }
  for (double duration : durations) {
    if (!std::isfinite(duration) || duration <= 0.0) {
      throw std::runtime_error("segment durations must be finite and positive");
    }
  }
  return durations;
}

Eigen::Matrix4d
finalTransform(const CartesianTrajectoryBuilderConfig &config,
               const space_assembly_msgs::TrajectoryCommand &command,
               const YAML::Node &profile,
               const Eigen::Matrix4d &start_transform) {
  if (command.target_type ==
      space_assembly_msgs::TrajectoryCommand::TARGET_TYPE_ABSOLUTE) {
    if (!command.header.frame_id.empty() &&
        command.header.frame_id != config.base_frame_id) {
      throw std::runtime_error(
          "absolute target frame must match base_frame_id");
    }
    const Eigen::Matrix4d target =
        transformations::transformFromPose(command.target_pose);
    checkDelta(config, lie::logTransform(start_transform.inverse() * target));
    return target;
  }

  lie::Vector6d delta = lie::Vector6d::Zero();
  if (profile["relative_delta_body"]) {
    const YAML::Node values = profile["relative_delta_body"];
    if (!values.IsSequence() || values.size() != lie::kTaskDof) {
      throw std::runtime_error(
          "profile.relative_delta_body must contain 6 values");
    }
    for (std::size_t index = 0; index < lie::kTaskDof; ++index) {
      delta[static_cast<Eigen::Index>(index)] = values[index].as<double>();
    }
  } else {
    for (std::size_t index = 0; index < lie::kTaskDof; ++index) {
      delta[static_cast<Eigen::Index>(index)] =
          command.relative_delta_body[index];
    }
  }
  checkDelta(config, delta);
  return start_transform * lie::expTransform(delta);
}

DecoupledTrajectory::TransformVector
yamlWaypoints(const YAML::Node &nodes, std::uint8_t target_type,
              const std::string &orientation_type,
              const Eigen::Matrix4d &start_transform) {
  if (!nodes.IsSequence()) {
    throw std::runtime_error("profile.waypoints must be a sequence");
  }
  if (!orientation_type.empty() && orientation_type != "quaternion_xyzw" &&
      orientation_type != "rotation_vector") {
    throw std::runtime_error(
        "profile.orientation_type must be `quaternion_xyzw` or "
        "`rotation_vector`");
  }
  DecoupledTrajectory::TransformVector waypoints;
  for (const auto &node : nodes) {
    if (!node["position"] || !node["orientation"]) {
      throw std::runtime_error(
          "waypoint must contain position and orientation");
    }
    const Eigen::Vector3d position =
        yamlVector3(node["position"], "waypoint.position");
    const YAML::Node orientation_node = node["orientation"];
    Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
    const bool quaternion_orientation =
        orientation_type == "quaternion_xyzw" ||
        (orientation_type.empty() && orientation_node.IsSequence() &&
         orientation_node.size() == 4);
    const bool rotation_vector_orientation =
        orientation_type == "rotation_vector" ||
        (orientation_type.empty() && orientation_node.IsSequence() &&
         orientation_node.size() == 3 &&
         target_type == space_assembly_msgs::TrajectoryCommand::
                            TARGET_TYPE_RELATIVE_TO_CURRENT_TCP);
    if (quaternion_orientation && orientation_node.IsSequence() &&
        orientation_node.size() == 4) {
      orientation = normalizedQuaternion(
          Eigen::Quaterniond(orientation_node[3].as<double>(),
                             orientation_node[0].as<double>(),
                             orientation_node[1].as<double>(),
                             orientation_node[2].as<double>()),
          "waypoint.orientation");
    } else if (rotation_vector_orientation && orientation_node.IsSequence() &&
               orientation_node.size() == 3) {
      orientation =
          normalizedQuaternion(Eigen::Quaterniond(lie::expRotation(yamlVector3(
                                   orientation_node, "waypoint.orientation"))),
                               "waypoint.orientation");
    } else {
      throw std::runtime_error(
          "waypoint.orientation does not match profile.orientation_type");
    }

    const Eigen::Matrix4d waypoint = makeTransform(position, orientation);
    waypoints.push_back(target_type == space_assembly_msgs::TrajectoryCommand::
                                           TARGET_TYPE_RELATIVE_TO_CURRENT_TCP
                            ? start_transform * waypoint
                            : waypoint);
  }
  return waypoints;
}

std::uint8_t
profileWaypointTargetType(const CartesianTrajectoryBuilderConfig &config,
                          const space_assembly_msgs::TrajectoryCommand &command,
                          const YAML::Node &profile) {
  if (!profile["frame_id"]) {
    return command.target_type;
  }
  const std::string frame_id = profile["frame_id"].as<std::string>();
  if (frame_id != config.base_frame_id) {
    throw std::runtime_error(
        "profile.frame_id must match the configured base_frame_id");
  }
  return space_assembly_msgs::TrajectoryCommand::TARGET_TYPE_ABSOLUTE;
}

DecoupledTrajectory::TransformVector
resolveWaypoints(const CartesianTrajectoryBuilderConfig &config,
                 const space_assembly_msgs::TrajectoryCommand &command,
                 const YAML::Node &profile,
                 const Eigen::Matrix4d &start_transform) {
  DecoupledTrajectory::TransformVector waypoints;
  if (!command.waypoints.empty()) {
    waypoints.push_back(start_transform);
    for (const auto &entry : command.waypoints) {
      const Eigen::Matrix4d waypoint =
          transformations::transformFromPose(entry.pose);
      waypoints.push_back(command.target_type ==
                                  space_assembly_msgs::TrajectoryCommand::
                                      TARGET_TYPE_RELATIVE_TO_CURRENT_TCP
                              ? start_transform * waypoint
                              : waypoint);
    }
    return waypoints;
  }
  if (profile["waypoints"]) {
    const std::uint8_t target_type =
        profileWaypointTargetType(config, command, profile);
    const std::string orientation_type =
        profile["orientation_type"]
            ? profile["orientation_type"].as<std::string>()
            : std::string{};
    waypoints = yamlWaypoints(profile["waypoints"], target_type,
                              orientation_type, start_transform);
    if (prependCurrentPose(config, profile) || waypoints.size() == 1) {
      waypoints.insert(waypoints.begin(), start_transform);
    }
    return waypoints;
  }

  const Eigen::Matrix4d target =
      finalTransform(config, command, profile, start_transform);
  waypoints.push_back(start_transform);
  if (lie::logTransform(start_transform.inverse() * target).norm() > 1.0e-9) {
    waypoints.push_back(target);
  }
  return waypoints;
}

} // namespace cartesian_trajectory_primitive_detail

void appendHold(const CartesianTrajectoryBuilderConfig &config,
                const Eigen::Matrix4d &start_transform,
                space_assembly_msgs::ReferenceTrajectory *trajectory) {
  using namespace cartesian_trajectory_primitive_detail;

  DecoupledTrajectorySample sample;
  sample.transform = start_transform;
  trajectory->points.push_back(makeTrajectoryPoint(0.0, sample));
  if (config.hold_command_duration > 0.0) {
    trajectory->points.push_back(
        makeTrajectoryPoint(config.hold_command_duration, sample));
  }
}

void appendCartesian(const CartesianTrajectoryBuilderConfig &config,
                     const space_assembly_msgs::TrajectoryCommand &command,
                     const YAML::Node &profile,
                     const Eigen::Matrix4d &start_transform,
                     space_assembly_msgs::ReferenceTrajectory *trajectory) {
  using namespace cartesian_trajectory_primitive_detail;

  const auto waypoints =
      resolveWaypoints(config, command, profile, start_transform);
  if (waypoints.size() < 2) {
    appendHold(config, start_transform, trajectory);
    return;
  }
  for (std::size_t index = 1; index < waypoints.size(); ++index) {
    checkDelta(config, lie::logTransform(waypoints[index - 1].inverse() *
                                         waypoints[index]));
  }

  const std::vector<double> durations =
      segmentDurations(config, profile, waypoints.size());
  const double dt = resolveTrajectoryDt(config, profile);
  const DecoupledTrajectory decoupled(waypoints, durations);
  const std::size_t steps =
      static_cast<std::size_t>(std::ceil(decoupled.duration() / dt));
  for (std::size_t index = 0; index <= steps; ++index) {
    const double time =
        index == steps
            ? decoupled.duration()
            : std::min(decoupled.duration(), static_cast<double>(index) * dt);
    trajectory->points.push_back(
        makeTrajectoryPoint(time, decoupled.sample(time)));
  }
}

} // namespace trajectory_internal
} // namespace space_assembly_runtime
// 圆轨迹基元实现

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace space_assembly_runtime {
namespace trajectory_internal {

namespace circle_trajectory_primitive_detail {
constexpr double kPi = 3.14159265358979323846;
} // namespace circle_trajectory_primitive_detail

void appendCircle(const CartesianTrajectoryBuilderConfig &config,
                  const YAML::Node &profile,
                  const Eigen::Matrix4d &start_transform,
                  space_assembly_msgs::ReferenceTrajectory *trajectory) {
  using namespace circle_trajectory_primitive_detail;

  const YAML::Node circle = profile["circle"];
  if (!circle || !circle.IsMap()) {
    throw std::runtime_error("circle_xy profile requires a `circle` map");
  }

  const double radius = yamlDoubleOrDefault(circle, "radius", 0.1);
  const double approach_duration =
      yamlDoubleOrDefault(circle, "approach_duration", 5.0);
  const double duration = yamlDoubleOrDefault(circle, "duration", 20.0);
  const double return_duration =
      yamlDoubleOrDefault(circle, "return_duration", 5.0);
  const double revolutions = yamlDoubleOrDefault(circle, "revolutions", 1.0);
  const double start_phase = yamlDoubleOrDefault(circle, "start_phase", 0.0);
  const std::string direction = yamlStringOrDefault(circle, "direction", "ccw");
  const double direction_sign = direction == "cw" ? -1.0 : 1.0;
  if (direction != "cw" && direction != "ccw") {
    throw std::runtime_error("circle.direction must be `cw` or `ccw`");
  }
  if (!std::isfinite(radius) || radius <= 0.0 || !std::isfinite(duration) ||
      duration <= 0.0 || !std::isfinite(revolutions) || revolutions <= 0.0 ||
      !std::isfinite(start_phase)) {
    throw std::runtime_error(
        "circle radius, duration, revolutions and phase must be valid");
  }
  if (!std::isfinite(approach_duration) || approach_duration < 0.0 ||
      !std::isfinite(return_duration) || return_duration < 0.0) {
    throw std::runtime_error(
        "circle approach/return durations must be finite and non-negative");
  }
  if (approach_duration <= 1.0e-9) {
    throw std::runtime_error(
        "circle.approach_duration must be positive to avoid a start pose jump");
  }

  const double dt = resolveTrajectoryDt(config, profile, circle);
  const Eigen::Vector3d center = start_transform.block<3, 1>(0, 3);
  const Eigen::Matrix3d rotation = start_transform.block<3, 3>(0, 0);
  const Eigen::Vector3d local_start(radius * std::cos(start_phase),
                                    radius * std::sin(start_phase), 0.0);
  Eigen::Matrix4d circle_start = start_transform;
  circle_start.block<3, 1>(0, 3) = center + rotation * local_start;

  const DecoupledTrajectory approach({start_transform, circle_start},
                                     {approach_duration});
  const std::size_t approach_steps =
      static_cast<std::size_t>(std::ceil(approach_duration / dt));
  for (std::size_t index = 0; index < approach_steps; ++index) {
    const double time =
        std::min(approach_duration, static_cast<double>(index) * dt);
    trajectory->points.push_back(
        makeTrajectoryPoint(time, approach.sample(time)));
  }

  const std::size_t circle_steps =
      static_cast<std::size_t>(std::ceil(duration / dt));
  for (std::size_t index = 0; index <= circle_steps; ++index) {
    const double local_time =
        index == circle_steps
            ? duration
            : std::min(duration, static_cast<double>(index) * dt);
    const double tau = std::clamp(local_time / duration, 0.0, 1.0);
    const double tau2 = tau * tau;
    const double tau3 = tau2 * tau;
    const double tau4 = tau3 * tau;
    const double alpha = 10.0 * tau3 - 15.0 * tau4 + 6.0 * tau4 * tau;
    const double alpha_dot =
        (30.0 * tau2 - 60.0 * tau3 + 30.0 * tau4) / duration;
    const double alpha_ddot =
        (60.0 * tau - 180.0 * tau2 + 120.0 * tau3) / (duration * duration);
    const double phase =
        start_phase + direction_sign * 2.0 * kPi * revolutions * alpha;
    const double phase_dot =
        direction_sign * 2.0 * kPi * revolutions * alpha_dot;
    const double phase_ddot =
        direction_sign * 2.0 * kPi * revolutions * alpha_ddot;

    const Eigen::Vector3d local_position(radius * std::cos(phase),
                                         radius * std::sin(phase), 0.0);
    const Eigen::Vector3d local_first(-radius * std::sin(phase),
                                      radius * std::cos(phase), 0.0);
    const Eigen::Vector3d local_second(-radius * std::cos(phase),
                                       -radius * std::sin(phase), 0.0);
    const Eigen::Vector3d world_velocity = rotation * (local_first * phase_dot);
    const Eigen::Vector3d world_acceleration =
        rotation *
        (local_second * phase_dot * phase_dot + local_first * phase_ddot);

    DecoupledTrajectorySample sample;
    sample.transform = start_transform;
    sample.transform.block<3, 1>(0, 3) = center + rotation * local_position;
    sample.body_twist.head<3>() = rotation.transpose() * world_velocity;
    sample.body_acceleration.head<3>() =
        rotation.transpose() * world_acceleration;
    trajectory->points.push_back(
        makeTrajectoryPoint(approach_duration + local_time, sample));
  }

  if (return_duration > 1.0e-9) {
    const double final_phase =
        start_phase + direction_sign * 2.0 * kPi * revolutions;
    Eigen::Matrix4d circle_end = start_transform;
    circle_end.block<3, 1>(0, 3) =
        center + rotation * Eigen::Vector3d(radius * std::cos(final_phase),
                                            radius * std::sin(final_phase),
                                            0.0);
    const DecoupledTrajectory return_trajectory({circle_end, start_transform},
                                                {return_duration});
    const std::size_t return_steps =
        static_cast<std::size_t>(std::ceil(return_duration / dt));
    const double return_start = approach_duration + duration;
    for (std::size_t index = 1; index <= return_steps; ++index) {
      const double local_time =
          index == return_steps
              ? return_duration
              : std::min(return_duration, static_cast<double>(index) * dt);
      trajectory->points.push_back(makeTrajectoryPoint(
          return_start + local_time, return_trajectory.sample(local_time)));
    }
  }
}

} // namespace trajectory_internal
} // namespace space_assembly_runtime
// 螺旋轨迹基元实现

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include <space_assembly_common/geometry.h>

namespace space_assembly_runtime {
namespace trajectory_internal {

namespace spiral_trajectory_primitive_detail {

namespace lie = space_assembly_common::lie_group;
namespace transformations = space_assembly_common::transformations;
constexpr double kPi = 3.14159265358979323846;

struct SpiralOptions {
  double approach_z = 0.02;
  double approach_duration = 4.0;
  double stage1_duration = 4.0;
  double stage2_duration = 6.0;
  double return_duration = 4.0;
  double stage1_z = 0.001;
  double stage2_z = 0.0;
  double stage1_radius = 0.06;
  double stage2_radius = 0.02;
  double frequency = 0.4;
  Eigen::Vector3d stage1_rotation_amplitude =
      Eigen::Vector3d::Constant(0.174533);
  Eigen::Vector3d stage2_rotation_amplitude =
      Eigen::Vector3d(0.104720, 0.104720, 0.174533);
  Eigen::Vector3d rotation_frequency = Eigen::Vector3d(0.4, 0.4, 0.5);
  Eigen::Vector3d rotation_phase = Eigen::Vector3d::Zero();
  double phase = 0.0;
  double dt = 0.005;
};

SpiralOptions parseOptions(const CartesianTrajectoryBuilderConfig &config,
                           const YAML::Node &profile) {
  const YAML::Node spiral = profile["spiral"];
  if (!spiral || !spiral.IsMap()) {
    throw std::runtime_error(
        "spiral_exploration profile requires a `spiral` map");
  }
  if (yamlBoolOrDefault(spiral, "random_phase", false)) {
    throw std::runtime_error("spiral.random_phase=true is not supported for "
                             "reproducible real-robot runs");
  }

  SpiralOptions output;
  output.approach_z =
      yamlDoubleOrDefault(spiral, "approach_z", output.approach_z);
  output.approach_duration = yamlDoubleOrDefault(spiral, "approach_duration",
                                                 output.approach_duration);
  output.stage1_duration =
      yamlDoubleOrDefault(spiral, "stage1_duration", output.stage1_duration);
  output.stage2_duration =
      yamlDoubleOrDefault(spiral, "stage2_duration", output.stage2_duration);
  output.return_duration =
      yamlDoubleOrDefault(spiral, "return_duration", output.return_duration);
  output.stage1_z = yamlDoubleOrDefault(spiral, "stage1_z", output.stage1_z);
  output.stage2_z = yamlDoubleOrDefault(spiral, "stage2_z", output.stage2_z);
  output.stage1_radius =
      yamlDoubleOrDefault(spiral, "stage1_radius", output.stage1_radius);
  output.stage2_radius =
      yamlDoubleOrDefault(spiral, "stage2_radius", output.stage2_radius);
  output.frequency =
      yamlDoubleOrDefault(spiral, "spiral_frequency", output.frequency);
  output.phase = yamlDoubleOrDefault(spiral, "spiral_phase", output.phase);
  output.dt = resolveTrajectoryDt(config, profile, spiral);
  if (spiral["stage1_rotation_amplitude"]) {
    output.stage1_rotation_amplitude =
        yamlVector3(spiral["stage1_rotation_amplitude"],
                    "spiral.stage1_rotation_amplitude");
  }
  if (spiral["stage2_rotation_amplitude"]) {
    output.stage2_rotation_amplitude =
        yamlVector3(spiral["stage2_rotation_amplitude"],
                    "spiral.stage2_rotation_amplitude");
  }
  if (spiral["rotation_frequency"]) {
    output.rotation_frequency =
        yamlVector3(spiral["rotation_frequency"], "spiral.rotation_frequency");
  }
  if (spiral["rotation_phase"]) {
    output.rotation_phase =
        yamlVector3(spiral["rotation_phase"], "spiral.rotation_phase");
  }

  if (!std::isfinite(output.approach_duration) ||
      output.approach_duration < 0.0 ||
      !std::isfinite(output.return_duration) || output.return_duration < 0.0 ||
      !std::isfinite(output.stage1_duration) || output.stage1_duration <= 0.0 ||
      !std::isfinite(output.stage2_duration) || output.stage2_duration <= 0.0) {
    throw std::runtime_error("spiral durations are invalid");
  }
  if (std::abs(output.approach_z) > 1.0e-12 &&
      output.approach_duration <= 1.0e-9) {
    throw std::runtime_error("spiral.approach_duration must be positive when "
                             "approach_z is non-zero");
  }
  if (!std::isfinite(output.stage1_radius) || output.stage1_radius < 0.0 ||
      !std::isfinite(output.stage2_radius) || output.stage2_radius < 0.0 ||
      !std::isfinite(output.frequency) || !std::isfinite(output.phase) ||
      !output.stage1_rotation_amplitude.allFinite() ||
      !output.stage2_rotation_amplitude.allFinite() ||
      !output.rotation_frequency.allFinite() ||
      !output.rotation_phase.allFinite()) {
    throw std::runtime_error(
        "spiral parameters must be finite and radii non-negative");
  }
  return output;
}

Eigen::Matrix4d sampleTransform(const Eigen::Matrix4d &reference,
                                const SpiralOptions &options, double elapsed) {
  const double exploration_duration =
      options.stage1_duration + options.stage2_duration;
  double radius = 0.0;
  double z = 0.0;
  Eigen::Vector3d amplitude = Eigen::Vector3d::Zero();
  if (elapsed < options.stage1_duration) {
    const double blend = quinticBlend(elapsed / options.stage1_duration);
    radius = options.stage1_radius * blend;
    z = options.approach_z + blend * (options.stage1_z - options.approach_z);
    amplitude = options.stage1_rotation_amplitude * blend;
  } else {
    const double blend = quinticBlend((elapsed - options.stage1_duration) /
                                      options.stage2_duration);
    radius = options.stage1_radius +
             blend * (options.stage2_radius - options.stage1_radius);
    z = options.stage1_z + blend * (options.stage2_z - options.stage1_z);
    amplitude = options.stage1_rotation_amplitude +
                blend * (options.stage2_rotation_amplitude -
                         options.stage1_rotation_amplitude);
  }

  const double phase_time =
      exploration_duration * quinticBlend(elapsed / exploration_duration);
  const double phase =
      options.phase + 2.0 * kPi * options.frequency * phase_time;
  const Eigen::Vector3d rotation_phase =
      2.0 * kPi * options.rotation_frequency * phase_time +
      options.rotation_phase;
  const Eigen::Vector3d rpy(amplitude.x() * std::sin(rotation_phase.x()),
                            amplitude.y() * std::sin(rotation_phase.y()),
                            amplitude.z() * std::sin(rotation_phase.z()));

  Eigen::Matrix4d relative = Eigen::Matrix4d::Identity();
  relative.block<3, 3>(0, 0) = rotationFromRollPitchYaw(rpy);
  relative.block<3, 1>(0, 3) =
      Eigen::Vector3d(radius * std::cos(phase), radius * std::sin(phase), z);
  return reference * relative;
}

} // namespace spiral_trajectory_primitive_detail

void appendSpiral(const CartesianTrajectoryBuilderConfig &config,
                  const YAML::Node &profile,
                  const Eigen::Matrix4d &start_transform,
                  space_assembly_msgs::ReferenceTrajectory *trajectory) {
  using namespace spiral_trajectory_primitive_detail;

  const SpiralOptions options = parseOptions(config, profile);
  const double exploration_duration =
      options.stage1_duration + options.stage2_duration;

  Eigen::Matrix4d approach_transform = start_transform;
  approach_transform.block<3, 1>(0, 3) +=
      start_transform.block<3, 3>(0, 0) *
      Eigen::Vector3d(0.0, 0.0, options.approach_z);
  if (options.approach_duration > 1.0e-9) {
    const DecoupledTrajectory approach({start_transform, approach_transform},
                                       {options.approach_duration});
    const std::size_t steps = static_cast<std::size_t>(
        std::ceil(options.approach_duration / options.dt));
    for (std::size_t index = 0; index < steps; ++index) {
      const double time = std::min(options.approach_duration,
                                   static_cast<double>(index) * options.dt);
      trajectory->points.push_back(
          makeTrajectoryPoint(time, approach.sample(time)));
    }
  }

  const std::size_t steps =
      static_cast<std::size_t>(std::ceil(exploration_duration / options.dt));
  std::vector<double> times;
  std::vector<Eigen::Matrix4d, Eigen::aligned_allocator<Eigen::Matrix4d>>
      transforms;
  times.reserve(steps + 1);
  transforms.reserve(steps + 1);
  for (std::size_t index = 0; index <= steps; ++index) {
    const double time = index == steps
                            ? exploration_duration
                            : std::min(exploration_duration,
                                       static_cast<double>(index) * options.dt);
    times.push_back(time);
    transforms.push_back(sampleTransform(start_transform, options, time));
  }

  std::vector<lie::Vector6d> world_twists(times.size(), lie::Vector6d::Zero());
  std::vector<lie::Vector6d> world_accelerations(times.size(),
                                                 lie::Vector6d::Zero());
  for (std::size_t index = 1; index + 1 < times.size(); ++index) {
    const double dt = times[index + 1] - times[index - 1];
    world_twists[index].head<3>() = (transforms[index + 1].block<3, 1>(0, 3) -
                                     transforms[index - 1].block<3, 1>(0, 3)) /
                                    dt;
    world_twists[index].tail<3>() = angularVelocityFromFiniteDifference(
        transforms[index - 1].block<3, 3>(0, 0),
        transforms[index].block<3, 3>(0, 0),
        transforms[index + 1].block<3, 3>(0, 0), dt);
  }
  for (std::size_t index = 1; index + 1 < times.size(); ++index) {
    const double dt = times[index + 1] - times[index - 1];
    world_accelerations[index] =
        (world_twists[index + 1] - world_twists[index - 1]) / dt;
  }

  for (std::size_t index = 0; index < times.size(); ++index) {
    DecoupledTrajectorySample sample;
    sample.transform = transforms[index];
    const Eigen::Matrix3d rotation = sample.transform.block<3, 3>(0, 0);
    sample.body_twist = transformations::bodyGeometricTwistFromWorld(
        sample.transform, world_twists[index]);
    sample.body_acceleration.head<3>() =
        rotation.transpose() * world_accelerations[index].head<3>() -
        sample.body_twist.tail<3>().cross(sample.body_twist.head<3>());
    sample.body_acceleration.tail<3>() =
        rotation.transpose() * world_accelerations[index].tail<3>();
    trajectory->points.push_back(
        makeTrajectoryPoint(options.approach_duration + times[index], sample));
  }

  if (options.return_duration > 1.0e-9) {
    const DecoupledTrajectory return_trajectory(
        {transforms.back(), start_transform}, {options.return_duration});
    const std::size_t return_steps = static_cast<std::size_t>(
        std::ceil(options.return_duration / options.dt));
    const double return_start =
        options.approach_duration + exploration_duration;
    for (std::size_t index = 1; index <= return_steps; ++index) {
      const double time =
          index == return_steps
              ? options.return_duration
              : std::min(options.return_duration,
                         static_cast<double>(index) * options.dt);
      trajectory->points.push_back(makeTrajectoryPoint(
          return_start + time, return_trajectory.sample(time)));
    }
  }
}

} // namespace trajectory_internal
} // namespace space_assembly_runtime
// 笛卡尔轨迹构建实现

#include <algorithm>
#include <stdexcept>
#include <utility>

#include <ros/ros.h>


namespace space_assembly_runtime {

namespace primitive = trajectory_internal;

CartesianTrajectoryBuilder::CartesianTrajectoryBuilder(
    CartesianTrajectoryBuilderConfig config)
    : config_(std::move(config)) {
  if (config_.base_frame_id.empty()) {
    throw std::runtime_error("Cartesian trajectory base_frame_id is empty");
  }
  if (config_.backend != "decoupled") {
    throw std::runtime_error("unsupported Cartesian trajectory backend: " +
                             config_.backend);
  }
  config_.trajectory_dt = std::max(1.0e-4, config_.trajectory_dt);
  config_.trajectory_start_delay =
      std::max(0.0, config_.trajectory_start_delay);
  config_.hold_command_duration = std::max(0.0, config_.hold_command_duration);
  if (config_.default_segment_durations.empty()) {
    config_.default_segment_durations.push_back(10.0);
  }
  for (double &duration : config_.default_segment_durations) {
    duration = std::max(1.0e-3, duration);
  }
}

space_assembly_msgs::ReferenceTrajectory CartesianTrajectoryBuilder::build(
    const CartesianTrajectoryRequest &request) const {
  const auto &command = request.command;
  YAML::Node profile = request.profile ? YAML::Clone(request.profile)
                                       : YAML::Node(YAML::NodeType::Map);
  if (!command.waypoints.empty()) {
    YAML::Node durations(YAML::NodeType::Sequence);
    for (const auto &waypoint : command.waypoints) {
      durations.push_back(waypoint.duration_from_previous.toSec());
    }
    profile["segment_durations"] = durations;
  }

  space_assembly_msgs::ReferenceTrajectory trajectory;
  trajectory.header.stamp =
      ros::Time::now() + ros::Duration(config_.trajectory_start_delay);
  trajectory.header.frame_id = config_.base_frame_id;
  trajectory.trajectory_id =
      command.command_id.empty() ? "planner_command" : command.command_id;
  trajectory.hold_last_point =
      primitive::resolveHoldLastPoint(config_, command, profile);

  const std::string mode = primitive::resolveMode(command, profile);
  if (mode == "hold_current_tcp") {
    primitive::appendHold(config_, request.start_transform, &trajectory);
  } else if (mode == "single_cartesian") {
    primitive::appendCartesian(config_, command, profile,
                               request.start_transform, &trajectory);
  } else if (mode == "multi_cartesian") {
    if (!profile["waypoints"] && command.waypoints.empty()) {
      throw std::runtime_error(
          "multi_cartesian requires profile or command waypoints");
    }
    primitive::appendCartesian(config_, command, profile,
                               request.start_transform, &trajectory);
  } else if (mode == "circle_xy") {
    primitive::appendCircle(config_, profile, request.start_transform,
                            &trajectory);
  } else if (mode == "spiral_exploration") {
    primitive::appendSpiral(config_, profile, request.start_transform,
                            &trajectory);
  } else {
    throw std::runtime_error("unsupported planner mode: " + mode);
  }

  if (trajectory.points.empty()) {
    throw std::runtime_error("trajectory primitive generated no points");
  }
  return trajectory;
}

} // namespace space_assembly_runtime
// 轨迹配置加载实现

#include <stdexcept>

#include <xmlrpcpp/XmlRpcValue.h>

namespace space_assembly_runtime {
namespace profile_loader_detail {

YAML::Node xmlRpcToYaml(const XmlRpc::XmlRpcValue &value) {
  switch (value.getType()) {
  case XmlRpc::XmlRpcValue::TypeBoolean:
    return YAML::Node(static_cast<bool>(value));
  case XmlRpc::XmlRpcValue::TypeInt:
    return YAML::Node(static_cast<int>(value));
  case XmlRpc::XmlRpcValue::TypeDouble:
    return YAML::Node(static_cast<double>(value));
  case XmlRpc::XmlRpcValue::TypeString:
    return YAML::Node(static_cast<std::string>(value));
  case XmlRpc::XmlRpcValue::TypeArray: {
    YAML::Node output(YAML::NodeType::Sequence);
    for (int index = 0; index < value.size(); ++index) {
      output.push_back(xmlRpcToYaml(value[index]));
    }
    return output;
  }
  case XmlRpc::XmlRpcValue::TypeStruct: {
    YAML::Node output(YAML::NodeType::Map);
    for (auto iterator = value.begin(); iterator != value.end(); ++iterator) {
      output[iterator->first] = xmlRpcToYaml(iterator->second);
    }
    return output;
  }
  default:
    return YAML::Node();
  }
}

} // namespace profile_loader_detail

YAML::Node readYamlParameter(const ros::NodeHandle &node_handle,
                             const std::string &name) {
  using namespace profile_loader_detail;

  XmlRpc::XmlRpcValue value;
  if (!node_handle.getParam(name, value)) {
    return YAML::Node();
  }
  return xmlRpcToYaml(value);
}

} // namespace space_assembly_runtime
