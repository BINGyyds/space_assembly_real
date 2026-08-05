#include "space_assembly_runtime/trajectory.h"

// 解耦轨迹实现

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iterator>
#include <limits>
#include <random>
#include <sstream>
#include <stdexcept>
#include <unordered_map>

namespace space_assembly_runtime {

SpiralEpisodeParameterVector
generateSpiralEpisodeParameters(const SpiralEpisodeRandomization &config) {
  constexpr double kTwoPi = 6.28318530717958647692;
  if (config.episodes == 0U || !std::isfinite(config.amplitude_jitter_ratio) ||
      config.amplitude_jitter_ratio < 0.0 ||
      config.amplitude_jitter_ratio >= 1.0 ||
      !std::isfinite(config.center_jitter_ratio) ||
      config.center_jitter_ratio < 0.0 || config.center_jitter_ratio >= 1.0 ||
      !std::isfinite(config.radius) || config.radius < 0.0 ||
      !std::isfinite(config.spiral_phase) ||
      !std::isfinite(config.episode_phase_step) ||
      !config.rotation_phase.allFinite()) {
    throw std::runtime_error("spiral episode randomization is invalid");
  }

  std::mt19937_64 generator(config.seed);
  std::uniform_real_distribution<double> unit_distribution(0.0, 1.0);
  const auto symmetric_sample = [&]() {
    return config.amplitude_jitter_ratio *
           (2.0 * unit_distribution(generator) - 1.0);
  };

  SpiralEpisodeParameterVector parameters;
  parameters.reserve(config.episodes);
  for (std::size_t episode = 0; episode < config.episodes; ++episode) {
    SpiralEpisodeParameters value;
    value.radius_scale = 1.0 + symmetric_sample();
    for (Eigen::Index axis = 0; axis < 3; ++axis) {
      value.rotation_scale[axis] = 1.0 + symmetric_sample();
    }
    value.spiral_phase =
        config.spiral_phase +
        (config.random_phase
             ? kTwoPi * unit_distribution(generator)
             : static_cast<double>(episode) * config.episode_phase_step);
    for (Eigen::Index axis = 0; axis < 3; ++axis) {
      value.rotation_phase[axis] =
          config.rotation_phase[axis] +
          (config.random_phase ? kTwoPi * unit_distribution(generator) : 0.0);
    }
    const double center_jitter = config.radius * config.center_jitter_ratio;
    for (Eigen::Index axis = 0; axis < 2; ++axis) {
      value.center_offset_xy[axis] =
          center_jitter * (2.0 * unit_distribution(generator) - 1.0);
    }
    parameters.push_back(value);
  }
  return parameters;
}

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

double adaptiveQuinticDuration(const Eigen::Matrix4d &start,
                               const Eigen::Matrix4d &target,
                               double minimum_duration, double maximum_duration,
                               double maximum_translation_speed,
                               double maximum_rotation_speed) {
  if (!start.allFinite() || !target.allFinite() ||
      !std::isfinite(minimum_duration) || minimum_duration <= 0.0 ||
      !std::isfinite(maximum_duration) || maximum_duration < minimum_duration ||
      !std::isfinite(maximum_translation_speed) ||
      maximum_translation_speed <= 0.0 ||
      !std::isfinite(maximum_rotation_speed) || maximum_rotation_speed <= 0.0) {
    throw std::runtime_error(
        "adaptive Cartesian timing parameters are invalid");
  }

  constexpr double kQuinticMaximumSlope = 1.875;
  const double translation_distance =
      (target.block<3, 1>(0, 3) - start.block<3, 1>(0, 3)).norm();
  const double rotation_distance =
      lie::logRotation(start.block<3, 3>(0, 0).transpose() *
                       target.block<3, 3>(0, 0))
          .norm();
  const double required_duration = std::max(
      kQuinticMaximumSlope * translation_distance / maximum_translation_speed,
      kQuinticMaximumSlope * rotation_distance / maximum_rotation_speed);
  return std::clamp(required_duration, minimum_duration, maximum_duration);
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

void appendCartesian(const CartesianTrajectoryBuilderConfig &config,
                     const space_assembly_msgs::TrajectoryCommand &command,
                     const YAML::Node &profile,
                     const Eigen::Matrix4d &start_transform,
                     space_assembly_msgs::ReferenceTrajectory *trajectory) {
  using namespace cartesian_trajectory_primitive_detail;

  const auto waypoints =
      resolveWaypoints(config, command, profile, start_transform);
  if (waypoints.size() < 2) {
    throw std::runtime_error(
        "Cartesian trajectory target must differ from the current pose");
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

struct SpiralStageOptions {
  SpiralStageOptions(double duration_in, double z_in, double radius_in,
                     const Eigen::Vector3d &rotation_amplitude_in)
      : duration(duration_in), z(z_in), radius(radius_in),
        rotation_amplitude(rotation_amplitude_in) {}

  double duration = 0.0;
  double z = 0.0;
  double radius = 0.0;
  Eigen::Vector3d rotation_amplitude = Eigen::Vector3d::Zero();
};

struct SpiralOptions {
  bool start_from_current_pose = false;
  double preapproach_z = 0.10;
  double sample_start_z = 0.01;
  double transfer_min_duration = 2.0;
  double transfer_max_duration = 20.0;
  double transfer_max_translation_speed = 0.03;
  double transfer_max_rotation_speed = 0.30;
  double approach_duration = 5.0;
  double contact_establish_duration = 2.0;
  double exploration_duration = 10.0;
  SpiralStageOptions stage1{4.0, -0.0015, 0.008,
                            Eigen::Vector3d(0.0523598775598299,
                                            0.0523598775598299,
                                            0.0523598775598299)};
  SpiralStageOptions stage2{6.0, -0.003, 0.004,
                            Eigen::Vector3d(0.0261799387799149,
                                            0.0261799387799149,
                                            0.0349065850398866)};
  double frequency = 0.4;
  Eigen::Vector3d rotation_frequency = Eigen::Vector3d(0.4, 0.4, 0.5);
  Eigen::Vector3d rotation_phase = Eigen::Vector3d::Zero();
  double phase = 0.0;
  double episode_phase_step = 0.0;
  bool random_phase = false;
  std::uint64_t episode_seed = 0U;
  double amplitude_jitter_ratio = 0.0;
  double center_jitter_ratio = 0.0;
  double retract_duration = 3.0;
  double recenter_duration = 3.0;
  double settle_duration = 1.0;
  std::size_t episodes = 1U;
  std::size_t episode_start_index = 0U;
  bool include_entry = true;
  double dt = 0.005;
};

SpiralOptions parseOptions(const CartesianTrajectoryBuilderConfig &config,
                           const YAML::Node &profile) {
  const YAML::Node spiral = profile["spiral"];
  if (!spiral || !spiral.IsMap()) {
    throw std::runtime_error(
        "spiral_exploration profile requires a `spiral` map");
  }
  SpiralOptions output;
  output.start_from_current_pose = yamlBoolOrDefault(
      spiral, "start_from_current_pose", output.start_from_current_pose);
  output.preapproach_z =
      yamlDoubleOrDefault(spiral, "preapproach_z", output.preapproach_z);
  output.sample_start_z =
      yamlDoubleOrDefault(spiral, "sample_start_z", output.sample_start_z);
  output.transfer_min_duration = yamlDoubleOrDefault(
      spiral, "transfer_min_duration", output.transfer_min_duration);
  output.transfer_max_duration = yamlDoubleOrDefault(
      spiral, "transfer_max_duration", output.transfer_max_duration);
  output.transfer_max_translation_speed =
      yamlDoubleOrDefault(spiral, "transfer_max_translation_speed",
                          output.transfer_max_translation_speed);
  output.transfer_max_rotation_speed =
      yamlDoubleOrDefault(spiral, "transfer_max_rotation_speed",
                          output.transfer_max_rotation_speed);
  output.approach_duration = yamlDoubleOrDefault(spiral, "approach_duration",
                                                 output.approach_duration);
  output.contact_establish_duration = yamlDoubleOrDefault(
      spiral, "contact_establish_duration", output.contact_establish_duration);
  output.exploration_duration = yamlDoubleOrDefault(
      spiral, "exploration_duration", output.exploration_duration);
  const YAML::Node stage1 = spiral["stage1"];
  const YAML::Node stage2 = spiral["stage2"];
  if (static_cast<bool>(stage1) != static_cast<bool>(stage2)) {
    throw std::runtime_error(
        "spiral.stage1 and spiral.stage2 must be configured together");
  }
  if (stage1 && stage2) {
    if (!stage1.IsMap() || !stage2.IsMap()) {
      throw std::runtime_error("spiral stages must be maps");
    }
    output.stage1.duration =
        yamlDoubleOrDefault(stage1, "duration", output.stage1.duration);
    output.stage1.z = yamlDoubleOrDefault(stage1, "z", output.stage1.z);
    output.stage1.radius =
        yamlDoubleOrDefault(stage1, "radius", output.stage1.radius);
    output.stage2.duration =
        yamlDoubleOrDefault(stage2, "duration", output.stage2.duration);
    output.stage2.z = yamlDoubleOrDefault(stage2, "z", output.stage2.z);
    output.stage2.radius =
        yamlDoubleOrDefault(stage2, "radius", output.stage2.radius);
    if (stage1["rotation_amplitude"]) {
      output.stage1.rotation_amplitude = yamlVector3(
          stage1["rotation_amplitude"], "spiral.stage1.rotation_amplitude");
    }
    if (stage2["rotation_amplitude"]) {
      output.stage2.rotation_amplitude = yamlVector3(
          stage2["rotation_amplitude"], "spiral.stage2.rotation_amplitude");
    }
  } else {
    const double envelope_duration = yamlDoubleOrDefault(
        spiral, "exploration_envelope_duration", output.exploration_duration);
    const double contact_z =
        yamlDoubleOrDefault(spiral, "contact_z", output.stage1.z);
    const double radius =
        yamlDoubleOrDefault(spiral, "spiral_radius", output.stage1.radius);
    Eigen::Vector3d rotation_amplitude = output.stage1.rotation_amplitude;
    if (spiral["rotation_amplitude"]) {
      rotation_amplitude = yamlVector3(spiral["rotation_amplitude"],
                                       "spiral.rotation_amplitude");
    }
    output.stage1.duration =
        std::min(envelope_duration, output.exploration_duration);
    output.stage1.z = contact_z;
    output.stage1.radius = radius;
    output.stage1.rotation_amplitude = rotation_amplitude;
    output.stage2.duration =
        output.exploration_duration - output.stage1.duration;
    output.stage2.z = contact_z;
    output.stage2.radius = radius;
    output.stage2.rotation_amplitude = rotation_amplitude;
  }
  output.frequency =
      yamlDoubleOrDefault(spiral, "spiral_frequency", output.frequency);
  output.phase = yamlDoubleOrDefault(spiral, "spiral_phase", output.phase);
  output.episode_phase_step = yamlDoubleOrDefault(spiral, "episode_phase_step",
                                                  output.episode_phase_step);
  output.random_phase =
      yamlBoolOrDefault(spiral, "random_phase", output.random_phase);
  output.episode_seed = spiral["episode_seed"]
                            ? spiral["episode_seed"].as<std::uint64_t>()
                            : output.episode_seed;
  output.amplitude_jitter_ratio = yamlDoubleOrDefault(
      spiral, "amplitude_jitter_ratio", output.amplitude_jitter_ratio);
  output.center_jitter_ratio = yamlDoubleOrDefault(
      spiral, "center_jitter_ratio", output.center_jitter_ratio);
  output.retract_duration =
      yamlDoubleOrDefault(spiral, "retract_duration", output.retract_duration);
  output.recenter_duration = yamlDoubleOrDefault(spiral, "recenter_duration",
                                                 output.recenter_duration);
  output.settle_duration =
      yamlDoubleOrDefault(spiral, "settle_duration", output.settle_duration);
  if (spiral["episodes"]) {
    const int episodes = spiral["episodes"].as<int>();
    if (episodes <= 0) {
      throw std::runtime_error("spiral.episodes must be positive");
    }
    output.episodes = static_cast<std::size_t>(episodes);
  }
  if (spiral["episode_start_index"]) {
    const int episode_start_index = spiral["episode_start_index"].as<int>();
    if (episode_start_index < 0) {
      throw std::runtime_error(
          "spiral.episode_start_index must be nonnegative");
    }
    output.episode_start_index = static_cast<std::size_t>(episode_start_index);
  }
  output.include_entry =
      yamlBoolOrDefault(spiral, "include_entry", output.include_entry);
  output.dt = resolveTrajectoryDt(config, profile, spiral);
  if (spiral["rotation_frequency"]) {
    output.rotation_frequency =
        yamlVector3(spiral["rotation_frequency"], "spiral.rotation_frequency");
  }
  if (spiral["rotation_phase"]) {
    output.rotation_phase =
        yamlVector3(spiral["rotation_phase"], "spiral.rotation_phase");
  }

  if (!std::isfinite(output.transfer_min_duration) ||
      output.transfer_min_duration <= 0.0 ||
      !std::isfinite(output.transfer_max_duration) ||
      output.transfer_max_duration < output.transfer_min_duration ||
      !std::isfinite(output.transfer_max_translation_speed) ||
      output.transfer_max_translation_speed <= 0.0 ||
      !std::isfinite(output.transfer_max_rotation_speed) ||
      output.transfer_max_rotation_speed <= 0.0 ||
      !std::isfinite(output.approach_duration) ||
      output.approach_duration <= 0.0 ||
      !std::isfinite(output.contact_establish_duration) ||
      output.contact_establish_duration <= 0.0 ||
      !std::isfinite(output.exploration_duration) ||
      output.exploration_duration <= 0.0 ||
      !std::isfinite(output.retract_duration) ||
      output.retract_duration <= 0.0 ||
      !std::isfinite(output.recenter_duration) ||
      output.recenter_duration <= 0.0 ||
      !std::isfinite(output.settle_duration) || output.settle_duration < 0.0) {
    throw std::runtime_error("spiral durations are invalid");
  }
  if (!std::isfinite(output.preapproach_z) ||
      !std::isfinite(output.sample_start_z) ||
      output.preapproach_z < output.sample_start_z ||
      !std::isfinite(output.stage1.z) || !std::isfinite(output.stage2.z) ||
      output.sample_start_z < output.stage1.z ||
      output.stage1.z < output.stage2.z) {
    throw std::runtime_error(
        "spiral z values must satisfy preapproach >= sample_start >= stage1 >= "
        "stage2");
  }
  const double stage_duration_sum =
      output.stage1.duration + output.stage2.duration;
  if (!std::isfinite(output.stage1.duration) || output.stage1.duration <= 0.0 ||
      !std::isfinite(output.stage2.duration) || output.stage2.duration < 0.0 ||
      std::abs(stage_duration_sum - output.exploration_duration) > 1.0e-9 ||
      !std::isfinite(output.stage1.radius) || output.stage1.radius < 0.0 ||
      !std::isfinite(output.stage2.radius) || output.stage2.radius < 0.0 ||
      !std::isfinite(output.frequency) || !std::isfinite(output.phase) ||
      !std::isfinite(output.episode_phase_step) ||
      !std::isfinite(output.amplitude_jitter_ratio) ||
      output.amplitude_jitter_ratio < 0.0 ||
      output.amplitude_jitter_ratio >= 1.0 ||
      !std::isfinite(output.center_jitter_ratio) ||
      output.center_jitter_ratio < 0.0 || output.center_jitter_ratio >= 1.0 ||
      !output.stage1.rotation_amplitude.allFinite() ||
      !output.stage2.rotation_amplitude.allFinite() ||
      !output.rotation_frequency.allFinite() ||
      !output.rotation_phase.allFinite()) {
    throw std::runtime_error(
        "spiral parameters must be finite and radii non-negative");
  }
  return output;
}

Eigen::Matrix4d
sampleTransform(const Eigen::Matrix4d &transform_base_female,
                const SpiralOptions &options, double elapsed,
                const SpiralEpisodeParameters &episode_parameters) {
  double z = options.stage1.z;
  double radius = 0.0;
  Eigen::Vector3d amplitude = Eigen::Vector3d::Zero();
  double center_blend = 0.0;
  if (elapsed <= options.stage1.duration || options.stage2.duration <= 0.0) {
    const double blend = quinticBlend(elapsed / options.stage1.duration);
    radius = options.stage1.radius * episode_parameters.radius_scale * blend;
    amplitude = options.stage1.rotation_amplitude.cwiseProduct(
                    episode_parameters.rotation_scale) *
                blend;
    center_blend = blend;
  } else {
    const double blend = quinticBlend((elapsed - options.stage1.duration) /
                                      options.stage2.duration);
    z = options.stage1.z + blend * (options.stage2.z - options.stage1.z);
    radius = (options.stage1.radius +
              blend * (options.stage2.radius - options.stage1.radius)) *
             episode_parameters.radius_scale;
    amplitude = (options.stage1.rotation_amplitude +
                 blend * (options.stage2.rotation_amplitude -
                          options.stage1.rotation_amplitude))
                    .cwiseProduct(episode_parameters.rotation_scale);
    center_blend = 1.0;
  }

  const double phase_time = elapsed;
  const double phase = episode_parameters.spiral_phase +
                       2.0 * kPi * options.frequency * phase_time;
  const Eigen::Vector3d rotation_phase =
      2.0 * kPi * options.rotation_frequency * phase_time +
      episode_parameters.rotation_phase;
  const Eigen::Vector3d rpy(amplitude.x() * std::sin(rotation_phase.x()),
                            amplitude.y() * std::sin(rotation_phase.y()),
                            amplitude.z() * std::sin(rotation_phase.z()));

  Eigen::Matrix4d relative = Eigen::Matrix4d::Identity();
  relative.block<3, 3>(0, 0) = rotationFromRollPitchYaw(rpy);
  relative.block<3, 1>(0, 3) =
      Eigen::Vector3d(center_blend * episode_parameters.center_offset_xy.x() +
                          radius * std::cos(phase),
                      center_blend * episode_parameters.center_offset_xy.y() +
                          radius * std::sin(phase),
                      z);
  return transform_base_female * relative;
}

} // namespace spiral_trajectory_primitive_detail

void appendSpiral(const CartesianTrajectoryBuilderConfig &config,
                  const YAML::Node &profile,
                  const Eigen::Matrix4d &start_transform,
                  const Eigen::Matrix4d &transform_base_female,
                  const Eigen::Matrix4d &transform_attachment_male,
                  space_assembly_msgs::ReferenceTrajectory *trajectory) {
  using namespace spiral_trajectory_primitive_detail;

  const SpiralOptions options = parseOptions(config, profile);
  SpiralEpisodeRandomization randomization;
  if (options.episode_start_index >
      std::numeric_limits<std::size_t>::max() - options.episodes) {
    throw std::runtime_error("spiral episode range overflows");
  }
  randomization.episodes = options.episode_start_index + options.episodes;
  randomization.random_phase = options.random_phase;
  randomization.seed = options.episode_seed;
  randomization.amplitude_jitter_ratio = options.amplitude_jitter_ratio;
  randomization.center_jitter_ratio = options.center_jitter_ratio;
  randomization.radius = std::max(options.stage1.radius, options.stage2.radius);
  randomization.spiral_phase = options.phase;
  randomization.episode_phase_step = options.episode_phase_step;
  randomization.rotation_phase = options.rotation_phase;
  const SpiralEpisodeParameterVector episode_parameters =
      generateSpiralEpisodeParameters(randomization);
  const double exploration_duration = options.exploration_duration;
  const Eigen::Matrix4d transform_male_attachment =
      transform_attachment_male.inverse();
  // Online probing starts at the detected contact pose. Treat the current
  // male pose as a local probe frame so the first generated point is exactly
  // continuous with the active controller reference.
  const Eigen::Matrix4d transform_base_probe =
      options.start_from_current_pose
          ? (start_transform * transform_attachment_male).eval()
          : transform_base_female;
  const auto centeredAttachmentTransform = [&](double z) -> Eigen::Matrix4d {
    Eigen::Matrix4d relative = Eigen::Matrix4d::Identity();
    relative(2, 3) = z;
    return (transform_base_probe * relative * transform_male_attachment).eval();
  };

  const Eigen::Matrix4d preapproach_transform =
      centeredAttachmentTransform(options.preapproach_z);
  const Eigen::Matrix4d sample_start_transform =
      centeredAttachmentTransform(options.sample_start_z);
  const Eigen::Matrix4d contact_transform =
      centeredAttachmentTransform(options.stage1.z);
  double trajectory_time = 0.0;
  if (!options.start_from_current_pose && options.include_entry) {
    const double transfer_duration = adaptiveQuinticDuration(
        start_transform, preapproach_transform, options.transfer_min_duration,
        options.transfer_max_duration, options.transfer_max_translation_speed,
        options.transfer_max_rotation_speed);
    const DecoupledTrajectory entry_trajectory(
        {start_transform, preapproach_transform, sample_start_transform},
        {transfer_duration, options.approach_duration});
    const double entry_duration = entry_trajectory.duration();
    const std::size_t entry_steps =
        static_cast<std::size_t>(std::ceil(entry_duration / options.dt));
    for (std::size_t index = 0; index < entry_steps; ++index) {
      const double time =
          std::min(entry_duration, static_cast<double>(index) * options.dt);
      trajectory->points.push_back(
          makeTrajectoryPoint(time, entry_trajectory.sample(time)));
    }
    trajectory_time = entry_duration;
  }
  const std::size_t exploration_steps =
      static_cast<std::size_t>(std::ceil(exploration_duration / options.dt));
  for (std::size_t episode = 0; episode < options.episodes; ++episode) {
    const Eigen::Matrix4d establish_start =
        episode == 0U && options.start_from_current_pose
            ? start_transform
            : sample_start_transform;
    const DecoupledTrajectory contact_establishment(
        {establish_start, contact_transform},
        {options.contact_establish_duration});
    const std::size_t establish_steps = static_cast<std::size_t>(
        std::ceil(options.contact_establish_duration / options.dt));
    const std::size_t establish_first_index = episode == 0U ? 0U : 1U;
    for (std::size_t index = establish_first_index; index <= establish_steps;
         ++index) {
      const double time =
          index == establish_steps
              ? options.contact_establish_duration
              : std::min(options.contact_establish_duration,
                         static_cast<double>(index) * options.dt);
      trajectory->points.push_back(makeTrajectoryPoint(
          trajectory_time + time, contact_establishment.sample(time)));
    }
    trajectory_time += options.contact_establish_duration;

    const SpiralEpisodeParameters &episode_parameter =
        episode_parameters[options.episode_start_index + episode];
    std::vector<double> times;
    std::vector<Eigen::Matrix4d, Eigen::aligned_allocator<Eigen::Matrix4d>>
        transforms;
    times.reserve(exploration_steps + 1U);
    transforms.reserve(exploration_steps + 1U);
    for (std::size_t index = 0; index <= exploration_steps; ++index) {
      const double time =
          index == exploration_steps
              ? exploration_duration
              : std::min(exploration_duration,
                         static_cast<double>(index) * options.dt);
      times.push_back(time);
      const Eigen::Matrix4d transform_base_male = sampleTransform(
          transform_base_probe, options, time, episode_parameter);
      transforms.push_back(transform_base_male * transform_male_attachment);
    }

    std::vector<lie::Vector6d> world_twists(times.size(),
                                            lie::Vector6d::Zero());
    std::vector<lie::Vector6d> world_accelerations(times.size(),
                                                   lie::Vector6d::Zero());
    for (std::size_t index = 1; index + 1 < times.size(); ++index) {
      const double dt = times[index + 1] - times[index - 1];
      world_twists[index].head<3>() =
          (transforms[index + 1].block<3, 1>(0, 3) -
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

    for (std::size_t index = 1U; index < times.size(); ++index) {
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
          makeTrajectoryPoint(trajectory_time + times[index], sample));
    }
    trajectory_time += exploration_duration;

    const Eigen::Matrix4d terminal_male = sampleTransform(
        transform_base_probe, options, exploration_duration, episode_parameter);
    Eigen::Matrix4d retracted_relative =
        transform_base_probe.inverse() * terminal_male;
    retracted_relative(2, 3) = options.sample_start_z;
    const Eigen::Matrix4d retracted_transform =
        transform_base_probe * retracted_relative * transform_male_attachment;
    const DecoupledTrajectory recovery_trajectory(
        {transforms.back(), retracted_transform, sample_start_transform},
        {options.retract_duration, options.recenter_duration});
    const double recovery_duration = recovery_trajectory.duration();
    const std::size_t recovery_steps =
        static_cast<std::size_t>(std::ceil(recovery_duration / options.dt));
    for (std::size_t index = 1; index <= recovery_steps; ++index) {
      const double time =
          index == recovery_steps
              ? recovery_duration
              : std::min(recovery_duration,
                         static_cast<double>(index) * options.dt);
      trajectory->points.push_back(makeTrajectoryPoint(
          trajectory_time + time, recovery_trajectory.sample(time)));
    }
    trajectory_time += recovery_duration;

    const std::size_t settle_steps = static_cast<std::size_t>(
        std::ceil(options.settle_duration / options.dt));
    for (std::size_t index = 1; index <= settle_steps; ++index) {
      const double time =
          index == settle_steps
              ? options.settle_duration
              : std::min(options.settle_duration,
                         static_cast<double>(index) * options.dt);
      DecoupledTrajectorySample sample;
      sample.transform = sample_start_transform;
      trajectory->points.push_back(
          makeTrajectoryPoint(trajectory_time + time, sample));
    }
    trajectory_time += options.settle_duration;
  }
}

namespace sim_contact_replay_detail {

constexpr double kDegreesToRadians = 0.01745329251994329577;

using TransformVector =
    std::vector<Eigen::Matrix4d, Eigen::aligned_allocator<Eigen::Matrix4d>>;

struct ReplaySamples {
  std::vector<double> times;
  TransformVector transforms_female_male;
};

std::vector<std::string> splitCsvRow(const std::string &line) {
  std::vector<std::string> values;
  std::stringstream stream(line);
  std::string value;
  while (std::getline(stream, value, ',')) {
    if (!value.empty() && value.back() == '\r') {
      value.pop_back();
    }
    values.push_back(value);
  }
  return values;
}

double parseCsvDouble(const std::string &value, const std::string &field,
                      std::size_t line_number) {
  try {
    std::size_t parsed = 0U;
    const double result = std::stod(value, &parsed);
    if (parsed != value.size() || !std::isfinite(result)) {
      throw std::runtime_error("not finite");
    }
    return result;
  } catch (const std::exception &) {
    throw std::runtime_error("sim contact replay CSV line " +
                             std::to_string(line_number) + " field `" + field +
                             "` is not a finite number");
  }
}

ReplaySamples loadReplaySamples(const std::string &path) {
  std::ifstream input(path);
  if (!input.is_open()) {
    throw std::runtime_error("cannot open sim contact replay CSV: " + path);
  }

  std::string line;
  if (!std::getline(input, line)) {
    throw std::runtime_error("sim contact replay CSV is empty: " + path);
  }
  const std::vector<std::string> header = splitCsvRow(line);
  std::unordered_map<std::string, std::size_t> columns;
  for (std::size_t index = 0U; index < header.size(); ++index) {
    columns.emplace(header[index], index);
  }
  const std::vector<std::string> required{"time", "x",  "y",  "z",
                                          "qx",   "qy", "qz", "qw"};
  for (const std::string &name : required) {
    if (columns.count(name) == 0U) {
      throw std::runtime_error("sim contact replay CSV is missing column `" +
                               name + "`");
    }
  }

  ReplaySamples samples;
  std::size_t line_number = 1U;
  while (std::getline(input, line)) {
    ++line_number;
    if (line.empty()) {
      continue;
    }
    const std::vector<std::string> values = splitCsvRow(line);
    if (values.size() != header.size()) {
      throw std::runtime_error("sim contact replay CSV line " +
                               std::to_string(line_number) +
                               " has an unexpected column count");
    }
    const auto value = [&](const std::string &name) {
      return parseCsvDouble(values[columns.at(name)], name, line_number);
    };
    const double time = value("time");
    Eigen::Quaterniond quaternion(value("qw"), value("qx"), value("qy"),
                                  value("qz"));
    if (!std::isfinite(quaternion.norm()) || quaternion.norm() < 1.0e-9) {
      throw std::runtime_error("sim contact replay CSV line " +
                               std::to_string(line_number) +
                               " has an invalid quaternion");
    }
    quaternion.normalize();
    Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
    transform.block<3, 3>(0, 0) = quaternion.toRotationMatrix();
    transform.block<3, 1>(0, 3) =
        Eigen::Vector3d(value("x"), value("y"), value("z"));
    samples.times.push_back(time);
    samples.transforms_female_male.push_back(transform);
  }
  if (samples.times.size() < 3U) {
    throw std::runtime_error(
        "sim contact replay CSV must contain at least three samples");
  }
  const double first_time = samples.times.front();
  for (double &time : samples.times) {
    time -= first_time;
  }
  for (std::size_t index = 1U; index < samples.times.size(); ++index) {
    if (!(samples.times[index] > samples.times[index - 1U])) {
      throw std::runtime_error(
          "sim contact replay CSV times must be strictly increasing");
    }
  }
  return samples;
}

Eigen::Matrix4d interpolateReplay(const ReplaySamples &samples, double time) {
  if (time <= 0.0) {
    return samples.transforms_female_male.front();
  }
  if (time >= samples.times.back()) {
    return samples.transforms_female_male.back();
  }
  const auto upper =
      std::upper_bound(samples.times.begin(), samples.times.end(), time);
  const std::size_t upper_index =
      static_cast<std::size_t>(std::distance(samples.times.begin(), upper));
  const std::size_t lower_index = upper_index - 1U;
  const double alpha =
      (time - samples.times[lower_index]) /
      (samples.times[upper_index] - samples.times[lower_index]);
  const Eigen::Matrix4d &lower = samples.transforms_female_male[lower_index];
  const Eigen::Matrix4d &upper_transform =
      samples.transforms_female_male[upper_index];
  Eigen::Matrix4d result = Eigen::Matrix4d::Identity();
  result.block<3, 1>(0, 3) = (1.0 - alpha) * lower.block<3, 1>(0, 3) +
                             alpha * upper_transform.block<3, 1>(0, 3);
  const Eigen::Quaterniond lower_quaternion(lower.block<3, 3>(0, 0));
  const Eigen::Quaterniond upper_quaternion(upper_transform.block<3, 3>(0, 0));
  result.block<3, 3>(0, 0) =
      lower_quaternion.slerp(alpha, upper_quaternion).toRotationMatrix();
  return result;
}

} // namespace sim_contact_replay_detail

void appendSimContactReplay(
    const CartesianTrajectoryBuilderConfig &config, const YAML::Node &profile,
    const Eigen::Matrix4d &start_transform,
    const Eigen::Matrix4d &transform_base_female,
    const Eigen::Matrix4d &transform_attachment_male,
    space_assembly_msgs::ReferenceTrajectory *trajectory) {
  using namespace sim_contact_replay_detail;
  if (!profile["replay"]) {
    throw std::runtime_error("sim_contact_replay profile requires `replay`");
  }
  const YAML::Node replay = profile["replay"];
  if (!replay["csv_path"] || !replay["max_interface_translation_m"] ||
      !replay["max_interface_rotation_deg"] ||
      !replay["max_attachment_translation_m"] || !replay["preapproach_z"] ||
      !replay["sample_start_z"] || !replay["contact_start_z"] ||
      !replay["transfer_min_duration"] || !replay["transfer_max_duration"] ||
      !replay["transfer_max_translation_speed"] ||
      !replay["transfer_max_rotation_speed"] || !replay["approach_duration"] ||
      !replay["contact_establish_duration"] || !replay["retract_duration"] ||
      !replay["recenter_duration"] || !replay["settle_duration"]) {
    throw std::runtime_error(
        "sim_contact_replay requires entry, replay, recovery and safety "
        "parameters");
  }
  const std::string csv_path = replay["csv_path"].as<std::string>();
  const double amplitude_scale =
      yamlDoubleOrDefault(replay, "amplitude_scale", 0.35);
  const double time_scale = yamlDoubleOrDefault(replay, "time_scale", 1.0);
  const double max_interface_translation =
      replay["max_interface_translation_m"].as<double>();
  const double max_interface_rotation =
      replay["max_interface_rotation_deg"].as<double>() * kDegreesToRadians;
  const double max_attachment_translation =
      replay["max_attachment_translation_m"].as<double>();
  const double preapproach_z = replay["preapproach_z"].as<double>();
  const double sample_start_z = replay["sample_start_z"].as<double>();
  const double contact_start_z = replay["contact_start_z"].as<double>();
  const double transfer_min_duration =
      replay["transfer_min_duration"].as<double>();
  const double transfer_max_duration =
      replay["transfer_max_duration"].as<double>();
  const double transfer_max_translation_speed =
      replay["transfer_max_translation_speed"].as<double>();
  const double transfer_max_rotation_speed =
      replay["transfer_max_rotation_speed"].as<double>();
  const double approach_duration = replay["approach_duration"].as<double>();
  const double contact_establish_duration =
      replay["contact_establish_duration"].as<double>();
  const double retract_duration = replay["retract_duration"].as<double>();
  const double recenter_duration = replay["recenter_duration"].as<double>();
  const double settle_duration = replay["settle_duration"].as<double>();
  if (csv_path.empty() || !std::isfinite(amplitude_scale) ||
      amplitude_scale <= 0.0 || amplitude_scale > 1.0 ||
      !std::isfinite(time_scale) || time_scale < 1.0 ||
      !std::isfinite(max_interface_translation) ||
      max_interface_translation <= 0.0 ||
      !std::isfinite(max_interface_rotation) || max_interface_rotation <= 0.0 ||
      !std::isfinite(max_attachment_translation) ||
      max_attachment_translation <= 0.0 || !std::isfinite(preapproach_z) ||
      !std::isfinite(sample_start_z) || !std::isfinite(contact_start_z) ||
      preapproach_z < sample_start_z || sample_start_z < contact_start_z ||
      !std::isfinite(transfer_min_duration) || transfer_min_duration <= 0.0 ||
      !std::isfinite(transfer_max_duration) ||
      transfer_max_duration < transfer_min_duration ||
      !std::isfinite(transfer_max_translation_speed) ||
      transfer_max_translation_speed <= 0.0 ||
      !std::isfinite(transfer_max_rotation_speed) ||
      transfer_max_rotation_speed <= 0.0 || !std::isfinite(approach_duration) ||
      approach_duration <= 0.0 || !std::isfinite(contact_establish_duration) ||
      contact_establish_duration <= 0.0 || !std::isfinite(retract_duration) ||
      retract_duration <= 0.0 || !std::isfinite(recenter_duration) ||
      recenter_duration <= 0.0 || !std::isfinite(settle_duration) ||
      settle_duration < 0.0) {
    throw std::runtime_error("sim_contact_replay parameters are invalid");
  }

  const ReplaySamples source = loadReplaySamples(csv_path);
  const double source_duration = source.times.back();
  const double replay_duration = source_duration * time_scale;
  const double dt = resolveTrajectoryDt(config, profile, replay);
  const std::size_t steps =
      static_cast<std::size_t>(std::ceil(replay_duration / dt));
  const Eigen::Matrix4d source_start_inverse =
      source.transforms_female_male.front().inverse();
  const Eigen::Matrix4d transform_male_attachment =
      transform_attachment_male.inverse();
  const auto centeredAttachmentTransform = [&](double z) {
    Eigen::Matrix4d relative = Eigen::Matrix4d::Identity();
    relative(2, 3) = z;
    return (transform_base_female * relative * transform_male_attachment)
        .eval();
  };
  const Eigen::Matrix4d preapproach_transform =
      centeredAttachmentTransform(preapproach_z);
  const Eigen::Matrix4d sample_start_transform =
      centeredAttachmentTransform(sample_start_z);
  const Eigen::Matrix4d contact_start_transform =
      centeredAttachmentTransform(contact_start_z);
  Eigen::Matrix4d transform_female_start_male = Eigen::Matrix4d::Identity();
  transform_female_start_male(2, 3) = contact_start_z;

  const double transfer_duration = adaptiveQuinticDuration(
      start_transform, preapproach_transform, transfer_min_duration,
      transfer_max_duration, transfer_max_translation_speed,
      transfer_max_rotation_speed);
  const DecoupledTrajectory entry_trajectory(
      {start_transform, preapproach_transform, sample_start_transform},
      {transfer_duration, approach_duration});
  const double entry_duration = entry_trajectory.duration();
  const std::size_t entry_steps =
      static_cast<std::size_t>(std::ceil(entry_duration / dt));
  for (std::size_t index = 0U; index < entry_steps; ++index) {
    const double time =
        std::min(entry_duration, static_cast<double>(index) * dt);
    trajectory->points.push_back(
        makeTrajectoryPoint(time, entry_trajectory.sample(time)));
  }
  double trajectory_time = entry_duration;

  const DecoupledTrajectory contact_establishment(
      {sample_start_transform, contact_start_transform},
      {contact_establish_duration});
  const std::size_t establish_steps =
      static_cast<std::size_t>(std::ceil(contact_establish_duration / dt));
  for (std::size_t index = 0U; index <= establish_steps; ++index) {
    const double time = index == establish_steps
                            ? contact_establish_duration
                            : std::min(contact_establish_duration,
                                       static_cast<double>(index) * dt);
    trajectory->points.push_back(makeTrajectoryPoint(
        trajectory_time + time, contact_establishment.sample(time)));
  }
  trajectory_time += contact_establish_duration;

  std::vector<double> times;
  TransformVector transforms;
  times.reserve(steps + 1U);
  transforms.reserve(steps + 1U);
  for (std::size_t index = 0U; index <= steps; ++index) {
    const double time =
        index == steps
            ? replay_duration
            : std::min(replay_duration, static_cast<double>(index) * dt);
    const double normalized_time = time / replay_duration;
    const double source_time = source_duration * quinticBlend(normalized_time);
    const Eigen::Matrix4d source_transform =
        interpolateReplay(source, source_time);
    const Eigen::Matrix4d spatial_delta =
        source_transform * source_start_inverse;
    const lie::Vector6d scaled_delta =
        amplitude_scale * lie::logTransform(spatial_delta);
    if (scaled_delta.head<3>().norm() > max_interface_translation ||
        scaled_delta.tail<3>().norm() > max_interface_rotation) {
      throw std::runtime_error(
          "scaled sim contact replay exceeds interface safety limits");
    }
    const Eigen::Matrix4d transform_base_attachment =
        transform_base_female * lie::expTransform(scaled_delta) *
        transform_female_start_male * transform_male_attachment;
    if ((transform_base_attachment.block<3, 1>(0, 3) -
         contact_start_transform.block<3, 1>(0, 3))
            .norm() > max_attachment_translation) {
      throw std::runtime_error(
          "scaled sim contact replay exceeds attachment translation limit");
    }
    times.push_back(time);
    transforms.push_back(transform_base_attachment);
  }

  std::vector<lie::Vector6d> world_twists(times.size(), lie::Vector6d::Zero());
  std::vector<lie::Vector6d> world_accelerations(times.size(),
                                                 lie::Vector6d::Zero());
  for (std::size_t index = 1U; index + 1U < times.size(); ++index) {
    const double interval = times[index + 1U] - times[index - 1U];
    world_twists[index].head<3>() = (transforms[index + 1U].block<3, 1>(0, 3) -
                                     transforms[index - 1U].block<3, 1>(0, 3)) /
                                    interval;
    world_twists[index].tail<3>() = angularVelocityFromFiniteDifference(
        transforms[index - 1U].block<3, 3>(0, 0),
        transforms[index].block<3, 3>(0, 0),
        transforms[index + 1U].block<3, 3>(0, 0), interval);
  }
  for (std::size_t index = 1U; index + 1U < times.size(); ++index) {
    const double interval = times[index + 1U] - times[index - 1U];
    world_accelerations[index] =
        (world_twists[index + 1U] - world_twists[index - 1U]) / interval;
  }
  for (std::size_t index = 1U; index < times.size(); ++index) {
    DecoupledTrajectorySample sample;
    sample.transform = transforms[index];
    sample.body_twist = transformations::bodyGeometricTwistFromWorld(
        sample.transform, world_twists[index]);
    const Eigen::Matrix3d rotation = sample.transform.block<3, 3>(0, 0);
    sample.body_acceleration.head<3>() =
        rotation.transpose() * world_accelerations[index].head<3>() -
        sample.body_twist.tail<3>().cross(sample.body_twist.head<3>());
    sample.body_acceleration.tail<3>() =
        rotation.transpose() * world_accelerations[index].tail<3>();
    trajectory->points.push_back(
        makeTrajectoryPoint(trajectory_time + times[index], sample));
  }
  trajectory_time += replay_duration;

  const Eigen::Matrix4d terminal_male =
      transforms.back() * transform_attachment_male;
  Eigen::Matrix4d retracted_relative =
      transform_base_female.inverse() * terminal_male;
  retracted_relative(2, 3) = sample_start_z;
  const Eigen::Matrix4d retracted_transform =
      transform_base_female * retracted_relative * transform_male_attachment;
  const DecoupledTrajectory recovery_trajectory(
      {transforms.back(), retracted_transform, sample_start_transform},
      {retract_duration, recenter_duration});
  const double recovery_duration = recovery_trajectory.duration();
  const std::size_t recovery_steps =
      static_cast<std::size_t>(std::ceil(recovery_duration / dt));
  for (std::size_t index = 1U; index <= recovery_steps; ++index) {
    const double time =
        index == recovery_steps
            ? recovery_duration
            : std::min(recovery_duration, static_cast<double>(index) * dt);
    trajectory->points.push_back(makeTrajectoryPoint(
        trajectory_time + time, recovery_trajectory.sample(time)));
  }
  trajectory_time += recovery_duration;

  const std::size_t settle_steps =
      static_cast<std::size_t>(std::ceil(settle_duration / dt));
  for (std::size_t index = 1U; index <= settle_steps; ++index) {
    const double time =
        index == settle_steps
            ? settle_duration
            : std::min(settle_duration, static_cast<double>(index) * dt);
    DecoupledTrajectorySample sample;
    sample.transform = sample_start_transform;
    trajectory->points.push_back(
        makeTrajectoryPoint(trajectory_time + time, sample));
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
  if (mode == "single_cartesian") {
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
    const Eigen::Matrix4d transform_base_female =
        request.interface_frames_configured ? request.transform_base_female
                                            : request.start_transform;
    const Eigen::Matrix4d transform_attachment_male =
        request.interface_frames_configured ? request.transform_attachment_male
                                            : Eigen::Matrix4d::Identity();
    primitive::appendSpiral(config_, profile, request.start_transform,
                            transform_base_female, transform_attachment_male,
                            &trajectory);
  } else if (mode == "sim_contact_replay") {
    if (!request.interface_frames_configured) {
      throw std::runtime_error(
          "sim_contact_replay requires configured female/male frames");
    }
    primitive::appendSimContactReplay(config_, profile, request.start_transform,
                                      request.transform_base_female,
                                      request.transform_attachment_male,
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
