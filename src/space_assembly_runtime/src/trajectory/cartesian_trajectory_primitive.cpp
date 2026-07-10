#include "space_assembly_runtime/trajectory/trajectory_primitives.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include <Eigen/Geometry>
#include <space_assembly_common/lie_group.h>
#include <space_assembly_common/transformations.h>

namespace space_assembly_runtime {
namespace trajectory_internal {
namespace {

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
              const Eigen::Matrix4d &start_transform) {
  if (!nodes.IsSequence()) {
    throw std::runtime_error("profile.waypoints must be a sequence");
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
    if (orientation_node.IsSequence() && orientation_node.size() == 4) {
      orientation = normalizedQuaternion(
          Eigen::Quaterniond(orientation_node[3].as<double>(),
                             orientation_node[0].as<double>(),
                             orientation_node[1].as<double>(),
                             orientation_node[2].as<double>()),
          "waypoint.orientation");
    } else if (orientation_node.IsSequence() && orientation_node.size() == 3 &&
               target_type == space_assembly_msgs::TrajectoryCommand::
                                  TARGET_TYPE_RELATIVE_TO_CURRENT_TCP) {
      orientation =
          normalizedQuaternion(Eigen::Quaterniond(lie::expRotation(yamlVector3(
                                   orientation_node, "waypoint.orientation"))),
                               "waypoint.orientation");
    } else {
      throw std::runtime_error(
          "absolute orientation must be [x,y,z,w]; relative may be [rx,ry,rz]");
    }

    const Eigen::Matrix4d waypoint = makeTransform(position, orientation);
    waypoints.push_back(target_type == space_assembly_msgs::TrajectoryCommand::
                                           TARGET_TYPE_RELATIVE_TO_CURRENT_TCP
                            ? start_transform * waypoint
                            : waypoint);
  }
  return waypoints;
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
    waypoints = yamlWaypoints(profile["waypoints"], command.target_type,
                              start_transform);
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

} // namespace

void appendHold(const CartesianTrajectoryBuilderConfig &config,
                const Eigen::Matrix4d &start_transform,
                space_assembly_msgs::ReferenceTrajectory *trajectory) {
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
