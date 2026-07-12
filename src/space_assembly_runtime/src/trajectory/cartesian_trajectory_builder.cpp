#include "space_assembly_runtime/trajectory/cartesian_trajectory_builder.h"

#include <algorithm>
#include <stdexcept>
#include <utility>

#include <ros/ros.h>

#include "space_assembly_runtime/trajectory/trajectory_primitives.h"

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
