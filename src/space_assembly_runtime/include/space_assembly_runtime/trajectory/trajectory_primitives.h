#pragma once

#include <string>

#include <Eigen/Core>
#include <yaml-cpp/yaml.h>

#include <space_assembly_msgs/ReferenceTrajectory.h>
#include <space_assembly_msgs/ReferenceTrajectoryPoint.h>
#include <space_assembly_msgs/TrajectoryCommand.h>

#include "space_assembly_runtime/trajectory/cartesian_trajectory_builder.h"
#include "space_assembly_runtime/trajectory/decoupled_trajectory.h"

namespace space_assembly_runtime {
namespace trajectory_internal {

std::string resolveMode(const space_assembly_msgs::TrajectoryCommand &command,
                        const YAML::Node &profile);
bool resolveHoldLastPoint(const CartesianTrajectoryBuilderConfig &config,
                          const space_assembly_msgs::TrajectoryCommand &command,
                          const YAML::Node &profile);

double yamlDoubleOrDefault(const YAML::Node &node, const std::string &name,
                           double default_value);
std::string yamlStringOrDefault(const YAML::Node &node, const std::string &name,
                                const std::string &default_value);
bool yamlBoolOrDefault(const YAML::Node &node, const std::string &name,
                       bool default_value);
Eigen::Vector3d yamlVector3(const YAML::Node &node,
                            const std::string &field_name);
double resolveTrajectoryDt(const CartesianTrajectoryBuilderConfig &config,
                           const YAML::Node &profile,
                           const YAML::Node &primitive = YAML::Node());
void checkDelta(const CartesianTrajectoryBuilderConfig &config,
                const space_assembly_common::lie_group::Vector6d &delta_body);
space_assembly_msgs::ReferenceTrajectoryPoint
makeTrajectoryPoint(double time_from_start,
                    const DecoupledTrajectorySample &sample);
Eigen::Matrix3d rotationFromRollPitchYaw(const Eigen::Vector3d &rpy);
Eigen::Vector3d
angularVelocityFromFiniteDifference(const Eigen::Matrix3d &rotation_prev,
                                    const Eigen::Matrix3d &rotation_current,
                                    const Eigen::Matrix3d &rotation_next,
                                    double dt);
double quinticBlend(double normalized_time);

void appendHold(const CartesianTrajectoryBuilderConfig &config,
                const Eigen::Matrix4d &start_transform,
                space_assembly_msgs::ReferenceTrajectory *trajectory);
void appendCartesian(const CartesianTrajectoryBuilderConfig &config,
                     const space_assembly_msgs::TrajectoryCommand &command,
                     const YAML::Node &profile,
                     const Eigen::Matrix4d &start_transform,
                     space_assembly_msgs::ReferenceTrajectory *trajectory);
void appendCircle(const CartesianTrajectoryBuilderConfig &config,
                  const YAML::Node &profile,
                  const Eigen::Matrix4d &start_transform,
                  space_assembly_msgs::ReferenceTrajectory *trajectory);
void appendSpiral(const CartesianTrajectoryBuilderConfig &config,
                  const YAML::Node &profile,
                  const Eigen::Matrix4d &start_transform,
                  space_assembly_msgs::ReferenceTrajectory *trajectory);

} // namespace trajectory_internal
} // namespace space_assembly_runtime
