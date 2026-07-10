#include "space_assembly_runtime/trajectory/trajectory_primitives.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <geometry_msgs/Accel.h>
#include <geometry_msgs/Twist.h>
#include <space_assembly_common/transformations.h>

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
  point.has_wrench = false;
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
