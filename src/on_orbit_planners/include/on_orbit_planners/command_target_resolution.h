#pragma once

#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <franka_msgs/FrankaState.h>
#include <geometry_msgs/PoseStamped.h>
#include <on_orbit_msgs/PlannerCommand.h>

namespace on_orbit_planners {

enum class PlannerTargetType
{
    kAbsolute = 0,
    kRelativeToCurrentEe = 1,
    kHoldCurrentEe = 2,
};

struct CartesianWaypoint
{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    Eigen::Vector3d    position = Eigen::Vector3d::Zero();
    Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
};

PlannerTargetType parseTargetType(const on_orbit_msgs::PlannerCommand& command);

CartesianWaypoint waypointFromPoseStamped(const geometry_msgs::PoseStamped& pose, const std::string& field_name);

CartesianWaypoint waypointFromPositionOrientation(const Eigen::Vector3d& position,
                                                 const Eigen::Matrix3d& orientation);

CartesianWaypoint currentEeWaypointFromFrankaState(const franka_msgs::FrankaState& state);

Eigen::Quaterniond relativeOrientationQuaternionFromSo3(const Eigen::Vector3d& so3_increment,
                                                        const std::string&     field_name);

CartesianWaypoint composeRelativeWaypoint(const CartesianWaypoint& current_waypoint,
                                          const CartesianWaypoint& relative_waypoint);

std::vector<CartesianWaypoint> composeRelativeWaypoints(const CartesianWaypoint& current_waypoint,
                                                        const std::vector<CartesianWaypoint>& relative_waypoints);

}   // namespace on_orbit_planners
