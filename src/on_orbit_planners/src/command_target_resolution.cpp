#include "on_orbit_planners/command_target_resolution.h"

#include <cmath>
#include <stdexcept>

namespace on_orbit_planners {

namespace {

Eigen::Quaterniond normalizedQuaternion(const Eigen::Quaterniond& quaternion, const std::string& field_name)
{
    if (quaternion.norm() <= 1e-12) {
        throw std::runtime_error(field_name + " has zero quaternion norm");
    }
    Eigen::Quaterniond normalized = quaternion.normalized();
    if (normalized.w() < 0.0) {
        normalized.coeffs() *= -1.0;
    }
    return normalized;
}

}   // namespace

PlannerTargetType parseTargetType(const on_orbit_msgs::PlannerCommand& command)
{
    switch (command.target_type) {
        case on_orbit_msgs::PlannerCommand::TARGET_TYPE_RELATIVE_TO_CURRENT_EE:
            return PlannerTargetType::kRelativeToCurrentEe;
        case on_orbit_msgs::PlannerCommand::TARGET_TYPE_HOLD_CURRENT_EE:
            return PlannerTargetType::kHoldCurrentEe;
        case on_orbit_msgs::PlannerCommand::TARGET_TYPE_ABSOLUTE:
        default:
            return PlannerTargetType::kAbsolute;
    }
}

CartesianWaypoint waypointFromPoseStamped(const geometry_msgs::PoseStamped& pose, const std::string& field_name)
{
    CartesianWaypoint waypoint;
    waypoint.position << pose.pose.position.x, pose.pose.position.y, pose.pose.position.z;
    waypoint.orientation = normalizedQuaternion(
        Eigen::Quaterniond(
            pose.pose.orientation.w, pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z),
        field_name);
    return waypoint;
}

CartesianWaypoint waypointFromPositionOrientation(const Eigen::Vector3d& position,
                                                 const Eigen::Matrix3d& orientation)
{
    CartesianWaypoint waypoint;
    waypoint.position = position;
    waypoint.orientation = normalizedQuaternion(Eigen::Quaterniond(orientation), "orientation");
    return waypoint;
}

CartesianWaypoint currentEeWaypointFromFrankaState(const franka_msgs::FrankaState& state)
{
    CartesianWaypoint waypoint;
    const Eigen::Map<const Eigen::Matrix4d> transform(state.O_T_EE.data());
    waypoint.position = transform.block<3, 1>(0, 3);
    waypoint.orientation = normalizedQuaternion(Eigen::Quaterniond(transform.block<3, 3>(0, 0)), "FrankaState.O_T_EE");
    return waypoint;
}

Eigen::Quaterniond relativeOrientationQuaternionFromSo3(const Eigen::Vector3d& so3_increment,
                                                        const std::string&     field_name)
{
    if (!so3_increment.allFinite()) {
        throw std::runtime_error(field_name + " must contain finite values");
    }

    const double angle = so3_increment.norm();
    if (angle <= 1e-12) {
        return Eigen::Quaterniond::Identity();
    }

    return normalizedQuaternion(Eigen::Quaterniond(Eigen::AngleAxisd(angle, so3_increment / angle)), field_name);
}

CartesianWaypoint composeRelativeWaypoint(const CartesianWaypoint& current_waypoint,
                                          const CartesianWaypoint& relative_waypoint)
{
    CartesianWaypoint resolved;
    // Relative translation is interpreted in the base/world frame and added
    // directly to the anchor EE position. Relative orientation is interpreted
    // as a right-multiplied SO(3) increment on top of the anchor orientation.
    resolved.position = current_waypoint.position + relative_waypoint.position;
    resolved.orientation = normalizedQuaternion(
        current_waypoint.orientation * relative_waypoint.orientation,
        "relative target orientation");
    return resolved;
}

std::vector<CartesianWaypoint> composeRelativeWaypoints(const CartesianWaypoint& current_waypoint,
                                                        const std::vector<CartesianWaypoint>& relative_waypoints)
{
    std::vector<CartesianWaypoint> resolved;
    resolved.reserve(relative_waypoints.size());
    for (const auto& waypoint : relative_waypoints) {
        resolved.push_back(composeRelativeWaypoint(current_waypoint, waypoint));
    }
    return resolved;
}

}   // namespace on_orbit_planners
