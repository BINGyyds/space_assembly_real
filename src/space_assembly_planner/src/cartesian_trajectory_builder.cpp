#include "space_assembly_planner/cartesian_trajectory_builder.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <utility>
#include <vector>

#include <Eigen/Geometry>
#include <geometry_msgs/Accel.h>
#include <geometry_msgs/Twist.h>
#include <ros/ros.h>
#include <space_assembly_common/lie_group.h>
#include <space_assembly_common/transformations.h>
#include <space_assembly_msgs/ReferenceTrajectoryPoint.h>

#include "space_assembly_planner/decoupled_trajectory.h"

namespace space_assembly_planner {

namespace {

namespace lie = space_assembly_common::lie_group;
namespace transformations = space_assembly_common::transformations;

constexpr double kPi = 3.14159265358979323846;

Eigen::Quaterniond normalizedQuaternion(const Eigen::Quaterniond& quaternion, const std::string& field_name)
{
    if (quaternion.norm() <= 1.0e-12) {
        throw std::runtime_error(field_name + " has zero quaternion norm");
    }
    Eigen::Quaterniond normalized = quaternion.normalized();
    if (normalized.w() < 0.0) {
        normalized.coeffs() *= -1.0;
    }
    return normalized;
}

Eigen::Matrix4d makeTransform(const Eigen::Vector3d& position, const Eigen::Quaterniond& orientation)
{
    Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
    transform.block<3, 3>(0, 0) = orientation.toRotationMatrix();
    transform.block<3, 1>(0, 3) = position;
    return transform;
}

Eigen::Vector3d yamlVector3(const YAML::Node& node, const std::string& field_name)
{
    if (!node.IsSequence() || node.size() != 3) {
        throw std::runtime_error(field_name + " must be a 3-vector");
    }
    return Eigen::Vector3d(node[0].as<double>(), node[1].as<double>(), node[2].as<double>());
}

double yamlDoubleOrDefault(const YAML::Node& node, const std::string& name, double default_value)
{
    return node[name] ? node[name].as<double>() : default_value;
}

std::string yamlStringOrDefault(const YAML::Node& node, const std::string& name, const std::string& default_value)
{
    return node[name] ? node[name].as<std::string>() : default_value;
}

bool yamlBoolOrDefault(const YAML::Node& node, const std::string& name, bool default_value)
{
    return node[name] ? node[name].as<bool>() : default_value;
}

double smoothStep(double value)
{
    const double tau = std::max(0.0, std::min(1.0, value));
    return tau * tau * (3.0 - 2.0 * tau);
}

std::string targetTypeName(std::uint8_t target_type)
{
    if (target_type == space_assembly_msgs::PlannerCommand::TARGET_TYPE_ABSOLUTE) {
        return "absolute";
    }
    if (target_type == space_assembly_msgs::PlannerCommand::TARGET_TYPE_HOLD_CURRENT_TCP) {
        return "hold_current_tcp";
    }
    return "relative_to_current_tcp";
}

std::string resolvePlannerMode(const YAML::Node& options)
{
    if (options["mode"]) {
        return options["mode"].as<std::string>();
    }
    if (options["primitive"]) {
        return options["primitive"].as<std::string>();
    }
    if (options["waypoints"]) {
        return "multi_cartesian";
    }
    return "single_cartesian";
}

void fillTwist(const lie::Vector6d& value, geometry_msgs::Twist* message)
{
    message->linear.x = value[0];
    message->linear.y = value[1];
    message->linear.z = value[2];
    message->angular.x = value[3];
    message->angular.y = value[4];
    message->angular.z = value[5];
}

void fillAccel(const lie::Vector6d& value, geometry_msgs::Accel* message)
{
    message->linear.x = value[0];
    message->linear.y = value[1];
    message->linear.z = value[2];
    message->angular.x = value[3];
    message->angular.y = value[4];
    message->angular.z = value[5];
}

void checkDelta(const CartesianTrajectoryBuilderConfig& config, const lie::Vector6d& delta_body)
{
    if (config.max_translation_delta > 0.0 && delta_body.head<3>().norm() > config.max_translation_delta) {
        throw std::runtime_error("translation delta exceeds max_translation_delta");
    }
    if (config.max_rotation_delta > 0.0 && delta_body.tail<3>().norm() > config.max_rotation_delta) {
        throw std::runtime_error("rotation delta exceeds max_rotation_delta");
    }
}

space_assembly_msgs::ReferenceTrajectoryPoint makeTrajectoryPoint(
    const CartesianTrajectoryBuilderConfig& config, double time_from_start,
    const DecoupledTrajectorySample& sample, const std::string& detail)
{
    space_assembly_msgs::ReferenceTrajectoryPoint point;
    point.time_from_start = ros::Duration(time_from_start);
    point.frame_id = config.tcp_frame_id;
    point.has_pose = true;
    point.pose = transformations::poseFromTransform(sample.transform);
    point.has_twist = true;
    fillTwist(sample.spatial_twist, &point.twist);
    point.has_acceleration = true;
    fillAccel(sample.spatial_acceleration, &point.acceleration);
    point.has_body_twist = false;
    point.has_body_acceleration = false;
    point.has_wrench = false;
    point.has_joint_position = false;
    point.has_joint_velocity = false;
    point.detail = detail;
    return point;
}

Eigen::Matrix3d rotationFromRollPitchYaw(const Eigen::Vector3d& rpy)
{
    return (Eigen::AngleAxisd(rpy.z(), Eigen::Vector3d::UnitZ()) *
            Eigen::AngleAxisd(rpy.y(), Eigen::Vector3d::UnitY()) *
            Eigen::AngleAxisd(rpy.x(), Eigen::Vector3d::UnitX()))
        .toRotationMatrix();
}

Eigen::Vector3d angularVelocityFromFiniteDifference(const Eigen::Matrix3d& rotation_prev,
                                                    const Eigen::Matrix3d& rotation_current,
                                                    const Eigen::Matrix3d& rotation_next,
                                                    double dt)
{
    if (dt <= 1.0e-12) {
        return Eigen::Vector3d::Zero();
    }
    const Eigen::Matrix3d rotation_dot = (rotation_next - rotation_prev) / dt;
    const Eigen::Matrix3d omega_hat = rotation_dot * rotation_current.transpose();
    const Eigen::Matrix3d skew_part = 0.5 * (omega_hat - omega_hat.transpose());
    return Eigen::Vector3d(skew_part(2, 1), skew_part(0, 2), skew_part(1, 0));
}

bool resolveHoldLastPoint(const CartesianTrajectoryBuilderConfig& config,
                          const space_assembly_msgs::PlannerCommand& command, const YAML::Node& options)
{
    if (options["hold_last_point"]) {
        return options["hold_last_point"].as<bool>();
    }
    return command.hold_position || config.hold_last_point;
}

bool resolvePrependCurrentPose(const CartesianTrajectoryBuilderConfig& config, const YAML::Node& options)
{
    if (options["prepend_current_pose"]) {
        return options["prepend_current_pose"].as<bool>();
    }
    return config.prepend_current_pose_to_target_commands;
}

double resolveTrajectoryDt(const CartesianTrajectoryBuilderConfig& config, const YAML::Node& options)
{
    const double value = options["trajectory_dt"] ? options["trajectory_dt"].as<double>() : config.trajectory_dt;
    if (!std::isfinite(value) || value <= 0.0) {
        throw std::runtime_error("trajectory_dt must be finite and positive");
    }
    return std::max(1.0e-4, value);
}

double resolveCircleTrajectoryDt(const CartesianTrajectoryBuilderConfig& config, const YAML::Node& options,
                                 const YAML::Node& circle_options)
{
    const double value = circle_options["trajectory_dt"]
                             ? circle_options["trajectory_dt"].as<double>()
                             : (options["trajectory_dt"] ? options["trajectory_dt"].as<double>() : config.trajectory_dt);
    if (!std::isfinite(value) || value <= 0.0) {
        throw std::runtime_error("circle.trajectory_dt must be finite and positive");
    }
    return std::max(1.0e-4, value);
}

std::vector<double> resolveSegmentDurations(const CartesianTrajectoryBuilderConfig& config,
                                            const YAML::Node& options, std::size_t waypoint_count)
{
    const std::size_t segment_count = waypoint_count - 1;
    std::vector<double> durations;

    if (options["segment_durations"]) {
        const YAML::Node duration_node = options["segment_durations"];
        if (duration_node.IsSequence()) {
            for (const auto& entry : duration_node) {
                durations.push_back(entry.as<double>());
            }
        } else {
            durations.push_back(duration_node.as<double>());
        }
    } else {
        durations = config.default_segment_durations;
    }

    if (durations.size() == 1 && segment_count > 1) {
        durations.assign(segment_count, durations.front());
    }
    if (durations.size() != segment_count) {
        throw std::runtime_error("segment_durations must be scalar or match segment count");
    }
    for (double& duration : durations) {
        if (!std::isfinite(duration) || duration <= 0.0) {
            throw std::runtime_error("segment_durations must contain finite positive values");
        }
    }
    return durations;
}

Eigen::Matrix4d resolveFinalTransform(const CartesianTrajectoryBuilderConfig& config,
                                      const space_assembly_msgs::PlannerCommand& command,
                                      const Eigen::Matrix4d& start_transform)
{
    if (command.target_type == space_assembly_msgs::PlannerCommand::TARGET_TYPE_ABSOLUTE) {
        if (!command.header.frame_id.empty() && command.header.frame_id != config.base_frame_id) {
            throw std::runtime_error("absolute target frame must match base_frame_id");
        }
        const Eigen::Matrix4d target = transformations::transformFromPose(command.target_pose);
        checkDelta(config, lie::logTransform(start_transform.inverse() * target));
        return target;
    }

    lie::Vector6d delta = lie::Vector6d::Zero();
    for (std::size_t index = 0; index < lie::kTaskDof; ++index) {
        delta[static_cast<Eigen::Index>(index)] = command.relative_delta_body[index];
    }
    checkDelta(config, delta);
    return start_transform * lie::expTransform(delta);
}

DecoupledTrajectory::TransformVector parseYamlWaypoints(const YAML::Node& waypoints_node, std::uint8_t target_type,
                                                        const Eigen::Matrix4d& start_transform)
{
    if (!waypoints_node.IsSequence()) {
        throw std::runtime_error("options_yaml/waypoints must be a sequence");
    }

    DecoupledTrajectory::TransformVector waypoints;
    for (const auto& waypoint_node : waypoints_node) {
        if (!waypoint_node["position"] || !waypoint_node["orientation"]) {
            throw std::runtime_error("waypoint must contain position and orientation");
        }

        const Eigen::Vector3d position = yamlVector3(waypoint_node["position"], "waypoint.position");
        const YAML::Node orientation_node = waypoint_node["orientation"];
        if (!orientation_node.IsSequence()) {
            throw std::runtime_error("waypoint.orientation must be a sequence");
        }

        Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
        if (orientation_node.size() == 4) {
            orientation = normalizedQuaternion(
                Eigen::Quaterniond(orientation_node[3].as<double>(), orientation_node[0].as<double>(),
                                   orientation_node[1].as<double>(), orientation_node[2].as<double>()),
                "waypoint.orientation");
        } else if (orientation_node.size() == 3 &&
                   target_type == space_assembly_msgs::PlannerCommand::TARGET_TYPE_RELATIVE_TO_CURRENT_TCP) {
            orientation = normalizedQuaternion(
                Eigen::Quaterniond(lie::expRotation(yamlVector3(orientation_node, "waypoint.orientation"))),
                "waypoint.orientation");
        } else {
            throw std::runtime_error("absolute waypoint orientation must be [x, y, z, w]; "
                                     "relative waypoint orientation may also be so(3) [rx, ry, rz]");
        }

        const Eigen::Matrix4d waypoint = makeTransform(position, orientation);
        if (target_type == space_assembly_msgs::PlannerCommand::TARGET_TYPE_RELATIVE_TO_CURRENT_TCP) {
            waypoints.push_back(start_transform * waypoint);
        } else {
            waypoints.push_back(waypoint);
        }
    }
    return waypoints;
}

DecoupledTrajectory::TransformVector resolveWaypoints(const CartesianTrajectoryBuilderConfig& config,
                                                      const space_assembly_msgs::PlannerCommand& command,
                                                      const YAML::Node& options,
                                                      const Eigen::Matrix4d& start_transform)
{
    DecoupledTrajectory::TransformVector waypoints;

    if (options["waypoints"]) {
        waypoints = parseYamlWaypoints(options["waypoints"], command.target_type, start_transform);
        if (resolvePrependCurrentPose(config, options) || waypoints.size() == 1) {
            waypoints.insert(waypoints.begin(), start_transform);
        }
        return waypoints;
    }

    const Eigen::Matrix4d final_transform = resolveFinalTransform(config, command, start_transform);
    waypoints.push_back(start_transform);
    if (lie::logTransform(start_transform.inverse() * final_transform).norm() > 1.0e-9) {
        waypoints.push_back(final_transform);
    }
    return waypoints;
}

void appendHoldTrajectory(const CartesianTrajectoryBuilderConfig& config, const Eigen::Matrix4d& transform,
                          const std::string& detail, space_assembly_msgs::ReferenceTrajectory* trajectory)
{
    DecoupledTrajectorySample sample;
    sample.transform = transform;
    sample.spatial_twist = lie::Vector6d::Zero();
    sample.spatial_acceleration = lie::Vector6d::Zero();
    trajectory->points.push_back(makeTrajectoryPoint(config, 0.0, sample, detail));
    if (config.hold_command_duration > 0.0) {
        trajectory->points.push_back(makeTrajectoryPoint(config, config.hold_command_duration, sample, detail));
    }
}

void appendDecoupledWaypointTrajectory(const CartesianTrajectoryBuilderConfig& config,
                                      const DecoupledTrajectory::TransformVector& waypoints,
                                      const YAML::Node& options, const std::string& detail,
                                      space_assembly_msgs::ReferenceTrajectory* trajectory)
{
    for (std::size_t index = 1; index < waypoints.size(); ++index) {
        checkDelta(config, lie::logTransform(waypoints[index - 1].inverse() * waypoints[index]));
    }

    const std::vector<double> durations = resolveSegmentDurations(config, options, waypoints.size());
    const double effective_dt = resolveTrajectoryDt(config, options);
    const DecoupledTrajectory decoupled_trajectory(waypoints, durations);
    const std::size_t step_count = static_cast<std::size_t>(std::ceil(decoupled_trajectory.duration() / effective_dt));
    for (std::size_t index = 0; index <= step_count; ++index) {
        const double time = (index == step_count)
                                ? decoupled_trajectory.duration()
                                : std::min(decoupled_trajectory.duration(), static_cast<double>(index) * effective_dt);
        trajectory->points.push_back(makeTrajectoryPoint(config, time, decoupled_trajectory.sample(time), detail));
    }
}

void appendCircleTrajectory(const CartesianTrajectoryBuilderConfig& config, const Eigen::Matrix4d& start_transform,
                            const YAML::Node& options, const std::string& detail,
                            space_assembly_msgs::ReferenceTrajectory* trajectory)
{
    const YAML::Node circle_options = options["circle"];
    if (!circle_options || !circle_options.IsMap()) {
        throw std::runtime_error("circle_xy primitive requires options_yaml/circle map");
    }

    const double radius = yamlDoubleOrDefault(circle_options, "radius", 0.1);
    const double approach_duration = yamlDoubleOrDefault(circle_options, "approach_duration", 5.0);
    const double circle_duration = yamlDoubleOrDefault(circle_options, "duration", 20.0);
    const double return_duration = yamlDoubleOrDefault(circle_options, "return_duration", 5.0);
    const double revolutions = yamlDoubleOrDefault(circle_options, "revolutions", 1.0);
    const double start_phase = yamlDoubleOrDefault(circle_options, "start_phase", 0.0);
    const std::string direction = yamlStringOrDefault(circle_options, "direction", "ccw");
    const double direction_sign = (direction == "cw") ? -1.0 : 1.0;
    if (direction != "cw" && direction != "ccw") {
        throw std::runtime_error("circle.direction must be `cw` or `ccw`");
    }
    if (!std::isfinite(radius) || radius <= 0.0) {
        throw std::runtime_error("circle.radius must be finite and positive");
    }
    if (!std::isfinite(approach_duration) || approach_duration < 0.0) {
        throw std::runtime_error("circle.approach_duration must be finite and non-negative");
    }
    if (!std::isfinite(circle_duration) || circle_duration <= 0.0) {
        throw std::runtime_error("circle.duration must be finite and positive");
    }
    if (!std::isfinite(return_duration) || return_duration < 0.0) {
        throw std::runtime_error("circle.return_duration must be finite and non-negative");
    }
    if (!std::isfinite(revolutions) || revolutions <= 0.0) {
        throw std::runtime_error("circle.revolutions must be finite and positive");
    }
    if (!std::isfinite(start_phase)) {
        throw std::runtime_error("circle.start_phase must be finite");
    }

    const double effective_dt = resolveCircleTrajectoryDt(config, options, circle_options);
    const Eigen::Vector3d center = start_transform.block<3, 1>(0, 3);
    const Eigen::Matrix3d rotation = start_transform.block<3, 3>(0, 0);
    const Eigen::Vector3d local_circle_start(radius * std::cos(start_phase), radius * std::sin(start_phase), 0.0);

    Eigen::Matrix4d circle_start_transform = start_transform;
    circle_start_transform.block<3, 1>(0, 3) = center + rotation * local_circle_start;

    // approach 段：从当前 TCP 平滑移动到圆周起点，避免第一帧 reference 跳变。
    if (approach_duration > 1.0e-9) {
        DecoupledTrajectory::TransformVector approach_waypoints;
        approach_waypoints.push_back(start_transform);
        approach_waypoints.push_back(circle_start_transform);
        const DecoupledTrajectory approach_trajectory(approach_waypoints, {approach_duration});
        const std::size_t approach_steps = static_cast<std::size_t>(std::ceil(approach_duration / effective_dt));
        for (std::size_t index = 0; index < approach_steps; ++index) {
            const double time = std::min(approach_duration, static_cast<double>(index) * effective_dt);
            trajectory->points.push_back(makeTrajectoryPoint(config, time, approach_trajectory.sample(time), detail));
        }
    }

    // circle 段：以当前 attachment 为圆心，在当前 attachment XY 平面内按五次时间律画圆。
    const std::size_t circle_steps = static_cast<std::size_t>(std::ceil(circle_duration / effective_dt));
    for (std::size_t index = 0; index <= circle_steps; ++index) {
        const double local_time =
            (index == circle_steps) ? circle_duration
                                    : std::min(circle_duration, static_cast<double>(index) * effective_dt);
        const double tau = std::max(0.0, std::min(1.0, local_time / circle_duration));
        const double tau2 = tau * tau;
        const double tau3 = tau2 * tau;
        const double tau4 = tau3 * tau;
        const double tau5 = tau4 * tau;
        const double alpha = 10.0 * tau3 - 15.0 * tau4 + 6.0 * tau5;
        const double alpha_dot = (30.0 * tau2 - 60.0 * tau3 + 30.0 * tau4) / circle_duration;
        const double alpha_ddot =
            (60.0 * tau - 180.0 * tau2 + 120.0 * tau3) / (circle_duration * circle_duration);

        const double phase = start_phase + direction_sign * 2.0 * kPi * revolutions * alpha;
        const double phase_dot = direction_sign * 2.0 * kPi * revolutions * alpha_dot;
        const double phase_ddot = direction_sign * 2.0 * kPi * revolutions * alpha_ddot;

        const Eigen::Vector3d local_position(radius * std::cos(phase), radius * std::sin(phase), 0.0);
        const Eigen::Vector3d local_phase_derivative(-radius * std::sin(phase), radius * std::cos(phase), 0.0);
        const Eigen::Vector3d local_phase_second_derivative(-radius * std::cos(phase), -radius * std::sin(phase), 0.0);

        DecoupledTrajectorySample sample;
        sample.transform = start_transform;
        sample.transform.block<3, 1>(0, 3) = center + rotation * local_position;
        sample.spatial_twist.head<3>() = rotation * (local_phase_derivative * phase_dot);
        sample.spatial_acceleration.head<3>() =
            rotation * (local_phase_second_derivative * phase_dot * phase_dot + local_phase_derivative * phase_ddot);
        sample.finished = index == circle_steps;
        trajectory->points.push_back(makeTrajectoryPoint(config, approach_duration + local_time, sample, detail));
    }

    // return 段：从圆周终点平滑回到触发命令时的当前 TCP 位姿。
    if (return_duration > 1.0e-9) {
        const double final_phase = start_phase + direction_sign * 2.0 * kPi * revolutions;
        const Eigen::Vector3d final_local_position(radius * std::cos(final_phase), radius * std::sin(final_phase), 0.0);
        Eigen::Matrix4d circle_end_transform = start_transform;
        circle_end_transform.block<3, 1>(0, 3) = center + rotation * final_local_position;

        DecoupledTrajectory::TransformVector return_waypoints;
        return_waypoints.push_back(circle_end_transform);
        return_waypoints.push_back(start_transform);
        const DecoupledTrajectory return_trajectory(return_waypoints, {return_duration});
        const std::size_t return_steps = static_cast<std::size_t>(std::ceil(return_duration / effective_dt));
        const double return_start_time = approach_duration + circle_duration;
        for (std::size_t index = 1; index <= return_steps; ++index) {
            const double local_time =
                (index == return_steps) ? return_duration
                                        : std::min(return_duration, static_cast<double>(index) * effective_dt);
            trajectory->points.push_back(
                makeTrajectoryPoint(config, return_start_time + local_time, return_trajectory.sample(local_time), detail));
        }
    }
}

struct SpiralExplorationOptions {
    double approach_z = 0.02;
    double stage1_duration = 4.0;
    double stage2_duration = 6.0;
    double stage1_z = 0.001;
    double stage2_z = 0.0;
    double stage1_radius = 0.06;
    double stage2_radius = 0.02;
    double spiral_frequency = 0.4;
    Eigen::Vector3d stage1_rotation_amplitude = Eigen::Vector3d::Constant(0.174533);
    Eigen::Vector3d stage2_rotation_amplitude = Eigen::Vector3d(0.104720, 0.104720, 0.174533);
    Eigen::Vector3d rotation_frequency = Eigen::Vector3d(0.4, 0.4, 0.5);
    double trajectory_dt = 0.005;
    double spiral_phase = 0.0;
    Eigen::Vector3d rotation_phase = Eigen::Vector3d::Zero();
};

SpiralExplorationOptions parseSpiralExplorationOptions(const CartesianTrajectoryBuilderConfig& config,
                                                       const YAML::Node& options)
{
    const YAML::Node spiral = options["spiral"];
    if (!spiral || !spiral.IsMap()) {
        throw std::runtime_error("spiral_exploration mode requires options_yaml/spiral map");
    }
    if (yamlBoolOrDefault(spiral, "random_phase", false)) {
        throw std::runtime_error("spiral.random_phase=true is not supported in the real-robot planner v1");
    }

    SpiralExplorationOptions output;
    output.approach_z = yamlDoubleOrDefault(spiral, "approach_z", output.approach_z);
    output.stage1_duration = yamlDoubleOrDefault(spiral, "stage1_duration", output.stage1_duration);
    output.stage2_duration = yamlDoubleOrDefault(spiral, "stage2_duration", output.stage2_duration);
    output.stage1_z = yamlDoubleOrDefault(spiral, "stage1_z", output.stage1_z);
    output.stage2_z = yamlDoubleOrDefault(spiral, "stage2_z", output.stage2_z);
    output.stage1_radius = yamlDoubleOrDefault(spiral, "stage1_radius", output.stage1_radius);
    output.stage2_radius = yamlDoubleOrDefault(spiral, "stage2_radius", output.stage2_radius);
    output.spiral_frequency = yamlDoubleOrDefault(spiral, "spiral_frequency", output.spiral_frequency);
    output.trajectory_dt = spiral["trajectory_dt"] ? spiral["trajectory_dt"].as<double>()
                                                    : (options["trajectory_dt"] ? options["trajectory_dt"].as<double>()
                                                                                : config.trajectory_dt);
    output.spiral_phase = yamlDoubleOrDefault(spiral, "spiral_phase", output.spiral_phase);

    if (spiral["stage1_rotation_amplitude"]) {
        output.stage1_rotation_amplitude =
            yamlVector3(spiral["stage1_rotation_amplitude"], "spiral.stage1_rotation_amplitude");
    }
    if (spiral["stage2_rotation_amplitude"]) {
        output.stage2_rotation_amplitude =
            yamlVector3(spiral["stage2_rotation_amplitude"], "spiral.stage2_rotation_amplitude");
    }
    if (spiral["rotation_frequency"]) {
        output.rotation_frequency = yamlVector3(spiral["rotation_frequency"], "spiral.rotation_frequency");
    }
    if (spiral["rotation_phase"]) {
        output.rotation_phase = yamlVector3(spiral["rotation_phase"], "spiral.rotation_phase");
    }

    if (!std::isfinite(output.stage1_duration) || output.stage1_duration <= 0.0) {
        throw std::runtime_error("spiral.stage1_duration must be finite and positive");
    }
    if (!std::isfinite(output.stage2_duration) || output.stage2_duration <= 0.0) {
        throw std::runtime_error("spiral.stage2_duration must be finite and positive");
    }
    if (!std::isfinite(output.stage1_radius) || output.stage1_radius < 0.0 ||
        !std::isfinite(output.stage2_radius) || output.stage2_radius < 0.0) {
        throw std::runtime_error("spiral stage radii must be finite and non-negative");
    }
    if (!std::isfinite(output.trajectory_dt) || output.trajectory_dt <= 0.0) {
        throw std::runtime_error("spiral.trajectory_dt must be finite and positive");
    }
    if (!std::isfinite(output.spiral_frequency) || !std::isfinite(output.spiral_phase) ||
        !output.stage1_rotation_amplitude.allFinite() || !output.stage2_rotation_amplitude.allFinite() ||
        !output.rotation_frequency.allFinite() || !output.rotation_phase.allFinite()) {
        throw std::runtime_error("spiral parameters must be finite");
    }

    output.trajectory_dt = std::max(1.0e-4, output.trajectory_dt);
    return output;
}

Eigen::Matrix4d sampleSpiralExplorationTransform(const Eigen::Matrix4d& reference_transform,
                                                 const SpiralExplorationOptions& options,
                                                 double elapsed)
{
    const double stage1_duration = options.stage1_duration;
    const double stage2_duration = options.stage2_duration;
    double radius = 0.0;
    double z = 0.0;
    Eigen::Vector3d rotation_amplitude = Eigen::Vector3d::Zero();

    if (elapsed < stage1_duration) {
        const double blend = smoothStep(elapsed / stage1_duration);
        radius = options.stage1_radius * blend;
        z = options.approach_z + blend * (options.stage1_z - options.approach_z);
        rotation_amplitude = options.stage1_rotation_amplitude * blend;
    } else {
        const double stage_time = std::min(std::max(elapsed - stage1_duration, 0.0), stage2_duration);
        const double blend = smoothStep(stage_time / stage2_duration);
        radius = options.stage1_radius + blend * (options.stage2_radius - options.stage1_radius);
        z = options.stage1_z + blend * (options.stage2_z - options.stage1_z);
        rotation_amplitude = options.stage1_rotation_amplitude +
                             blend * (options.stage2_rotation_amplitude - options.stage1_rotation_amplitude);
    }

    const double phase = options.spiral_phase + 2.0 * kPi * options.spiral_frequency * elapsed;
    const Eigen::Vector3d translation(radius * std::cos(phase), radius * std::sin(phase), z);
    const Eigen::Vector3d rotation_phase =
        2.0 * kPi * options.rotation_frequency * elapsed + options.rotation_phase;
    const Eigen::Vector3d rpy(rotation_amplitude.x() * std::sin(rotation_phase.x()),
                              rotation_amplitude.y() * std::sin(rotation_phase.y()),
                              rotation_amplitude.z() * std::sin(rotation_phase.z()));

    Eigen::Matrix4d relative_transform = Eigen::Matrix4d::Identity();
    relative_transform.block<3, 3>(0, 0) = rotationFromRollPitchYaw(rpy);
    relative_transform.block<3, 1>(0, 3) = translation;
    return reference_transform * relative_transform;
}

void appendSpiralExplorationTrajectory(const CartesianTrajectoryBuilderConfig& config,
                                       const Eigen::Matrix4d& start_transform,
                                       const YAML::Node& options,
                                       const std::string& detail,
                                       space_assembly_msgs::ReferenceTrajectory* trajectory)
{
    const SpiralExplorationOptions spiral_options = parseSpiralExplorationOptions(config, options);
    const double total_duration = spiral_options.stage1_duration + spiral_options.stage2_duration;
    const std::size_t step_count =
        static_cast<std::size_t>(std::ceil(total_duration / spiral_options.trajectory_dt));

    std::vector<double> times;
    std::vector<Eigen::Matrix4d, Eigen::aligned_allocator<Eigen::Matrix4d>> transforms;
    times.reserve(step_count + 1);
    transforms.reserve(step_count + 1);
    for (std::size_t index = 0; index <= step_count; ++index) {
        const double time = (index == step_count)
                                ? total_duration
                                : std::min(total_duration, static_cast<double>(index) * spiral_options.trajectory_dt);
        times.push_back(time);
        transforms.push_back(sampleSpiralExplorationTransform(start_transform, spiral_options, time));
    }

    std::vector<lie::Vector6d> twists(times.size(), lie::Vector6d::Zero());
    std::vector<lie::Vector6d> accelerations(times.size(), lie::Vector6d::Zero());
    for (std::size_t index = 0; index < times.size(); ++index) {
        const std::size_t prev = (index == 0) ? index : index - 1;
        const std::size_t next = (index + 1 < times.size()) ? index + 1 : index;
        const double dt = times[next] - times[prev];
        if (dt <= 1.0e-12) {
            continue;
        }

        const Eigen::Vector3d position_prev = transforms[prev].block<3, 1>(0, 3);
        const Eigen::Vector3d position_next = transforms[next].block<3, 1>(0, 3);
        const Eigen::Matrix3d rotation_prev = transforms[prev].block<3, 3>(0, 0);
        const Eigen::Matrix3d rotation_current = transforms[index].block<3, 3>(0, 0);
        const Eigen::Matrix3d rotation_next = transforms[next].block<3, 3>(0, 0);

        twists[index].head<3>() = (position_next - position_prev) / dt;
        twists[index].tail<3>() =
            angularVelocityFromFiniteDifference(rotation_prev, rotation_current, rotation_next, dt);
    }
    for (std::size_t index = 0; index < times.size(); ++index) {
        const std::size_t prev = (index == 0) ? index : index - 1;
        const std::size_t next = (index + 1 < times.size()) ? index + 1 : index;
        const double dt = times[next] - times[prev];
        if (dt > 1.0e-12) {
            accelerations[index] = (twists[next] - twists[prev]) / dt;
        }
    }

    for (std::size_t index = 0; index < times.size(); ++index) {
        DecoupledTrajectorySample sample;
        sample.transform = transforms[index];
        sample.spatial_twist = twists[index];
        sample.spatial_acceleration = accelerations[index];
        sample.finished = index + 1 == times.size();
        trajectory->points.push_back(makeTrajectoryPoint(config, times[index], sample, detail));
    }
}

} // namespace

CartesianTrajectoryBuilder::CartesianTrajectoryBuilder(CartesianTrajectoryBuilderConfig config)
    : config_(std::move(config))
{
    config_.trajectory_dt = std::max(1.0e-4, config_.trajectory_dt);
    config_.hold_command_duration = std::max(0.0, config_.hold_command_duration);
    for (double& duration : config_.default_segment_durations) {
        duration = std::max(1.0e-3, duration);
    }
    if (config_.default_segment_durations.empty()) {
        config_.default_segment_durations.push_back(10.0);
    }
}

space_assembly_msgs::ReferenceTrajectory CartesianTrajectoryBuilder::build(
    const CartesianTrajectoryRequest& request) const
{
    const auto& command = request.command;
    const YAML::Node& options = request.options;
    const std::string detail = command.detail.empty() ? "target_type=" + targetTypeName(command.target_type)
                                                      : command.detail;

    space_assembly_msgs::ReferenceTrajectory trajectory;
    trajectory.header.stamp = ros::Time::now();
    trajectory.header.frame_id = config_.base_frame_id;
    trajectory.source = "planner";
    trajectory.control_mode =
        command.preferred_controller.empty() ? config_.preferred_controller : command.preferred_controller;
    trajectory.trajectory_id = command.command_id.empty() ? "planner_command" : command.command_id;
    trajectory.hold_last_point = resolveHoldLastPoint(config_, command, options);
    trajectory.detail = detail;

    if (command.target_type == space_assembly_msgs::PlannerCommand::TARGET_TYPE_HOLD_CURRENT_TCP) {
        appendHoldTrajectory(config_, request.start_transform, detail, &trajectory);
        return trajectory;
    }

    const std::string mode = resolvePlannerMode(options);
    if (mode == "circle_xy") {
        appendCircleTrajectory(config_, request.start_transform, options, detail, &trajectory);
        return trajectory;
    }
    if (mode == "spiral_exploration") {
        appendSpiralExplorationTrajectory(config_, request.start_transform, options, detail, &trajectory);
        return trajectory;
    }
    if (mode != "single_cartesian" && mode != "multi_cartesian") {
        throw std::runtime_error("unsupported planner mode: " + mode);
    }
    if (mode == "multi_cartesian" && !options["waypoints"]) {
        throw std::runtime_error("multi_cartesian mode requires options_yaml/waypoints");
    }

    if (config_.backend != "decoupled") {
        ROS_WARN_STREAM_THROTTLE(1.0, "planner: unsupported backend `" << config_.backend << "`, using decoupled");
    }

    const auto waypoints = resolveWaypoints(config_, command, options, request.start_transform);
    if (waypoints.size() < 2) {
        appendHoldTrajectory(config_, request.start_transform, detail, &trajectory);
        return trajectory;
    }

    appendDecoupledWaypointTrajectory(config_, waypoints, options, detail, &trajectory);
    return trajectory;
}

} // namespace space_assembly_planner
