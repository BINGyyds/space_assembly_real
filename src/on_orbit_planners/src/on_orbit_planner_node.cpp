#include "on_orbit_planners/command_target_resolution.h"
#include "on_orbit_planners/trajectory_planning_opti.h"
#include "on_orbit_planners/trajectory_planning_se3.h"
#include <XmlRpcValue.h>
#include <cmath>
#include <franka_msgs/FrankaState.h>
#include <memory>
#include <on_orbit_msgs/PlannerCommand.h>
#include <on_orbit_msgs/PlannerStatus.h>
#include <on_orbit_msgs/ReferenceTrajectory.h>
#include <on_orbit_msgs/ReferenceTrajectoryPoint.h>
#include <ros/ros.h>
#include <yaml-cpp/yaml.h>

namespace {

Eigen::Vector3d parseVector3Param(const XmlRpc::XmlRpcValue& value, const std::string& param_name)
{
    if (value.getType() != XmlRpc::XmlRpcValue::TypeArray || value.size() != 3) {
        throw std::runtime_error(param_name + " must be an array of size 3");
    }

    Eigen::Vector3d result;
    for (int i = 0; i < 3; ++i) {
        if (value[i].getType() != XmlRpc::XmlRpcValue::TypeDouble &&
            value[i].getType() != XmlRpc::XmlRpcValue::TypeInt) {
            throw std::runtime_error(param_name + " must contain numeric values");
        }
        result[i] = static_cast<double>(value[i]);
    }
    return result;
}

Eigen::Matrix3d normalizedRotationFromQuaternion(const Eigen::Quaterniond& quaternion, const std::string& param_name)
{
    Eigen::Quaterniond q = quaternion;
    if (q.norm() <= 1e-12) {
        throw std::runtime_error(param_name + " has zero quaternion norm");
    }
    q.normalize();
    if (q.w() < 0.0) {
        q.coeffs() *= -1.0;
    }
    return q.toRotationMatrix();
}

Eigen::Matrix3d parseQuaternionParam(const XmlRpc::XmlRpcValue& value, const std::string& param_name)
{
    if (value.getType() != XmlRpc::XmlRpcValue::TypeArray || value.size() != 4) {
        throw std::runtime_error(param_name + " must be an array of size 4 (xyzw)");
    }

    double qx = 0.0;
    double qy = 0.0;
    double qz = 0.0;
    double qw = 1.0;
    for (int i = 0; i < 4; ++i) {
        if (value[i].getType() != XmlRpc::XmlRpcValue::TypeDouble &&
            value[i].getType() != XmlRpc::XmlRpcValue::TypeInt) {
            throw std::runtime_error(param_name + " must contain numeric values");
        }
        const double current = static_cast<double>(value[i]);
        if (i == 0) {
            qx = current;
        }
        else if (i == 1) {
            qy = current;
        }
        else if (i == 2) {
            qz = current;
        }
        else {
            qw = current;
        }
    }

    return normalizedRotationFromQuaternion(Eigen::Quaterniond(qw, qx, qy, qz), param_name);
}

bool hasTargetPose(const geometry_msgs::PoseStamped& target_pose)
{
    const auto&  p               = target_pose.pose.position;
    const auto&  q               = target_pose.pose.orientation;
    const double position_norm   = std::abs(p.x) + std::abs(p.y) + std::abs(p.z);
    const double quaternion_norm = std::abs(q.x) + std::abs(q.y) + std::abs(q.z) + std::abs(q.w);
    return !target_pose.header.frame_id.empty() || !target_pose.header.stamp.isZero() || position_norm > 1e-12 ||
           quaternion_norm > 1e-12;
}

std::string targetTypeName(on_orbit_planners::PlannerTargetType target_type)
{
    switch (target_type) {
    case on_orbit_planners::PlannerTargetType::kRelativeToCurrentEe: return "relative_to_current_ee";
    case on_orbit_planners::PlannerTargetType::kHoldCurrentEe: return "hold_current_ee";
    case on_orbit_planners::PlannerTargetType::kAbsolute:
    default: return "absolute";
    }
}

}   // namespace

class OnOrbitPlannerNode
{
public:
    OnOrbitPlannerNode(ros::NodeHandle& nh, ros::NodeHandle& pnh)
        : nh_(nh)
        , pnh_(pnh)
    {
        pnh_.param<std::string>("planner_id", planner_id_, "planner");
        pnh_.param<std::string>("backend", backend_, "decoupled");
        pnh_.param<std::string>("preferred_controller", preferred_controller_, "imp");
        pnh_.param<std::string>("franka_state_topic", franka_state_topic_, "/franka_state_controller/franka_states");
        pnh_.param<double>("trajectory_dt", trajectory_dt_, 0.02);
        pnh_.param<double>("hold_command_duration", hold_command_duration_, 0.25);
        pnh_.param<bool>("hold_last_point", hold_last_point_, true);
        pnh_.param<bool>("prepend_current_pose_to_target_commands", prepend_current_pose_to_target_commands_, true);
        pnh_.param<double>("status_publish_rate", status_publish_rate_, 2.0);
        pnh_.param("default_segment_durations", default_segment_durations_, std::vector<double>{5.0});

        pnh_.param<double>("v_max", default_v_max_, 0.05);
        pnh_.param<double>("w_max", default_w_max_, 0.1);
        pnh_.param<double>("a_max", default_a_max_, 0.2);
        pnh_.param<double>("alpha_max", default_alpha_max_, 0.2);
        loadDefaultWaypoints();

        std::string ref_topic    = "/on_orbit/planners/" + planner_id_ + "/reference";
        std::string status_topic = "/on_orbit/planners/" + planner_id_ + "/status";
        pnh_.param<std::string>("reference_topic", ref_topic, ref_topic);
        pnh_.param<std::string>("status_topic", status_topic, status_topic);

        trajectory_pub_ = nh_.advertise<on_orbit_msgs::ReferenceTrajectory>(ref_topic, 10, true);
        status_pub_     = nh_.advertise<on_orbit_msgs::PlannerStatus>(status_topic, 10);
        if (status_publish_rate_ > 0.0) {
            status_timer_ = nh_.createTimer(
                ros::Duration(1.0 / status_publish_rate_), &OnOrbitPlannerNode::statusTimerCallback, this);
        }
        else {
            ROS_WARN(
                "[%s] status_publish_rate=%.3f disables status heartbeat", planner_id_.c_str(), status_publish_rate_);
        }

        std::string command_topic;
        pnh_.param<std::string>("command_topic", command_topic, "/on_orbit/planner/command");
        command_sub_      = nh_.subscribe(command_topic, 10, &OnOrbitPlannerNode::commandCallback, this);
        franka_state_sub_ = nh_.subscribe(franka_state_topic_, 1, &OnOrbitPlannerNode::frankaStateCallback, this);

        publishStatus("idle", 0.0, "Planner node ready.");
        ROS_INFO("[%s] Unified C++ planner node started (backend=%s, franka_state_topic=%s)",
                 planner_id_.c_str(),
                 backend_.c_str(),
                 franka_state_topic_.c_str());
    }

private:
    void publishStatus(const std::string& state, double progress, const std::string& detail)
    {
        current_status_state_    = state;
        current_status_progress_ = progress;
        current_status_detail_   = detail;
        status_pub_.publish(buildStatusMessage());
    }

    on_orbit_msgs::PlannerStatus buildStatusMessage() const
    {
        on_orbit_msgs::PlannerStatus msg;
        msg.header.stamp = ros::Time::now();
        msg.planner_id   = planner_id_;
        msg.state        = current_status_state_;
        msg.progress     = current_status_progress_;
        msg.detail       = current_status_detail_;
        return msg;
    }

    void statusTimerCallback(const ros::TimerEvent&) { status_pub_.publish(buildStatusMessage()); }

    std::vector<double> resolveSegmentDurations(const YAML::Node& options, size_t waypoint_count) const
    {
        const size_t        num_segments = waypoint_count - 1;
        std::vector<double> segment_durations;

        if (options["segment_durations"]) {
            const YAML::Node& duration_node = options["segment_durations"];
            if (duration_node.IsScalar()) {
                segment_durations.assign(num_segments, duration_node.as<double>());
            }
            else if (duration_node.IsSequence()) {
                for (const auto& item : duration_node) {
                    segment_durations.push_back(item.as<double>());
                }
                if (segment_durations.size() == 1) {
                    segment_durations.assign(num_segments, segment_durations.front());
                }
            }
            else {
                throw std::runtime_error("segment_durations must be a scalar or sequence");
            }
        }
        else if (default_segment_durations_.size() == 1) {
            segment_durations.assign(num_segments, default_segment_durations_.front());
        }
        else {
            segment_durations = default_segment_durations_;
        }

        if (segment_durations.size() != num_segments) {
            throw std::runtime_error("segment_durations mismatch");
        }

        for (const double duration : segment_durations) {
            if (!std::isfinite(duration) || duration <= 0.0) {
                throw std::runtime_error("segment_durations must be finite and > 0");
            }
        }

        return segment_durations;
    }

    std::vector<double> resolvePerSegmentPositiveOption(const YAML::Node& options,
                                                        const std::string& key,
                                                        double             default_value,
                                                        size_t             waypoint_count) const
    {
        const size_t        num_segments = waypoint_count - 1;
        std::vector<double> values;

        if (options[key]) {
            const YAML::Node& value_node = options[key];
            if (value_node.IsScalar()) {
                values.assign(num_segments, value_node.as<double>());
            }
            else if (value_node.IsSequence()) {
                for (const auto& item : value_node) {
                    values.push_back(item.as<double>());
                }
                if (values.size() == 1) {
                    values.assign(num_segments, values.front());
                }
            }
            else {
                throw std::runtime_error(key + " must be a scalar or sequence");
            }
        }
        else {
            values.assign(num_segments, default_value);
        }

        if (values.size() != num_segments) {
            throw std::runtime_error(key + " mismatch");
        }

        for (const double value : values) {
            if (!std::isfinite(value) || value <= 0.0) {
                throw std::runtime_error(key + " must be finite and > 0");
            }
        }

        return values;
    }

    bool resolveHoldLastPoint(const YAML::Node& options, const on_orbit_msgs::PlannerCommand::ConstPtr& msg) const
    {
        if (options["hold_last_point"]) {
            return options["hold_last_point"].as<bool>();
        }
        if (msg->hold_position) {
            return true;
        }
        return hold_last_point_;
    }

    bool resolvePrependCurrentPose(const YAML::Node& options) const
    {
        if (options["prepend_current_pose"]) {
            return options["prepend_current_pose"].as<bool>();
        }
        return prepend_current_pose_to_target_commands_;
    }

    void frankaStateCallback(const franka_msgs::FrankaState::ConstPtr& msg) { last_franka_state_ = msg; }

    std::vector<on_orbit_planners::CartesianWaypoint> buildDefaultWaypoints() const
    {
        std::vector<on_orbit_planners::CartesianWaypoint> waypoints;
        if (default_positions_.size() != default_orientations_.size()) {
            throw std::runtime_error("default_positions/default_orientations size mismatch");
        }

        waypoints.reserve(default_positions_.size());
        for (size_t i = 0; i < default_positions_.size(); ++i) {
            waypoints.push_back(
                on_orbit_planners::waypointFromPositionOrientation(default_positions_[i], default_orientations_[i]));
        }
        return waypoints;
    }

    std::vector<on_orbit_planners::CartesianWaypoint> parseYamlWaypoints(
        const YAML::Node&                          waypoints_node,
        on_orbit_planners::PlannerTargetType target_type) const
    {
        std::vector<on_orbit_planners::CartesianWaypoint> waypoints;
        for (const auto& wp : waypoints_node) {
            if (!wp["position"] || !wp["orientation"]) {
                throw std::runtime_error("Waypoint missing position or orientation.");
            }

            Eigen::Vector3d position;
            position << wp["position"][0].as<double>(), wp["position"][1].as<double>(), wp["position"][2].as<double>();

            on_orbit_planners::CartesianWaypoint waypoint;
            waypoint.position = position;
            const YAML::Node orientation_node = wp["orientation"];
            if (!orientation_node.IsSequence()) {
                throw std::runtime_error("waypoints.orientation must be a sequence");
            }
            if (target_type == on_orbit_planners::PlannerTargetType::kRelativeToCurrentEe &&
                orientation_node.size() == 3) {
                Eigen::Vector3d so3_increment;
                so3_increment << orientation_node[0].as<double>(), orientation_node[1].as<double>(),
                    orientation_node[2].as<double>();
                waypoint.orientation = on_orbit_planners::relativeOrientationQuaternionFromSo3(
                    so3_increment, "waypoints.orientation");
            }
            else if (orientation_node.size() == 4) {
                const Eigen::Quaterniond orientation(orientation_node[3].as<double>(),
                                                     orientation_node[0].as<double>(),
                                                     orientation_node[1].as<double>(),
                                                     orientation_node[2].as<double>());
                if (orientation.norm() <= 1e-12) {
                    throw std::runtime_error("waypoints.orientation has zero quaternion norm");
                }
                waypoint.orientation = orientation.normalized();
            }
            else if (target_type == on_orbit_planners::PlannerTargetType::kRelativeToCurrentEe) {
                throw std::runtime_error("relative waypoints.orientation must be a 3-vector so3 increment");
            }
            else {
                throw std::runtime_error("absolute waypoints.orientation must be a quaternion [x, y, z, w]");
            }
            if (waypoint.orientation.w() < 0.0) {
                waypoint.orientation.coeffs() *= -1.0;
            }
            waypoints.push_back(waypoint);
        }
        return waypoints;
    }

    on_orbit_planners::CartesianWaypoint requireCurrentWaypoint(const std::string& reason) const
    {
        if (!last_franka_state_) {
            throw std::runtime_error("Current end-effector pose unavailable for " + reason + "; waiting on " +
                                     franka_state_topic_);
        }
        return on_orbit_planners::currentEeWaypointFromFrankaState(*last_franka_state_);
    }

    void waypointsToPlannerInputs(const std::vector<on_orbit_planners::CartesianWaypoint>& waypoints,
                                  std::vector<Eigen::Vector3d>*                            positions,
                                  std::vector<Eigen::Matrix3d>*                            orientations) const
    {
        if (positions == nullptr || orientations == nullptr) {
            throw std::runtime_error("waypoint output buffers are null");
        }

        positions->clear();
        orientations->clear();
        positions->reserve(waypoints.size());
        orientations->reserve(waypoints.size());
        for (const auto& waypoint : waypoints) {
            positions->push_back(waypoint.position);
            orientations->push_back(waypoint.orientation.toRotationMatrix());
        }
    }

    on_orbit_msgs::ReferenceTrajectory buildHoldTrajectory(
        const std::string& control_mode, const std::string& trajectory_id,
        const on_orbit_planners::CartesianWaypoint& current_waypoint) const
    {
        on_orbit_msgs::ReferenceTrajectory trajectory;
        trajectory.header.stamp    = ros::Time::now();
        trajectory.source          = "planner";
        trajectory.control_mode    = control_mode;
        trajectory.trajectory_id   = trajectory_id;
        trajectory.hold_last_point = true;
        trajectory.detail          = "target_type=hold_current_ee";

        on_orbit_planners::TrajectoryPointState hold_state;
        hold_state.has_pose = true;
        hold_state.pos      = current_waypoint.position;
        hold_state.vel.setZero();
        hold_state.acc.setZero();
        hold_state.quat << current_waypoint.orientation.x(), current_waypoint.orientation.y(),
            current_waypoint.orientation.z(), current_waypoint.orientation.w();
        hold_state.has_twist = false;
        hold_state.omega.setZero();
        hold_state.has_acceleration = false;
        hold_state.alpha.setZero();
        hold_state.has_body_twist = false;
        hold_state.body_twist.setZero();
        hold_state.has_body_acceleration = false;
        hold_state.body_acc_twist.setZero();

        trajectory.points.push_back(createPoint(0.0, hold_state));
        if (hold_command_duration_ > 0.0) {
            trajectory.points.push_back(createPoint(hold_command_duration_, hold_state));
        }
        return trajectory;
    }

    void commandCallback(const on_orbit_msgs::PlannerCommand::ConstPtr& msg)
    {
        if (!msg->planner_id.empty() && msg->planner_id != planner_id_) {
            publishStatus("ignored", 0.0, "Command targets another planner.");
            return;
        }

        publishStatus("received", 0.1, "Command received, planning...");

        try {
            YAML::Node options;
            if (!msg->options_yaml.empty()) {
                options = YAML::Load(msg->options_yaml);
            }

            const auto target_type = on_orbit_planners::parseTargetType(*msg);

            std::vector<on_orbit_planners::CartesianWaypoint> resolved_waypoints;
            bool                                              current_waypoint_ready = false;
            on_orbit_planners::CartesianWaypoint              current_waypoint;
            const auto                                        current_waypoint_for =
                [&](const std::string& reason) -> const on_orbit_planners::CartesianWaypoint& {
                if (!current_waypoint_ready) {
                    current_waypoint       = requireCurrentWaypoint(reason);
                    current_waypoint_ready = true;
                }
                return current_waypoint;
            };
            bool                                 relative_anchor_waypoint_ready = false;
            on_orbit_planners::CartesianWaypoint relative_anchor_waypoint;
            const auto                           relative_anchor_waypoint_for =
                [&](const std::string& reason) -> const on_orbit_planners::CartesianWaypoint& {
                if (!relative_anchor_waypoint_ready) {
                    if (has_last_planned_endpoint_) {
                        relative_anchor_waypoint = last_planned_endpoint_;
                        ROS_INFO("[%s] Relative command anchored to previous planned trajectory endpoint for %s",
                                 planner_id_.c_str(),
                                 reason.c_str());
                    }
                    else {
                        relative_anchor_waypoint = requireCurrentWaypoint(reason);
                        ROS_INFO("[%s] Relative command anchored to current EE pose for %s",
                                 planner_id_.c_str(),
                                 reason.c_str());
                    }
                    relative_anchor_waypoint_ready = true;
                }
                return relative_anchor_waypoint;
            };
            const auto relative_orientation_from_options =
                [&](const YAML::Node& command_options) -> Eigen::Quaterniond {
                const YAML::Node so3_node = command_options["relative_orientation_so3"];
                if (!so3_node) {
                    return Eigen::Quaterniond::Identity();
                }
                if (!so3_node.IsSequence() || so3_node.size() != 3) {
                    throw std::runtime_error("relative_orientation_so3 must be a 3-vector [rx, ry, rz]");
                }
                Eigen::Vector3d so3_increment;
                so3_increment << so3_node[0].as<double>(), so3_node[1].as<double>(), so3_node[2].as<double>();
                return on_orbit_planners::relativeOrientationQuaternionFromSo3(
                    so3_increment, "relative_orientation_so3");
            };

            const std::string control_mode =
                msg->preferred_controller.empty() ? preferred_controller_ : msg->preferred_controller;
            const std::string traj_id  = msg->task_id.empty() ? (planner_id_ + "_trajectory") : msg->task_id;
            const bool        hold_end = resolveHoldLastPoint(options, msg);

            if (target_type == on_orbit_planners::PlannerTargetType::kHoldCurrentEe) {
                const auto& current = current_waypoint_for("hold_current_ee command");
                on_orbit_msgs::ReferenceTrajectory hold_traj =
                    buildHoldTrajectory(control_mode, traj_id, current);
                trajectory_pub_.publish(hold_traj);
                last_planned_endpoint_     = current;
                has_last_planned_endpoint_ = true;
                publishStatus("ready", 1.0, "Hold trajectory published: 1 pose held");
                ROS_INFO("[%s] Hold-current-pose trajectory published", planner_id_.c_str());
                return;
            }

            const bool prepend_current = resolvePrependCurrentPose(options);

            if (options["waypoints"]) {
                resolved_waypoints = parseYamlWaypoints(options["waypoints"], target_type);
                if (target_type == on_orbit_planners::PlannerTargetType::kRelativeToCurrentEe) {
                    const auto& anchor = relative_anchor_waypoint_for("relative waypoint command");
                    resolved_waypoints = on_orbit_planners::composeRelativeWaypoints(anchor, resolved_waypoints);
                    resolved_waypoints.insert(resolved_waypoints.begin(), anchor);
                }
                else if (prepend_current) {
                    resolved_waypoints.insert(resolved_waypoints.begin(),
                                              current_waypoint_for("prepend_current_pose for waypoints"));
                }
            }
            else if (hasTargetPose(msg->target_pose)) {
                if (target_type == on_orbit_planners::PlannerTargetType::kRelativeToCurrentEe || prepend_current) {
                    if (target_type == on_orbit_planners::PlannerTargetType::kRelativeToCurrentEe) {
                        resolved_waypoints.push_back(relative_anchor_waypoint_for("relative target command"));
                    }
                    else {
                        resolved_waypoints.push_back(current_waypoint_for("target_pose command"));
                    }
                }
                else {
                    resolved_waypoints = buildDefaultWaypoints();
                }

                auto target_waypoint =
                    on_orbit_planners::waypointFromPoseStamped(msg->target_pose, "target_pose orientation");
                if (target_type == on_orbit_planners::PlannerTargetType::kRelativeToCurrentEe) {
                    if (options["relative_orientation_so3"]) {
                        target_waypoint.orientation = relative_orientation_from_options(options);
                    }
                    target_waypoint = on_orbit_planners::composeRelativeWaypoint(
                        relative_anchor_waypoint_for("relative target command"), target_waypoint);
                }
                resolved_waypoints.push_back(target_waypoint);
            }
            else {
                resolved_waypoints = buildDefaultWaypoints();
            }

            if (resolved_waypoints.empty()) {
                throw std::runtime_error("No waypoints provided in options_yaml and no default waypoints configured.");
            }

            std::vector<Eigen::Vector3d> positions;
            std::vector<Eigen::Matrix3d> orientations;
            waypointsToPlannerInputs(resolved_waypoints, &positions, &orientations);

            if (positions.size() != orientations.size()) {
                throw std::runtime_error("Waypoint positions/orientations size mismatch.");
            }

            if (positions.size() < 2) {
                throw std::runtime_error("At least 2 waypoints required.");
            }

            const double effective_trajectory_dt =
                options["trajectory_dt"] ? options["trajectory_dt"].as<double>() : trajectory_dt_;
            if (!std::isfinite(effective_trajectory_dt) || effective_trajectory_dt <= 0.0) {
                throw std::runtime_error("trajectory_dt must be finite and > 0");
            }

            on_orbit_msgs::ReferenceTrajectory out_traj;
            out_traj.header.stamp    = ros::Time::now();
            out_traj.source          = "planner";
            out_traj.control_mode    = control_mode;
            out_traj.trajectory_id   = traj_id;
            out_traj.hold_last_point = hold_end;
            out_traj.detail          = "target_type=" + targetTypeName(target_type);

            double              total_duration = 0.0;
            std::vector<double> segment_durations;

            if (backend_ == "decoupled") {
                segment_durations = resolveSegmentDurations(options, positions.size());

                on_orbit_planners::TrajectoryPlannerOpti planner(positions, orientations, segment_durations);
                total_duration = planner.getTotalDuration();

                int n_steps = std::ceil(total_duration / effective_trajectory_dt);
                for (int i = 0; i <= n_steps; ++i) {
                    double t = std::min(i * effective_trajectory_dt, total_duration);
                    auto   s = planner.getState(t);
                    out_traj.points.push_back(createPoint(t, s));
                }
            }
            else if (backend_ == "se3") {
                if (options["segment_durations"]) {
                    ROS_WARN("[%s] segment_durations provided but backend 'se3' currently ignores them.",
                             planner_id_.c_str());
                }

                const std::vector<double> segment_v_max =
                    resolvePerSegmentPositiveOption(options, "v_max", default_v_max_, positions.size());
                const std::vector<double> segment_w_max =
                    resolvePerSegmentPositiveOption(options, "w_max", default_w_max_, positions.size());
                const std::vector<double> segment_a_max =
                    resolvePerSegmentPositiveOption(options, "a_max", default_a_max_, positions.size());
                const std::vector<double> segment_alpha_max =
                    resolvePerSegmentPositiveOption(options, "alpha_max", default_alpha_max_, positions.size());

                on_orbit_planners::TrajectoryPlannerSE3 planner(
                    positions, orientations, segment_v_max, segment_w_max, segment_a_max, segment_alpha_max);
                if (!planner.computeTrajectory()) {
                    throw std::runtime_error("SE3 planning failed.");
                }
                total_duration    = planner.getTotalDuration();
                segment_durations = planner.getSegmentDurations();

                int n_steps = std::ceil(total_duration / effective_trajectory_dt);
                for (int i = 0; i <= n_steps; ++i) {
                    double t = std::min(i * effective_trajectory_dt, total_duration);
                    auto   s = planner.getState(t);
                    out_traj.points.push_back(createPoint(t, s));
                }
            }
            else {
                throw std::runtime_error("Unknown backend: " + backend_);
            }

            trajectory_pub_.publish(out_traj);
            last_planned_endpoint_     = resolved_waypoints.back();
            has_last_planned_endpoint_ = true;
            publishStatus("ready", 1.0, "Trajectory published: " + std::to_string(out_traj.points.size()) + " pts");
            ROS_INFO("[%s] Trajectory planned: %.2fs, %zu pts, target_type=%s",
                     planner_id_.c_str(),
                     total_duration,
                     out_traj.points.size(),
                     targetTypeName(target_type).c_str());
            if (!segment_durations.empty()) {
                double segment_start_time = 0.0;
                for (size_t i = 0; i < segment_durations.size(); ++i) {
                    const double segment_duration = segment_durations[i];
                    const double segment_end_time = segment_start_time + segment_duration;
                    ROS_INFO("[%s] Segment %zu/%zu: %.2fs, t=[%.2f, %.2f]",
                             planner_id_.c_str(),
                             i + 1,
                             segment_durations.size(),
                             segment_duration,
                             segment_start_time,
                             segment_end_time);
                    segment_start_time = segment_end_time;
                }
            }
        }
        catch (const std::exception& e) {
            ROS_ERROR("[%s] Planning failed: %s", planner_id_.c_str(), e.what());
            publishStatus("error", 0.0, e.what());
        }
    }

    on_orbit_msgs::ReferenceTrajectoryPoint createPoint(double                                         t,
                                                        const on_orbit_planners::TrajectoryPointState& s) const
    {
        on_orbit_msgs::ReferenceTrajectoryPoint pt;
        pt.time_from_start = ros::Duration(t);

        pt.has_pose        = s.has_pose;
        pt.pose.position.x = s.pos.x();
        pt.pose.position.y = s.pos.y();
        pt.pose.position.z = s.pos.z();
        Eigen::Quaterniond published_orientation(s.quat.w(), s.quat.x(), s.quat.y(), s.quat.z());
        if (published_orientation.norm() > 1e-12) {
            published_orientation.normalize();
            if (published_orientation.w() < 0.0) {
                published_orientation.coeffs() *= -1.0;
            }
        }
        pt.pose.orientation.x = published_orientation.x();
        pt.pose.orientation.y = published_orientation.y();
        pt.pose.orientation.z = published_orientation.z();
        pt.pose.orientation.w = published_orientation.w();

        pt.has_twist       = s.has_twist;
        pt.twist.linear.x  = s.vel.x();
        pt.twist.linear.y  = s.vel.y();
        pt.twist.linear.z  = s.vel.z();
        pt.twist.angular.x = s.omega.x();
        pt.twist.angular.y = s.omega.y();
        pt.twist.angular.z = s.omega.z();

        pt.has_acceleration       = s.has_acceleration;
        pt.acceleration.linear.x  = s.acc.x();
        pt.acceleration.linear.y  = s.acc.y();
        pt.acceleration.linear.z  = s.acc.z();
        pt.acceleration.angular.x = s.alpha.x();
        pt.acceleration.angular.y = s.alpha.y();
        pt.acceleration.angular.z = s.alpha.z();

        pt.has_body_twist       = s.has_body_twist;
        pt.body_twist.linear.x  = s.body_twist(0);
        pt.body_twist.linear.y  = s.body_twist(1);
        pt.body_twist.linear.z  = s.body_twist(2);
        pt.body_twist.angular.x = s.body_twist(3);
        pt.body_twist.angular.y = s.body_twist(4);
        pt.body_twist.angular.z = s.body_twist(5);

        pt.has_body_acceleration       = s.has_body_acceleration;
        pt.body_acceleration.linear.x  = s.body_acc_twist(0);
        pt.body_acceleration.linear.y  = s.body_acc_twist(1);
        pt.body_acceleration.linear.z  = s.body_acc_twist(2);
        pt.body_acceleration.angular.x = s.body_acc_twist(3);
        pt.body_acceleration.angular.y = s.body_acc_twist(4);
        pt.body_acceleration.angular.z = s.body_acc_twist(5);

        pt.has_wrench         = false;
        pt.has_joint_position = false;
        pt.has_joint_velocity = false;
        return pt;
    }

    void loadDefaultWaypoints()
    {
        XmlRpc::XmlRpcValue default_positions_param;
        XmlRpc::XmlRpcValue default_orientations_param;
        if (!pnh_.getParam("default_positions", default_positions_param) ||
            !pnh_.getParam("default_orientations", default_orientations_param)) {
            return;
        }

        if (default_positions_param.getType() != XmlRpc::XmlRpcValue::TypeArray ||
            default_orientations_param.getType() != XmlRpc::XmlRpcValue::TypeArray) {
            throw std::runtime_error("default_positions/default_orientations must be arrays");
        }

        if (default_positions_param.size() != default_orientations_param.size()) {
            throw std::runtime_error("default_positions/default_orientations size mismatch");
        }

        default_positions_.clear();
        default_orientations_.clear();
        for (int i = 0; i < default_positions_param.size(); ++i) {
            default_positions_.push_back(parseVector3Param(default_positions_param[i], "default_positions"));
            default_orientations_.push_back(
                parseQuaternionParam(default_orientations_param[i], "default_orientations"));
        }
    }

    ros::NodeHandle nh_, pnh_;
    ros::Publisher  trajectory_pub_;
    ros::Publisher  status_pub_;
    ros::Subscriber command_sub_;
    ros::Subscriber franka_state_sub_;
    ros::Timer      status_timer_;

    std::string planner_id_;
    std::string backend_;
    std::string preferred_controller_;
    std::string franka_state_topic_;
    double      trajectory_dt_;
    double      hold_command_duration_;
    bool        hold_last_point_;
    bool        prepend_current_pose_to_target_commands_;
    double      status_publish_rate_;

    double                             default_v_max_, default_w_max_, default_a_max_, default_alpha_max_;
    std::vector<double>                default_segment_durations_;
    std::vector<Eigen::Vector3d>       default_positions_;
    std::vector<Eigen::Matrix3d>       default_orientations_;
    franka_msgs::FrankaState::ConstPtr last_franka_state_;
    on_orbit_planners::CartesianWaypoint last_planned_endpoint_;
    bool                                 has_last_planned_endpoint_{false};
    std::string                        current_status_state_{"idle"};
    double                             current_status_progress_{0.0};
    std::string                        current_status_detail_{"Planner node ready."};
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "on_orbit_planner_node");
    ros::NodeHandle    nh;
    ros::NodeHandle    pnh("~");
    OnOrbitPlannerNode node(nh, pnh);
    ros::spin();
    return 0;
}
