#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <franka_msgs/FrankaState.h>
#include <geometry_msgs/Accel.h>
#include <geometry_msgs/Twist.h>
#include <ros/ros.h>
#include <space_assembly_common/lie_group.h>
#include <space_assembly_common/ros_params.h>
#include <space_assembly_common/tcp_frame.h>
#include <space_assembly_common/transformations.h>
#include <space_assembly_msgs/PlannerCommand.h>
#include <space_assembly_msgs/PlannerStatus.h>
#include <space_assembly_msgs/ReferenceTrajectory.h>
#include <space_assembly_msgs/ReferenceTrajectoryPoint.h>
#include <yaml-cpp/yaml.h>

#include "space_assembly_planner/decoupled_trajectory.h"

namespace {

namespace lie = space_assembly_common::lie_group;
namespace ros_params = space_assembly_common::ros_params;
namespace tcp_frame = space_assembly_common::tcp_frame;
namespace transformations = space_assembly_common::transformations;

std::uint8_t parseTargetType(const std::string &name) {
    if (name == "absolute") {
        return space_assembly_msgs::PlannerCommand::TARGET_TYPE_ABSOLUTE;
    }
    if (name == "hold_current_tcp") {
        return space_assembly_msgs::PlannerCommand::TARGET_TYPE_HOLD_CURRENT_TCP;
    }
    return space_assembly_msgs::PlannerCommand::TARGET_TYPE_RELATIVE_TO_CURRENT_TCP;
}

Eigen::Quaterniond normalizedQuaternion(const Eigen::Quaterniond &quaternion, const std::string &field_name) {
    if (quaternion.norm() <= 1.0e-12) {
        throw std::runtime_error(field_name + " has zero quaternion norm");
    }
    Eigen::Quaterniond normalized = quaternion.normalized();
    if (normalized.w() < 0.0) {
        normalized.coeffs() *= -1.0;
    }
    return normalized;
}

Eigen::Matrix4d makeTransform(const Eigen::Vector3d &position, const Eigen::Quaterniond &orientation) {
    Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
    transform.block<3, 3>(0, 0) = orientation.toRotationMatrix();
    transform.block<3, 1>(0, 3) = position;
    return transform;
}

Eigen::Vector3d yamlVector3(const YAML::Node &node, const std::string &field_name) {
    if (!node.IsSequence() || node.size() != 3) {
        throw std::runtime_error(field_name + " must be a 3-vector");
    }
    return Eigen::Vector3d(node[0].as<double>(), node[1].as<double>(), node[2].as<double>());
}

void fillTwist(const lie::Vector6d &value, geometry_msgs::Twist *message) {
    message->linear.x = value[0];
    message->linear.y = value[1];
    message->linear.z = value[2];
    message->angular.x = value[3];
    message->angular.y = value[4];
    message->angular.z = value[5];
}

void fillAccel(const lie::Vector6d &value, geometry_msgs::Accel *message) {
    message->linear.x = value[0];
    message->linear.y = value[1];
    message->linear.z = value[2];
    message->angular.x = value[3];
    message->angular.y = value[4];
    message->angular.z = value[5];
}

} // namespace

class PlannerNode {
public:
    PlannerNode(ros::NodeHandle nh, ros::NodeHandle private_nh)
        : nh_(std::move(nh)), private_nh_(std::move(private_nh)) {
        loadParameters();

        command_subscriber_ = nh_.subscribe(command_topic_, 10, &PlannerNode::commandCallback, this);
        state_subscriber_ = nh_.subscribe(state_topic_, 1, &PlannerNode::stateCallback, this);
        trajectory_publisher_ = nh_.advertise<space_assembly_msgs::ReferenceTrajectory>(trajectory_topic_, 1, true);
        status_publisher_ = nh_.advertise<space_assembly_msgs::PlannerStatus>(status_topic_, 10);

        if (status_publish_rate_ > 0.0) {
            status_timer_ =
                nh_.createTimer(ros::Duration(1.0 / status_publish_rate_), &PlannerNode::statusTimerCallback, this);
        }
        if (auto_start_) {
            auto_start_deadline_ = ros::Time::now() + ros::Duration(auto_start_wait_timeout_);
            auto_start_timer_ = nh_.createTimer(ros::Duration(0.1), &PlannerNode::autoStartTimerCallback, this);
        }

        publishStatus("idle", 0.0, "planner_ready");
        ROS_INFO_STREAM("planner: backend = " << backend_);
        ROS_INFO_STREAM("planner: command topic = " << command_topic_);
        ROS_INFO_STREAM("planner: trajectory topic = " << trajectory_topic_);
    }

private:
    void loadParameters() {
        ros::NodeHandle topics_nh(private_nh_, "topics");
        ros::NodeHandle frames_nh(private_nh_, "frames");
        ros::NodeHandle tcp_nh(private_nh_, "tcp");
        ros::NodeHandle planner_nh(private_nh_, "planner");
        ros::NodeHandle default_command_nh(private_nh_, "default_command");

        topics_nh.param<std::string>("state", state_topic_, "/franka_state_controller/franka_states");
        topics_nh.param<std::string>("command", command_topic_, "/space_assembly/planner/command");
        topics_nh.param<std::string>("trajectory", trajectory_topic_, "/space_assembly/control/trajectory");
        topics_nh.param<std::string>("status", status_topic_, "/space_assembly/planner/status");
        frames_nh.param<std::string>("base_frame_id", base_frame_id_, "panda_link0");

        if (!tcp_frame::readTcpFrameParameters(tcp_nh, &tcp_config_)) {
            throw std::runtime_error("planner failed to read TCP frame parameters");
        }

        planner_nh.param<std::string>("planner_id", planner_id_, "decoupled");
        planner_nh.param<std::string>("backend", backend_, "decoupled");
        planner_nh.param<std::string>("preferred_controller", preferred_controller_, "imp");
        planner_nh.param("trajectory_dt", trajectory_dt_, trajectory_dt_);
        planner_nh.param("hold_command_duration", hold_command_duration_, hold_command_duration_);
        planner_nh.param("hold_last_point", hold_last_point_, hold_last_point_);
        planner_nh.param("prepend_current_pose_to_target_commands", prepend_current_pose_to_target_commands_,
                         prepend_current_pose_to_target_commands_);
        planner_nh.param("max_translation_delta", max_translation_delta_, max_translation_delta_);
        planner_nh.param("max_rotation_delta", max_rotation_delta_, max_rotation_delta_);
        planner_nh.param("status_publish_rate", status_publish_rate_, status_publish_rate_);
        planner_nh.param("v_max", default_v_max_, default_v_max_);
        planner_nh.param("w_max", default_w_max_, default_w_max_);
        planner_nh.param("a_max", default_a_max_, default_a_max_);
        planner_nh.param("alpha_max", default_alpha_max_, default_alpha_max_);
        planner_nh.getParam("default_segment_durations", default_segment_durations_);
        if (default_segment_durations_.empty()) {
            default_segment_durations_.push_back(5.0);
        }

        default_command_nh.param("auto_start", auto_start_, auto_start_);
        default_command_nh.param("wait_timeout", auto_start_wait_timeout_, auto_start_wait_timeout_);
        default_command_nh.param<std::string>("command_id", default_command_id_, "trajectory_default");
        default_command_nh.param<std::string>("planner_id", default_planner_id_, "");
        default_command_nh.param<std::string>("task_id", default_task_id_, "");
        default_command_nh.param<std::string>("target_type", default_target_type_, "relative_to_current_tcp");
        default_command_nh.param<std::string>("preferred_controller", default_preferred_controller_,
                                              preferred_controller_);
        default_command_nh.param<std::string>("options_yaml", default_options_yaml_, "");
        default_command_nh.param<std::string>("detail", default_command_detail_, "trajectory_default_command");
        default_command_nh.param("hold_position", default_hold_position_, default_hold_position_);
        if (!ros_params::readVector6Param(default_command_nh, "relative_delta_body", lie::Vector6d::Zero(),
                                          &default_relative_delta_body_)) {
            throw std::runtime_error("planner failed to read default_command/relative_delta_body");
        }

        trajectory_dt_ = std::max(1.0e-4, trajectory_dt_);
        hold_command_duration_ = std::max(0.0, hold_command_duration_);
        status_publish_rate_ = std::max(0.0, status_publish_rate_);
        auto_start_wait_timeout_ = std::max(0.1, auto_start_wait_timeout_);
        for (double &duration : default_segment_durations_) {
            duration = std::max(1.0e-3, duration);
        }
    }

    void stateCallback(const franka_msgs::FrankaStateConstPtr &message) {
        latest_state_ = *message;
        has_state_ = true;
    }

    void commandCallback(const space_assembly_msgs::PlannerCommandConstPtr &message) { handleCommand(*message); }

    void autoStartTimerCallback(const ros::TimerEvent &) {
        if (auto_command_sent_) {
            return;
        }
        if (!has_state_) {
            if (ros::Time::now() > auto_start_deadline_) {
                publishStatus("error", 0.0, "auto_start_timeout_waiting_for_franka_state");
                auto_command_sent_ = true;
            }
            return;
        }

        space_assembly_msgs::PlannerCommand command;
        command.header.stamp = ros::Time::now();
        command.header.frame_id = base_frame_id_;
        command.command_id = default_command_id_;
        command.planner_id = default_planner_id_;
        command.task_id = default_task_id_;
        command.target_type = parseTargetType(default_target_type_);
        command.hold_position = default_hold_position_;
        command.preferred_controller = default_preferred_controller_;
        command.options_yaml = default_options_yaml_;
        for (std::size_t index = 0; index < lie::kTaskDof; ++index) {
            command.relative_delta_body[index] = default_relative_delta_body_[static_cast<Eigen::Index>(index)];
        }
        command.detail = default_command_detail_;
        auto_command_sent_ = true;
        handleCommand(command);
    }

    void statusTimerCallback(const ros::TimerEvent &) {
        publishStatus(current_status_state_, current_status_progress_, current_status_detail_);
    }

    void handleCommand(const space_assembly_msgs::PlannerCommand &command) {
        active_command_id_ = command.command_id.empty() ? "planner_command" : command.command_id;

        if (!command.planner_id.empty() && command.planner_id != planner_id_) {
            publishStatus("ignored", 0.0, "command_targets_another_planner");
            return;
        }

        publishStatus("planning", 0.1, "command_received");
        if (!has_state_) {
            publishStatus("error", 0.0, "missing_franka_state");
            return;
        }

        try {
            YAML::Node options;
            if (!command.options_yaml.empty()) {
                options = YAML::Load(command.options_yaml);
            }

            const Eigen::Matrix4d start_transform = currentTcpTransform();
            const space_assembly_msgs::ReferenceTrajectory trajectory =
                buildTrajectory(command, options, start_transform);
            trajectory_publisher_.publish(trajectory);
            publishStatus("ready", 1.0, "trajectory_published");
            ROS_INFO_STREAM("planner: published trajectory `" << trajectory.trajectory_id << "` with "
                                                              << trajectory.points.size() << " points");
        } catch (const std::exception &error) {
            publishStatus("error", 0.0, error.what());
            ROS_ERROR_STREAM("planner: " << error.what());
        }
    }

    Eigen::Matrix4d currentTcpTransform() const {
        const Eigen::Matrix4d transform_base_ee = transformations::transformFromFrankaArray(latest_state_.O_T_EE);
        return tcp_frame::transformBaseTcp(transform_base_ee, tcp_config_.transform_ee_tcp);
    }

    space_assembly_msgs::ReferenceTrajectory buildTrajectory(const space_assembly_msgs::PlannerCommand &command,
                                                             const YAML::Node &options,
                                                             const Eigen::Matrix4d &start_transform) const {
        space_assembly_msgs::ReferenceTrajectory trajectory;
        trajectory.header.stamp = ros::Time::now();
        trajectory.header.frame_id = base_frame_id_;
        trajectory.source = "planner";
        trajectory.control_mode =
            command.preferred_controller.empty() ? preferred_controller_ : command.preferred_controller;
        trajectory.trajectory_id = active_command_id_;
        trajectory.hold_last_point = resolveHoldLastPoint(command, options);
        trajectory.detail = command.detail.empty() ? "target_type=" + targetTypeName(command.target_type)
                                                   : command.detail;

        if (command.target_type == space_assembly_msgs::PlannerCommand::TARGET_TYPE_HOLD_CURRENT_TCP) {
            appendHoldTrajectory(start_transform, trajectory.detail, &trajectory);
            return trajectory;
        }

        if (backend_ != "decoupled") {
            ROS_WARN_STREAM_THROTTLE(1.0, "planner: unsupported backend `" << backend_
                                                                            << "`, using decoupled");
        }

        const auto waypoints = resolveWaypoints(command, options, start_transform);
        if (waypoints.size() < 2) {
            appendHoldTrajectory(start_transform, trajectory.detail, &trajectory);
            return trajectory;
        }

        for (std::size_t index = 1; index < waypoints.size(); ++index) {
            checkDelta(lie::logTransform(waypoints[index - 1].inverse() * waypoints[index]));
        }

        const std::vector<double> durations = resolveSegmentDurations(options, waypoints.size());
        const double effective_dt = resolveTrajectoryDt(options);
        const space_assembly_planner::DecoupledTrajectory decoupled_trajectory(waypoints, durations);
        const std::size_t step_count =
            static_cast<std::size_t>(std::ceil(decoupled_trajectory.duration() / effective_dt));
        for (std::size_t index = 0; index <= step_count; ++index) {
            const double time = (index == step_count) ? decoupled_trajectory.duration()
                                                      : std::min(decoupled_trajectory.duration(),
                                                                 static_cast<double>(index) * effective_dt);
            trajectory.points.push_back(makeTrajectoryPoint(time, decoupled_trajectory.sample(time), trajectory.detail));
        }
        return trajectory;
    }

    space_assembly_planner::DecoupledTrajectory::TransformVector
    resolveWaypoints(const space_assembly_msgs::PlannerCommand &command, const YAML::Node &options,
                     const Eigen::Matrix4d &start_transform) const {
        space_assembly_planner::DecoupledTrajectory::TransformVector waypoints;

        if (options["waypoints"]) {
            waypoints = parseYamlWaypoints(options["waypoints"], command.target_type, start_transform);
            if (resolvePrependCurrentPose(options) || waypoints.size() == 1) {
                waypoints.insert(waypoints.begin(), start_transform);
            }
            return waypoints;
        }

        const Eigen::Matrix4d final_transform = resolveFinalTransform(command, start_transform);
        waypoints.push_back(start_transform);
        if (lie::logTransform(start_transform.inverse() * final_transform).norm() > 1.0e-9) {
            waypoints.push_back(final_transform);
        }
        return waypoints;
    }

    space_assembly_planner::DecoupledTrajectory::TransformVector
    parseYamlWaypoints(const YAML::Node &waypoints_node, std::uint8_t target_type,
                       const Eigen::Matrix4d &start_transform) const {
        if (!waypoints_node.IsSequence()) {
            throw std::runtime_error("options_yaml/waypoints must be a sequence");
        }

        space_assembly_planner::DecoupledTrajectory::TransformVector waypoints;
        for (const auto &waypoint_node : waypoints_node) {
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
                orientation = normalizedQuaternion(Eigen::Quaterniond(orientation_node[3].as<double>(),
                                                                      orientation_node[0].as<double>(),
                                                                      orientation_node[1].as<double>(),
                                                                      orientation_node[2].as<double>()),
                                                   "waypoint.orientation");
            } else if (orientation_node.size() == 3 &&
                       target_type == space_assembly_msgs::PlannerCommand::TARGET_TYPE_RELATIVE_TO_CURRENT_TCP) {
                orientation =
                    normalizedQuaternion(Eigen::Quaterniond(lie::expRotation(yamlVector3(orientation_node,
                                                                                          "waypoint.orientation"))),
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

    Eigen::Matrix4d resolveFinalTransform(const space_assembly_msgs::PlannerCommand &command,
                                          const Eigen::Matrix4d &start_transform) const {
        if (command.target_type == space_assembly_msgs::PlannerCommand::TARGET_TYPE_ABSOLUTE) {
            if (!command.header.frame_id.empty() && command.header.frame_id != base_frame_id_) {
                throw std::runtime_error("absolute target frame must match base_frame_id");
            }
            const Eigen::Matrix4d target = transformations::transformFromPose(command.target_pose);
            checkDelta(lie::logTransform(start_transform.inverse() * target));
            return target;
        }

        lie::Vector6d delta = lie::Vector6d::Zero();
        for (std::size_t index = 0; index < lie::kTaskDof; ++index) {
            delta[static_cast<Eigen::Index>(index)] = command.relative_delta_body[index];
        }
        checkDelta(delta);
        return start_transform * lie::expTransform(delta);
    }

    bool resolveHoldLastPoint(const space_assembly_msgs::PlannerCommand &command, const YAML::Node &options) const {
        if (options["hold_last_point"]) {
            return options["hold_last_point"].as<bool>();
        }
        return command.hold_position || hold_last_point_;
    }

    bool resolvePrependCurrentPose(const YAML::Node &options) const {
        if (options["prepend_current_pose"]) {
            return options["prepend_current_pose"].as<bool>();
        }
        return prepend_current_pose_to_target_commands_;
    }

    double resolveTrajectoryDt(const YAML::Node &options) const {
        const double value = options["trajectory_dt"] ? options["trajectory_dt"].as<double>() : trajectory_dt_;
        if (!std::isfinite(value) || value <= 0.0) {
            throw std::runtime_error("trajectory_dt must be finite and positive");
        }
        return std::max(1.0e-4, value);
    }

    std::vector<double> resolveSegmentDurations(const YAML::Node &options, std::size_t waypoint_count) const {
        const std::size_t segment_count = waypoint_count - 1;
        std::vector<double> durations;

        if (options["segment_durations"]) {
            const YAML::Node duration_node = options["segment_durations"];
            if (duration_node.IsSequence()) {
                for (const auto &entry : duration_node) {
                    durations.push_back(entry.as<double>());
                }
            } else {
                durations.push_back(duration_node.as<double>());
            }
        } else {
            durations = default_segment_durations_;
        }

        if (durations.size() == 1 && segment_count > 1) {
            durations.assign(segment_count, durations.front());
        }
        if (durations.size() != segment_count) {
            throw std::runtime_error("segment_durations must be scalar or match segment count");
        }
        for (double &duration : durations) {
            if (!std::isfinite(duration) || duration <= 0.0) {
                throw std::runtime_error("segment_durations must contain finite positive values");
            }
        }
        return durations;
    }

    void checkDelta(const lie::Vector6d &delta_body) const {
        if (max_translation_delta_ > 0.0 && delta_body.head<3>().norm() > max_translation_delta_) {
            throw std::runtime_error("translation delta exceeds max_translation_delta");
        }
        if (max_rotation_delta_ > 0.0 && delta_body.tail<3>().norm() > max_rotation_delta_) {
            throw std::runtime_error("rotation delta exceeds max_rotation_delta");
        }
    }

    void appendHoldTrajectory(const Eigen::Matrix4d &transform, const std::string &detail,
                              space_assembly_msgs::ReferenceTrajectory *trajectory) const {
        space_assembly_planner::DecoupledTrajectorySample sample;
        sample.transform = transform;
        sample.spatial_twist = lie::Vector6d::Zero();
        sample.spatial_acceleration = lie::Vector6d::Zero();
        trajectory->points.push_back(makeTrajectoryPoint(0.0, sample, detail));
        if (hold_command_duration_ > 0.0) {
            trajectory->points.push_back(makeTrajectoryPoint(hold_command_duration_, sample, detail));
        }
    }

    space_assembly_msgs::ReferenceTrajectoryPoint
    makeTrajectoryPoint(double time_from_start, const space_assembly_planner::DecoupledTrajectorySample &sample,
                        const std::string &detail) const {
        space_assembly_msgs::ReferenceTrajectoryPoint point;
        point.time_from_start = ros::Duration(time_from_start);
        point.frame_id = tcp_config_.frame_id;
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

    std::string targetTypeName(std::uint8_t target_type) const {
        if (target_type == space_assembly_msgs::PlannerCommand::TARGET_TYPE_ABSOLUTE) {
            return "absolute";
        }
        if (target_type == space_assembly_msgs::PlannerCommand::TARGET_TYPE_HOLD_CURRENT_TCP) {
            return "hold_current_tcp";
        }
        return "relative_to_current_tcp";
    }

    void publishStatus(const std::string &state, double progress, const std::string &detail) {
        current_status_state_ = state;
        current_status_progress_ = static_cast<float>(std::max(0.0, std::min(1.0, progress)));
        current_status_detail_ = detail;

        space_assembly_msgs::PlannerStatus status;
        status.header.stamp = ros::Time::now();
        status.state = current_status_state_;
        status.progress = current_status_progress_;
        status.active_command_id = active_command_id_;
        status.detail = current_status_detail_;
        status_publisher_.publish(status);
    }

    ros::NodeHandle nh_;
    ros::NodeHandle private_nh_;
    std::string state_topic_;
    std::string command_topic_;
    std::string trajectory_topic_;
    std::string status_topic_;
    std::string base_frame_id_;
    tcp_frame::TcpFrameConfig tcp_config_;
    std::string planner_id_ = "decoupled";
    std::string backend_ = "decoupled";
    std::string preferred_controller_ = "imp";
    double trajectory_dt_ = 0.001;
    double hold_command_duration_ = 5.0;
    bool hold_last_point_ = true;
    bool prepend_current_pose_to_target_commands_ = true;
    double max_translation_delta_ = 0.05;
    double max_rotation_delta_ = 0.35;
    double status_publish_rate_ = 2.0;
    double default_v_max_ = 0.1;
    double default_w_max_ = 0.3;
    double default_a_max_ = 0.5;
    double default_alpha_max_ = 0.5;
    std::vector<double> default_segment_durations_;
    bool auto_start_ = false;
    bool auto_command_sent_ = false;
    double auto_start_wait_timeout_ = 30.0;
    ros::Time auto_start_deadline_;
    std::string default_command_id_;
    std::string default_planner_id_;
    std::string default_task_id_;
    std::string default_target_type_;
    std::string default_preferred_controller_;
    std::string default_options_yaml_;
    std::string default_command_detail_;
    bool default_hold_position_ = true;
    lie::Vector6d default_relative_delta_body_ = lie::Vector6d::Zero();

    franka_msgs::FrankaState latest_state_;
    bool has_state_ = false;
    std::string active_command_id_;
    std::string current_status_state_ = "idle";
    float current_status_progress_ = 0.0F;
    std::string current_status_detail_ = "planner_ready";

    ros::Subscriber command_subscriber_;
    ros::Subscriber state_subscriber_;
    ros::Publisher trajectory_publisher_;
    ros::Publisher status_publisher_;
    ros::Timer status_timer_;
    ros::Timer auto_start_timer_;
};

int main(int argc, char **argv) {
    ros::init(argc, argv, "planner");
    ros::NodeHandle nh;
    ros::NodeHandle private_nh("~");

    try {
        PlannerNode node(nh, private_nh);
        ros::spin();
    } catch (const std::exception &error) {
        ROS_FATAL_STREAM("planner: " << error.what());
        return 1;
    }

    return 0;
}
