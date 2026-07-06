#include <algorithm>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <franka_msgs/FrankaState.h>
#include <ros/ros.h>
#include <space_assembly_common/lie_group.h>
#include <space_assembly_common/ros_params.h>
#include <space_assembly_common/tcp_frame.h>
#include <space_assembly_common/transformations.h>
#include <space_assembly_msgs/PlannerCommand.h>
#include <space_assembly_msgs/PlannerStatus.h>
#include <space_assembly_msgs/ReferenceTrajectory.h>
#include <yaml-cpp/yaml.h>

#include "space_assembly_planner/cartesian_trajectory_builder.h"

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
        default_command_nh.param<std::string>("detail", default_command_detail_, "");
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

            space_assembly_planner::CartesianTrajectoryRequest request;
            request.command = command;
            request.options = options;
            request.start_transform = currentTcpTransform();

            const space_assembly_planner::CartesianTrajectoryBuilder builder(builderConfig());
            const space_assembly_msgs::ReferenceTrajectory trajectory = builder.build(request);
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

    space_assembly_planner::CartesianTrajectoryBuilderConfig builderConfig() const {
        space_assembly_planner::CartesianTrajectoryBuilderConfig config;
        config.base_frame_id = base_frame_id_;
        config.tcp_frame_id = tcp_config_.frame_id;
        config.preferred_controller = preferred_controller_;
        config.backend = backend_;
        config.trajectory_dt = trajectory_dt_;
        config.hold_command_duration = hold_command_duration_;
        config.hold_last_point = hold_last_point_;
        config.prepend_current_pose_to_target_commands = prepend_current_pose_to_target_commands_;
        config.max_translation_delta = max_translation_delta_;
        config.max_rotation_delta = max_rotation_delta_;
        config.default_segment_durations = default_segment_durations_;
        return config;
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
