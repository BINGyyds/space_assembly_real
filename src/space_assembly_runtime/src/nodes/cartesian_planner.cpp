#include <algorithm>
#include <stdexcept>
#include <string>
#include <utility>

#include <franka_msgs/FrankaState.h>
#include <ros/ros.h>
#include <space_assembly_common/robot_profile.h>
#include <space_assembly_common/tcp_frame.h>
#include <space_assembly_common/transformations.h>
#include <space_assembly_msgs/PlannerStatus.h>
#include <space_assembly_msgs/ReferenceTrajectory.h>
#include <space_assembly_msgs/TrajectoryCommand.h>

#include "space_assembly_runtime/trajectory/cartesian_trajectory_builder.h"
#include "space_assembly_runtime/trajectory/profile_loader.h"

namespace tcp_frame = space_assembly_common::tcp_frame;
namespace transformations = space_assembly_common::transformations;

class CartesianPlannerNode {
public:
  CartesianPlannerNode(ros::NodeHandle node_handle,
                       ros::NodeHandle private_node_handle)
      : node_handle_(std::move(node_handle)),
        private_node_handle_(std::move(private_node_handle)),
        robot_profile_(
            loadRobotProfile(private_node_handle_, &robot_config_ns_)) {
    loadParameters();
    state_subscriber_ = node_handle_.subscribe(
        state_topic_, 1, &CartesianPlannerNode::stateCallback, this);
    command_subscriber_ = node_handle_.subscribe(
        command_topic_, 10, &CartesianPlannerNode::commandCallback, this);
    trajectory_publisher_ =
        node_handle_.advertise<space_assembly_msgs::ReferenceTrajectory>(
            trajectory_topic_, 1, false);
    status_publisher_ =
        node_handle_.advertise<space_assembly_msgs::PlannerStatus>(
            status_topic_, 10);
    status_timer_ = node_handle_.createTimer(
        ros::Duration(1.0 / status_publish_rate_),
        &CartesianPlannerNode::statusTimerCallback, this);

    publishStatus("idle", 0.0F, "planner_ready");
    ROS_INFO_STREAM(
        "cartesian_planner: default profile = " << default_profile_);
  }

private:
  static space_assembly_common::RobotKinematicsProfile
  loadRobotProfile(const ros::NodeHandle &private_node_handle,
                   std::string *robot_config_ns) {
    if (!private_node_handle.getParam("robot_config_ns", *robot_config_ns)) {
      throw std::runtime_error(
          "cartesian_planner requires private parameter robot_config_ns");
    }

    std::string detail;
    if (!space_assembly_common::validateAbsoluteRobotConfigNamespace(
            *robot_config_ns, &detail)) {
      throw std::runtime_error(
          "cartesian_planner robot_config_ns is invalid: " + detail);
    }

    ros::NodeHandle robot_profile_nh(*robot_config_ns);
    space_assembly_common::RobotKinematicsProfile robot_profile;
    if (!space_assembly_common::loadRobotKinematicsProfile(
            robot_profile_nh, &robot_profile, &detail)) {
      throw std::runtime_error(
          "cartesian_planner failed to load robot profile from `" +
          *robot_config_ns + "`: " + detail);
    }
    return robot_profile;
  }

  void loadParameters() {
    ros::NodeHandle topics_node(private_node_handle_, "topics");
    ros::NodeHandle planner_node(private_node_handle_, "planner");

    topics_node.param<std::string>("state", state_topic_,
                                   "/franka_state_controller/franka_states");
    topics_node.param<std::string>("command", command_topic_,
                                   "/space_assembly/planner/command");
    topics_node.param<std::string>("trajectory", trajectory_topic_,
                                   "/space_assembly/control/trajectory");
    topics_node.param<std::string>("status", status_topic_,
                                   "/space_assembly/planner/status");

    planner_node.param<std::string>("backend", builder_config_.backend,
                                    "decoupled");
    planner_node.param<std::string>("default_profile", default_profile_,
                                    "single_test");
    planner_node.param("trajectory_dt", builder_config_.trajectory_dt,
                       builder_config_.trajectory_dt);
    planner_node.param("trajectory_start_delay",
                       builder_config_.trajectory_start_delay,
                       builder_config_.trajectory_start_delay);
    planner_node.param("hold_command_duration",
                       builder_config_.hold_command_duration,
                       builder_config_.hold_command_duration);
    planner_node.param("hold_last_point", builder_config_.hold_last_point,
                       builder_config_.hold_last_point);
    planner_node.param("prepend_current_pose_to_target_commands",
                       builder_config_.prepend_current_pose_to_target_commands,
                       builder_config_.prepend_current_pose_to_target_commands);
    planner_node.param("max_translation_delta",
                       builder_config_.max_translation_delta,
                       builder_config_.max_translation_delta);
    planner_node.param("max_rotation_delta", builder_config_.max_rotation_delta,
                       builder_config_.max_rotation_delta);
    planner_node.param("status_publish_rate", status_publish_rate_,
                       status_publish_rate_);
    planner_node.getParam("default_segment_durations",
                          builder_config_.default_segment_durations);

    builder_config_.base_frame_id = robot_profile_.base_frame_id;
    status_publish_rate_ = std::max(0.1, status_publish_rate_);
    profiles_ = space_assembly_runtime::readYamlParameter(private_node_handle_,
                                                          "profiles");
    if (!profiles_ || !profiles_.IsMap()) {
      throw std::runtime_error("cartesian_planner requires a `profiles` map");
    }
  }

  void stateCallback(const franka_msgs::FrankaStateConstPtr &message) {
    latest_state_ = *message;
    has_state_ = true;
  }

  void commandCallback(
      const space_assembly_msgs::TrajectoryCommandConstPtr &message) {
    active_command_id_ = message->command_id.empty() ? "trajectory_command"
                                                     : message->command_id;
    publishStatus("planning", 0.1F, "command_received");
    if (!has_state_) {
      publishStatus("error", 0.0F, "missing_franka_state");
      return;
    }

    try {
      space_assembly_runtime::CartesianTrajectoryRequest request;
      request.command = *message;
      request.start_transform = currentTcpTransform();
      if (message->mode ==
          space_assembly_msgs::TrajectoryCommand::MODE_PROFILE) {
        const std::string profile_name = message->profile_name.empty()
                                             ? default_profile_
                                             : message->profile_name;
        request.profile = profiles_[profile_name];
        if (!request.profile) {
          throw std::runtime_error("unknown trajectory profile: " +
                                   profile_name);
        }
      }

      const space_assembly_runtime::CartesianTrajectoryBuilder builder(
          builder_config_);
      const auto trajectory = builder.build(request);
      trajectory_publisher_.publish(trajectory);
      publishStatus("ready", 1.0F, "trajectory_published");
      ROS_INFO_STREAM("cartesian_planner: published `"
                      << trajectory.trajectory_id << "` with "
                      << trajectory.points.size() << " points");
    } catch (const std::exception &error) {
      publishStatus("error", 0.0F, error.what());
      ROS_ERROR_STREAM("cartesian_planner: " << error.what());
    }
  }

  Eigen::Matrix4d currentTcpTransform() const {
    const Eigen::Matrix4d transform_base_ee =
        transformations::transformFromFrankaArray(latest_state_.O_T_EE);
    return tcp_frame::transformBaseTcp(transform_base_ee,
                                       robot_profile_.tcp.transform_ee_tcp);
  }

  void statusTimerCallback(const ros::TimerEvent &) {
    publishStatus(status_state_, status_progress_, status_detail_);
  }

  void publishStatus(const std::string &state, float progress,
                     const std::string &detail) {
    status_state_ = state;
    status_progress_ = std::max(0.0F, std::min(1.0F, progress));
    status_detail_ = detail;
    space_assembly_msgs::PlannerStatus message;
    message.header.stamp = ros::Time::now();
    message.state = status_state_;
    message.progress = status_progress_;
    message.active_command_id = active_command_id_;
    message.detail = status_detail_;
    status_publisher_.publish(message);
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  std::string state_topic_;
  std::string command_topic_;
  std::string trajectory_topic_;
  std::string status_topic_;
  std::string robot_config_ns_;
  const space_assembly_common::RobotKinematicsProfile robot_profile_;
  std::string default_profile_;
  double status_publish_rate_ = 2.0;
  space_assembly_runtime::CartesianTrajectoryBuilderConfig builder_config_;
  YAML::Node profiles_;
  franka_msgs::FrankaState latest_state_;
  bool has_state_ = false;
  std::string active_command_id_;
  std::string status_state_ = "idle";
  float status_progress_ = 0.0F;
  std::string status_detail_ = "planner_ready";
  ros::Subscriber state_subscriber_;
  ros::Subscriber command_subscriber_;
  ros::Publisher trajectory_publisher_;
  ros::Publisher status_publisher_;
  ros::Timer status_timer_;
};

int main(int argc, char **argv) {
  ros::init(argc, argv, "cartesian_planner");
  try {
    CartesianPlannerNode node(ros::NodeHandle{}, ros::NodeHandle{"~"});
    ros::spin();
  } catch (const std::exception &error) {
    ROS_FATAL_STREAM("cartesian_planner: " << error.what());
    return 1;
  }
  return 0;
}
