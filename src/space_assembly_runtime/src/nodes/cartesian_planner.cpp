#include <algorithm>
#include <stdexcept>
#include <string>
#include <utility>

#include <franka_msgs/FrankaState.h>
#include <ros/ros.h>
#include <space_assembly_common/interface_names.h>
#include <space_assembly_common/robot_profile.h>
#include <space_assembly_common/tcp_frame.h>
#include <space_assembly_common/transformations.h>
#include <space_assembly_msgs/PlannerStatus.h>
#include <space_assembly_msgs/ReferenceTrajectory.h>
#include <space_assembly_msgs/TrajectoryCommand.h>
#include <xmlrpcpp/XmlRpcValue.h>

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
    ros::NodeHandle public_node_handle(interface_namespace_);
    state_subscriber_ = node_handle_.subscribe(
        "franka_states", 1, &CartesianPlannerNode::stateCallback, this);
    command_subscriber_ = public_node_handle.subscribe(
        interface_names_.planner_command, 10,
        &CartesianPlannerNode::commandCallback, this);
    trajectory_publisher_ =
        public_node_handle.advertise<space_assembly_msgs::ReferenceTrajectory>(
            interface_names_.trajectory, 1, false);
    status_publisher_ =
        public_node_handle.advertise<space_assembly_msgs::PlannerStatus>(
            interface_names_.planner_status, 10);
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
    private_node_handle_.param<std::string>(
        "interface_namespace", interface_namespace_, "/space_assembly");
    std::string detail;
    if (!space_assembly_common::makeInterfaceNames(
            interface_namespace_, &interface_names_, &detail)) {
      throw std::runtime_error(
          "cartesian_planner interface_namespace is invalid: " + detail);
    }

    if (!private_node_handle_.getParam("trajectory_config_ns",
                                       trajectory_config_ns_)) {
      throw std::runtime_error(
          "cartesian_planner requires private parameter "
          "trajectory_config_ns");
    }
    if (!space_assembly_common::validateAbsoluteRobotConfigNamespace(
            trajectory_config_ns_, &detail)) {
      throw std::runtime_error(
          "cartesian_planner trajectory_config_ns is invalid: " + detail);
    }
    private_node_handle_.param<std::string>(
        "legacy_planner_config_ns", legacy_planner_config_ns_, "");
    if (!legacy_planner_config_ns_.empty() &&
        !space_assembly_common::validateAbsoluteRobotConfigNamespace(
            legacy_planner_config_ns_, &detail)) {
      throw std::runtime_error(
          "cartesian_planner legacy_planner_config_ns is invalid: " +
          detail);
    }

    ros::NodeHandle canonical_catalog_node(trajectory_config_ns_);
    int schema_version = 0;
    if (!canonical_catalog_node.getParam("schema_version", schema_version) ||
        schema_version != 1 ||
        !canonical_catalog_node.getParam("catalog_name",
                                         trajectory_catalog_name_) ||
        trajectory_catalog_name_.empty()) {
      throw std::runtime_error(
          "cartesian_planner requires canonical trajectory schema_version=1 "
          "and a non-empty catalog_name");
    }
    const std::size_t leaf_separator =
        trajectory_config_ns_.find_last_of('/');
    if (trajectory_catalog_name_ !=
        trajectory_config_ns_.substr(leaf_separator + 1U)) {
      throw std::runtime_error(
          "cartesian_planner trajectory catalog_name does not match the "
          "selected namespace leaf");
    }

    ros::NodeHandle selected_catalog_node = canonical_catalog_node;
    if (!legacy_planner_config_ns_.empty()) {
      selected_catalog_node = ros::NodeHandle(legacy_planner_config_ns_);
      XmlRpc::XmlRpcValue legacy_root;
      if (!selected_catalog_node.getParam("", legacy_root) ||
          legacy_root.getType() != XmlRpc::XmlRpcValue::TypeStruct) {
        throw std::runtime_error(
            "cartesian_planner explicit legacy planner root is missing");
      }
      ROS_WARN_STREAM(
          "cartesian_planner: explicit legacy planner config overrides "
          "canonical catalog `" << trajectory_catalog_name_ << "`");
    }
    ros::NodeHandle planner_node(selected_catalog_node, "planner");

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
    profiles_ = space_assembly_runtime::readYamlParameter(
        selected_catalog_node, "profiles");
    if (!profiles_ || !profiles_.IsMap()) {
      throw std::runtime_error(
          "cartesian_planner selected trajectory config requires a `profiles` "
          "map");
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
  std::string interface_namespace_;
  space_assembly_common::InterfaceNames interface_names_;
  std::string robot_config_ns_;
  const space_assembly_common::RobotKinematicsProfile robot_profile_;
  std::string trajectory_config_ns_;
  std::string legacy_planner_config_ns_;
  std::string trajectory_catalog_name_;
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
