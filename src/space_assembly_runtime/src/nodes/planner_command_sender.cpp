#include <algorithm>
#include <stdexcept>
#include <string>
#include <utility>

#include <controller_manager_msgs/ListControllers.h>
#include <ros/ros.h>
#include <space_assembly_common/lie_group.h>
#include <space_assembly_common/ros_params.h>
#include <space_assembly_msgs/PlannerStatus.h>
#include <space_assembly_msgs/TrajectoryCommand.h>

namespace lie = space_assembly_common::lie_group;
namespace ros_params = space_assembly_common::ros_params;

namespace {

std::uint8_t parseMode(const std::string &name) {
  if (name == "hold_current_tcp") {
    return space_assembly_msgs::TrajectoryCommand::MODE_HOLD_CURRENT_TCP;
  }
  if (name == "single_cartesian") {
    return space_assembly_msgs::TrajectoryCommand::MODE_SINGLE_CARTESIAN;
  }
  if (name == "multi_cartesian") {
    return space_assembly_msgs::TrajectoryCommand::MODE_MULTI_CARTESIAN;
  }
  return space_assembly_msgs::TrajectoryCommand::MODE_PROFILE;
}

std::uint8_t parseTargetType(const std::string &name) {
  return name == "absolute"
             ? space_assembly_msgs::TrajectoryCommand::TARGET_TYPE_ABSOLUTE
             : space_assembly_msgs::TrajectoryCommand::
                   TARGET_TYPE_RELATIVE_TO_CURRENT_TCP;
}

} // namespace

class PlannerCommandSender {
public:
  PlannerCommandSender(ros::NodeHandle node_handle,
                       ros::NodeHandle private_node_handle)
      : node_handle_(std::move(node_handle)),
        private_node_handle_(std::move(private_node_handle)) {
    loadParameters();
    status_subscriber_ = node_handle_.subscribe(
        status_topic_, 10, &PlannerCommandSender::statusCallback, this);
    command_publisher_ =
        node_handle_.advertise<space_assembly_msgs::TrajectoryCommand>(
            command_topic_, 1, false);
  }

  bool run() {
    if (!waitForController() || !waitForPlanner()) {
      return false;
    }
    const auto command = makeCommand();
    ROS_INFO_STREAM("planner_command_sender: sending `"
                    << command.command_id
                    << "`, profile=" << command.profile_name);
    command_publisher_.publish(command);
    return waitForResult(command.command_id);
  }

private:
  void loadParameters() {
    ros::NodeHandle topics_node(private_node_handle_, "topics");
    ros::NodeHandle controller_node(private_node_handle_, "controller");
    ros::NodeHandle planner_node(private_node_handle_, "planner");
    ros::NodeHandle sender_node(private_node_handle_, "command_sender");

    topics_node.param<std::string>("command", command_topic_,
                                   "/space_assembly/planner/command");
    topics_node.param<std::string>("status", status_topic_,
                                   "/space_assembly/planner/status");
    controller_node.param<std::string>("name", controller_name_,
                                       "space_assembly_controller");
    controller_node.param<std::string>("manager_ns", controller_manager_ns_,
                                       "/controller_manager");
    controller_node.param("wait_timeout", controller_wait_timeout_,
                          controller_wait_timeout_);
    planner_node.param<std::string>("default_profile", default_profile_,
                                    "single_test");
    sender_node.param<std::string>("command_id", command_id_,
                                   "trajectory_command");
    sender_node.param<std::string>("profile_name", profile_name_,
                                   default_profile_);
    sender_node.param<std::string>("mode", mode_name_, "profile");
    sender_node.param<std::string>("target_type", target_type_name_,
                                   "relative_to_current_tcp");
    sender_node.param("hold_last_point", hold_last_point_, hold_last_point_);
    sender_node.param("wait_timeout", planner_wait_timeout_,
                      planner_wait_timeout_);
    sender_node.param("result_timeout", result_timeout_, result_timeout_);
    if (!ros_params::readVector6Param(sender_node, "relative_delta_body",
                                      lie::Vector6d::Zero(),
                                      &relative_delta_body_)) {
      throw std::runtime_error(
          "planner_command_sender failed to read relative_delta_body");
    }
  }

  void
  statusCallback(const space_assembly_msgs::PlannerStatusConstPtr &message) {
    latest_status_ = *message;
    has_status_ = true;
  }

  bool waitForController() const {
    const std::string service_name =
        controller_manager_ns_ + "/list_controllers";
    if (!ros::service::waitForService(
            service_name, ros::Duration(controller_wait_timeout_))) {
      ROS_ERROR_STREAM("planner_command_sender: unavailable service "
                       << service_name);
      return false;
    }
    ros::NodeHandle node_handle;
    auto client =
        node_handle.serviceClient<controller_manager_msgs::ListControllers>(
            service_name);
    const ros::Time deadline =
        ros::Time::now() + ros::Duration(controller_wait_timeout_);
    ros::Rate rate(10.0);
    while (ros::ok() && ros::Time::now() < deadline) {
      controller_manager_msgs::ListControllers request;
      if (client.call(request)) {
        for (const auto &controller : request.response.controller) {
          if (controller.name == controller_name_ &&
              controller.state == "running") {
            return true;
          }
        }
      }
      rate.sleep();
    }
    ROS_ERROR_STREAM(
        "planner_command_sender: controller did not enter running state");
    return false;
  }

  bool waitForPlanner() {
    const ros::Time deadline =
        ros::Time::now() + ros::Duration(planner_wait_timeout_);
    ros::Rate rate(10.0);
    while (ros::ok() && ros::Time::now() < deadline) {
      ros::spinOnce();
      if (command_publisher_.getNumSubscribers() > 0) {
        return true;
      }
      rate.sleep();
    }
    ROS_ERROR_STREAM(
        "planner_command_sender: planner command subscriber unavailable");
    return false;
  }

  space_assembly_msgs::TrajectoryCommand makeCommand() const {
    space_assembly_msgs::TrajectoryCommand command;
    command.header.stamp = ros::Time::now();
    command.command_id = command_id_;
    command.profile_name = profile_name_;
    command.mode = parseMode(mode_name_);
    command.target_type = parseTargetType(target_type_name_);
    command.hold_last_point = hold_last_point_;
    for (std::size_t index = 0; index < lie::kTaskDof; ++index) {
      command.relative_delta_body[index] =
          relative_delta_body_[static_cast<Eigen::Index>(index)];
    }
    return command;
  }

  bool waitForResult(const std::string &command_id) {
    const ros::Time deadline =
        ros::Time::now() + ros::Duration(result_timeout_);
    ros::Rate rate(20.0);
    while (ros::ok() && ros::Time::now() < deadline) {
      ros::spinOnce();
      if (has_status_ && latest_status_.active_command_id == command_id) {
        if (latest_status_.state == "ready") {
          return true;
        }
        if (latest_status_.state == "error") {
          ROS_ERROR_STREAM("planner_command_sender: " << latest_status_.detail);
          return false;
        }
      }
      rate.sleep();
    }
    ROS_ERROR_STREAM(
        "planner_command_sender: timeout waiting for planner result");
    return false;
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  std::string command_topic_;
  std::string status_topic_;
  std::string controller_name_;
  std::string controller_manager_ns_;
  std::string default_profile_;
  std::string command_id_;
  std::string profile_name_;
  std::string mode_name_;
  std::string target_type_name_;
  double controller_wait_timeout_ = 30.0;
  double planner_wait_timeout_ = 30.0;
  double result_timeout_ = 10.0;
  bool hold_last_point_ = true;
  lie::Vector6d relative_delta_body_ = lie::Vector6d::Zero();
  bool has_status_ = false;
  space_assembly_msgs::PlannerStatus latest_status_;
  ros::Subscriber status_subscriber_;
  ros::Publisher command_publisher_;
};

int main(int argc, char **argv) {
  ros::init(argc, argv, "planner_command_sender");
  try {
    PlannerCommandSender sender(ros::NodeHandle{}, ros::NodeHandle{"~"});
    return sender.run() ? 0 : 1;
  } catch (const std::exception &error) {
    ROS_FATAL_STREAM("planner_command_sender: " << error.what());
    return 1;
  }
}
