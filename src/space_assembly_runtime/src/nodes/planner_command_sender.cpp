#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

#include <controller_manager_msgs/ListControllers.h>
#include <ros/names.h>
#include <ros/ros.h>
#include <space_assembly_common/interface_names.h>
#include <space_assembly_common/lie_group.h>
#include <space_assembly_common/robot_profile.h>
#include <space_assembly_common/ros_params.h>
#include <space_assembly_msgs/PlannerStatus.h>
#include <space_assembly_msgs/TrajectoryCommand.h>
#include <xmlrpcpp/XmlRpcValue.h>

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

std::string canonicalManagerNamespace(std::string manager_namespace) {
  if (manager_namespace.size() > 1U && manager_namespace.back() == '/') {
    manager_namespace.pop_back();
  }
  std::string detail;
  if (!space_assembly_common::validateAbsoluteRobotConfigNamespace(
          manager_namespace, &detail)) {
    throw std::invalid_argument(
        "planner_command_sender controller_manager_ns is invalid: " + detail);
  }
  return manager_namespace;
}

} // namespace

class PlannerCommandSender {
public:
  PlannerCommandSender(ros::NodeHandle node_handle,
                       ros::NodeHandle private_node_handle)
      : node_handle_(std::move(node_handle)),
        private_node_handle_(std::move(private_node_handle)) {
    loadParameters();
    ros::NodeHandle public_node_handle(interface_namespace_);
    status_subscriber_ = public_node_handle.subscribe(
        interface_names_.planner_status, 10,
        &PlannerCommandSender::statusCallback, this);
    command_publisher_ =
        public_node_handle.advertise<space_assembly_msgs::TrajectoryCommand>(
            interface_names_.planner_command, 1, false);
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
  void loadPlannerSection(const ros::NodeHandle &catalog_node) {
    ros::NodeHandle planner_node(catalog_node, "planner");
    planner_node.param<std::string>("default_profile", default_profile_,
                                    default_profile_);
  }

  void loadSenderSection(const ros::NodeHandle &catalog_node,
                         bool legacy_source) {
    ros::NodeHandle sender_node(catalog_node, "command_sender");
    sender_node.param<std::string>("command_id", command_id_, command_id_);
    if (legacy_source) {
      std::string legacy_profile;
      if (sender_node.getParam("profile_name", legacy_profile) &&
          !legacy_profile.empty()) {
        trajectory_profile_ = legacy_profile;
      }
    } else {
      sender_node.param<std::string>("trajectory_profile",
                                     trajectory_profile_,
                                     trajectory_profile_);
    }
    sender_node.param<std::string>("mode", mode_name_, mode_name_);
    sender_node.param<std::string>("target_type", target_type_name_,
                                   target_type_name_);
    sender_node.param("hold_last_point", hold_last_point_, hold_last_point_);
    sender_node.param("wait_timeout", planner_wait_timeout_,
                      planner_wait_timeout_);
    sender_node.param("result_timeout", result_timeout_, result_timeout_);
    if (!ros_params::readVector6Param(sender_node, "relative_delta_body",
                                      relative_delta_body_,
                                      &relative_delta_body_)) {
      throw std::runtime_error(
          "planner_command_sender failed to read relative_delta_body");
    }
  }

  void loadExplicitOverrides(const ros::NodeHandle &override_node) {
    override_node.param<std::string>("controller_name", controller_name_,
                                     controller_name_);
    override_node.param<std::string>("controller_manager_ns",
                                     controller_manager_ns_,
                                     controller_manager_ns_);
    override_node.param("controller_wait_timeout", controller_wait_timeout_,
                        controller_wait_timeout_);
    override_node.param<std::string>("command_id", command_id_, command_id_);
    override_node.param<std::string>("mode", mode_name_, mode_name_);
    override_node.param<std::string>("target_type", target_type_name_,
                                     target_type_name_);
    override_node.param("hold_last_point", hold_last_point_,
                        hold_last_point_);

    std::string explicit_profile;
    std::string legacy_profile_alias;
    const bool has_explicit_profile =
        override_node.getParam("trajectory_profile", explicit_profile) &&
        !explicit_profile.empty();
    const bool has_legacy_alias =
        override_node.getParam("profile_name", legacy_profile_alias) &&
        !legacy_profile_alias.empty();
    if (has_explicit_profile) {
      trajectory_profile_ = explicit_profile;
      if (has_legacy_alias && legacy_profile_alias != explicit_profile) {
        ROS_WARN_STREAM(
            "planner_command_sender: ignored deprecated profile_name=`"
            << legacy_profile_alias << "` because trajectory_profile=`"
            << explicit_profile << "` has explicit-scalar precedence");
      }
    } else if (has_legacy_alias) {
      trajectory_profile_ = legacy_profile_alias;
      ROS_WARN_STREAM(
          "planner_command_sender: profile_name is deprecated; use "
          "trajectory_profile");
    }
    if (!ros_params::readVector6Param(override_node, "relative_delta_body",
                                      relative_delta_body_,
                                      &relative_delta_body_)) {
      throw std::runtime_error(
          "planner_command_sender failed to read explicit "
          "relative_delta_body");
    }
  }

  void loadParameters() {
    private_node_handle_.param<std::string>(
        "interface_namespace", interface_namespace_, "/space_assembly");
    std::string detail;
    if (!space_assembly_common::makeInterfaceNames(
            interface_namespace_, &interface_names_, &detail)) {
      throw std::invalid_argument(
          "planner_command_sender interface_namespace is invalid: " + detail);
    }

    if (!private_node_handle_.getParam("trajectory_config_ns",
                                       trajectory_config_ns_)) {
      throw std::invalid_argument(
          "planner_command_sender requires trajectory_config_ns");
    }
    if (!space_assembly_common::validateAbsoluteRobotConfigNamespace(
            trajectory_config_ns_, &detail)) {
      throw std::invalid_argument(
          "planner_command_sender trajectory_config_ns is invalid: " +
          detail);
    }
    private_node_handle_.param<std::string>(
        "legacy_planner_config_ns", legacy_planner_config_ns_, "");
    if (!legacy_planner_config_ns_.empty() &&
        !space_assembly_common::validateAbsoluteRobotConfigNamespace(
            legacy_planner_config_ns_, &detail)) {
      throw std::invalid_argument(
          "planner_command_sender legacy_planner_config_ns is invalid: " +
          detail);
    }
    private_node_handle_.param<std::string>(
        "override_config_ns", override_config_ns_,
        interface_namespace_ + "/overrides/planner_command_sender");
    if (!space_assembly_common::validateAbsoluteRobotConfigNamespace(
            override_config_ns_, &detail)) {
      throw std::invalid_argument(
          "planner_command_sender override_config_ns is invalid: " + detail);
    }

    ros::NodeHandle canonical_catalog_node(trajectory_config_ns_);
    int schema_version = 0;
    std::string catalog_name;
    if (!canonical_catalog_node.getParam("schema_version", schema_version) ||
        schema_version != 1 ||
        !canonical_catalog_node.getParam("catalog_name", catalog_name) ||
        catalog_name.empty()) {
      throw std::invalid_argument(
          "planner_command_sender requires a canonical trajectory catalog");
    }
    const std::size_t leaf_separator =
        trajectory_config_ns_.find_last_of('/');
    if (catalog_name !=
        trajectory_config_ns_.substr(leaf_separator + 1U)) {
      throw std::invalid_argument(
          "planner_command_sender catalog_name does not match namespace "
          "selection");
    }

    loadPlannerSection(canonical_catalog_node);
    trajectory_profile_ = default_profile_;
    loadSenderSection(canonical_catalog_node, false);
    if (!legacy_planner_config_ns_.empty()) {
      ros::NodeHandle legacy_catalog_node(legacy_planner_config_ns_);
      XmlRpc::XmlRpcValue legacy_root;
      if (!legacy_catalog_node.getParam("", legacy_root) ||
          legacy_root.getType() != XmlRpc::XmlRpcValue::TypeStruct) {
        throw std::invalid_argument(
            "planner_command_sender explicit legacy planner root is missing");
      }
      loadPlannerSection(legacy_catalog_node);
      trajectory_profile_ = default_profile_;
      loadSenderSection(legacy_catalog_node, true);
      ROS_WARN_STREAM(
          "planner_command_sender: explicit legacy planner config overrides "
          "canonical catalog `" << catalog_name << "`");
    }
    loadExplicitOverrides(ros::NodeHandle(override_config_ns_));

    if (controller_name_.empty()) {
      throw std::invalid_argument(
          "planner_command_sender controller_name must not be empty");
    }
    controller_manager_ns_ =
        canonicalManagerNamespace(controller_manager_ns_);
    if (trajectory_profile_.empty() || command_id_.empty() ||
        !relative_delta_body_.allFinite() ||
        !std::isfinite(controller_wait_timeout_) ||
        controller_wait_timeout_ <= 0.0 ||
        !std::isfinite(planner_wait_timeout_) ||
        planner_wait_timeout_ <= 0.0 || !std::isfinite(result_timeout_) ||
        result_timeout_ <= 0.0) {
      throw std::invalid_argument(
          "planner_command_sender resolved configuration is invalid");
    }
  }

  void
  statusCallback(const space_assembly_msgs::PlannerStatusConstPtr &message) {
    latest_status_ = *message;
    has_status_ = true;
  }

  bool waitForController() const {
    const std::string service_name =
        ros::names::append(controller_manager_ns_, "list_controllers");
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
    command.profile_name = trajectory_profile_;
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
  std::string interface_namespace_;
  space_assembly_common::InterfaceNames interface_names_;
  std::string controller_name_ = "space_assembly_controller";
  std::string controller_manager_ns_ = "/controller_manager";
  std::string trajectory_config_ns_;
  std::string legacy_planner_config_ns_;
  std::string override_config_ns_;
  std::string default_profile_ = "single_test";
  std::string command_id_ = "trajectory_command";
  std::string trajectory_profile_;
  std::string mode_name_ = "profile";
  std::string target_type_name_ = "relative_to_current_tcp";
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
