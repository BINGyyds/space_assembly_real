#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <controller_manager_msgs/ListControllers.h>
#include <ros/names.h>
#include <ros/ros.h>
#include <space_assembly_common/geometry.h>
#include <space_assembly_common/robot_config.h>
#include <space_assembly_common/ros_utils.h>
#include <space_assembly_msgs/PlannerStatus.h>
#include <space_assembly_msgs/ReferenceTrajectory.h>
#include <space_assembly_msgs/TrajectoryCommand.h>
#include <std_msgs/Empty.h>
#include <xmlrpcpp/XmlRpcValue.h>

namespace lie = space_assembly_common::lie_group;
namespace ros_params = space_assembly_common::ros_params;

namespace {

constexpr const char *kDefaultExperimentConfigRoot =
    "/space_assembly/config/experiment";

std::uint8_t parseMode(const std::string &name) {
  if (name == "profile") {
    return space_assembly_msgs::TrajectoryCommand::MODE_PROFILE;
  }
  if (name == "single_cartesian") {
    return space_assembly_msgs::TrajectoryCommand::MODE_SINGLE_CARTESIAN;
  }
  if (name == "multi_cartesian") {
    return space_assembly_msgs::TrajectoryCommand::MODE_MULTI_CARTESIAN;
  }
  throw std::invalid_argument("unsupported planner command mode: " + name);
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
    trajectory_subscriber_ = public_node_handle.subscribe(
        interface_names_.trajectory, 1,
        &PlannerCommandSender::trajectoryCallback, this);
    cancel_subscriber_ = public_node_handle.subscribe(
        interface_names_.controller_cancel, 1,
        &PlannerCommandSender::cancelCallback, this);
    command_publisher_ =
        public_node_handle.advertise<space_assembly_msgs::TrajectoryCommand>(
            interface_names_.planner_command, 1, false);
  }

  bool run() {
    if (!waitForController() || !waitForPlanner()) {
      return false;
    }
    if (spiral_episode_total_ > 0U && spiral_episodes_per_trajectory_ > 0U) {
      return runSpiralSequence();
    }
    const auto command = makeCommand(command_id_);
    ROS_INFO_STREAM("planner_command_sender: sending `"
                    << command.command_id
                    << "`, profile=" << command.profile_name);
    command_publisher_.publish(command);
    return waitForResult(command.command_id);
  }

private:
  void loadPlannerSection(const ros::NodeHandle &trajectory_node) {
    trajectory_node.param<std::string>("default_profile", default_profile_,
                                       default_profile_);
  }

  void loadSenderSection(const ros::NodeHandle &trajectory_node) {
    ros::NodeHandle sender_node(trajectory_node, "command");
    sender_node.param<std::string>("command_id", command_id_, command_id_);
    sender_node.param("wait_timeout", planner_wait_timeout_,
                      planner_wait_timeout_);
    sender_node.param("result_timeout", result_timeout_, result_timeout_);

    const std::uint8_t mode = parseMode(mode_name_);
    if (mode == space_assembly_msgs::TrajectoryCommand::MODE_SINGLE_CARTESIAN ||
        mode == space_assembly_msgs::TrajectoryCommand::MODE_MULTI_CARTESIAN) {
      sender_node.param<std::string>("target_type", target_type_name_,
                                     target_type_name_);
      sender_node.param("hold_last_point", hold_last_point_, hold_last_point_);
    }
    if (mode == space_assembly_msgs::TrajectoryCommand::MODE_SINGLE_CARTESIAN) {
      if (!ros_params::readVector6Param(sender_node, "relative_delta_body",
                                        relative_delta_body_,
                                        &relative_delta_body_)) {
        throw std::runtime_error(
            "planner_command_sender failed to read relative_delta_body");
      }
    }
  }

  void loadSpiralSequence(const ros::NodeHandle &trajectory_node) {
    if (parseMode(mode_name_) !=
            space_assembly_msgs::TrajectoryCommand::MODE_PROFILE ||
        trajectory_profile_.empty()) {
      return;
    }
    // Explicit episodes, one per command: rows of [spiral phase, three
    // rotation phases, radius scale] drawn by tools/run_offline_collection.py.
    XmlRpc::XmlRpcValue rows;
    if (private_node_handle_.getParam("episode_parameters", rows)) {
      if (rows.getType() != XmlRpc::XmlRpcValue::TypeArray || rows.size() == 0) {
        throw std::invalid_argument(
            "planner_command_sender episode_parameters must be a nonempty list");
      }
      for (int row = 0; row < rows.size(); ++row) {
        std::array<double, 5> values{};
        if (rows[row].getType() != XmlRpc::XmlRpcValue::TypeArray ||
            rows[row].size() != 5) {
          throw std::invalid_argument(
              "planner_command_sender episode_parameters rows need 5 values");
        }
        for (int column = 0; column < 5; ++column) {
          XmlRpc::XmlRpcValue &value = rows[row][column];
          values[column] = value.getType() == XmlRpc::XmlRpcValue::TypeInt
                               ? static_cast<double>(static_cast<int>(value))
                               : static_cast<double>(value);
        }
        explicit_episodes_.push_back(values);
      }
      spiral_episode_total_ =
          static_cast<std::uint32_t>(explicit_episodes_.size());
      spiral_episodes_per_trajectory_ = 1U;
      return;
    }
    ros::NodeHandle spiral_node(trajectory_node,
                                "profiles/" + trajectory_profile_ + "/spiral");
    int episodes = 0;
    int episodes_per_trajectory = 0;
    if (!spiral_node.getParam("episodes", episodes) ||
        !spiral_node.getParam("episodes_per_trajectory",
                              episodes_per_trajectory)) {
      return;
    }
    if (episodes <= 0 || episodes_per_trajectory <= 0 ||
        episodes_per_trajectory > episodes) {
      throw std::invalid_argument(
          "planner_command_sender spiral episode chunking is invalid");
    }
    spiral_episode_total_ = static_cast<std::uint32_t>(episodes);
    spiral_episodes_per_trajectory_ =
        static_cast<std::uint32_t>(episodes_per_trajectory);
  }

  void loadParameters() {
    private_node_handle_.param<std::string>(
        "interface_namespace", interface_namespace_, "/space_assembly");
    private_node_handle_.param<std::string>("experiment_config_root",
                                            experiment_config_root_,
                                            kDefaultExperimentConfigRoot);
    std::string detail;
    if (!space_assembly_common::makeInterfaceNames(
            interface_namespace_, &interface_names_, &detail)) {
      throw std::invalid_argument(
          "planner_command_sender interface_namespace is invalid: " + detail);
    }

    ros::NodeHandle experiment_node(experiment_config_root_);
    int schema_version = 0;
    if (!experiment_node.getParam("schema_version", schema_version) ||
        schema_version != 2) {
      throw std::invalid_argument("planner_command_sender requires "
                                  "experiment.yaml schema_version=2");
    }

    ros::NodeHandle trajectory_node(experiment_node, "trajectory");
    loadPlannerSection(trajectory_node);
    trajectory_profile_ = default_profile_;

    // 仅允许 launch 在启动时覆盖本次命令的轨迹、模式和运行标识。
    std::string startup_trajectory;
    if (private_node_handle_.getParam("trajectory", startup_trajectory) &&
        !startup_trajectory.empty()) {
      trajectory_profile_ = startup_trajectory;
    }
    private_node_handle_.param<std::string>("bias_set", bias_set_, bias_set_);
    private_node_handle_.param<std::string>("bias_id", bias_id_, bias_id_);
    private_node_handle_.param<std::string>("mode", mode_name_, mode_name_);
    loadSenderSection(trajectory_node);
    loadSpiralSequence(trajectory_node);
    std::string run_id;
    if (private_node_handle_.getParam("run_id", run_id) && !run_id.empty()) {
      command_id_ = run_id;
    }

    if (controller_name_.empty()) {
      throw std::invalid_argument(
          "planner_command_sender controller_name must not be empty");
    }
    controller_manager_ns_ = canonicalManagerNamespace(controller_manager_ns_);
    const std::uint8_t mode = parseMode(mode_name_);
    const bool missing_profile =
        mode == space_assembly_msgs::TrajectoryCommand::MODE_PROFILE &&
        trajectory_profile_.empty();
    const bool invalid_single_delta =
        mode == space_assembly_msgs::TrajectoryCommand::MODE_SINGLE_CARTESIAN &&
        !relative_delta_body_.allFinite();
    const bool invalid_bias_target =
        (!bias_set_.empty() || !bias_id_.empty()) &&
        (mode != space_assembly_msgs::TrajectoryCommand::MODE_PROFILE ||
         trajectory_profile_ != "benchmark");
    if (invalid_bias_target) {
      throw std::invalid_argument(
          "planner_command_sender bias_set/bias_id require "
          "trajectory=benchmark and mode=profile");
    }
    if (missing_profile || invalid_single_delta || command_id_.empty() ||
        !std::isfinite(controller_wait_timeout_) ||
        controller_wait_timeout_ <= 0.0 ||
        !std::isfinite(planner_wait_timeout_) || planner_wait_timeout_ <= 0.0 ||
        !std::isfinite(result_timeout_) || result_timeout_ <= 0.0) {
      throw std::invalid_argument(
          "planner_command_sender resolved configuration is invalid");
    }
  }

  void
  statusCallback(const space_assembly_msgs::PlannerStatusConstPtr &message) {
    latest_status_ = *message;
    has_status_ = true;
  }

  void trajectoryCallback(
      const space_assembly_msgs::ReferenceTrajectoryConstPtr &message) {
    if (!waiting_for_sequence_trajectory_ || !message ||
        message->points.empty() ||
        message->trajectory_id != trajectory_profile_ ||
        message->sequence_size != spiral_episode_total_ ||
        message->sequence_index != expected_sequence_index_) {
      return;
    }
    const ros::Time start = message->header.stamp.isZero()
                                ? ros::Time::now()
                                : message->header.stamp;
    sequence_trajectory_end_ = start + message->points.back().time_from_start;
    sequence_trajectory_received_ = true;
  }

  void cancelCallback(const std_msgs::EmptyConstPtr & /*message*/) {
    cancel_requested_ = true;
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
    const bool needs_trajectory =
        spiral_episode_total_ > 0U && spiral_episodes_per_trajectory_ > 0U;
    const ros::Time deadline =
        ros::Time::now() + ros::Duration(planner_wait_timeout_);
    ros::Rate rate(10.0);
    while (ros::ok() && ros::Time::now() < deadline) {
      ros::spinOnce();
      // Command and feedback connections complete independently in ROS.
      // Establish feedback before publishing the first non-latched trajectory.
      if (command_publisher_.getNumSubscribers() > 0 &&
          status_subscriber_.getNumPublishers() > 0 &&
          (!needs_trajectory || trajectory_subscriber_.getNumPublishers() > 0)) {
        return true;
      }
      rate.sleep();
    }
    ROS_ERROR_STREAM(
        "planner_command_sender: timeout waiting for planner connections; "
        "command subscribers=" << command_publisher_.getNumSubscribers()
        << ", status publishers=" << status_subscriber_.getNumPublishers()
        << ", trajectory publishers=" << trajectory_subscriber_.getNumPublishers()
        << ", trajectory connection required=" << needs_trajectory);
    return false;
  }

  space_assembly_msgs::TrajectoryCommand
  makeCommand(const std::string &command_id) const {
    space_assembly_msgs::TrajectoryCommand command;
    command.header.stamp = ros::Time::now();
    command.command_id = command_id;
    command.mode = parseMode(mode_name_);

    if (command.mode == space_assembly_msgs::TrajectoryCommand::MODE_PROFILE) {
      command.profile_name = trajectory_profile_;
      command.bias_set = bias_set_;
      command.bias_id = bias_id_;
      command.target_type = space_assembly_msgs::TrajectoryCommand::
          TARGET_TYPE_RELATIVE_TO_CURRENT_TCP;
    } else if (command.mode == space_assembly_msgs::TrajectoryCommand::
                                   MODE_SINGLE_CARTESIAN ||
               command.mode == space_assembly_msgs::TrajectoryCommand::
                                   MODE_MULTI_CARTESIAN) {
      command.target_type = parseTargetType(target_type_name_);
      command.hold_last_point = hold_last_point_;
      if (command.mode ==
          space_assembly_msgs::TrajectoryCommand::MODE_SINGLE_CARTESIAN) {
        for (std::size_t index = 0; index < lie::kTaskDof; ++index) {
          command.relative_delta_body[index] =
              relative_delta_body_[static_cast<Eigen::Index>(index)];
        }
      }
    }
    return command;
  }

  bool waitForSequenceTrajectory() {
    const ros::Time deadline =
        ros::Time::now() + ros::Duration(result_timeout_);
    ros::Rate rate(50.0);
    while (ros::ok() && ros::Time::now() < deadline) {
      ros::spinOnce();
      if (cancel_requested_) {
        return false;
      }
      if (sequence_trajectory_received_) {
        return true;
      }
      rate.sleep();
    }
    ROS_ERROR_STREAM("planner_command_sender: timeout waiting for trajectory "
                     "sequence index "
                     << expected_sequence_index_);
    return false;
  }

  bool waitForSequenceExecution() {
    ros::Rate rate(50.0);
    while (ros::ok() && ros::Time::now() < sequence_trajectory_end_) {
      ros::spinOnce();
      if (cancel_requested_) {
        ROS_WARN("planner_command_sender: sequence cancelled; no further "
                 "episodes will be sent");
        return false;
      }
      rate.sleep();
    }
    return ros::ok();
  }

  bool runSpiralSequence() {
    for (std::uint32_t start = 0U; start < spiral_episode_total_;
         start += spiral_episodes_per_trajectory_) {
      const std::uint32_t count = std::min(spiral_episodes_per_trajectory_,
                                           spiral_episode_total_ - start);
      std::ostringstream suffix;
      suffix << command_id_ << "_episode_" << std::setw(3) << std::setfill('0')
             << (start + 1U);
      auto command = makeCommand(suffix.str());
      command.spiral_episode_start_index = start;
      command.spiral_episode_count = count;
      if (!explicit_episodes_.empty()) {
        const std::array<double, 5> &values = explicit_episodes_[start];
        command.spiral_explicit = true;
        command.spiral_sequence_size = spiral_episode_total_;
        command.spiral_phase = values[0];
        for (int axis = 0; axis < 3; ++axis) {
          command.spiral_rotation_phase[axis] = values[axis + 1];
        }
        command.spiral_radius_scale = values[4];
      }

      expected_sequence_index_ = start;
      waiting_for_sequence_trajectory_ = true;
      sequence_trajectory_received_ = false;
      ROS_INFO_STREAM("planner_command_sender: sending spiral episode "
                      << (start + 1U) << "/" << spiral_episode_total_);
      command_publisher_.publish(command);
      if (!waitForResult(command.command_id) || !waitForSequenceTrajectory()) {
        return cancel_requested_;
      }
      waiting_for_sequence_trajectory_ = false;
      ROS_INFO_STREAM("planner_command_sender: episode "
                      << (start + 1U)
                      << " accepted; waiting until planned end at "
                      << sequence_trajectory_end_.toSec());
      if (!waitForSequenceExecution()) {
        return cancel_requested_;
      }
    }
    ROS_INFO_STREAM("planner_command_sender: completed "
                    << spiral_episode_total_ << " spiral episodes");
    return true;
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
  std::string experiment_config_root_ = kDefaultExperimentConfigRoot;
  space_assembly_common::InterfaceNames interface_names_;
  std::string controller_name_ = "space_assembly_controller";
  std::string controller_manager_ns_ = "/controller_manager";
  std::string default_profile_ = "circle_test";
  std::string command_id_ = "trajectory_command";
  std::string trajectory_profile_;
  std::string bias_set_;
  std::string bias_id_;
  std::string mode_name_ = "profile";
  std::string target_type_name_ = "relative_to_current_tcp";
  double controller_wait_timeout_ = 30.0;
  double planner_wait_timeout_ = 30.0;
  double result_timeout_ = 10.0;
  bool hold_last_point_ = true;
  lie::Vector6d relative_delta_body_ = lie::Vector6d::Zero();
  bool has_status_ = false;
  std::uint32_t spiral_episode_total_ = 0U;
  std::uint32_t spiral_episodes_per_trajectory_ = 0U;
  std::vector<std::array<double, 5>> explicit_episodes_;
  std::uint32_t expected_sequence_index_ = 0U;
  bool waiting_for_sequence_trajectory_ = false;
  bool sequence_trajectory_received_ = false;
  bool cancel_requested_ = false;
  ros::Time sequence_trajectory_end_;
  space_assembly_msgs::PlannerStatus latest_status_;
  ros::Subscriber status_subscriber_;
  ros::Subscriber trajectory_subscriber_;
  ros::Subscriber cancel_subscriber_;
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
