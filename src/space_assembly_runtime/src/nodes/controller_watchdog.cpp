#include <chrono>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>

#include <controller_manager_msgs/SwitchController.h>
#include <ros/names.h>
#include <ros/ros.h>
#include <space_assembly_common/ros_utils.h>
#include <space_assembly_common/robot_config.h>
#include <space_assembly_msgs/ControllerStatus.h>

#include "space_assembly_runtime/policies.h"

namespace space_assembly_runtime {
namespace {

std::string canonicalManagerNamespace(std::string manager_namespace) {
  if (manager_namespace.size() > 1U && manager_namespace.back() == '/') {
    manager_namespace.pop_back();
  }
  std::string detail;
  if (!space_assembly_common::validateAbsoluteRobotConfigNamespace(
          manager_namespace, &detail)) {
    throw std::invalid_argument(
        "controller_manager_ns is invalid: " + detail);
  }
  return manager_namespace;
}

ControllerWatchdogPolicy::Duration steadyDuration(double seconds) {
  return std::chrono::duration_cast<ControllerWatchdogPolicy::Duration>(
      std::chrono::duration<double>(seconds));
}

class ControllerWatchdog {
public:
  ControllerWatchdog()
      : node_handle_(), private_node_handle_("~"),
        policy_(std::chrono::seconds(1)) {
    std::string interface_namespace;
    private_node_handle_.param<std::string>(
        "interface_namespace", interface_namespace, "/space_assembly");
    space_assembly_common::InterfaceNames interface_names;
    std::string detail;
    if (!space_assembly_common::makeInterfaceNames(
            interface_namespace, &interface_names, &detail)) {
      throw std::invalid_argument(
          "interface_namespace is invalid: " + detail);
    }
    ros::NodeHandle public_node_handle(interface_namespace);
    private_node_handle_.param<std::string>(
        "controller_name", controller_name_, "space_assembly_controller");
    private_node_handle_.param<std::string>(
        "controller_manager_ns", controller_manager_ns_,
        "/controller_manager");
    controller_manager_ns_ =
        canonicalManagerNamespace(controller_manager_ns_);
    private_node_handle_.param("poll_period", poll_period_, poll_period_);
    private_node_handle_.param("retry_period", retry_period_, retry_period_);
    private_node_handle_.param("service_timeout", service_timeout_,
                               service_timeout_);
    validateConfiguration();

    policy_ = ControllerWatchdogPolicy(steadyDuration(retry_period_));
    switch_client_ =
        node_handle_.serviceClient<controller_manager_msgs::SwitchController>(
            ros::names::append(controller_manager_ns_, "switch_controller"));
    status_subscriber_ = public_node_handle.subscribe(
        interface_names.controller_status, 1,
        &ControllerWatchdog::statusCallback, this,
        ros::TransportHints().reliable().tcpNoDelay());
    poll_timer_ = node_handle_.createSteadyTimer(
        ros::WallDuration(poll_period_),
        &ControllerWatchdog::pollTimerCallback, this);
  }

private:
  void validateConfiguration() const {
    if (controller_name_.empty()) {
      throw std::invalid_argument("controller_name must not be empty");
    }
    if (controller_manager_ns_.empty()) {
      throw std::invalid_argument("controller_manager_ns must not be empty");
    }
    if (!std::isfinite(poll_period_) || poll_period_ <= 0.0) {
      throw std::invalid_argument("poll_period must be finite and positive");
    }
    if (!std::isfinite(retry_period_) || retry_period_ <= 0.0) {
      throw std::invalid_argument(
          "retry_period must be finite and positive");
    }
    if (!std::isfinite(service_timeout_) || service_timeout_ <= 0.0) {
      throw std::invalid_argument(
          "service_timeout must be finite and positive");
    }
  }

  void statusCallback(
      const space_assembly_msgs::ControllerStatusConstPtr &status) {
    last_fault_code_ = status->fault_code;
    last_control_period_ = status->control_period;
    last_deadline_overrun_count_ = status->deadline_overrun_count;
    const bool hard_fault =
        status->hard_fault ||
        status->state ==
            space_assembly_msgs::ControllerStatus::STATE_HARD_FAULT;
    policy_.observeStatus(
        ControllerWatchdogStatus{hard_fault, status->stop_requested != 0});
  }

  void pollTimerCallback(const ros::SteadyTimerEvent &) {
    const ControllerWatchdogPolicy::TimePoint now =
        ControllerWatchdogPolicy::Clock::now();
    if (!policy_.shouldAttemptStop(now)) {
      return;
    }

    controller_manager_msgs::SwitchController request;
    request.request.start_controllers.clear();
    request.request.stop_controllers.push_back(controller_name_);
    request.request.strictness =
        controller_manager_msgs::SwitchController::Request::STRICT;
    request.request.start_asap = false;
    request.request.timeout = service_timeout_;

    const bool call_succeeded = switch_client_.call(request);
    const bool stop_succeeded = call_succeeded && request.response.ok;
    policy_.recordStopAttempt(now, stop_succeeded);
    if (stop_succeeded) {
      ROS_WARN_STREAM("controller_watchdog: stopped controller after HARD_FAULT '"
                      << controller_name_ << "', fault_code="
                      << last_fault_code_
                      << ", control_period=" << last_control_period_
                      << ", deadline_overrun_count="
                      << last_deadline_overrun_count_);
    } else if (!call_succeeded) {
      ROS_ERROR_STREAM("controller_watchdog: switch_controller transport "
                             "failure; retrying in "
                       << retry_period_ << " s");
    } else {
      ROS_ERROR_STREAM("controller_watchdog: switch_controller rejected stop "
                "request; retrying in "
                       << retry_period_ << " s");
    }
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  std::string controller_name_;
  std::string controller_manager_ns_;
  double poll_period_{0.02};
  double retry_period_{1.0};
  double service_timeout_{0.5};
  ControllerWatchdogPolicy policy_;
  ros::ServiceClient switch_client_;
  ros::Subscriber status_subscriber_;
  ros::SteadyTimer poll_timer_;
  std::uint16_t last_fault_code_{0U};
  double last_control_period_{0.0};
  std::uint64_t last_deadline_overrun_count_{0U};
};

} // namespace
} // namespace space_assembly_runtime

int main(int argc, char **argv) {
  ros::init(argc, argv, "controller_watchdog");
  try {
    space_assembly_runtime::ControllerWatchdog watchdog;
    ros::spin();
    return 0;
  } catch (const std::exception &exception) {
    ROS_FATAL_STREAM("controller_watchdog: " << exception.what());
    return 1;
  }
}
