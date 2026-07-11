#include <chrono>
#include <cmath>
#include <stdexcept>
#include <string>

#include <controller_manager_msgs/SwitchController.h>
#include <ros/ros.h>
#include <space_assembly_msgs/ControllerStatus.h>

#include "space_assembly_runtime/controller_watchdog_policy.h"

namespace space_assembly_runtime {
namespace {

constexpr char kControllerName[] = "space_assembly_controller";

std::string switchServiceName(std::string controller_manager_ns) {
  while (controller_manager_ns.size() > 1U &&
         controller_manager_ns.back() == '/') {
    controller_manager_ns.pop_back();
  }
  return controller_manager_ns + "/switch_controller";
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
    private_node_handle_.param<std::string>(
        "status_topic", status_topic_, "/space_assembly/control/status");
    private_node_handle_.param<std::string>(
        "controller_manager_ns", controller_manager_ns_,
        "/controller_manager");
    private_node_handle_.param("poll_period", poll_period_, poll_period_);
    private_node_handle_.param("retry_period", retry_period_, retry_period_);
    private_node_handle_.param("service_timeout", service_timeout_,
                               service_timeout_);
    validateConfiguration();

    policy_ = ControllerWatchdogPolicy(steadyDuration(retry_period_));
    switch_client_ =
        node_handle_.serviceClient<controller_manager_msgs::SwitchController>(
            switchServiceName(controller_manager_ns_));
    status_subscriber_ = node_handle_.subscribe(
        status_topic_, 1, &ControllerWatchdog::statusCallback, this,
        ros::TransportHints().reliable().tcpNoDelay());
    poll_timer_ = node_handle_.createSteadyTimer(
        ros::WallDuration(poll_period_),
        &ControllerWatchdog::pollTimerCallback, this);
  }

private:
  void validateConfiguration() const {
    if (status_topic_.empty()) {
      throw std::invalid_argument("status_topic must not be empty");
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
    const bool hard_fault =
        status->hard_fault ||
        status->state ==
            space_assembly_msgs::ControllerStatus::STATE_HARD_FAULT;
    policy_.observeStatus(
        ControllerWatchdogStatus{hard_fault, status->stop_requested});
  }

  void pollTimerCallback(const ros::SteadyTimerEvent &) {
    const ControllerWatchdogPolicy::TimePoint now =
        ControllerWatchdogPolicy::Clock::now();
    if (!policy_.shouldAttemptStop(now)) {
      return;
    }

    controller_manager_msgs::SwitchController request;
    request.request.start_controllers.clear();
    request.request.stop_controllers.push_back(kControllerName);
    request.request.strictness =
        controller_manager_msgs::SwitchController::Request::STRICT;
    request.request.start_asap = false;
    request.request.timeout = service_timeout_;

    const bool call_succeeded = switch_client_.call(request);
    const bool stop_succeeded = call_succeeded && request.response.ok;
    policy_.recordStopAttempt(now, stop_succeeded);
    if (stop_succeeded) {
      ROS_WARN_STREAM("controller_watchdog: stopped controller '"
                      << kControllerName << "' after HARD_FAULT");
    } else if (!call_succeeded) {
      ROS_ERROR_STREAM("controller_watchdog: switch_controller call failed; "
                       "will retry after "
                       << retry_period_ << " s");
    } else {
      ROS_ERROR_STREAM("controller_watchdog: switch_controller rejected the "
                       "stop request; will retry after "
                       << retry_period_ << " s");
    }
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  std::string status_topic_;
  std::string controller_manager_ns_;
  double poll_period_{0.02};
  double retry_period_{1.0};
  double service_timeout_{0.5};
  ControllerWatchdogPolicy policy_;
  ros::ServiceClient switch_client_;
  ros::Subscriber status_subscriber_;
  ros::SteadyTimer poll_timer_;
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
