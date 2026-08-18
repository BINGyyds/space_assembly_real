#include <chrono>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

#include <ros/ros.h>
#include <space_assembly_common/ros_utils.h>
#include <space_assembly_msgs/ContactState.h>
#include <space_assembly_msgs/FtWrenchStamped.h>
#include <std_msgs/Header.h>

#include "space_assembly_runtime/policies.h"

namespace runtime = space_assembly_runtime;

namespace {
constexpr const char *kExperimentConfigRoot =
    "/space_assembly/config/experiment";
} // namespace

class ContactDetector {
public:
  ContactDetector(ros::NodeHandle node_handle,
                  ros::NodeHandle private_node_handle)
      : node_handle_(std::move(node_handle)),
        private_node_handle_(std::move(private_node_handle)) {
    loadParameters();
    policy_ = runtime::ContactDetectorPolicy(runtime::ContactDetectorConfig{
        on_threshold_, off_threshold_, on_duration_, off_duration_});
    if (!policy_.valid()) {
      throw std::runtime_error(
          "contact_detector parameters are not finite and valid");
    }
    ros::NodeHandle public_node_handle(interface_namespace_);
    contact_subscriber_ = public_node_handle.subscribe(
        interface_names_.contact_detection_wrench, 50,
        &ContactDetector::contactWrenchCallback, this);
    state_publisher_ =
        public_node_handle.advertise<space_assembly_msgs::ContactState>(
            interface_names_.contact_state, 20);
    watchdog_timer_ = node_handle_.createWallTimer(
        ros::WallDuration(0.010), &ContactDetector::watchdogCallback, this);

    ROS_INFO_STREAM("contact_detector: detection wrench topic = "
                    << contact_subscriber_.getTopic());
    ROS_INFO_STREAM(
        "contact_detector: contact state topic = " << state_publisher_.getTopic());
    ROS_INFO_STREAM("contact_detector: on/off thresholds = "
                    << on_threshold_ << " / " << off_threshold_);
  }

private:
  void loadParameters() {
    private_node_handle_.param<std::string>(
        "interface_namespace", interface_namespace_, "/space_assembly");
    std::string detail;
    if (!space_assembly_common::makeInterfaceNames(
            interface_namespace_, &interface_names_, &detail)) {
      throw std::runtime_error(
          "contact_detector interface_namespace is invalid: " + detail);
    }

    std::string experiment_config_root{kExperimentConfigRoot};
    private_node_handle_.param<std::string>("experiment_config_root",
                                            experiment_config_root,
                                            experiment_config_root);
    ros::NodeHandle experiment_node(experiment_config_root);
    int schema_version = 0;
    if (!experiment_node.getParam("schema_version", schema_version) ||
        schema_version != 2) {
      throw std::runtime_error(
          "contact_detector requires experiment.yaml schema_version=2");
    }
    ros::NodeHandle detector_nh(experiment_node, "contact_detector");

    detector_nh.param("contact_on_threshold", on_threshold_, on_threshold_);
    detector_nh.param("contact_off_threshold", off_threshold_, off_threshold_);
    detector_nh.param("contact_on_duration", on_duration_, on_duration_);
    detector_nh.param("contact_off_duration", off_duration_, off_duration_);
  }

  void contactWrenchCallback(
      const space_assembly_msgs::FtWrenchStampedConstPtr &message) {
    if (!message) {
      ROS_WARN_STREAM_THROTTLE(
          1.0, "contact_detector: rejected null contact wrench message");
      return;
    }
    const ros::Time ros_now = ros::Time::now();
    const std::int64_t receipt_steady_time_ns = steadyNowNanoseconds();
    runtime::ContactDetectorInput input;
    input.source_frame_number = message->source_frame_number;
    input.source_time_ns = message->header.stamp.toNSec();
    input.ros_now_ns = ros_now.toNSec();
    input.receipt_steady_time_ns = receipt_steady_time_ns;
    input.wrench = {
        message->wrench.force.x,  message->wrench.force.y,
        message->wrench.force.z,  message->wrench.torque.x,
        message->wrench.torque.y, message->wrench.torque.z,
    };

    runtime::ContactDetectorOutput output;
    const runtime::ContactDetectorStatus status =
        policy_.update(input, &output);
    if (!runtime::contactDetectorOutputReady(status)) {
      publishInvalidOnce("rejected input");
      ROS_WARN_STREAM_THROTTLE(
          1.0, "contact_detector: rejected contact wrench, policy status = "
                   << static_cast<int>(status));
      return;
    }
    if (status != runtime::ContactDetectorStatus::kAccepted) {
      ROS_WARN_STREAM_THROTTLE(
          1.0, "contact_detector: reset debounce state, policy status = "
                   << static_cast<int>(status));
    }

    space_assembly_msgs::ContactState state;
    state.header = message->header;
    state.source_frame_number = output.source_frame_number;
    state.valid = true;
    state.in_contact = output.in_contact;
    state.rising_edge = output.rising_edge;
    state.falling_edge = output.falling_edge;
    state.force_norm = output.force_norm;
    state.on_threshold = output.on_threshold;
    state.off_threshold = output.off_threshold;
    state.paired_tcp_pose = message->paired_tcp_pose;
    state_publisher_.publish(state);
    last_valid_header_ = message->header;
    last_valid_source_frame_number_ = output.source_frame_number;
    static_cast<void>(watchdog_.observe(receipt_steady_time_ns));
    has_live_state_ = true;
  }

  static std::int64_t steadyNowNanoseconds() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
  }

  void watchdogCallback(const ros::WallTimerEvent &) {
    if (has_live_state_ && watchdog_.takeExpired(steadyNowNanoseconds())) {
      publishInvalidOnce("input watchdog expired");
    }
  }

  void publishInvalidOnce(const char *reason) {
    if (!has_live_state_) {
      return;
    }
    // 失效时保留最后一次有效源身份，防止重复或重放样本重新变为有效。
    policy_.invalidate();
    watchdog_.disarm();
    space_assembly_msgs::ContactState state;
    state.header = last_valid_header_;
    state.source_frame_number = last_valid_source_frame_number_;
    state.valid = false;
    state.in_contact = false;
    state.rising_edge = false;
    state.falling_edge = false;
    state.force_norm = std::numeric_limits<double>::quiet_NaN();
    state.on_threshold = on_threshold_;
    state.off_threshold = off_threshold_;
    state_publisher_.publish(state);
    has_live_state_ = false;
    ROS_WARN_STREAM("contact_detector: contact state invalidated: " << reason);
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  ros::Subscriber contact_subscriber_;
  ros::Publisher state_publisher_;
  ros::WallTimer watchdog_timer_;

  std::string interface_namespace_;
  space_assembly_common::InterfaceNames interface_names_;
  double on_threshold_ = 5.0;
  double off_threshold_ = 3.0;
  double on_duration_ = 0.02;
  double off_duration_ = 0.05;
  runtime::ContactDetectorPolicy policy_;
  runtime::ContactStateWatchdog watchdog_;
  bool has_live_state_ = false;
  std_msgs::Header last_valid_header_;
  std::uint64_t last_valid_source_frame_number_ = 0U;
};

int main(int argc, char **argv) {
  ros::init(argc, argv, "contact_detector");
  try {
    ContactDetector detector(ros::NodeHandle{}, ros::NodeHandle{"~"});
    ros::spin();
  } catch (const std::exception &error) {
    ROS_FATAL_STREAM("contact_detector: " << error.what());
    return 1;
  }
  return 0;
}
