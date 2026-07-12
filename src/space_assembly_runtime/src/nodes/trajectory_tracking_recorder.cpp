#include <algorithm>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

#include <franka_msgs/FrankaState.h>
#include <geometry_msgs/TwistStamped.h>
#include <ros/ros.h>
#include <space_assembly_common/interface_names.h>
#include <space_assembly_common/reference_trajectory_sampler.h>
#include <space_assembly_common/robot_profile.h>
#include <space_assembly_common/tcp_frame.h>
#include <space_assembly_common/transformations.h>
#include <space_assembly_msgs/ReferenceTrajectory.h>
#include <xmlrpcpp/XmlRpcValue.h>

#include "space_assembly_runtime/recording/recording_utils.h"
#include "space_assembly_runtime/recording/recording_profile.h"

namespace {

namespace recording = space_assembly_runtime::recording;
namespace reference_trajectory = space_assembly_common::reference_trajectory;
namespace tcp_frame = space_assembly_common::tcp_frame;
namespace transformations = space_assembly_common::transformations;

struct ActiveTrajectory {
  bool valid = false;
  double duration = 0.0;
  space_assembly_msgs::ReferenceTrajectory message;
};

class TrajectoryTrackingRecorder {
public:
  TrajectoryTrackingRecorder(ros::NodeHandle node_handle,
                             ros::NodeHandle private_node_handle)
      : node_handle_(std::move(node_handle)),
        private_node_handle_(std::move(private_node_handle)),
        robot_profile_(
            loadRobotProfile(private_node_handle_, &robot_config_ns_)) {
    loadParameters();
    ros::NodeHandle public_node_handle(interface_namespace_);
    trajectory_subscriber_ = public_node_handle.subscribe(
        interface_names_.trajectory, 1,
        &TrajectoryTrackingRecorder::trajectoryCallback, this);
    state_subscriber_ = node_handle_.subscribe(
        "franka_states", 1, &TrajectoryTrackingRecorder::stateCallback, this);
    error_publisher_ = public_node_handle.advertise<geometry_msgs::TwistStamped>(
        interface_names_.trajectory_error, 10);
    record_timer_ = node_handle_.createTimer(
        ros::Duration(record_interval_),
        &TrajectoryTrackingRecorder::recordTimerCallback, this);
    ROS_INFO_STREAM("trajectory_tracking_recorder: waiting for trajectory on "
                    << trajectory_subscriber_.getTopic());
  }

private:
  static space_assembly_common::RobotKinematicsProfile
  loadRobotProfile(const ros::NodeHandle &private_node_handle,
                   std::string *robot_config_ns) {
    if (!private_node_handle.getParam("robot_config_ns", *robot_config_ns)) {
      throw std::runtime_error("trajectory_tracking_recorder requires private "
                               "parameter robot_config_ns");
    }
    std::string detail;
    if (!space_assembly_common::validateAbsoluteRobotConfigNamespace(
            *robot_config_ns, &detail)) {
      throw std::runtime_error(
          "trajectory_tracking_recorder robot_config_ns is invalid: " +
          detail);
    }
    ros::NodeHandle robot_profile_nh(*robot_config_ns);
    space_assembly_common::RobotKinematicsProfile robot_profile;
    if (!space_assembly_common::loadRobotKinematicsProfile(
            robot_profile_nh, &robot_profile, &detail)) {
      throw std::runtime_error(
          "trajectory_tracking_recorder failed to load robot profile from `" +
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
          "trajectory_tracking_recorder interface_namespace is invalid: " +
          detail);
    }
    std::string recording_config_ns;
    if (!private_node_handle_.getParam("recording_config_ns",
                                       recording_config_ns) ||
        !space_assembly_common::validateAbsoluteRobotConfigNamespace(
            recording_config_ns, &detail)) {
      throw std::runtime_error(
          "trajectory_tracking_recorder requires a valid "
          "recording_config_ns: " + detail);
    }
    ros::NodeHandle selected_config(recording_config_ns);
    XmlRpc::XmlRpcValue canonical_root;
    if (!selected_config.getParam("", canonical_root) ||
        !recording::validateCanonicalRecordingProfile(
            canonical_root, recording_config_ns, &detail)) {
      throw std::runtime_error(
          "trajectory_tracking_recorder canonical recording profile is "
          "invalid: " + detail);
    }
    std::string legacy_recording_config_ns;
    private_node_handle_.param<std::string>(
        "legacy_recording_config_ns", legacy_recording_config_ns, "");
    if (!legacy_recording_config_ns.empty()) {
      if (!space_assembly_common::validateAbsoluteRobotConfigNamespace(
              legacy_recording_config_ns, &detail)) {
        throw std::runtime_error(
            "trajectory_tracking_recorder legacy namespace is invalid: " +
            detail);
      }
      selected_config = ros::NodeHandle(legacy_recording_config_ns);
      ROS_WARN_STREAM(
          "trajectory_tracking_recorder: explicit legacy config overrides `"
          << recording_config_ns << "`");
    }
    XmlRpc::XmlRpcValue selected_root;
    if (!selected_config.getParam("", selected_root) ||
        selected_root.getType() != XmlRpc::XmlRpcValue::TypeStruct) {
      throw std::runtime_error(
          "trajectory_tracking_recorder selected configuration is missing");
    }
    ros::NodeHandle recorder_nh(selected_config, "recorder");
    recorder_nh.param<std::string>("output_root", output_root_, output_root_);
    recorder_nh.param("record_interval", record_interval_, record_interval_);
    recorder_nh.param("post_record_duration", post_record_duration_,
                      post_record_duration_);
    recorder_nh.param("write_header", write_header_, write_header_);
    record_interval_ = std::max(0.001, record_interval_);
    post_record_duration_ = std::max(0.0, post_record_duration_);
  }

  void trajectoryCallback(
      const space_assembly_msgs::ReferenceTrajectoryConstPtr &message) {
    if (!message || message->points.empty()) {
      ROS_WARN("trajectory_tracking_recorder: ignored empty trajectory");
      return;
    }
    for (std::size_t index = 1; index < message->points.size(); ++index) {
      if (message->points[index].time_from_start <
          message->points[index - 1].time_from_start) {
        ROS_WARN("trajectory_tracking_recorder: ignored trajectory with "
                 "unsorted times");
        return;
      }
    }

    closeFiles();
    active_trajectory_.message = *message;
    if (active_trajectory_.message.header.stamp.isZero()) {
      active_trajectory_.message.header.stamp = ros::Time::now();
    }
    active_trajectory_.duration =
        message->points.back().time_from_start.toSec();
    active_trajectory_.valid =
        openFiles(active_trajectory_.message.trajectory_id);
    final_sample_written_ = false;
  }

  void stateCallback(const franka_msgs::FrankaStateConstPtr &message) {
    latest_state_ = *message;
    has_state_ = true;
  }

  void recordTimerCallback(const ros::TimerEvent &event) {
    if (!active_trajectory_.valid || !files_open_ || !has_state_) {
      return;
    }
    const double elapsed =
        (event.current_real - active_trajectory_.message.header.stamp).toSec();
    if (elapsed < 0.0) {
      return;
    }

    const double stop_time =
        active_trajectory_.duration + post_record_duration_;
    if (elapsed >= stop_time) {
      if (!final_sample_written_) {
        writeSample(stop_time, event.current_real);
        final_sample_written_ = true;
      }
      closeFiles();
      active_trajectory_ = ActiveTrajectory{};
      ROS_INFO_STREAM("trajectory_tracking_recorder: finished "
                      << active_output_dir_);
      return;
    }
    writeSample(elapsed, event.current_real);
  }

  bool openFiles(const std::string &trajectory_id) {
    const std::string name =
        trajectory_id.empty() ? "trajectory" : trajectory_id;
    const std::string directory = output_root_ + "/" +
                                  recording::localTimestampString() + "_" +
                                  recording::sanitizePathToken(name);
    if (!recording::createDirectories(directory)) {
      ROS_ERROR_STREAM("trajectory_tracking_recorder: failed to create "
                       << directory);
      return false;
    }
    desired_stream_.open(directory + "/desired_trajectory.csv",
                         std::ios::out | std::ios::trunc);
    actual_stream_.open(directory + "/actual_trajectory.csv",
                        std::ios::out | std::ios::trunc);
    error_stream_.open(directory + "/tracking_error.csv",
                       std::ios::out | std::ios::trunc);
    if (!desired_stream_ || !actual_stream_ || !error_stream_) {
      closeFiles();
      return false;
    }
    if (write_header_) {
      recording::writePoseCsvHeader(desired_stream_);
      recording::writePoseCsvHeader(actual_stream_);
      recording::writePoseCsvHeader(error_stream_);
    }
    active_output_dir_ = directory;
    files_open_ = true;
    ROS_INFO_STREAM("trajectory_tracking_recorder: writing " << directory);
    return true;
  }

  void closeFiles() {
    desired_stream_.close();
    actual_stream_.close();
    error_stream_.close();
    files_open_ = false;
  }

  void writeSample(double elapsed, const ros::Time &stamp) {
    const double desired_elapsed =
        std::clamp(elapsed, 0.0, active_trajectory_.duration);
    const ros::Time desired_time = active_trajectory_.message.header.stamp +
                                   ros::Duration(desired_elapsed);
    reference_trajectory::ReferenceTrajectorySample desired_sample;
    if (!reference_trajectory::sample(active_trajectory_.message, desired_time,
                                      std::numeric_limits<double>::infinity(),
                                      &desired_sample)) {
      return;
    }

    const Eigen::Matrix4d transform_base_ee =
        transformations::transformFromFrankaArray(latest_state_.O_T_EE);
    const Eigen::Matrix4d actual_transform = tcp_frame::transformBaseTcp(
        transform_base_ee, robot_profile_.tcp.transform_ee_tcp);
    const recording::PoseRow desired =
        recording::poseRowFromTransform(desired_sample.transform, elapsed);
    const recording::PoseRow actual =
        recording::poseRowFromTransform(actual_transform, elapsed);
    const recording::PoseRow error = recording::poseError(desired, actual);

    recording::writePoseCsvRow(desired_stream_, desired);
    recording::writePoseCsvRow(actual_stream_, actual);
    recording::writePoseCsvRow(error_stream_, error);
    publishError(stamp, error);
  }

  void publishError(const ros::Time &stamp, const recording::PoseRow &error) {
    geometry_msgs::TwistStamped message;
    message.header.stamp = stamp;
    message.header.frame_id = robot_profile_.base_frame_id;
    message.twist.linear.x = error.x;
    message.twist.linear.y = error.y;
    message.twist.linear.z = error.z;
    message.twist.angular.x = error.roll;
    message.twist.angular.y = error.pitch;
    message.twist.angular.z = error.yaw;
    error_publisher_.publish(message);
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  std::string robot_config_ns_;
  std::string interface_namespace_;
  const space_assembly_common::RobotKinematicsProfile robot_profile_;
  ros::Subscriber trajectory_subscriber_;
  ros::Subscriber state_subscriber_;
  ros::Publisher error_publisher_;
  ros::Timer record_timer_;

  space_assembly_common::InterfaceNames interface_names_;
  std::string output_root_{
      "/home/developer/catkin_ws/output/trajectory_tracking"};
  double record_interval_{0.01};
  double post_record_duration_{0.0};
  bool write_header_{true};

  ActiveTrajectory active_trajectory_;
  bool final_sample_written_{false};
  bool has_state_{false};
  franka_msgs::FrankaState latest_state_;

  std::string active_output_dir_;
  bool files_open_{false};
  std::ofstream desired_stream_;
  std::ofstream actual_stream_;
  std::ofstream error_stream_;
};

} // namespace

int main(int argc, char **argv) {
  ros::init(argc, argv, "trajectory_tracking_recorder");
  try {
    TrajectoryTrackingRecorder recorder(ros::NodeHandle{},
                                        ros::NodeHandle{"~"});
    ros::spin();
  } catch (const std::exception &error) {
    ROS_FATAL_STREAM("trajectory_tracking_recorder: " << error.what());
    return 1;
  }
  return 0;
}
