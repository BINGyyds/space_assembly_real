#include <algorithm>
#include <fstream>
#include <iomanip>
#include <stdexcept>
#include <string>
#include <utility>

#include <franka_msgs/FrankaState.h>
#include <geometry_msgs/WrenchStamped.h>
#include <ros/ros.h>
#include <space_assembly_common/interface_names.h>
#include <space_assembly_common/reference_trajectory_sampler.h>
#include <space_assembly_common/robot_profile.h>
#include <space_assembly_common/tcp_frame.h>
#include <space_assembly_common/transformations.h>
#include <space_assembly_msgs/ContactState.h>
#include <space_assembly_msgs/ReferenceTrajectory.h>

#include "space_assembly_runtime/recording/recording_utils.h"

namespace {

namespace recording = space_assembly_runtime::recording;
namespace reference_trajectory = space_assembly_common::reference_trajectory;
namespace tcp_frame = space_assembly_common::tcp_frame;
namespace transformations = space_assembly_common::transformations;

class ExperimentRecorder {
public:
  ExperimentRecorder(ros::NodeHandle node_handle,
                     ros::NodeHandle private_node_handle)
      : node_handle_(std::move(node_handle)),
        private_node_handle_(std::move(private_node_handle)),
        robot_profile_(
            loadRobotProfile(private_node_handle_, &robot_config_ns_)),
        run_start_time_(ros::Time::now()) {
    loadParameters();
    openRunDirectory();
    writeHeaders();

    ros::NodeHandle public_node_handle(interface_namespace_);
    state_subscriber_ = node_handle_.subscribe(
        "franka_states", 20, &ExperimentRecorder::stateCallback, this);
    contact_wrench_subscriber_ = public_node_handle.subscribe(
        interface_names_.contact_wrench, 50,
        &ExperimentRecorder::contactWrenchCallback, this);
    contact_state_subscriber_ =
        public_node_handle.subscribe(interface_names_.contact_state, 50,
                                     &ExperimentRecorder::contactStateCallback,
                                     this);
    trajectory_subscriber_ = public_node_handle.subscribe(
        interface_names_.trajectory, 1,
        &ExperimentRecorder::trajectoryCallback, this);
    writeMetadata();
    record_timer_ = node_handle_.createTimer(
        ros::Duration(record_interval_),
        &ExperimentRecorder::recordTimerCallback, this);
    ROS_INFO_STREAM(
        "experiment_recorder: output directory = " << output_directory_);
  }

private:
  static space_assembly_common::RobotKinematicsProfile
  loadRobotProfile(const ros::NodeHandle &private_node_handle,
                   std::string *robot_config_ns) {
    if (!private_node_handle.getParam("robot_config_ns", *robot_config_ns)) {
      throw std::runtime_error(
          "experiment_recorder requires private parameter robot_config_ns");
    }
    std::string detail;
    if (!space_assembly_common::validateAbsoluteRobotConfigNamespace(
            *robot_config_ns, &detail)) {
      throw std::runtime_error(
          "experiment_recorder robot_config_ns is invalid: " + detail);
    }
    ros::NodeHandle robot_profile_nh(*robot_config_ns);
    space_assembly_common::RobotKinematicsProfile robot_profile;
    if (!space_assembly_common::loadRobotKinematicsProfile(
            robot_profile_nh, &robot_profile, &detail)) {
      throw std::runtime_error(
          "experiment_recorder failed to load robot profile from `" +
          *robot_config_ns + "`: " + detail);
    }
    return robot_profile;
  }

  void loadParameters() {
    ros::NodeHandle recorder_nh(private_node_handle_, "recorder");

    private_node_handle_.param<std::string>(
        "interface_namespace", interface_namespace_, "/space_assembly");
    std::string detail;
    if (!space_assembly_common::makeInterfaceNames(
            interface_namespace_, &interface_names_, &detail)) {
      throw std::runtime_error(
          "experiment_recorder interface_namespace is invalid: " + detail);
    }

    recorder_nh.param<std::string>("output_root", output_root_, output_root_);
    recorder_nh.param<std::string>("run_id", run_id_, run_id_);
    recorder_nh.param("record_interval", record_interval_, record_interval_);
    recorder_nh.param("write_header", write_header_, write_header_);
    record_interval_ = std::max(0.001, record_interval_);
    run_id_ = recording::sanitizePathToken(run_id_);
  }

  void openRunDirectory() {
    output_directory_ =
        output_root_ + "/" + recording::localTimestampString() + "_" + run_id_;
    if (!recording::createDirectories(output_directory_)) {
      throw std::runtime_error("experiment_recorder failed to create " +
                               output_directory_);
    }
    robot_stream_.open(output_directory_ + "/robot_timeseries.csv",
                       std::ios::out | std::ios::trunc);
    boundary_stream_.open(output_directory_ + "/contact_boundary_points.csv",
                          std::ios::out | std::ios::trunc);
    metadata_stream_.open(output_directory_ + "/metadata.yaml",
                          std::ios::out | std::ios::trunc);
    if (!robot_stream_ || !boundary_stream_ || !metadata_stream_) {
      throw std::runtime_error("experiment_recorder failed to open files in " +
                               output_directory_);
    }
    robot_stream_ << std::fixed << std::setprecision(9);
    boundary_stream_ << std::fixed << std::setprecision(9);
  }

  void writeMetadata() {
    metadata_stream_ << "run_id: " << run_id_ << '\n';
    metadata_stream_ << "created_at: " << recording::localTimestampString()
                     << '\n';
    metadata_stream_ << "base_frame_id: " << robot_profile_.base_frame_id
                     << '\n';
    metadata_stream_ << "tcp_frame_id: " << robot_profile_.tcp.frame_id
                     << '\n';
    metadata_stream_ << "record_interval: " << record_interval_ << '\n';
    metadata_stream_ << "topics:\n";
    metadata_stream_ << "  state: " << state_subscriber_.getTopic() << '\n';
    metadata_stream_ << "  contact_wrench: "
                     << contact_wrench_subscriber_.getTopic() << '\n';
    metadata_stream_ << "  contact_state: "
                     << contact_state_subscriber_.getTopic() << '\n';
    metadata_stream_ << "  trajectory: "
                     << trajectory_subscriber_.getTopic() << '\n';
  }

  void writeHeaders() {
    if (!write_header_) {
      return;
    }
    robot_stream_ << "t,ros_time";
    robot_stream_
        << ",actual_x,actual_y,actual_z,actual_roll,actual_pitch,actual_yaw";
    robot_stream_ << ",desired_x,desired_y,desired_z,desired_roll,desired_"
                     "pitch,desired_yaw";
    robot_stream_
        << ",error_x,error_y,error_z,error_roll,error_pitch,error_yaw";
    robot_stream_
        << ",contact_fx,contact_fy,contact_fz,contact_tx,contact_ty,contact_tz";
    robot_stream_ << ",force_norm,in_contact\n";

    boundary_stream_ << "t,ros_time,alpha,force_norm,on_threshold";
    boundary_stream_ << ",O_T_attachment_x,O_T_attachment_y,O_T_attachment_z,O_"
                        "T_attachment_roll,";
    boundary_stream_ << "O_T_attachment_pitch,O_T_attachment_yaw";
    boundary_stream_ << ",contact_fx,contact_fy,contact_fz,contact_tx,contact_"
                        "ty,contact_tz\n";
  }

  void stateCallback(const franka_msgs::FrankaStateConstPtr &message) {
    latest_state_ = *message;
    has_state_ = true;
  }

  void
  contactWrenchCallback(const geometry_msgs::WrenchStampedConstPtr &message) {
    latest_contact_wrench_ = *message;
    has_contact_wrench_ = true;
  }

  void contactStateCallback(
      const space_assembly_msgs::ContactStateConstPtr &message) {
    latest_contact_state_ = *message;
    has_contact_state_ = true;
    if (!message->rising_edge) {
      return;
    }
    const ros::Time stamp = message->header.stamp.isZero()
                                ? ros::Time::now()
                                : message->header.stamp;
    const recording::ContactSample current = makeCurrentSample(stamp);
    if (current.valid) {
      writeBoundaryPoint(*message, current);
    }
  }

  void trajectoryCallback(
      const space_assembly_msgs::ReferenceTrajectoryConstPtr &message) {
    if (!message || message->points.empty()) {
      active_trajectory_valid_ = false;
      return;
    }
    active_trajectory_ = *message;
    if (active_trajectory_.header.stamp.isZero()) {
      active_trajectory_.header.stamp = ros::Time::now();
    }
    active_trajectory_valid_ = true;
  }

  void recordTimerCallback(const ros::TimerEvent &event) {
    const recording::ContactSample sample =
        makeCurrentSample(event.current_real);
    writeRobotTimeseries(sample);
    if (sample.valid) {
      previous_sample_ = sample;
    }
  }

  recording::ContactSample makeCurrentSample(const ros::Time &stamp) const {
    recording::ContactSample sample;
    sample.stamp = stamp;
    if (!has_state_) {
      return sample;
    }
    const Eigen::Matrix4d transform_base_ee =
        transformations::transformFromFrankaArray(latest_state_.O_T_EE);
    sample.transform = tcp_frame::transformBaseTcp(
        transform_base_ee, robot_profile_.tcp.transform_ee_tcp);
    if (has_contact_wrench_) {
      sample.wrench = recording::wrenchRowFromMessage(latest_contact_wrench_);
      sample.force_norm = recording::forceNorm(sample.wrench);
    }
    sample.valid = true;
    return sample;
  }

  bool sampleDesiredTransform(const ros::Time &stamp,
                              Eigen::Matrix4d *transform) const {
    if (!active_trajectory_valid_ || transform == nullptr) {
      return false;
    }
    reference_trajectory::ReferenceTrajectorySample sample;
    if (!reference_trajectory::sample(active_trajectory_, stamp, 0.0,
                                      &sample)) {
      return false;
    }
    *transform = sample.transform;
    return true;
  }

  void writeRobotTimeseries(const recording::ContactSample &sample) {
    const ros::Time stamp =
        sample.stamp.isZero() ? ros::Time::now() : sample.stamp;
    robot_stream_ << (stamp - run_start_time_).toSec() << ',' << stamp.toSec();

    recording::PoseRow actual;
    if (sample.valid) {
      actual = recording::poseRowFromTransform(sample.transform);
      recording::writePoseColumns(robot_stream_, actual);
    } else {
      recording::writeNaNColumns(robot_stream_, 6);
    }

    Eigen::Matrix4d desired_transform = Eigen::Matrix4d::Identity();
    const bool has_desired = sampleDesiredTransform(stamp, &desired_transform);
    recording::PoseRow desired;
    if (has_desired) {
      desired = recording::poseRowFromTransform(desired_transform);
      recording::writePoseColumns(robot_stream_, desired);
    } else {
      recording::writeNaNColumns(robot_stream_, 6);
    }

    if (has_desired && sample.valid) {
      recording::writePoseColumns(robot_stream_,
                                  recording::poseError(desired, actual));
    } else {
      recording::writeNaNColumns(robot_stream_, 6);
    }

    if (has_contact_wrench_) {
      recording::writeWrenchColumns(
          robot_stream_,
          recording::wrenchRowFromMessage(latest_contact_wrench_));
    } else {
      recording::writeNaNColumns(robot_stream_, 6);
    }
    robot_stream_ << ','
                  << (has_contact_state_ ? latest_contact_state_.force_norm
                                         : recording::kNaN);
    robot_stream_ << ','
                  << (has_contact_state_ && latest_contact_state_.in_contact
                          ? 1
                          : 0)
                  << '\n';
  }

  void writeBoundaryPoint(const space_assembly_msgs::ContactState &state,
                          const recording::ContactSample &current) {
    const recording::ContactBoundary boundary =
        recording::interpolateContactBoundary(previous_sample_, current,
                                              state.on_threshold);
    boundary_stream_ << (boundary.stamp - run_start_time_).toSec() << ','
                     << boundary.stamp.toSec() << ',' << boundary.alpha << ','
                     << boundary.force_norm << ',' << state.on_threshold;
    recording::writePoseColumns(
        boundary_stream_, recording::poseRowFromTransform(boundary.transform));
    recording::writeWrenchColumns(boundary_stream_, boundary.wrench);
    boundary_stream_ << '\n';
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  std::string robot_config_ns_;
  std::string interface_namespace_;
  const space_assembly_common::RobotKinematicsProfile robot_profile_;
  ros::Subscriber state_subscriber_;
  ros::Subscriber contact_wrench_subscriber_;
  ros::Subscriber contact_state_subscriber_;
  ros::Subscriber trajectory_subscriber_;
  ros::Timer record_timer_;

  space_assembly_common::InterfaceNames interface_names_;

  std::string output_root_{"/home/developer/catkin_ws/output/runs"};
  std::string run_id_{"experiment"};
  std::string output_directory_;
  double record_interval_{0.01};
  bool write_header_{true};
  ros::Time run_start_time_;

  std::ofstream robot_stream_;
  std::ofstream boundary_stream_;
  std::ofstream metadata_stream_;

  bool has_state_{false};
  bool has_contact_wrench_{false};
  bool has_contact_state_{false};
  franka_msgs::FrankaState latest_state_;
  geometry_msgs::WrenchStamped latest_contact_wrench_;
  space_assembly_msgs::ContactState latest_contact_state_;
  bool active_trajectory_valid_{false};
  space_assembly_msgs::ReferenceTrajectory active_trajectory_;
  recording::ContactSample previous_sample_;
};

} // namespace

int main(int argc, char **argv) {
  ros::init(argc, argv, "experiment_recorder");
  try {
    ExperimentRecorder recorder(ros::NodeHandle{}, ros::NodeHandle{"~"});
    ros::spin();
  } catch (const std::exception &error) {
    ROS_FATAL_STREAM("experiment_recorder: " << error.what());
    return 1;
  }
  return 0;
}
