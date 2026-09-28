#include <space_assembly_common/config_snapshot.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <franka_msgs/FrankaState.h>
#include <geometry_msgs/TwistStamped.h>
#include <ros/ros.h>
#include <space_assembly_common/geometry.h>
#include <space_assembly_common/robot_config.h>
#include <space_assembly_common/ros_utils.h>
#include <space_assembly_common/trajectory.h>
#include <space_assembly_msgs/ContactManifoldReference.h>
#include <space_assembly_msgs/FtWrenchStamped.h>
#include <space_assembly_msgs/ReferenceTrajectory.h>
#include <std_msgs/String.h>

#include "space_assembly_runtime/recording.h"

namespace {

namespace recording = space_assembly_runtime::recording;
namespace reference_trajectory = space_assembly_common::reference_trajectory;
namespace lie = space_assembly_common::lie_group;
namespace tcp_frame = space_assembly_common::tcp_frame;
namespace transformations = space_assembly_common::transformations;

constexpr const char *kRobotConfigRoot = "/space_assembly/config/robot";
constexpr const char *kExperimentConfigRoot =
    "/space_assembly/config/experiment";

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
        robot_profile_(loadRobotProfile(private_node_handle_)) {
    loadParameters();
    ros::NodeHandle public_node_handle(interface_namespace_);
    trajectory_subscriber_ = public_node_handle.subscribe(
        interface_names_.trajectory, 1,
        &TrajectoryTrackingRecorder::trajectoryCallback, this);
    state_subscriber_ = node_handle_.subscribe(
        "franka_states", 1, &TrajectoryTrackingRecorder::stateCallback, this);
    contact_wrench_subscriber_ = public_node_handle.subscribe(
        interface_names_.contact_wrench, 50,
        &TrajectoryTrackingRecorder::contactWrenchCallback, this);
    contact_manifold_reference_subscriber_ = public_node_handle.subscribe(
        interface_names_.contact_manifold_reference, 1,
        &TrajectoryTrackingRecorder::contactManifoldReferenceCallback, this);
    output_directory_publisher_ =
        public_node_handle.advertise<std_msgs::String>(
            "data/trajectory_tracking_output_directory", 1, true);
    error_publisher_ =
        public_node_handle.advertise<geometry_msgs::TwistStamped>(
            interface_names_.trajectory_error, 10);
    record_timer_ = node_handle_.createTimer(
        ros::Duration(record_interval_),
        &TrajectoryTrackingRecorder::recordTimerCallback, this);
    ROS_INFO_STREAM("trajectory_tracking_recorder: waiting for trajectory on "
                    << trajectory_subscriber_.getTopic());
  }

private:
  static space_assembly_common::RobotKinematicsProfile
  loadRobotProfile(const ros::NodeHandle &private_node_handle) {
    std::string robot_config_root{kRobotConfigRoot};
    private_node_handle.param<std::string>(
        "robot_config_root", robot_config_root, robot_config_root);
    std::string detail;
    ros::NodeHandle robot_profile_nh(robot_config_root);
    space_assembly_common::RobotKinematicsProfile robot_profile;
    if (!space_assembly_common::loadRobotKinematicsProfile(
            robot_profile_nh, &robot_profile, &detail)) {
      throw std::runtime_error("trajectory_tracking_recorder failed to "
                               "read fixed robot.yaml: " +
                               detail);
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
    std::string experiment_config_root{kExperimentConfigRoot};
    private_node_handle_.param<std::string>("experiment_config_root",
                                            experiment_config_root,
                                            experiment_config_root);
    ros::NodeHandle experiment_node(experiment_config_root);
    int schema_version = 0;
    if (!experiment_node.getParam("schema_version", schema_version) ||
        schema_version != 2) {
      throw std::runtime_error("trajectory_tracking_recorder requires "
                               "experiment.yaml schema_version=2");
    }
    ros::NodeHandle recorder_nh(experiment_node,
                                "recording/trajectory_tracking");
    recorder_nh.param<std::string>("output_root", output_root_, output_root_);
    recorder_nh.param("record_interval", record_interval_, record_interval_);
    recorder_nh.param("post_record_duration", post_record_duration_,
                      post_record_duration_);
    recorder_nh.param("write_header", write_header_, write_header_);
    private_node_handle_.param("follow_task_completion", follow_task_completion_, false);
    // run_id 是单次记录标识，只允许由 launch 在启动时覆盖。
    private_node_handle_.param<std::string>("run_id", run_id_, run_id_);
    private_node_handle_.param<std::string>(
        "experiment_variant", experiment_variant_, experiment_variant_);
    private_node_handle_.param<std::string>("bias_set", bias_set_, bias_set_);
    private_node_handle_.param<std::string>("bias_id", bias_id_, bias_id_);
    private_node_handle_.param("camera_bias_scale", camera_bias_scale_, 1.0);
    private_node_handle_.param("group_trajectories", group_trajectories_,
                               group_trajectories_);
    // 批量实验可把本轮数据写入指定批次目录；未传参时保持配置文件原行为。
    private_node_handle_.param<std::string>("output_root", output_root_,
                                            output_root_);
    // Benchmark 仅含一条轨迹，可在记录完成后主动退出；Experiment 默认不退出。
    private_node_handle_.param("shutdown_on_completion",
                               shutdown_on_completion_,
                               shutdown_on_completion_);
    record_interval_ = std::max(0.001, record_interval_);
    post_record_duration_ = std::max(0.0, post_record_duration_);

    ros::NodeHandle aligned_pose_nh(experiment_node,
                                    "benchmark/aligned_attachment_pose");
    bool approved = false;
    aligned_pose_nh.param("approved", approved, approved);
    if (!approved) {
      throw std::runtime_error(
          "trajectory_tracking_recorder requires an approved "
          "benchmark/aligned_attachment_pose");
    }
    if (!aligned_pose_nh.getParam("frame_id", aligned_pose_frame_id_) ||
        aligned_pose_frame_id_ != robot_profile_.base_frame_id) {
      throw std::runtime_error(
          "benchmark aligned_attachment_pose.frame_id must match robot "
          "base_frame_id");
    }
    std::vector<double> position;
    std::vector<double> orientation_rotation_vector;
    if (!aligned_pose_nh.getParam("position", position) ||
        position.size() != 3U ||
        !aligned_pose_nh.getParam("orientation_rotation_vector",
                                  orientation_rotation_vector) ||
        orientation_rotation_vector.size() != 3U) {
      throw std::runtime_error(
          "benchmark aligned_attachment_pose requires three-element position "
          "and orientation_rotation_vector");
    }
    for (double value : position) {
      if (!std::isfinite(value)) {
        throw std::runtime_error(
            "benchmark aligned_attachment_pose.position must be finite");
      }
    }
    for (double value : orientation_rotation_vector) {
      if (!std::isfinite(value)) {
        throw std::runtime_error(
            "benchmark aligned_attachment_pose.orientation_rotation_vector "
            "must be finite");
      }
    }
    transform_base_aligned_attachment_.setIdentity();
    transform_base_aligned_attachment_.block<3, 1>(0, 3) =
        Eigen::Vector3d(position[0], position[1], position[2]);
    transform_base_aligned_attachment_.block<3, 3>(0, 0) =
        lie::expRotation(Eigen::Vector3d(orientation_rotation_vector[0],
                                         orientation_rotation_vector[1],
                                         orientation_rotation_vector[2]));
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

    ActiveTrajectory next_trajectory;
    next_trajectory.message = *message;
    if (next_trajectory.message.header.stamp.isZero()) {
      next_trajectory.message.header.stamp = ros::Time::now();
    }
    next_trajectory.duration = message->points.back().time_from_start.toSec();

    if (!group_trajectories_ || !files_open_) {
      closeFiles();
      sample_index_ = 0U;
      session_started_ = ros::WallTime::now();
      hold_started_ = ros::WallTime{};
      hold_sample_time_ = -1.0;
      has_contact_manifold_reference_ = false;
      if (!openFiles(next_trajectory.message.trajectory_id)) {
        active_trajectory_ = ActiveTrajectory{};
        return;
      }
    }
    next_trajectory.valid = true;
    active_trajectory_ = std::move(next_trajectory);
    if (group_trajectories_) {
      segment_stream_ << std::fixed << std::setprecision(9)
                      << static_cast<double>(sample_index_) * record_interval_
                      << ','
                      << recording::sanitizePathToken(
                             active_trajectory_.message.trajectory_id)
                      << ',' << active_trajectory_.duration << '\n';
      segment_stream_.flush();
    }
  }

  void stateCallback(const franka_msgs::FrankaStateConstPtr &message) {
    latest_state_ = *message;
    has_state_ = true;
  }

  void contactWrenchCallback(
      const space_assembly_msgs::FtWrenchStampedConstPtr &message) {
    if (!message) {
      return;
    }
    if (message->header.frame_id != robot_profile_.tcp.frame_id) {
      ROS_WARN_STREAM_THROTTLE(
          1.0, "trajectory_tracking_recorder: ignored contact wrench in `"
                   << message->header.frame_id << "`; expected `"
                   << robot_profile_.tcp.frame_id << "`");
      return;
    }
    recording::ContactWrenchSnapshot snapshot;
    snapshot.received = true;
    snapshot.source_stamp = message->header.stamp;
    snapshot.source_frame_number = message->source_frame_number;
    snapshot.wrench = recording::wrenchRowFromWrench(message->wrench);
    snapshot.receipt_steady_seconds = steadyNowSeconds();
    contact_wrench_history_.add(snapshot);
    if (source_wrench_stream_) {
      source_wrench_stream_ << message->header.stamp.sec << ',' << message->header.stamp.nsec
          << ',' << message->source_frame_number << ',' << message->paired_tcp_pose.header.stamp.sec
          << ',' << message->paired_tcp_pose.header.stamp.nsec;
      recording::writeWrenchColumns(source_wrench_stream_, snapshot.wrench);
      source_wrench_stream_ << '\n';
    }
  }

  void contactManifoldReferenceCallback(
      const space_assembly_msgs::ContactManifoldReferenceConstPtr &message) {
    if (!message) {
      return;
    }
    if (message->active &&
        message->header.frame_id != robot_profile_.base_frame_id) {
      ROS_WARN_STREAM_THROTTLE(
          1.0, "trajectory_tracking_recorder: ignored online reference in `"
                   << message->header.frame_id << "`; expected `"
                   << robot_profile_.base_frame_id << "`");
      return;
    }
    latest_contact_manifold_reference_ = *message;
    has_contact_manifold_reference_ = true;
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
    // 离线分析时间按已写行数严格对齐；真实调度时间只用于轨迹采样。
    const double sample_time =
        static_cast<double>(sample_index_) * record_interval_;
    bool finished = elapsed >= stop_time;
    bool successful = true;
    if (follow_task_completion_) {
      const auto now = ros::WallTime::now();
      const std::string phase = has_contact_manifold_reference_
          ? latest_contact_manifold_reference_.task_phase : "";
      if (phase == "hold" && hold_sample_time_ < 0.0) {
        hold_sample_time_ = sample_time;
        hold_started_ = now;
      }
      finished = phase == "hold" && hold_sample_time_ >= 0.0 &&
          sample_time >= hold_sample_time_ + 2.0 - 1e-9 &&
          (now - hold_started_).toSec() >= 2.0;
      if (phase == "prepared") finished = true;  // collection completed safely; no capture/hold score
      if (phase == "failed" || (now - session_started_).toSec() >= 600.0) {
        finished = true;
        successful = false;
        ROS_ERROR("trajectory_tracking_recorder: task failed or 600 s recording timeout");
      }
    }
    if (finished) {
      writeSample(sample_time, follow_task_completion_ ? elapsed : stop_time, event.current_real);
      ++sample_index_;
      closeFiles();
      const bool completion_written =
          writeCompletionMarker(follow_task_completion_ ? elapsed : stop_time,
                                event.current_real, successful);
      active_trajectory_ = ActiveTrajectory{};
      ROS_INFO_STREAM("trajectory_tracking_recorder: finished "
                      << active_output_dir_);
      if (!completion_written) {
        ROS_ERROR("trajectory_tracking_recorder: failed to write completion "
                  "marker");
      }
      if (shutdown_on_completion_) {
        ROS_INFO("trajectory_tracking_recorder: recording complete; "
                 "shutting down by request");
        ros::shutdown();
      }
      return;
    }
    writeSample(sample_time, elapsed, event.current_real);
    ++sample_index_;
  }

  bool openFiles(const std::string &trajectory_id) {
    const std::string name =
        run_id_.empty() ? (trajectory_id.empty() ? "trajectory" : trajectory_id)
                        : run_id_;
    const std::string directory = output_root_ + "/" +
                                  recording::localTimestampString() + "_" +
                                  recording::sanitizePathToken(name);
    if (!recording::createDirectories(directory)) {
      ROS_ERROR_STREAM("trajectory_tracking_recorder: failed to create "
                       << directory);
      return false;
    }
    space_assembly_common::saveLoadedConfig(directory);
    source_wrench_stream_.open(directory + "/contact_wrench_sources.csv");
    if (!source_wrench_stream_) return false;
    source_wrench_stream_ << "source_sec,source_nsec,source_frame_number,pose_sec,pose_nsec,fx,fy,fz,nx,ny,nz\n" << std::setprecision(17);
    desired_stream_.open(directory + "/desired_trajectory.csv",
                         std::ios::out | std::ios::trunc);
    actual_stream_.open(directory + "/actual_trajectory.csv",
                        std::ios::out | std::ios::trunc);
    contact_wrench_stream_.open(directory + "/contact_wrench.csv",
                                std::ios::out | std::ios::trunc);
    task_event_stream_.open(directory + "/task_events.csv",
                            std::ios::out | std::ios::trunc);
    if (group_trajectories_) {
      segment_stream_.open(directory + "/trajectory_segments.csv",
                           std::ios::out | std::ios::trunc);
    }
    std::ofstream aligned_pose_stream(directory +
                                          "/aligned_attachment_pose.csv",
                                      std::ios::out | std::ios::trunc);
    std::ofstream metadata_stream(directory + "/metadata.yaml",
                                  std::ios::out | std::ios::trunc);
    if (!desired_stream_ || !actual_stream_ || !contact_wrench_stream_ ||
        !task_event_stream_ ||
        (group_trajectories_ && !segment_stream_) || !aligned_pose_stream ||
        !metadata_stream) {
      closeFiles();
      return false;
    }
    if (write_header_) {
      recording::writePoseCsvHeader(desired_stream_);
      recording::writePoseCsvHeader(actual_stream_);
      contact_wrench_stream_
          << "t,source_time,source_frame_number,valid,fx,fy,fz,nx,ny,nz\n";
      task_event_stream_
          << "t,method,registration_backend,active,generation,"
             "raw_observations,unique_observations,selected_"
             "observations,mean_projection_distance,quality_observations,"
             "inlier_observations,robust_loss_initial,robust_loss_final,"
             "median_eigenvalue_ratio,median_knn_distance,scaled_jacobian_"
             "rank,scaled_jacobian_condition,registration_compute_time,"
             "raw_dx,raw_dy,raw_dz,raw_drx,raw_dry,raw_drz,"
             "applied_dx,applied_dy,applied_dz,applied_drx,applied_dry,"
             "applied_drz,experiment_variant,registration_"
             "completed,task_phase\n";
      if (group_trajectories_) {
        segment_stream_ << "start_t,trajectory_id,planned_duration\n";
      }
      aligned_pose_stream << "frame_id,x,y,z,qx,qy,qz,qw\n";
    }
    const Eigen::Quaterniond aligned_orientation(
        transform_base_aligned_attachment_.block<3, 3>(0, 0));
    aligned_pose_stream << std::fixed << std::setprecision(9)
                        << aligned_pose_frame_id_ << ','
                        << transform_base_aligned_attachment_(0, 3) << ','
                        << transform_base_aligned_attachment_(1, 3) << ','
                        << transform_base_aligned_attachment_(2, 3) << ','
                        << aligned_orientation.x() << ','
                        << aligned_orientation.y() << ','
                        << aligned_orientation.z() << ','
                        << aligned_orientation.w() << '\n';
    metadata_stream << "trajectory_recording_schema_version: 2\n";
    metadata_stream << "base_frame_id: " << robot_profile_.base_frame_id
                    << '\n';
    metadata_stream << "run_id: " << run_id_ << '\n';
    metadata_stream << "experiment_variant: " << experiment_variant_ << '\n';
    metadata_stream << "bias_set: " << bias_set_ << '\n';
    metadata_stream << "camera_bias_scale: " << camera_bias_scale_ << '\n';
    metadata_stream << "bias_id: " << std::quoted(bias_id_) << '\n';
    metadata_stream << "tcp_frame_id: " << robot_profile_.tcp.frame_id << '\n';
    metadata_stream << "aligned_attachment_pose_frame_id: "
                    << aligned_pose_frame_id_ << '\n';
    metadata_stream << "contact_wrench_frame_id: "
                    << robot_profile_.tcp.frame_id << '\n';
    metadata_stream << "contact_wrench_topic: "
                    << contact_wrench_subscriber_.getTopic() << '\n';
    metadata_stream << "contact_manifold_reference_topic: "
                    << contact_manifold_reference_subscriber_.getTopic()
                    << '\n';
    metadata_stream << "record_interval: " << record_interval_ << '\n';
    metadata_stream << "time_axis: uniform_sample_index\n";
    metadata_stream << "group_trajectories: "
                    << (group_trajectories_ ? "true" : "false") << '\n';
    metadata_stream << "shutdown_on_completion: "
                    << (shutdown_on_completion_ ? "true" : "false") << '\n';
    metadata_stream << "recorded_files: [desired_trajectory.csv, "
                       "actual_trajectory.csv, contact_wrench.csv, "
                       "task_events.csv]\n";
    active_output_dir_ = directory;
    files_open_ = true;
    has_written_task_event_ = false;
    std_msgs::String output_directory_message;
    output_directory_message.data = active_output_dir_;
    output_directory_publisher_.publish(output_directory_message);
    ROS_INFO_STREAM("trajectory_tracking_recorder: writing " << directory);
    return true;
  }

  bool writeCompletionMarker(double planned_stop_time,
                             const ros::Time &completed_at, bool successful = true) const {
    if (active_output_dir_.empty()) {
      return false;
    }
    const std::string path =
        active_output_dir_ + "/recording_complete.yaml";
    const std::string temporary_path = path + ".tmp";
    std::ofstream stream(temporary_path, std::ios::out | std::ios::trunc);
    if (!stream) {
      return false;
    }
    stream << "schema_version: 1\n";
    stream << "status: " << (successful ? "complete" : "incomplete") << '\n';
    stream << "trajectory_id: "
           << recording::sanitizePathToken(
                  active_trajectory_.message.trajectory_id)
           << '\n';
    stream << "sample_count: " << sample_index_ << '\n';
    stream << std::fixed << std::setprecision(9)
           << "planned_stop_time: " << planned_stop_time << '\n'
           << "completed_at_ros_time: " << completed_at.toSec() << '\n';
    stream.close();
    if (!stream || std::rename(temporary_path.c_str(), path.c_str()) != 0) {
      std::remove(temporary_path.c_str());
      return false;
    }
    return true;
  }

  void closeFiles() {
    desired_stream_.close();
    actual_stream_.close();
    contact_wrench_stream_.close();
    source_wrench_stream_.close();
    task_event_stream_.close();
    segment_stream_.close();
    files_open_ = false;
  }

  void writeSample(double sample_time, double trajectory_elapsed,
                   const ros::Time &stamp) {
    const double desired_elapsed =
        std::clamp(trajectory_elapsed, 0.0, active_trajectory_.duration);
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
    Eigen::Matrix4d desired_transform = desired_sample.transform;
    if (has_contact_manifold_reference_ &&
        latest_contact_manifold_reference_.active) {
      const double reference_age = std::clamp(
          (stamp - latest_contact_manifold_reference_.header.stamp).toSec(),
          0.0, 0.1);
      desired_transform =
          transformations::transformFromPose(
              latest_contact_manifold_reference_.reference_pose) *
          lie::expTransform(
              reference_age *
              transformations::vectorFromTwist(
                  latest_contact_manifold_reference_.reference_body_twist));
    }
    const recording::PoseRow desired =
        recording::poseRowFromTransform(desired_transform, sample_time);
    const recording::PoseRow actual =
        recording::poseRowFromTransform(actual_transform, sample_time);
    const recording::PoseRow error = recording::poseError(desired, actual);

    recording::writePoseCsvRow(desired_stream_, desired);
    recording::writePoseCsvRow(actual_stream_, actual);
    writeContactWrenchSample(sample_time, ros::Time::now(), steadyNowSeconds());
    writeTaskEvent(sample_time);
    publishError(stamp, error);
  }

  void writeTaskEvent(double elapsed) {
    if (!has_contact_manifold_reference_) {
      return;
    }
    const auto &message = latest_contact_manifold_reference_;
    const bool event_changed =
        !has_written_task_event_ || message.method != last_event_method_ ||
        message.registration_backend != last_event_registration_backend_ ||
        message.active != last_event_active_ ||
        message.generation != last_event_generation_ ||
        message.raw_observation_count != last_event_raw_observations_ ||
        message.unique_observation_count != last_event_unique_observations_ ||
        message.selected_observation_count != last_event_selected_observations_ ||
        message.registration_completed != last_event_registration_completed_ ||
        message.task_phase != last_event_task_phase_;
    if (!event_changed) {
      return;
    }
    task_event_stream_ << std::fixed << std::setprecision(9) << elapsed
        << ',' << message.method << ',' << message.registration_backend << ','
        << (message.active ? 1 : 0) << ',' << message.generation << ','
        << message.raw_observation_count << ','
        << message.unique_observation_count << ','
        << message.selected_observation_count << ','
        << message.mean_projection_distance << ','
        << message.quality_observation_count << ','
        << message.inlier_observation_count << ','
        << message.robust_loss_initial << ',' << message.robust_loss_final
        << ',' << message.median_eigenvalue_ratio << ','
        << message.median_knn_distance << ',' << message.scaled_jacobian_rank
        << ',' << message.scaled_jacobian_condition << ','
        << message.registration_compute_time;
    for (const double value : message.raw_delta) {
      task_event_stream_ << ',' << value;
    }
    for (const double value : message.applied_delta) {
      task_event_stream_ << ',' << value;
    }
    task_event_stream_ << ',' << message.experiment_variant << ','
        << (message.registration_completed ? 1 : 0) << ',' << message.task_phase
        << '\n';
    task_event_stream_.flush();
    has_written_task_event_ = true;
    last_event_method_ = message.method;
    last_event_registration_backend_ = message.registration_backend;
    last_event_active_ = message.active;
    last_event_generation_ = message.generation;
    last_event_raw_observations_ = message.raw_observation_count;
    last_event_unique_observations_ = message.unique_observation_count;
    last_event_selected_observations_ = message.selected_observation_count;
    last_event_registration_completed_ = message.registration_completed;
    last_event_task_phase_ = message.task_phase;
  }

  void writeContactWrenchSample(double elapsed, const ros::Time &ros_now,
                                double steady_now_seconds) {
    const recording::ContactObservation observation =
        contact_wrench_history_.latest(nullptr, ros_now, steady_now_seconds);
    contact_wrench_stream_ << std::fixed << std::setprecision(9) << elapsed;
    if (!observation.wrench_valid) {
      contact_wrench_stream_ << ',' << recording::kNaN << ',' << recording::kNaN
                             << ",0";
      recording::writeNaNColumns(contact_wrench_stream_, 6);
      contact_wrench_stream_ << '\n';
      return;
    }
    contact_wrench_stream_ << ',' << observation.source_stamp.toSec() << ','
                           << observation.source_frame_number << ",1";
    recording::writeWrenchColumns(contact_wrench_stream_, observation.wrench);
    contact_wrench_stream_ << '\n';
  }

  static double steadyNowSeconds() {
    return std::chrono::duration<double>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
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
  std::string interface_namespace_;
  const space_assembly_common::RobotKinematicsProfile robot_profile_;
  ros::Subscriber trajectory_subscriber_;
  ros::Subscriber state_subscriber_;
  ros::Subscriber contact_wrench_subscriber_;
  ros::Subscriber contact_manifold_reference_subscriber_;
  ros::Publisher output_directory_publisher_;
  ros::Publisher error_publisher_;
  ros::Timer record_timer_;

  space_assembly_common::InterfaceNames interface_names_;
  std::string output_root_{
      "/home/developer/catkin_ws/output/trajectory_tracking"};
  std::string run_id_{"trajectory"};
  std::string experiment_variant_{"unknown"};
  std::string bias_set_;
  std::string bias_id_;
  double camera_bias_scale_{1.0};
  double record_interval_{0.01};
  double post_record_duration_{0.0};
  bool write_header_{true};
  bool group_trajectories_{false};
  bool follow_task_completion_{false};
  ros::WallTime session_started_;
  ros::WallTime hold_started_;
  double hold_sample_time_{-1.0};
  bool shutdown_on_completion_{false};
  std::string aligned_pose_frame_id_;
  Eigen::Matrix4d transform_base_aligned_attachment_ =
      Eigen::Matrix4d::Identity();

  ActiveTrajectory active_trajectory_;
  std::uint64_t sample_index_{0U};
  bool has_state_{false};
  franka_msgs::FrankaState latest_state_;
  recording::ContactWrenchHistory contact_wrench_history_;
  bool has_contact_manifold_reference_{false};
  space_assembly_msgs::ContactManifoldReference
      latest_contact_manifold_reference_;

  std::string active_output_dir_;
  bool files_open_{false};
  std::ofstream desired_stream_;
  std::ofstream actual_stream_;
  std::ofstream contact_wrench_stream_;
  std::ofstream source_wrench_stream_;
  std::ofstream task_event_stream_;
  std::ofstream segment_stream_;
  bool has_written_task_event_{false};
  std::string last_event_method_;
  std::string last_event_registration_backend_;
  bool last_event_active_{false};
  std::uint64_t last_event_generation_{0U};
  std::uint64_t last_event_raw_observations_{0U};
  std::uint64_t last_event_unique_observations_{0U};
  std::uint64_t last_event_selected_observations_{0U};
  bool last_event_registration_completed_{false};
  std::string last_event_task_phase_;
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
