#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <map>
#include <stdexcept>
#include <string>
#include <utility>

#include <franka_msgs/FrankaState.h>
#include <ros/ros.h>
#include <space_assembly_common/geometry.h>
#include <space_assembly_common/robot_config.h>
#include <space_assembly_common/ros_utils.h>
#include <space_assembly_common/trajectory.h>
#include <space_assembly_msgs/ContactState.h>
#include <space_assembly_msgs/FtWrenchStamped.h>
#include <space_assembly_msgs/ReferenceTrajectory.h>

#include "space_assembly_runtime/contact_manifold.h"
#include "space_assembly_runtime/recording.h"
#include "space_assembly_runtime/trajectory.h"

namespace {

namespace recording = space_assembly_runtime::recording;
namespace reference_trajectory = space_assembly_common::reference_trajectory;
namespace tcp_frame = space_assembly_common::tcp_frame;
namespace transformations = space_assembly_common::transformations;
namespace contact_manifold = space_assembly_runtime::contact_manifold;

constexpr const char *kRobotConfigRoot = "/space_assembly/config/robot";
constexpr const char *kExperimentConfigRoot =
    "/space_assembly/config/experiment";

struct CollectionProfileTiming {
  double entry_duration = 0.0;
  double preapproach_z = 0.0;
  double approach_duration = 0.0;
  double transfer_min_duration = 0.0;
  double transfer_max_duration = 0.0;
  double transfer_max_translation_speed = 0.0;
  double transfer_max_rotation_speed = 0.0;
  double exploration_duration = 0.0;
  double recovery_duration = 0.0;
  double settle_duration = 0.0;
  std::size_t episodes = 0U;

  double episodeDuration() const {
    return exploration_duration + recovery_duration + settle_duration;
  }
};

class ExperimentRecorder {
public:
  ExperimentRecorder(ros::NodeHandle node_handle,
                     ros::NodeHandle private_node_handle)
      : node_handle_(std::move(node_handle)),
        private_node_handle_(std::move(private_node_handle)),
        robot_profile_(loadRobotProfile(private_node_handle_)) {
    loadParameters();
    openRunDirectory();
    writeHeaders();

    ros::NodeHandle public_node_handle(interface_namespace_);
    state_subscriber_ = node_handle_.subscribe(
        "franka_states", 20, &ExperimentRecorder::stateCallback, this);
    contact_wrench_subscriber_ = public_node_handle.subscribe(
        interface_names_.contact_wrench, 50,
        &ExperimentRecorder::contactWrenchCallback, this);
    contact_state_subscriber_ = public_node_handle.subscribe(
        interface_names_.contact_state, 50,
        &ExperimentRecorder::contactStateCallback, this);
    trajectory_subscriber_ = public_node_handle.subscribe(
        interface_names_.trajectory, 1, &ExperimentRecorder::trajectoryCallback,
        this);
    writeMetadata();
    record_timer_ = node_handle_.createTimer(
        ros::Duration(record_interval_),
        &ExperimentRecorder::recordTimerCallback, this);
    ROS_INFO_STREAM(
        "experiment_recorder: output directory = " << output_directory_);
  }

  ~ExperimentRecorder() {
    if (collect_contact_manifold_ && metadata_stream_) {
      metadata_stream_ << "accepted_contact_samples: " << contact_sample_index_
                       << '\n';
      metadata_stream_.flush();
    }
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
      throw std::runtime_error(
          "experiment_recorder failed to read fixed robot.yaml: " + detail);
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
          "experiment_recorder interface_namespace is invalid: " + detail);
    }

    std::string experiment_config_root{kExperimentConfigRoot};
    private_node_handle_.param<std::string>("experiment_config_root",
                                            experiment_config_root,
                                            experiment_config_root);
    ros::NodeHandle experiment_node(experiment_config_root);
    int schema_version = 0;
    if (!experiment_node.getParam("schema_version", schema_version) ||
        schema_version != 2) {
      throw std::runtime_error("experiment_recorder requires "
                               "experiment.yaml schema_version=2");
    }
    ros::NodeHandle recorder_nh(experiment_node, "recording/experiment");

    recorder_nh.param<std::string>("output_root", output_root_, output_root_);
    recorder_nh.param<std::string>("run_id", run_id_, run_id_);
    recorder_nh.param("record_interval", record_interval_, record_interval_);
    recorder_nh.param("write_header", write_header_, write_header_);
    private_node_handle_.param("contact_manifold_collection",
                               collect_contact_manifold_, false);
    // run_id 是本次实验标识，只允许 launch 在启动时覆盖。
    private_node_handle_.param<std::string>("run_id", run_id_, run_id_);
    record_interval_ = std::max(0.001, record_interval_);
    run_id_ = recording::sanitizePathToken(run_id_);

    if (!collect_contact_manifold_) {
      return;
    }

    std::string robot_config_root{kRobotConfigRoot};
    private_node_handle_.param<std::string>(
        "robot_config_root", robot_config_root, robot_config_root);
    ros::NodeHandle robot_node(robot_config_root);
    if (!contact_manifold::loadDockingInterfaceConfig(
            robot_node, robot_profile_.tcp.frame_id, &docking_interface_,
            &detail)) {
      throw std::runtime_error("experiment_recorder: " + detail);
    }
    if (!docking_interface_.complete()) {
      throw std::runtime_error(
          "contact manifold collection requires measured "
          "robot.yaml/docking_interface/position_attachment_male");
    }
    if (!contact_manifold::loadOfflineContactManifoldConfig(
            experiment_node, docking_interface_.male_frame_id,
            &contact_manifold_config_, &detail)) {
      throw std::runtime_error("experiment_recorder: " + detail);
    }
    ros::NodeHandle contact_detector_node(experiment_node, "contact_detector");
    if (!contact_detector_node.getParam("contact_on_threshold",
                                        min_sample_force_norm_) ||
        !std::isfinite(min_sample_force_norm_) ||
        min_sample_force_norm_ <= 0.0 ||
        contact_manifold_config_.max_sample_force_norm <
            min_sample_force_norm_) {
      throw std::runtime_error(
          "contact manifold collection requires a finite contact on "
          "threshold and max sample force not below it");
    }
    Eigen::Matrix4d transform_base_aligned_attachment =
        Eigen::Matrix4d::Identity();
    if (!contact_manifold::loadAlignedAttachmentPose(
            experiment_node, robot_profile_.base_frame_id,
            robot_profile_.tcp.frame_id, &transform_base_aligned_attachment,
            &detail)) {
      throw std::runtime_error("experiment_recorder: " + detail);
    }
    transform_base_female_ = contact_manifold::deriveBaseFemaleTransform(
        transform_base_aligned_attachment,
        docking_interface_.transform_attachment_male);

    for (const std::string &profile_name :
         {"spiral_collection_debug", "spiral_collection_experiment"}) {
      ros::NodeHandle spiral_node(
          experiment_node, "trajectory/profiles/" + profile_name + "/spiral");
      double preapproach_z = 0.0;
      double transfer_min_duration = 0.0;
      double transfer_max_duration = 0.0;
      double transfer_max_translation_speed = 0.0;
      double transfer_max_rotation_speed = 0.0;
      double approach_duration = 0.0;
      double stage1_duration = 0.0;
      double stage2_duration = 0.0;
      double retract_duration = 0.0;
      double recenter_duration = 0.0;
      double settle_duration = 0.0;
      int episodes = 0;
      if (!spiral_node.getParam("preapproach_z", preapproach_z) ||
          !spiral_node.getParam("transfer_min_duration",
                                transfer_min_duration) ||
          !spiral_node.getParam("transfer_max_duration",
                                transfer_max_duration) ||
          !spiral_node.getParam("transfer_max_translation_speed",
                                transfer_max_translation_speed) ||
          !spiral_node.getParam("transfer_max_rotation_speed",
                                transfer_max_rotation_speed) ||
          !spiral_node.getParam("approach_duration", approach_duration) ||
          !spiral_node.getParam("stage1_duration", stage1_duration) ||
          !spiral_node.getParam("stage2_duration", stage2_duration) ||
          !spiral_node.getParam("retract_duration", retract_duration) ||
          !spiral_node.getParam("recenter_duration", recenter_duration) ||
          !spiral_node.getParam("settle_duration", settle_duration) ||
          !spiral_node.getParam("episodes", episodes) ||
          !std::isfinite(preapproach_z) || preapproach_z <= 0.0 ||
          !std::isfinite(transfer_min_duration) ||
          transfer_min_duration <= 0.0 ||
          !std::isfinite(transfer_max_duration) ||
          transfer_max_duration < transfer_min_duration ||
          !std::isfinite(transfer_max_translation_speed) ||
          transfer_max_translation_speed <= 0.0 ||
          !std::isfinite(transfer_max_rotation_speed) ||
          transfer_max_rotation_speed <= 0.0 ||
          !std::isfinite(approach_duration) || approach_duration <= 0.0 ||
          !std::isfinite(stage1_duration) || stage1_duration <= 0.0 ||
          !std::isfinite(stage2_duration) || stage2_duration <= 0.0 ||
          !std::isfinite(retract_duration) || retract_duration <= 0.0 ||
          !std::isfinite(recenter_duration) || recenter_duration <= 0.0 ||
          !std::isfinite(settle_duration) || settle_duration < 0.0 ||
          episodes <= 0) {
        throw std::runtime_error("contact manifold collection profile " +
                                 profile_name + " has invalid timing");
      }
      CollectionProfileTiming timing;
      timing.preapproach_z = preapproach_z;
      timing.approach_duration = approach_duration;
      timing.transfer_min_duration = transfer_min_duration;
      timing.transfer_max_duration = transfer_max_duration;
      timing.transfer_max_translation_speed =
          transfer_max_translation_speed;
      timing.transfer_max_rotation_speed = transfer_max_rotation_speed;
      timing.exploration_duration = stage1_duration + stage2_duration;
      timing.recovery_duration = retract_duration + recenter_duration;
      timing.settle_duration = settle_duration;
      timing.episodes = static_cast<std::size_t>(episodes);
      collection_profile_timings_.emplace(profile_name, timing);
    }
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
    if (collect_contact_manifold_) {
      offline_stream_.open(output_directory_ + "/offline_data.csv",
                           std::ios::out | std::ios::trunc);
    }
    metadata_stream_.open(output_directory_ + "/metadata.yaml",
                          std::ios::out | std::ios::trunc);
    if (!robot_stream_ || !metadata_stream_ ||
        (collect_contact_manifold_ && !offline_stream_)) {
      throw std::runtime_error("experiment_recorder failed to open files in " +
                               output_directory_);
    }
    robot_stream_ << std::fixed << std::setprecision(9);
    offline_stream_ << std::fixed << std::setprecision(9);
    metadata_stream_ << std::setprecision(17);
  }

  static void writeTransformYaml(std::ostream &stream, const char *name,
                                 const Eigen::Matrix4d &transform) {
    stream << name << ":\n";
    for (Eigen::Index row = 0; row < 4; ++row) {
      stream << "  - [";
      for (Eigen::Index column = 0; column < 4; ++column) {
        if (column != 0) {
          stream << ", ";
        }
        stream << transform(row, column);
      }
      stream << "]\n";
    }
  }

  void writeMetadata() {
    metadata_stream_ << "run_id: " << run_id_ << '\n';
    metadata_stream_ << "created_at: " << recording::localTimestampString()
                     << '\n';
    metadata_stream_ << "base_frame_id: " << robot_profile_.base_frame_id
                     << '\n';
    metadata_stream_ << "tcp_frame_id: " << robot_profile_.tcp.frame_id << '\n';
    metadata_stream_ << "record_interval: " << record_interval_ << '\n';
    metadata_stream_ << "time_axis: uniform_sample_index\n";
    metadata_stream_ << "mode: "
                     << (collect_contact_manifold_ ? "offline_contact_manifold"
                                                   : "experiment_timeseries")
                     << '\n';
    metadata_stream_ << "ft_source_past_ttl: "
                     << recording::kFtSourcePastTtlSeconds << '\n';
    metadata_stream_ << "ft_receipt_ttl: " << recording::kFtReceiptTtlSeconds
                     << '\n';
    metadata_stream_ << "ft_future_tolerance: "
                     << recording::kFtFutureToleranceSeconds << '\n';
    metadata_stream_ << "robot_pose_source_past_ttl: "
                     << recording::kRobotPoseSourcePastTtlSeconds << '\n';
    metadata_stream_ << "robot_pose_receipt_ttl: "
                     << recording::kRobotPoseReceiptTtlSeconds << '\n';
    metadata_stream_ << "robot_pose_future_tolerance: "
                     << recording::kRobotPoseFutureToleranceSeconds << '\n';
    metadata_stream_ << "robot_pose_contact_skew: "
                     << recording::kRobotPoseContactSkewSeconds << '\n';
    metadata_stream_ << "topics:\n";
    metadata_stream_ << "  state: " << state_subscriber_.getTopic() << '\n';
    metadata_stream_ << "  contact_wrench: "
                     << contact_wrench_subscriber_.getTopic() << '\n';
    metadata_stream_ << "  contact_state: "
                     << contact_state_subscriber_.getTopic() << '\n';
    metadata_stream_ << "  trajectory: " << trajectory_subscriber_.getTopic()
                     << '\n';
    if (collect_contact_manifold_) {
      metadata_stream_ << "offline_data: offline_data.csv\n";
      metadata_stream_ << "offline_coordinates: lambda_fm\n";
      metadata_stream_ << "offline_csv_columns: legacy_xi_alias_lambda_fm\n";
      metadata_stream_ << "offline_coordinate_convention: "
                          "taught_alignment_is_identity\n";
      metadata_stream_
          << "contact_sample_rule: valid_in_contact_and_force_norm_range\n";
      metadata_stream_ << "contact_sample_force_norm_min: "
                       << min_sample_force_norm_ << '\n';
      metadata_stream_ << "contact_sample_force_norm_max: "
                       << contact_manifold_config_.max_sample_force_norm
                       << '\n';
      metadata_stream_ << "contact_sample_window: spiral_stage1_and_stage2\n";
      metadata_stream_ << "collection_profiles:\n";
      for (const auto &entry : collection_profile_timings_) {
        metadata_stream_ << "  " << entry.first << ":\n";
        metadata_stream_ << "    episodes: " << entry.second.episodes << '\n';
        metadata_stream_ << "    entry_duration: adaptive\n";
        metadata_stream_ << "    transfer_duration_min: "
                         << entry.second.transfer_min_duration << '\n';
        metadata_stream_ << "    transfer_duration_max: "
                         << entry.second.transfer_max_duration << '\n';
        metadata_stream_ << "    approach_duration: "
                         << entry.second.approach_duration << '\n';
        metadata_stream_ << "    exploration_duration: "
                         << entry.second.exploration_duration << '\n';
        metadata_stream_ << "    recovery_duration: "
                         << entry.second.recovery_duration << '\n';
        metadata_stream_ << "    settle_duration: "
                         << entry.second.settle_duration << '\n';
      }
      metadata_stream_ << "female_frame_id: "
                       << contact_manifold_config_.female_frame_id << '\n';
      metadata_stream_ << "male_frame_id: " << docking_interface_.male_frame_id
                       << '\n';
      writeTransformYaml(metadata_stream_, "transform_base_female",
                         transform_base_female_);
      writeTransformYaml(metadata_stream_, "transform_attachment_male",
                         docking_interface_.transform_attachment_male);
      writeTransformYaml(metadata_stream_, "aligned_transform_female_male",
                         Eigen::Matrix4d::Identity());
    }
    metadata_stream_.flush();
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
    robot_stream_ << ",contact_source_time,contact_source_frame_number,contact_"
                     "source_age";
    robot_stream_
        << ",contact_fx,contact_fy,contact_fz,contact_nx,contact_ny,contact_nz";
    robot_stream_ << ",force_norm,in_contact\n";

    if (collect_contact_manifold_) {
      offline_stream_ << "index,xi_x,xi_y,xi_z,xi_rx,xi_ry,xi_rz\n";
      offline_stream_.flush();
    }
  }

  void stateCallback(const franka_msgs::FrankaStateConstPtr &message) {
    if (!message) {
      return;
    }
    recording::RobotPoseSnapshot snapshot;
    snapshot.received = true;
    snapshot.source_stamp = message->header.stamp;
    const double steady_now_seconds = steadyNowSeconds();
    snapshot.receipt_steady_seconds = steady_now_seconds;
    const Eigen::Matrix4d transform_base_ee =
        transformations::transformFromFrankaArray(message->O_T_EE);
    snapshot.transform = tcp_frame::transformBaseTcp(
        transform_base_ee, robot_profile_.tcp.transform_ee_tcp);
    robot_pose_history_.add(snapshot);
  }

  void contactWrenchCallback(
      const space_assembly_msgs::FtWrenchStampedConstPtr &message) {
    if (!message) {
      return;
    }
    const double receipt_steady_seconds = steadyNowSeconds();
    recording::ContactWrenchSnapshot snapshot;
    snapshot.received = true;
    snapshot.source_stamp = message->header.stamp;
    snapshot.source_frame_number = message->source_frame_number;
    snapshot.wrench = recording::wrenchRowFromWrench(message->wrench);
    snapshot.receipt_steady_seconds = receipt_steady_seconds;
    if (contact_wrench_history_.add(snapshot)) {
      latest_contact_state_ = space_assembly_msgs::ContactState{};
      latest_contact_state_receipt_steady_seconds_ = recording::kNaN;
      has_contact_state_ = false;
    }
  }

  void contactStateCallback(
      const space_assembly_msgs::ContactStateConstPtr &message) {
    if (!message) {
      return;
    }
    const double steady_now_seconds = steadyNowSeconds();
    if (!message->valid) {
      latest_contact_state_ = space_assembly_msgs::ContactState{};
      latest_contact_state_receipt_steady_seconds_ = recording::kNaN;
      has_contact_state_ = false;
      return;
    }
    latest_contact_state_ = *message;
    latest_contact_state_receipt_steady_seconds_ = steady_now_seconds;
    has_contact_state_ = true;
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
    const auto timing_iterator =
        collection_profile_timings_.find(active_trajectory_.trajectory_id);
    if (timing_iterator != collection_profile_timings_.end()) {
      CollectionProfileTiming &timing = timing_iterator->second;
      Eigen::Matrix4d preapproach_relative = Eigen::Matrix4d::Identity();
      preapproach_relative(2, 3) = timing.preapproach_z;
      const Eigen::Matrix4d transform_male_attachment =
          docking_interface_.transform_attachment_male.inverse();
      const Eigen::Matrix4d preapproach_transform =
          transform_base_female_ * preapproach_relative *
          transform_male_attachment;
      try {
        const double transfer_duration =
            space_assembly_runtime::adaptiveQuinticDuration(
                transformations::transformFromPose(
                    active_trajectory_.points.front().pose),
                preapproach_transform, timing.transfer_min_duration,
                timing.transfer_max_duration,
                timing.transfer_max_translation_speed,
                timing.transfer_max_rotation_speed);
        timing.entry_duration = transfer_duration + timing.approach_duration;
        ROS_INFO_STREAM("experiment_recorder: "
                        << active_trajectory_.trajectory_id
                        << " adaptive transfer duration = "
                        << transfer_duration << " s");
      } catch (const std::exception &error) {
        ROS_ERROR_STREAM("experiment_recorder: failed to resolve adaptive "
                         "transfer duration: "
                         << error.what());
        active_trajectory_valid_ = false;
        return;
      }
    }
    active_trajectory_valid_ = true;
  }

  void recordTimerCallback(const ros::TimerEvent &event) {
    const ros::Time ros_now = ros::Time::now();
    const double steady_now_seconds = steadyNowSeconds();
    // CSV 相对时间按已写行数生成，真实 ROS 时间保留在 ros_time 列。
    const double sample_time =
        static_cast<double>(sample_index_) * record_interval_;
    const recording::ContactSample sample =
        makeCurrentSample(event.current_real, ros_now, steady_now_seconds);
    writeRobotTimeseries(sample, sample_time);
    writeOfflineContactSample(sample);
    ++sample_index_;
  }

  static double steadyNowSeconds() {
    return std::chrono::duration<double>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
  }

  recording::ContactStateSnapshot latestContactStateSnapshot() const {
    if (!has_contact_state_) {
      return recording::ContactStateSnapshot{};
    }
    return contactStateSnapshot(latest_contact_state_,
                                latest_contact_state_receipt_steady_seconds_);
  }

  static recording::ContactStateSnapshot
  contactStateSnapshot(const space_assembly_msgs::ContactState &message,
                       double receipt_steady_seconds) {
    recording::ContactStateSnapshot snapshot;
    snapshot.received = true;
    snapshot.valid = message.valid;
    snapshot.source_stamp = message.header.stamp;
    snapshot.source_frame_number = message.source_frame_number;
    snapshot.receipt_steady_seconds = receipt_steady_seconds;
    snapshot.in_contact = message.in_contact;
    snapshot.force_norm = message.force_norm;
    snapshot.on_threshold = message.on_threshold;
    snapshot.off_threshold = message.off_threshold;
    return snapshot;
  }

  recording::ContactSample makeCurrentSample(const ros::Time &stamp,
                                             const ros::Time &ros_now,
                                             double steady_now_seconds) {
    recording::ContactSample sample;
    sample.stamp = stamp;
    const recording::ContactStateSnapshot state = latestContactStateSnapshot();
    const recording::ContactStateSnapshot *state_pointer =
        state.received ? &state : nullptr;
    const recording::ContactObservation observation =
        state_pointer != nullptr
            ? contact_wrench_history_.matching(*state_pointer, ros_now,
                                               steady_now_seconds)
            : contact_wrench_history_.latest(nullptr, ros_now,
                                             steady_now_seconds);
    if (observation.wrench_valid) {
      sample.contact_wrench_valid = true;
      sample.contact_source_stamp = observation.source_stamp;
      sample.contact_source_frame_number = observation.source_frame_number;
      sample.contact_source_age_seconds = observation.source_age_seconds;
      sample.wrench = observation.wrench;
      sample.force_norm = observation.force_norm;
    }
    if (observation.state_valid) {
      sample.contact_state_valid = true;
      sample.in_contact = observation.in_contact;
    }
    const recording::RobotPoseObservation pose =
        observation.wrench_valid
            ? robot_pose_history_.matching(observation.source_stamp, ros_now,
                                           steady_now_seconds)
            : robot_pose_history_.latest(ros_now, steady_now_seconds);
    if (!pose.valid) {
      return sample;
    }
    sample.transform = pose.transform;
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

  void writeRobotTimeseries(const recording::ContactSample &sample,
                            double sample_time) {
    const ros::Time stamp =
        sample.stamp.isZero() ? ros::Time::now() : sample.stamp;
    robot_stream_ << sample_time << ',' << stamp.toSec();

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

    recording::writeContactColumns(robot_stream_, sample);
    robot_stream_ << '\n';
  }

  void writeOfflineContactSample(const recording::ContactSample &sample) {
    if (!collect_contact_manifold_ || !sample.valid ||
        !sample.contact_state_valid || !sample.in_contact ||
        sample.force_norm < min_sample_force_norm_ ||
        sample.force_norm > contact_manifold_config_.max_sample_force_norm ||
        !collectionWindowActive(sample.contact_source_stamp)) {
      return;
    }
    const space_assembly_common::lie_group::Vector6d coordinates =
        contact_manifold::offlineMaleInFemaleCoordinates(
            sample.transform, transform_base_female_,
            docking_interface_.transform_attachment_male);
    offline_stream_ << contact_sample_index_;
    for (Eigen::Index index = 0; index < coordinates.size(); ++index) {
      offline_stream_ << ',' << coordinates[index];
    }
    offline_stream_ << '\n';
    offline_stream_.flush();
    ++contact_sample_index_;
  }

  bool collectionWindowActive(const ros::Time &stamp) const {
    if (!active_trajectory_valid_ || stamp.isZero()) {
      return false;
    }
    const auto timing_iterator =
        collection_profile_timings_.find(active_trajectory_.trajectory_id);
    if (timing_iterator == collection_profile_timings_.end()) {
      return false;
    }
    const CollectionProfileTiming &timing = timing_iterator->second;
    constexpr double kTimeTolerance = 1.0e-6;
    const double elapsed = (stamp - active_trajectory_.header.stamp).toSec();
    if (!std::isfinite(elapsed) ||
        elapsed < timing.entry_duration - kTimeTolerance) {
      return false;
    }
    const double episode_time = timing.episodeDuration();
    const double collection_elapsed =
        std::max(0.0, elapsed - timing.entry_duration);
    const std::size_t episode =
        static_cast<std::size_t>(std::floor(collection_elapsed / episode_time));
    if (episode >= timing.episodes) {
      return false;
    }
    const double elapsed_in_episode =
        collection_elapsed - static_cast<double>(episode) * episode_time;
    return elapsed_in_episode <= timing.exploration_duration + kTimeTolerance;
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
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
  bool collect_contact_manifold_{false};
  double min_sample_force_norm_{0.0};
  std::map<std::string, CollectionProfileTiming> collection_profile_timings_;
  std::uint64_t sample_index_{0U};
  std::uint64_t contact_sample_index_{0U};

  std::ofstream robot_stream_;
  std::ofstream offline_stream_;
  std::ofstream metadata_stream_;

  contact_manifold::DockingInterfaceConfig docking_interface_;
  contact_manifold::OfflineContactManifoldConfig contact_manifold_config_;
  Eigen::Matrix4d transform_base_female_ = Eigen::Matrix4d::Identity();

  bool has_contact_state_{false};
  space_assembly_msgs::ContactState latest_contact_state_;
  double latest_contact_state_receipt_steady_seconds_{recording::kNaN};
  recording::ContactWrenchHistory contact_wrench_history_;
  recording::RobotPoseHistory robot_pose_history_;
  bool active_trajectory_valid_{false};
  space_assembly_msgs::ReferenceTrajectory active_trajectory_;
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
