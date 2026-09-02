#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <map>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <Eigen/StdVector>
#include <franka_msgs/FrankaState.h>
#include <ros/ros.h>
#include <space_assembly_common/geometry.h>
#include <space_assembly_common/robot_config.h>
#include <space_assembly_common/ros_utils.h>
#include <space_assembly_common/trajectory.h>
#include <space_assembly_msgs/ContactState.h>
#include <space_assembly_msgs/FtWrenchStamped.h>
#include <space_assembly_msgs/ReferenceTrajectory.h>
#include <std_msgs/Empty.h>

#include "space_assembly_runtime/contact_manifold.h"
#include "space_assembly_runtime/recording.h"
#include "space_assembly_runtime/trajectory.h"

namespace {

namespace recording = space_assembly_runtime::recording;
namespace reference_trajectory = space_assembly_common::reference_trajectory;
namespace tcp_frame = space_assembly_common::tcp_frame;
namespace transformations = space_assembly_common::transformations;
namespace contact_manifold = space_assembly_runtime::contact_manifold;
namespace lie = space_assembly_common::lie_group;

constexpr const char *kRobotConfigRoot = "/space_assembly/config/robot";
constexpr const char *kExperimentConfigRoot =
    "/space_assembly/config/experiment";
constexpr std::size_t kPendingContactJoinCapacity = 256U;
constexpr double kPendingContactJoinTimeoutSeconds = 0.250;
constexpr std::size_t kOfflineFlushBatchSize = 100U;
constexpr double kOfflineFlushIntervalSeconds = 1.0;

using ContactIdentity = std::tuple<std::uint32_t, std::uint32_t, std::uint64_t>;

struct PendingContactWrench {
  recording::ContactSample sample;
  double receipt_steady_seconds = recording::kNaN;
};

struct PendingContactState {
  space_assembly_msgs::ContactState state;
  double receipt_steady_seconds = recording::kNaN;
};

struct CollectionProfileTiming {
  bool axial_contact_support = false;
  bool entry_each_episode = false;
  double entry_duration = 0.0;
  double preapproach_z = 0.0;
  double sample_start_z = 0.0;
  double approach_duration = 0.0;
  double transfer_min_duration = 0.0;
  double transfer_max_duration = 0.0;
  double transfer_max_translation_speed = 0.0;
  double transfer_max_rotation_speed = 0.0;
  double contact_establish_duration = 0.0;
  double exploration_duration = 0.0;
  double stage1_duration = 0.0;
  double stage1_z = 0.0;
  double stage1_radius = 0.0;
  Eigen::Vector3d stage1_rotation_amplitude = Eigen::Vector3d::Zero();
  double stage2_duration = 0.0;
  double stage2_z = 0.0;
  double stage2_radius = 0.0;
  Eigen::Vector3d stage2_rotation_amplitude = Eigen::Vector3d::Zero();
  double spiral_frequency = 0.0;
  Eigen::Vector3d rotation_frequency = Eigen::Vector3d::Zero();
  double recovery_duration = 0.0;
  double settle_duration = 0.0;
  std::size_t episodes = 0U;
  std::string episode_sampling = "legacy_random";
  bool random_phase = false;
  std::uint64_t episode_seed = 0U;
  double amplitude_jitter_ratio = 0.0;
  double center_jitter_ratio = 0.0;
  std::string episode_bias_set;
  std::vector<std::string> episode_bias_ids;
  std::vector<Eigen::Matrix4d, Eigen::aligned_allocator<Eigen::Matrix4d>>
      episode_center_transforms;
  std::vector<lie::Vector6d, Eigen::aligned_allocator<lie::Vector6d>>
      episode_bias_coordinates;
  space_assembly_runtime::SpiralEpisodeParameterVector episode_parameters;

  double episodeDuration() const {
    return contact_establish_duration + exploration_duration +
           recovery_duration + settle_duration;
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
    controller_cancel_publisher_ =
        public_node_handle.advertise<std_msgs::Empty>(
            interface_names_.controller_cancel, 1, false);
    writeMetadata();
    record_timer_ = node_handle_.createTimer(
        ros::Duration(record_interval_),
        &ExperimentRecorder::recordTimerCallback, this);
    ROS_INFO_STREAM(
        "experiment_recorder: output directory = " << output_directory_);
  }

  ~ExperimentRecorder() {
    flushOfflineSamples(steadyNowSeconds(), true);
    if (collect_contact_manifold_ && metadata_stream_) {
      metadata_stream_ << "accepted_contact_samples: "
                       << contact_sample_counter_.acceptedCount() << '\n';
      metadata_stream_ << "duplicate_source_samples_rejected: "
                       << contact_sample_counter_.duplicateCount() << '\n';
      metadata_stream_ << "duplicate_robot_pose_samples_rejected: "
                       << contact_sample_counter_.duplicateRobotPoseCount()
                       << '\n';
      metadata_stream_ << "expired_contact_wrench_joins: "
                       << expired_contact_wrench_joins_ << '\n';
      metadata_stream_ << "expired_contact_state_joins: "
                       << expired_contact_state_joins_ << '\n';
      metadata_stream_ << "pending_contact_join_evictions: "
                       << pending_contact_join_evictions_ << '\n';
      metadata_stream_ << "duplicate_pending_contact_messages: "
                       << duplicate_pending_contact_messages_ << '\n';
      metadata_stream_ << "pending_contact_wrenches_at_shutdown: "
                       << pending_contact_wrenches_.size() << '\n';
      metadata_stream_ << "pending_contact_states_at_shutdown: "
                       << pending_contact_states_.size() << '\n';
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
    contact_sample_counter_ = recording::UniqueContactSampleCounter(
        contact_manifold_config_.max_contact_samples);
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
         {"spiral_collection_debug", "spiral_collection_experiment",
          "spiral_collection_multicenter"}) {
      ros::NodeHandle spiral_node(
          experiment_node, "trajectory/profiles/" + profile_name + "/spiral");
      ros::NodeHandle stage1_node(spiral_node, "stage1");
      ros::NodeHandle stage2_node(spiral_node, "stage2");
      double preapproach_z = 0.0;
      double sample_start_z = 0.0;
      double transfer_min_duration = 0.0;
      double transfer_max_duration = 0.0;
      double transfer_max_translation_speed = 0.0;
      double transfer_max_rotation_speed = 0.0;
      double approach_duration = 0.0;
      double contact_establish_duration = 0.0;
      double exploration_duration = 0.0;
      double stage1_duration = 0.0;
      double stage1_z = 0.0;
      double stage1_radius = 0.0;
      double stage2_duration = 0.0;
      double stage2_z = 0.0;
      double stage2_radius = 0.0;
      double spiral_frequency = 0.0;
      double retract_duration = 0.0;
      double recenter_duration = 0.0;
      double settle_duration = 0.0;
      double spiral_phase = 0.0;
      double episode_phase_step = 0.0;
      double amplitude_jitter_ratio = 0.0;
      double center_jitter_ratio = 0.0;
      std::string episode_sampling = "legacy_random";
      std::string episode_bias_set;
      std::vector<std::string> episode_bias_ids;
      bool random_phase = false;
      bool axial_contact_support = false;
      bool entry_each_episode = false;
      int episode_seed = 0;
      int episodes = 0;
      std::vector<double> stage1_rotation_amplitude;
      std::vector<double> stage2_rotation_amplitude;
      std::vector<double> rotation_frequency;
      std::vector<double> rotation_phase{0.0, 0.0, 0.0};
      if (!spiral_node.getParam("axial_contact_support",
                                axial_contact_support) ||
          !spiral_node.getParam("preapproach_z", preapproach_z) ||
          !spiral_node.getParam("sample_start_z", sample_start_z) ||
          !spiral_node.getParam("transfer_min_duration",
                                transfer_min_duration) ||
          !spiral_node.getParam("transfer_max_duration",
                                transfer_max_duration) ||
          !spiral_node.getParam("transfer_max_translation_speed",
                                transfer_max_translation_speed) ||
          !spiral_node.getParam("transfer_max_rotation_speed",
                                transfer_max_rotation_speed) ||
          !spiral_node.getParam("approach_duration", approach_duration) ||
          !spiral_node.getParam("contact_establish_duration",
                                contact_establish_duration) ||
          !spiral_node.getParam("exploration_duration", exploration_duration) ||
          !stage1_node.getParam("duration", stage1_duration) ||
          !stage1_node.getParam("z", stage1_z) ||
          !stage1_node.getParam("radius", stage1_radius) ||
          !stage1_node.getParam("rotation_amplitude",
                                stage1_rotation_amplitude) ||
          !stage2_node.getParam("duration", stage2_duration) ||
          !stage2_node.getParam("z", stage2_z) ||
          !stage2_node.getParam("radius", stage2_radius) ||
          !stage2_node.getParam("rotation_amplitude",
                                stage2_rotation_amplitude) ||
          !spiral_node.getParam("spiral_frequency", spiral_frequency) ||
          !spiral_node.getParam("rotation_frequency", rotation_frequency) ||
          !spiral_node.getParam("retract_duration", retract_duration) ||
          !spiral_node.getParam("recenter_duration", recenter_duration) ||
          !spiral_node.getParam("settle_duration", settle_duration) ||
          !spiral_node.getParam("episode_phase_step", episode_phase_step) ||
          !spiral_node.getParam("amplitude_jitter_ratio",
                                amplitude_jitter_ratio) ||
          !spiral_node.getParam("center_jitter_ratio", center_jitter_ratio) ||
          !spiral_node.getParam("random_phase", random_phase) ||
          !spiral_node.getParam("episode_seed", episode_seed) ||
          !spiral_node.getParam("episodes", episodes) ||
          !std::isfinite(preapproach_z) || preapproach_z <= 0.0 ||
          !std::isfinite(sample_start_z) || preapproach_z < sample_start_z ||
          !std::isfinite(transfer_min_duration) ||
          transfer_min_duration <= 0.0 ||
          !std::isfinite(transfer_max_duration) ||
          transfer_max_duration < transfer_min_duration ||
          !std::isfinite(transfer_max_translation_speed) ||
          transfer_max_translation_speed <= 0.0 ||
          !std::isfinite(transfer_max_rotation_speed) ||
          transfer_max_rotation_speed <= 0.0 ||
          !std::isfinite(approach_duration) || approach_duration <= 0.0 ||
          !std::isfinite(contact_establish_duration) ||
          contact_establish_duration <= 0.0 ||
          !std::isfinite(exploration_duration) || exploration_duration <= 0.0 ||
          !std::isfinite(stage1_duration) || stage1_duration <= 0.0 ||
          !std::isfinite(stage2_duration) || stage2_duration <= 0.0 ||
          std::abs(stage1_duration + stage2_duration - exploration_duration) >
              1.0e-9 ||
          !std::isfinite(stage1_z) || !std::isfinite(stage2_z) ||
          sample_start_z < stage1_z || stage1_z < stage2_z ||
          !std::isfinite(stage1_radius) || stage1_radius < 0.0 ||
          !std::isfinite(stage2_radius) || stage2_radius < 0.0 ||
          !std::isfinite(spiral_frequency) ||
          stage1_rotation_amplitude.size() != 3U ||
          stage2_rotation_amplitude.size() != 3U ||
          rotation_frequency.size() != 3U || !std::isfinite(retract_duration) ||
          retract_duration <= 0.0 || !std::isfinite(recenter_duration) ||
          recenter_duration <= 0.0 || !std::isfinite(settle_duration) ||
          settle_duration < 0.0 || !std::isfinite(episode_phase_step) ||
          !std::isfinite(amplitude_jitter_ratio) ||
          amplitude_jitter_ratio < 0.0 || amplitude_jitter_ratio >= 1.0 ||
          !std::isfinite(center_jitter_ratio) || center_jitter_ratio < 0.0 ||
          center_jitter_ratio >= 1.0 || episode_seed < 0 || episodes <= 0) {
        throw std::runtime_error("contact manifold collection profile " +
                                 profile_name + " has invalid timing");
      }
      const auto finiteVector = [](const std::vector<double> &values) {
        return std::all_of(values.begin(), values.end(),
                           [](double value) { return std::isfinite(value); });
      };
      spiral_node.param("spiral_phase", spiral_phase, spiral_phase);
      spiral_node.param("rotation_phase", rotation_phase, rotation_phase);
      spiral_node.param("episode_sampling", episode_sampling, episode_sampling);
      spiral_node.param("entry_each_episode", entry_each_episode,
                        entry_each_episode);
      const bool has_episode_bias_set =
          spiral_node.getParam("episode_bias_set", episode_bias_set);
      const bool has_episode_bias_ids =
          spiral_node.getParam("episode_bias_ids", episode_bias_ids);
      if (has_episode_bias_set != has_episode_bias_ids ||
          (has_episode_bias_set &&
           (episode_bias_set.empty() ||
            episode_bias_ids.size() != static_cast<std::size_t>(episodes) ||
            !entry_each_episode))) {
        throw std::runtime_error(
            "contact manifold collection profile " + profile_name +
            " has an invalid center-bias schedule; multi-center collection "
            "requires one bias id per episode and entry_each_episode=true");
      }
      const auto episode_sampling_mode =
          space_assembly_runtime::spiralEpisodeSamplingModeFromString(
              episode_sampling);
      if (!std::isfinite(spiral_phase) || rotation_phase.size() != 3U ||
          !finiteVector(stage1_rotation_amplitude) ||
          !finiteVector(stage2_rotation_amplitude) ||
          !finiteVector(rotation_frequency) || !finiteVector(rotation_phase)) {
        throw std::runtime_error("contact manifold collection profile " +
                                 profile_name +
                                 " has invalid phase parameters");
      }
      CollectionProfileTiming timing;
      timing.axial_contact_support = axial_contact_support;
      timing.entry_each_episode = entry_each_episode;
      timing.preapproach_z = preapproach_z;
      timing.sample_start_z = sample_start_z;
      timing.approach_duration = approach_duration;
      timing.transfer_min_duration = transfer_min_duration;
      timing.transfer_max_duration = transfer_max_duration;
      timing.transfer_max_translation_speed = transfer_max_translation_speed;
      timing.transfer_max_rotation_speed = transfer_max_rotation_speed;
      timing.contact_establish_duration = contact_establish_duration;
      timing.exploration_duration = exploration_duration;
      timing.stage1_duration = stage1_duration;
      timing.stage1_z = stage1_z;
      timing.stage1_radius = stage1_radius;
      timing.stage1_rotation_amplitude = Eigen::Vector3d(
          stage1_rotation_amplitude[0], stage1_rotation_amplitude[1],
          stage1_rotation_amplitude[2]);
      timing.stage2_duration = stage2_duration;
      timing.stage2_z = stage2_z;
      timing.stage2_radius = stage2_radius;
      timing.stage2_rotation_amplitude = Eigen::Vector3d(
          stage2_rotation_amplitude[0], stage2_rotation_amplitude[1],
          stage2_rotation_amplitude[2]);
      timing.spiral_frequency = spiral_frequency;
      timing.rotation_frequency = Eigen::Vector3d(
          rotation_frequency[0], rotation_frequency[1], rotation_frequency[2]);
      timing.recovery_duration = retract_duration + recenter_duration;
      timing.settle_duration = settle_duration;
      timing.episodes = static_cast<std::size_t>(episodes);
      timing.episode_sampling =
          space_assembly_runtime::spiralEpisodeSamplingModeName(
              episode_sampling_mode);
      timing.random_phase = random_phase;
      timing.episode_seed = static_cast<std::uint64_t>(episode_seed);
      timing.amplitude_jitter_ratio = amplitude_jitter_ratio;
      timing.center_jitter_ratio = center_jitter_ratio;
      timing.episode_bias_set = episode_bias_set;
      timing.episode_bias_ids = episode_bias_ids;
      for (const std::string &episode_bias_id : episode_bias_ids) {
        std::string resolved_bias_set;
        std::string resolved_bias_id;
        Eigen::Matrix4d transform_target_bias = Eigen::Matrix4d::Identity();
        std::string bias_detail;
        if (!contact_manifold::loadBenchmarkTargetBiasTransform(
                experiment_node, robot_profile_.base_frame_id,
                transform_base_aligned_attachment, transform_base_female_,
                episode_bias_set, episode_bias_id, &resolved_bias_set,
                &resolved_bias_id, &transform_target_bias, &bias_detail)) {
          throw std::runtime_error("contact manifold collection profile " +
                                   profile_name + ": " + bias_detail);
        }
        timing.episode_center_transforms.push_back(transform_base_female_ *
                                                   transform_target_bias);
        lie::Vector6d bias_coordinates =
            lie::logTransform(transform_target_bias);
        // 配置中的translation_target是齐次变换的直接平移；SE(3) log的
        // 平移分量会与旋转耦合，不能用于元数据复述该配置。
        bias_coordinates.head<3>() = transform_target_bias.block<3, 1>(0, 3);
        timing.episode_bias_coordinates.push_back(bias_coordinates);
      }
      space_assembly_runtime::SpiralEpisodeRandomization randomization;
      randomization.episodes = timing.episodes;
      randomization.schedule_size = timing.episodes;
      randomization.sampling_mode = episode_sampling_mode;
      randomization.random_phase = random_phase;
      randomization.seed = timing.episode_seed;
      randomization.amplitude_jitter_ratio = amplitude_jitter_ratio;
      randomization.center_jitter_ratio = center_jitter_ratio;
      randomization.radius = std::max(stage1_radius, stage2_radius);
      randomization.spiral_phase = spiral_phase;
      randomization.episode_phase_step = episode_phase_step;
      randomization.rotation_phase = Eigen::Vector3d(
          rotation_phase[0], rotation_phase[1], rotation_phase[2]);
      timing.episode_parameters =
          space_assembly_runtime::generateSpiralEpisodeParameters(
              randomization);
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
      offline_sample_metadata_stream_.open(output_directory_ +
                                               "/offline_sample_metadata.csv",
                                           std::ios::out | std::ios::trunc);
    }
    metadata_stream_.open(output_directory_ + "/metadata.yaml",
                          std::ios::out | std::ios::trunc);
    if (!robot_stream_ || !metadata_stream_ ||
        (collect_contact_manifold_ &&
         (!offline_stream_ || !offline_sample_metadata_stream_))) {
      throw std::runtime_error("experiment_recorder failed to open files in " +
                               output_directory_);
    }
    robot_stream_ << std::fixed << std::setprecision(9);
    offline_stream_ << std::fixed << std::setprecision(9);
    offline_sample_metadata_stream_ << std::fixed << std::setprecision(9);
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
    metadata_stream_ << "  controller_cancel: "
                     << controller_cancel_publisher_.getTopic() << '\n';
    if (collect_contact_manifold_) {
      metadata_stream_ << "offline_data: offline_data.csv\n";
      metadata_stream_
          << "offline_sample_metadata: offline_sample_metadata.csv\n";
      metadata_stream_ << "offline_coordinates: lambda_fm\n";
      metadata_stream_ << "offline_csv_columns: legacy_xi_alias_lambda_fm\n";
      metadata_stream_ << "offline_coordinate_convention: "
                          "taught_alignment_is_identity\n";
      metadata_stream_
          << "contact_sample_rule: event_joined_contact_source_and_exact_"
             "paired_robot_pose_valid_in_contact_and_force_norm_range\n";
      metadata_stream_ << "contact_sample_trigger: contact_wrench_and_contact_"
                          "state_identity_join\n";
      metadata_stream_ << "pending_contact_join_capacity: "
                       << kPendingContactJoinCapacity << '\n';
      metadata_stream_ << "pending_contact_join_timeout: "
                       << kPendingContactJoinTimeoutSeconds << '\n';
      metadata_stream_ << "max_contact_samples: "
                       << contact_manifold_config_.max_contact_samples << '\n';
      metadata_stream_ << "contact_sample_force_norm_min: "
                       << contact_manifold_config_.min_sample_force_norm
                       << '\n';
      metadata_stream_ << "contact_sample_force_norm_max: "
                       << contact_manifold_config_.max_sample_force_norm
                       << '\n';
      metadata_stream_
          << "contact_sample_force_norm_source: "
             "contact_state_from_high_bandwidth_detection_wrench\n";
      metadata_stream_
          << "contact_sample_window: two_stage_spiral_after_contact_"
             "establishment\n";
      metadata_stream_ << "collection_profiles:\n";
      for (const auto &entry : collection_profile_timings_) {
        metadata_stream_ << "  " << entry.first << ":\n";
        metadata_stream_ << "    axial_contact_support: "
                         << (entry.second.axial_contact_support ? "true"
                                                                : "false")
                         << '\n';
        metadata_stream_ << "    entry_each_episode: "
                         << (entry.second.entry_each_episode ? "true" : "false")
                         << '\n';
        metadata_stream_ << "    episodes: " << entry.second.episodes << '\n';
        metadata_stream_ << "    episode_sampling: "
                         << entry.second.episode_sampling << '\n';
        metadata_stream_ << "    random_phase: "
                         << (entry.second.random_phase ? "true" : "false")
                         << '\n';
        metadata_stream_ << "    episode_seed: " << entry.second.episode_seed
                         << '\n';
        metadata_stream_ << "    amplitude_jitter_ratio: "
                         << entry.second.amplitude_jitter_ratio << '\n';
        metadata_stream_ << "    center_jitter_ratio: "
                         << entry.second.center_jitter_ratio << '\n';
        if (!entry.second.episode_bias_ids.empty()) {
          metadata_stream_ << "    episode_bias_set: "
                           << entry.second.episode_bias_set << '\n';
          metadata_stream_ << "    episode_center_biases:\n";
          for (std::size_t index = 0U;
               index < entry.second.episode_bias_ids.size(); ++index) {
            const lie::Vector6d &bias =
                entry.second.episode_bias_coordinates.at(index);
            metadata_stream_ << "      - episode_index: " << index << '\n';
            metadata_stream_ << "        bias_id: "
                             << entry.second.episode_bias_ids.at(index) << '\n';
            metadata_stream_ << "        translation_target_m: [" << bias.x()
                             << ", " << bias.y() << ", " << bias.z() << "]\n";
            metadata_stream_ << "        rotation_vector_target_rad: ["
                             << bias[3] << ", " << bias[4] << ", " << bias[5]
                             << "]\n";
          }
        }
        metadata_stream_ << "    entry_duration: adaptive\n";
        metadata_stream_ << "    transfer_duration_min: "
                         << entry.second.transfer_min_duration << '\n';
        metadata_stream_ << "    transfer_duration_max: "
                         << entry.second.transfer_max_duration << '\n';
        metadata_stream_ << "    approach_duration: "
                         << entry.second.approach_duration << '\n';
        metadata_stream_ << "    sample_start_z: "
                         << entry.second.sample_start_z << '\n';
        metadata_stream_ << "    exploration_duration: "
                         << entry.second.exploration_duration << '\n';
        metadata_stream_ << "    stage1:\n";
        metadata_stream_ << "      duration: " << entry.second.stage1_duration
                         << '\n';
        metadata_stream_ << "      z: " << entry.second.stage1_z << '\n';
        metadata_stream_ << "      radius: " << entry.second.stage1_radius
                         << '\n';
        metadata_stream_ << "      rotation_amplitude: ["
                         << entry.second.stage1_rotation_amplitude.x() << ", "
                         << entry.second.stage1_rotation_amplitude.y() << ", "
                         << entry.second.stage1_rotation_amplitude.z() << "]\n";
        metadata_stream_ << "    stage2:\n";
        metadata_stream_ << "      duration: " << entry.second.stage2_duration
                         << '\n';
        metadata_stream_ << "      z: " << entry.second.stage2_z << '\n';
        metadata_stream_ << "      radius: " << entry.second.stage2_radius
                         << '\n';
        metadata_stream_ << "      rotation_amplitude: ["
                         << entry.second.stage2_rotation_amplitude.x() << ", "
                         << entry.second.stage2_rotation_amplitude.y() << ", "
                         << entry.second.stage2_rotation_amplitude.z() << "]\n";
        metadata_stream_ << "    spiral_frequency: "
                         << entry.second.spiral_frequency << '\n';
        metadata_stream_ << "    rotation_frequency: ["
                         << entry.second.rotation_frequency.x() << ", "
                         << entry.second.rotation_frequency.y() << ", "
                         << entry.second.rotation_frequency.z() << "]\n";
        metadata_stream_ << "    contact_establish_duration: "
                         << entry.second.contact_establish_duration << '\n';
        metadata_stream_ << "    recovery_duration: "
                         << entry.second.recovery_duration << '\n';
        metadata_stream_ << "    settle_duration: "
                         << entry.second.settle_duration << '\n';
        metadata_stream_ << "    episode_parameters:\n";
        for (const auto &parameters : entry.second.episode_parameters) {
          metadata_stream_ << "      - spiral_phase: "
                           << parameters.spiral_phase << '\n';
          metadata_stream_ << "        rotation_phase: ["
                           << parameters.rotation_phase.x() << ", "
                           << parameters.rotation_phase.y() << ", "
                           << parameters.rotation_phase.z() << "]\n";
          metadata_stream_ << "        radius_scale: "
                           << parameters.radius_scale << '\n';
          metadata_stream_ << "        rotation_scale: ["
                           << parameters.rotation_scale.x() << ", "
                           << parameters.rotation_scale.y() << ", "
                           << parameters.rotation_scale.z() << "]\n";
          metadata_stream_ << "        center_offset_xy: ["
                           << parameters.center_offset_xy.x() << ", "
                           << parameters.center_offset_xy.y() << "]\n";
        }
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
    robot_stream_ << ",force_norm,detection_force_norm,in_contact,robot_pose_"
                     "source_time,robot_pose_contact_skew\n";

    if (collect_contact_manifold_) {
      offline_stream_ << "index,xi_x,xi_y,xi_z,xi_rx,xi_ry,xi_rz\n";
      offline_sample_metadata_stream_
          << "index,profile,episode_index,bias_set,bias_id,contact_source_"
             "time,contact_source_frame_number,detection_force_norm,"
             "elapsed_in_episode\n";
      offline_stream_.flush();
      offline_sample_metadata_stream_.flush();
      last_offline_flush_steady_seconds_ = steadyNowSeconds();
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
    const recording::ContactSample event_sample =
        contactSampleFromMessage(*message, receipt_steady_seconds);
    if (event_sample.valid) {
      snapshot.paired_pose_received = true;
      snapshot.paired_pose_source_stamp = event_sample.robot_pose_source_stamp;
      snapshot.paired_pose = event_sample.transform;
    }
    if (contact_wrench_history_.add(snapshot)) {
      latest_contact_state_ = space_assembly_msgs::ContactState{};
      latest_contact_state_receipt_steady_seconds_ = recording::kNaN;
      has_contact_state_ = false;
    }
    if (collect_contact_manifold_) {
      enqueueContactWrench(event_sample, receipt_steady_seconds);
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
    } else {
      latest_contact_state_ = *message;
      latest_contact_state_receipt_steady_seconds_ = steady_now_seconds;
      has_contact_state_ = true;
    }
    if (collect_contact_manifold_ && message->valid) {
      enqueueContactState(*message, steady_now_seconds);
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
    if (active_trajectory_.sequence_size > 0U &&
        active_trajectory_.sequence_index >= active_trajectory_.sequence_size) {
      ROS_ERROR("experiment_recorder: invalid trajectory sequence metadata");
      active_trajectory_valid_ = false;
      return;
    }
    const auto timing_iterator =
        collection_profile_timings_.find(active_trajectory_.trajectory_id);
    if (timing_iterator != collection_profile_timings_.end()) {
      CollectionProfileTiming &timing = timing_iterator->second;
      if (active_trajectory_.sequence_size > 0U &&
          active_trajectory_.sequence_index > 0U &&
          !timing.entry_each_episode) {
        timing.entry_duration = 0.0;
        ROS_INFO_STREAM("experiment_recorder: "
                        << active_trajectory_.trajectory_id << " episode "
                        << (active_trajectory_.sequence_index + 1U) << "/"
                        << active_trajectory_.sequence_size
                        << " continues from the settled sample-start pose");
        active_trajectory_valid_ = true;
        return;
      }
      Eigen::Matrix4d preapproach_relative = Eigen::Matrix4d::Identity();
      preapproach_relative(2, 3) = timing.preapproach_z;
      const Eigen::Matrix4d transform_male_attachment =
          docking_interface_.transform_attachment_male.inverse();
      Eigen::Matrix4d transform_base_episode_center = transform_base_female_;
      if (!timing.episode_center_transforms.empty()) {
        const std::size_t global_episode =
            active_trajectory_.sequence_size > 0U
                ? static_cast<std::size_t>(active_trajectory_.sequence_index)
                : 0U;
        if (global_episode >= timing.episode_center_transforms.size()) {
          ROS_ERROR("experiment_recorder: trajectory episode exceeds the "
                    "configured center-bias schedule");
          active_trajectory_valid_ = false;
          return;
        }
        transform_base_episode_center =
            timing.episode_center_transforms.at(global_episode);
      }
      const Eigen::Matrix4d preapproach_transform =
          transform_base_episode_center * preapproach_relative *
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
                        << " adaptive transfer duration = " << transfer_duration
                        << " s");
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
    cleanupPendingContactJoins(steady_now_seconds);
    flushOfflineSamples(steady_now_seconds, false);
    maybeCancelCompletedCollection(ros_now);
    ++sample_index_;
  }

  static double steadyNowSeconds() {
    return std::chrono::duration<double>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
  }

  static ContactIdentity contactIdentity(const ros::Time &source_stamp,
                                         std::uint64_t source_frame_number) {
    return std::make_tuple(source_stamp.sec, source_stamp.nsec,
                           source_frame_number);
  }

  recording::ContactSample
  contactSampleFromMessage(const space_assembly_msgs::FtWrenchStamped &message,
                           double receipt_steady_seconds) const {
    recording::ContactSample sample;
    sample.stamp = message.header.stamp;
    sample.contact_source_stamp = message.header.stamp;
    sample.contact_source_frame_number = message.source_frame_number;
    sample.contact_source_age_seconds =
        (ros::Time::now() - message.header.stamp).toSec();
    sample.wrench = recording::wrenchRowFromWrench(message.wrench);
    sample.force_norm = recording::forceNorm(sample.wrench);
    sample.contact_wrench_valid =
        !message.header.stamp.isZero() && std::isfinite(sample.force_norm);

    const auto &paired_pose = message.paired_tcp_pose;
    const auto &pose = paired_pose.pose;
    const double quaternion_norm_squared =
        pose.orientation.x * pose.orientation.x +
        pose.orientation.y * pose.orientation.y +
        pose.orientation.z * pose.orientation.z +
        pose.orientation.w * pose.orientation.w;
    const bool finite_pose = std::isfinite(pose.position.x) &&
                             std::isfinite(pose.position.y) &&
                             std::isfinite(pose.position.z) &&
                             std::isfinite(quaternion_norm_squared) &&
                             quaternion_norm_squared > 1.0e-18;
    if (!sample.contact_wrench_valid || paired_pose.header.stamp.isZero() ||
        paired_pose.header.frame_id != robot_profile_.base_frame_id ||
        !finite_pose || !std::isfinite(receipt_steady_seconds)) {
      ROS_WARN_STREAM_THROTTLE(
          1.0, "experiment_recorder: contact wrench lacks an exact paired `"
                   << robot_profile_.base_frame_id << " -> "
                   << robot_profile_.tcp.frame_id
                   << "` pose; offline sample rejected");
      return sample;
    }

    sample.transform = transformations::transformFromPose(pose);
    sample.robot_pose_source_stamp = paired_pose.header.stamp;
    sample.robot_pose_contact_skew_seconds =
        std::abs((paired_pose.header.stamp - message.header.stamp).toSec());
    sample.valid = sample.transform.allFinite() &&
                   std::isfinite(sample.robot_pose_contact_skew_seconds) &&
                   sample.robot_pose_contact_skew_seconds <=
                       recording::kRobotPoseContactSkewSeconds;
    return sample;
  }

  void enqueueContactWrench(const recording::ContactSample &sample,
                            double receipt_steady_seconds) {
    if (sample.contact_source_stamp.isZero()) {
      return;
    }
    cleanupPendingContactJoins(receipt_steady_seconds);
    const ContactIdentity identity = contactIdentity(
        sample.contact_source_stamp, sample.contact_source_frame_number);
    const auto result = pending_contact_wrenches_.emplace(
        identity, PendingContactWrench{sample, receipt_steady_seconds});
    if (!result.second) {
      ++duplicate_pending_contact_messages_;
      return;
    }
    tryWriteJoinedContactSample(identity);
    enforcePendingContactJoinCapacity();
  }

  void enqueueContactState(const space_assembly_msgs::ContactState &state,
                           double receipt_steady_seconds) {
    if (state.header.stamp.isZero()) {
      return;
    }
    cleanupPendingContactJoins(receipt_steady_seconds);
    const ContactIdentity identity =
        contactIdentity(state.header.stamp, state.source_frame_number);
    const auto result = pending_contact_states_.emplace(
        identity, PendingContactState{state, receipt_steady_seconds});
    if (!result.second) {
      ++duplicate_pending_contact_messages_;
      return;
    }
    tryWriteJoinedContactSample(identity);
    enforcePendingContactJoinCapacity();
  }

  void tryWriteJoinedContactSample(const ContactIdentity &identity) {
    const auto wrench_iterator = pending_contact_wrenches_.find(identity);
    const auto state_iterator = pending_contact_states_.find(identity);
    if (wrench_iterator == pending_contact_wrenches_.end() ||
        state_iterator == pending_contact_states_.end()) {
      return;
    }

    recording::ContactSample sample = wrench_iterator->second.sample;
    sample.contact_state_valid = state_iterator->second.state.valid;
    sample.in_contact = state_iterator->second.state.in_contact;
    // 接触样本的力阈值必须与接触状态使用同一高带宽检测信号。
    // 低带宽 wrench 仍保留在 sample 中供控制与常规时序记录使用。
    sample.detection_force_norm = state_iterator->second.state.force_norm;
    pending_contact_wrenches_.erase(wrench_iterator);
    pending_contact_states_.erase(state_iterator);
    writeOfflineContactSample(sample);
  }

  void cleanupPendingContactJoins(double steady_now_seconds) {
    if (!std::isfinite(steady_now_seconds)) {
      return;
    }
    for (auto iterator = pending_contact_wrenches_.begin();
         iterator != pending_contact_wrenches_.end();) {
      const double age =
          steady_now_seconds - iterator->second.receipt_steady_seconds;
      if (std::isfinite(age) && age > kPendingContactJoinTimeoutSeconds) {
        iterator = pending_contact_wrenches_.erase(iterator);
        ++expired_contact_wrench_joins_;
      } else {
        ++iterator;
      }
    }
    for (auto iterator = pending_contact_states_.begin();
         iterator != pending_contact_states_.end();) {
      const double age =
          steady_now_seconds - iterator->second.receipt_steady_seconds;
      if (std::isfinite(age) && age > kPendingContactJoinTimeoutSeconds) {
        iterator = pending_contact_states_.erase(iterator);
        ++expired_contact_state_joins_;
      } else {
        ++iterator;
      }
    }
  }

  void enforcePendingContactJoinCapacity() {
    while (pending_contact_wrenches_.size() > kPendingContactJoinCapacity) {
      const auto oldest = std::min_element(
          pending_contact_wrenches_.begin(), pending_contact_wrenches_.end(),
          [](const auto &left, const auto &right) {
            return left.second.receipt_steady_seconds <
                   right.second.receipt_steady_seconds;
          });
      pending_contact_wrenches_.erase(oldest);
      ++pending_contact_join_evictions_;
    }
    while (pending_contact_states_.size() > kPendingContactJoinCapacity) {
      const auto oldest = std::min_element(
          pending_contact_states_.begin(), pending_contact_states_.end(),
          [](const auto &left, const auto &right) {
            return left.second.receipt_steady_seconds <
                   right.second.receipt_steady_seconds;
          });
      pending_contact_states_.erase(oldest);
      ++pending_contact_join_evictions_;
    }
  }

  void flushOfflineSamples(double steady_now_seconds, bool force) {
    if (!collect_contact_manifold_ || !offline_stream_ ||
        !offline_stream_dirty_) {
      return;
    }
    const bool interval_elapsed =
        std::isfinite(steady_now_seconds) &&
        std::isfinite(last_offline_flush_steady_seconds_) &&
        steady_now_seconds - last_offline_flush_steady_seconds_ >=
            kOfflineFlushIntervalSeconds;
    if (!force && offline_rows_since_flush_ < kOfflineFlushBatchSize &&
        !interval_elapsed) {
      return;
    }
    offline_stream_.flush();
    offline_sample_metadata_stream_.flush();
    offline_stream_dirty_ = false;
    offline_rows_since_flush_ = 0U;
    last_offline_flush_steady_seconds_ = steady_now_seconds;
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
      sample.detection_force_norm = observation.detection_force_norm;
      sample.in_contact = observation.in_contact;
    }
    if (observation.paired_pose_valid) {
      sample.transform = observation.paired_pose;
      sample.robot_pose_source_stamp = observation.paired_pose_source_stamp;
      sample.robot_pose_contact_skew_seconds =
          observation.paired_pose_source_skew_seconds;
      sample.valid = true;
      return sample;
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
    sample.robot_pose_source_stamp = pose.source_stamp;
    sample.robot_pose_contact_skew_seconds = pose.source_skew_seconds;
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
    if (sample.valid && !sample.robot_pose_source_stamp.isZero()) {
      robot_stream_ << ',' << sample.robot_pose_source_stamp.toSec() << ','
                    << sample.robot_pose_contact_skew_seconds;
    } else {
      recording::writeNaNColumns(robot_stream_, 2);
    }
    robot_stream_ << '\n';
  }

  void writeOfflineContactSample(const recording::ContactSample &sample) {
    if (!collect_contact_manifold_ || !sample.valid ||
        !sample.contact_state_valid || !sample.in_contact ||
        sample.detection_force_norm <
            contact_manifold_config_.min_sample_force_norm ||
        sample.detection_force_norm >
            contact_manifold_config_.max_sample_force_norm ||
        !collectionWindowActive(sample.contact_source_stamp)) {
      return;
    }
    std::size_t global_episode = 0U;
    const CollectionProfileTiming *timing = nullptr;
    double elapsed_in_episode = 0.0;
    if (!resolveCollectionEpisode(sample.contact_source_stamp, &timing,
                                  &global_episode, &elapsed_in_episode) ||
        timing == nullptr) {
      return;
    }
    if (!contact_sample_counter_.accept(sample.contact_source_stamp,
                                        sample.contact_source_frame_number,
                                        sample.robot_pose_source_stamp)) {
      return;
    }
    const space_assembly_common::lie_group::Vector6d coordinates =
        contact_manifold::offlineMaleInFemaleCoordinates(
            sample.transform, transform_base_female_,
            docking_interface_.transform_attachment_male);
    const std::size_t sample_index =
        contact_sample_counter_.acceptedCount() - 1U;
    offline_stream_ << sample_index;
    for (Eigen::Index index = 0; index < coordinates.size(); ++index) {
      offline_stream_ << ',' << coordinates[index];
    }
    offline_stream_ << '\n';
    const std::string bias_id =
        global_episode < timing->episode_bias_ids.size()
            ? timing->episode_bias_ids.at(global_episode)
            : std::string{};
    offline_sample_metadata_stream_
        << sample_index << ',' << active_trajectory_.trajectory_id << ','
        << global_episode << ',' << timing->episode_bias_set << ',' << bias_id
        << ',' << sample.contact_source_stamp.toSec() << ','
        << sample.contact_source_frame_number << ','
        << sample.detection_force_norm << ',' << elapsed_in_episode << '\n';
    offline_stream_dirty_ = true;
    ++offline_rows_since_flush_;
    if (contact_sample_counter_.targetReached()) {
      scheduleSafeCollectionStop(sample.contact_source_stamp);
    }
  }

  void scheduleSafeCollectionStop(const ros::Time &source_stamp) {
    if (collection_target_reached_) {
      return;
    }
    collection_target_reached_ = true;
    const auto timing_iterator =
        collection_profile_timings_.find(active_trajectory_.trajectory_id);
    if (timing_iterator == collection_profile_timings_.end()) {
      ROS_ERROR("experiment_recorder: target reached but active collection "
                "profile timing is unavailable; cancel manually");
      return;
    }
    const CollectionProfileTiming &timing = timing_iterator->second;
    const double elapsed =
        (source_stamp - active_trajectory_.header.stamp).toSec();
    const double episode_time = timing.episodeDuration();
    if (!std::isfinite(elapsed) || episode_time <= 0.0 ||
        elapsed < timing.entry_duration) {
      ROS_ERROR("experiment_recorder: target reached but safe episode stop "
                "could not be resolved; cancel manually");
      return;
    }
    const double collection_elapsed = elapsed - timing.entry_duration;
    const std::size_t episode =
        static_cast<std::size_t>(std::floor(collection_elapsed / episode_time));
    const std::size_t global_episode =
        episode + (active_trajectory_.sequence_size > 0U
                       ? active_trajectory_.sequence_index
                       : 0U);
    safe_cancel_stamp_ =
        active_trajectory_.header.stamp +
        ros::Duration(timing.entry_duration +
                      static_cast<double>(episode + 1U) * episode_time);
    ROS_INFO_STREAM("experiment_recorder: collected "
                    << contact_sample_counter_.acceptedCount()
                    << " unique contact source frames; controller cancel is "
                       "scheduled after episode "
                    << (global_episode + 1U) << " recovery/recenter/settle at "
                    << safe_cancel_stamp_.toSec());
  }

  void maybeCancelCompletedCollection(const ros::Time &ros_now) {
    if (!collection_target_reached_ || collection_cancel_published_ ||
        safe_cancel_stamp_.isZero() || ros_now < safe_cancel_stamp_) {
      return;
    }
    controller_cancel_publisher_.publish(std_msgs::Empty{});
    collection_cancel_published_ = true;
    active_trajectory_valid_ = false;
    ROS_INFO_STREAM("experiment_recorder: collection stopped safely at "
                    << contact_sample_counter_.acceptedCount()
                    << " unique contact source frames");
  }

  bool collectionWindowActive(const ros::Time &stamp) const {
    const CollectionProfileTiming *timing = nullptr;
    std::size_t global_episode = 0U;
    double elapsed_in_episode = 0.0;
    if (!resolveCollectionEpisode(stamp, &timing, &global_episode,
                                  &elapsed_in_episode) ||
        timing == nullptr) {
      return false;
    }
    (void)global_episode;
    constexpr double kTimeTolerance = 1.0e-6;
    return elapsed_in_episode >=
               timing->contact_establish_duration - kTimeTolerance &&
           elapsed_in_episode <= timing->contact_establish_duration +
                                     timing->exploration_duration +
                                     kTimeTolerance;
  }

  bool resolveCollectionEpisode(const ros::Time &stamp,
                                const CollectionProfileTiming **timing_out,
                                std::size_t *global_episode_out,
                                double *elapsed_in_episode_out) const {
    if (!active_trajectory_valid_ || stamp.isZero() || timing_out == nullptr ||
        global_episode_out == nullptr || elapsed_in_episode_out == nullptr) {
      return false;
    }
    const auto timing_iterator =
        collection_profile_timings_.find(active_trajectory_.trajectory_id);
    if (timing_iterator == collection_profile_timings_.end()) {
      return false;
    }
    const CollectionProfileTiming &timing = timing_iterator->second;
    const double elapsed = (stamp - active_trajectory_.header.stamp).toSec();
    if (!std::isfinite(elapsed) || elapsed < timing.entry_duration) {
      return false;
    }
    if (active_trajectory_.points.empty() ||
        elapsed >
            active_trajectory_.points.back().time_from_start.toSec() + 1.0e-6) {
      return false;
    }
    const double episode_time = timing.episodeDuration();
    if (!std::isfinite(episode_time) || episode_time <= 0.0) {
      return false;
    }
    const double collection_elapsed = elapsed - timing.entry_duration;
    const std::size_t local_episode =
        static_cast<std::size_t>(std::floor(collection_elapsed / episode_time));
    const std::size_t sequence_offset =
        active_trajectory_.sequence_size > 0U
            ? static_cast<std::size_t>(active_trajectory_.sequence_index)
            : 0U;
    const std::size_t global_episode = sequence_offset + local_episode;
    if (global_episode >= timing.episodes) {
      return false;
    }
    *timing_out = &timing;
    *global_episode_out = global_episode;
    *elapsed_in_episode_out =
        collection_elapsed - static_cast<double>(local_episode) * episode_time;
    return true;
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  std::string interface_namespace_;
  const space_assembly_common::RobotKinematicsProfile robot_profile_;
  ros::Subscriber state_subscriber_;
  ros::Subscriber contact_wrench_subscriber_;
  ros::Subscriber contact_state_subscriber_;
  ros::Subscriber trajectory_subscriber_;
  ros::Publisher controller_cancel_publisher_;
  ros::Timer record_timer_;

  space_assembly_common::InterfaceNames interface_names_;

  std::string output_root_{"/home/developer/catkin_ws/output/runs"};
  std::string run_id_{"experiment"};
  std::string output_directory_;
  double record_interval_{0.01};
  bool write_header_{true};
  bool collect_contact_manifold_{false};
  std::map<std::string, CollectionProfileTiming> collection_profile_timings_;
  std::uint64_t sample_index_{0U};
  recording::UniqueContactSampleCounter contact_sample_counter_;
  bool collection_target_reached_{false};
  bool collection_cancel_published_{false};
  ros::Time safe_cancel_stamp_;

  std::ofstream robot_stream_;
  std::ofstream offline_stream_;
  std::ofstream offline_sample_metadata_stream_;
  std::ofstream metadata_stream_;
  bool offline_stream_dirty_{false};
  std::size_t offline_rows_since_flush_{0U};
  double last_offline_flush_steady_seconds_{recording::kNaN};

  contact_manifold::DockingInterfaceConfig docking_interface_;
  contact_manifold::OfflineContactManifoldConfig contact_manifold_config_;
  Eigen::Matrix4d transform_base_female_ = Eigen::Matrix4d::Identity();

  bool has_contact_state_{false};
  space_assembly_msgs::ContactState latest_contact_state_;
  double latest_contact_state_receipt_steady_seconds_{recording::kNaN};
  recording::ContactWrenchHistory contact_wrench_history_;
  recording::RobotPoseHistory robot_pose_history_;
  std::map<ContactIdentity, PendingContactWrench> pending_contact_wrenches_;
  std::map<ContactIdentity, PendingContactState> pending_contact_states_;
  std::uint64_t expired_contact_wrench_joins_{0U};
  std::uint64_t expired_contact_state_joins_{0U};
  std::uint64_t pending_contact_join_evictions_{0U};
  std::uint64_t duplicate_pending_contact_messages_{0U};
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
