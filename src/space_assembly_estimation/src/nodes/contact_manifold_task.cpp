#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <franka_msgs/FrankaState.h>
#include <ros/ros.h>
#include <space_assembly_common/geometry.h>
#include <space_assembly_common/robot_config.h>
#include <space_assembly_common/ros_utils.h>
#include <space_assembly_msgs/CartesianWaypoint.h>
#include <space_assembly_msgs/ContactManifoldReference.h>
#include <space_assembly_msgs/ContactState.h>
#include <space_assembly_msgs/FtWrenchStamped.h>
#include <space_assembly_msgs/TrajectoryCommand.h>
#include <std_msgs/String.h>

#include <space_assembly_runtime/contact_manifold.h>
#include <space_assembly_runtime/trajectory.h>

#include "space_assembly_estimation/contact_manifold.h"
#include "space_assembly_estimation/registration.h"
#include "space_assembly_estimation/wrench_reference.h"

namespace {

namespace lie = space_assembly_common::lie_group;
namespace tcp_frame = space_assembly_common::tcp_frame;
namespace transformations = space_assembly_common::transformations;
namespace runtime_manifold = space_assembly_runtime::contact_manifold;
namespace estimation = space_assembly_estimation;

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegreesToRadians = kPi / 180.0;
constexpr double kMaxWrenchUpdateInterval = 0.1;

enum class TaskMethod { kProposed, kPaper6s, kPaper8s, kPaper10s, kPaper20s };

TaskMethod parseTaskMethod(const std::string &name) {
  if (name == "proposed") {
    return TaskMethod::kProposed;
  }
  if (name == "paper_6s") {
    return TaskMethod::kPaper6s;
  }
  if (name == "paper_8s") {
    return TaskMethod::kPaper8s;
  }
  if (name == "paper_10s") {
    return TaskMethod::kPaper10s;
  }
  if (name == "paper_20s") {
    return TaskMethod::kPaper20s;
  }
  throw std::runtime_error(
      "method must be proposed, paper_6s, paper_8s, paper_10s or paper_20s");
}

std::string taskMethodName(TaskMethod method) {
  switch (method) {
  case TaskMethod::kProposed:
    return "proposed";
  case TaskMethod::kPaper6s:
    return "paper_6s";
  case TaskMethod::kPaper8s:
    return "paper_8s";
  case TaskMethod::kPaper10s:
    return "paper_10s";
  case TaskMethod::kPaper20s:
    return "paper_20s";
  }
  throw std::runtime_error("unknown contact manifold task method");
}

bool isPaperMethod(TaskMethod method) {
  return method != TaskMethod::kProposed;
}

double observationDuration(TaskMethod method) {
  switch (method) {
  case TaskMethod::kProposed:
    return 3.0;
  case TaskMethod::kPaper6s:
    return 6.0;
  case TaskMethod::kPaper8s:
    return 8.0;
  case TaskMethod::kPaper10s:
    return 10.0;
  case TaskMethod::kPaper20s:
    return 20.0;
  }
  throw std::runtime_error("unknown contact manifold task method");
}

struct TaskConfig {
  TaskMethod method = TaskMethod::kProposed;
  std::string manifold_path;
  std::string exploration_profile = "online_contact_probe";
  bool exploration_starts_from_current_pose = false;
  double observation_duration = 3.0;
  double trajectory_start_delay = 0.1;
  double preapproach_z = 0.10;
  double transfer_min_duration = 2.0;
  double transfer_max_duration = 20.0;
  double transfer_max_translation_speed = 0.03;
  double transfer_max_rotation_speed = 0.30;
  double approach_duration = 5.0;
  double contact_establish_duration = 2.0;
  double exploration_duration = 10.0;
  double min_observation_force_norm = 1.0;
  double max_observation_force_norm = 3.0;
  std::size_t registration_observations = 60U;
  double coverage_translation_scale = 0.005;
  double coverage_rotation_scale = 2.0 * kDegreesToRadians;
  double minimum_translation_coverage = 0.005;
  double minimum_rotation_coverage = 2.0 * kDegreesToRadians;
  bool proposed_early_registration = true;
  estimation::RegistrationOptions registration;
  estimation::CorrectionOptions correction;
  double insertion_z = -0.03;
  estimation::WrenchReferenceConfig wrench_reference;
  double paper_insertion_duration = 5.0;
};

TaskConfig loadTaskConfig(const ros::NodeHandle &private_node,
                          const ros::NodeHandle &experiment_root) {
  const ros::NodeHandle node(experiment_root, "online_contact_manifold");
  const ros::NodeHandle common_node(node, "common");
  const ros::NodeHandle proposed_node(node, "proposed");
  const ros::NodeHandle paper_node(node, "paper_baseline");
  TaskConfig config;
  std::string method_name = "proposed";
  private_node.param<std::string>("method", method_name, method_name);
  config.method = parseTaskMethod(method_name);
  config.observation_duration = observationDuration(config.method);
  const ros::NodeHandle &method_node =
      isPaperMethod(config.method) ? paper_node : proposed_node;
  if (!private_node.getParam("manifold_path", config.manifold_path) &&
      !common_node.getParam("manifold_path", config.manifold_path)) {
    throw std::runtime_error(
        "online_contact_manifold/common/manifold_path is missing");
  }

  method_node.param<std::string>("exploration_profile",
                                 config.exploration_profile,
                                 config.exploration_profile);
  method_node.param("observation_duration", config.observation_duration,
                    config.observation_duration);
  const ros::NodeHandle planner_node(experiment_root, "trajectory/planner");
  planner_node.param("trajectory_start_delay", config.trajectory_start_delay,
                     config.trajectory_start_delay);
  const ros::NodeHandle spiral_node(experiment_root,
                                    "trajectory/profiles/" +
                                        config.exploration_profile + "/spiral");
  spiral_node.param("start_from_current_pose",
                    config.exploration_starts_from_current_pose,
                    config.exploration_starts_from_current_pose);
  spiral_node.param("preapproach_z", config.preapproach_z,
                    config.preapproach_z);
  spiral_node.param("transfer_min_duration", config.transfer_min_duration,
                    config.transfer_min_duration);
  spiral_node.param("transfer_max_duration", config.transfer_max_duration,
                    config.transfer_max_duration);
  spiral_node.param("transfer_max_translation_speed",
                    config.transfer_max_translation_speed,
                    config.transfer_max_translation_speed);
  spiral_node.param("transfer_max_rotation_speed",
                    config.transfer_max_rotation_speed,
                    config.transfer_max_rotation_speed);
  spiral_node.param("approach_duration", config.approach_duration,
                    config.approach_duration);
  spiral_node.param("contact_establish_duration",
                    config.contact_establish_duration,
                    config.contact_establish_duration);
  spiral_node.param("exploration_duration", config.exploration_duration,
                    config.exploration_duration);
  const ros::NodeHandle offline_node(experiment_root,
                                     "offline_contact_manifold");
  offline_node.param("min_sample_force_norm", config.min_observation_force_norm,
                     config.min_observation_force_norm);
  offline_node.param("max_sample_force_norm", config.max_observation_force_norm,
                     config.max_observation_force_norm);
  int registration_observations =
      static_cast<int>(config.registration_observations);
  method_node.param("registration_observations", registration_observations,
                    registration_observations);
  int registration_iterations =
      static_cast<int>(config.registration.iterations);
  common_node.param("registration_iterations", registration_iterations,
                    registration_iterations);
  proposed_node.param("coverage_translation_scale",
                      config.coverage_translation_scale,
                      config.coverage_translation_scale);
  double coverage_rotation_scale_degrees =
      config.coverage_rotation_scale / kDegreesToRadians;
  proposed_node.param("coverage_rotation_scale_deg",
                      coverage_rotation_scale_degrees,
                      coverage_rotation_scale_degrees);
  common_node.param("minimum_translation_coverage",
                    config.minimum_translation_coverage,
                    config.minimum_translation_coverage);
  double minimum_rotation_coverage_degrees =
      config.minimum_rotation_coverage / kDegreesToRadians;
  common_node.param("minimum_rotation_coverage_deg",
                    minimum_rotation_coverage_degrees,
                    minimum_rotation_coverage_degrees);
  proposed_node.param("early_registration", config.proposed_early_registration,
                      config.proposed_early_registration);
  common_node.param("correction_alpha", config.correction.alpha,
                    config.correction.alpha);
  common_node.param("max_translation_correction",
                    config.correction.max_translation,
                    config.correction.max_translation);
  double max_rotation_degrees =
      config.correction.max_rotation / kDegreesToRadians;
  common_node.param("max_rotation_correction_deg", max_rotation_degrees,
                    max_rotation_degrees);
  common_node.param("insertion_z", config.insertion_z, config.insertion_z);
  proposed_node.param("insertion_duration",
                      config.wrench_reference.motion_duration,
                      config.wrench_reference.motion_duration);
  paper_node.param("insertion_duration", config.paper_insertion_duration,
                   config.paper_insertion_duration);

  std::vector<double> force_velocity_gain{
      config.wrench_reference.force_velocity_gain.x(),
      config.wrench_reference.force_velocity_gain.y()};
  std::vector<double> moment_velocity_gain{
      config.wrench_reference.moment_velocity_gain.x(),
      config.wrench_reference.moment_velocity_gain.y(),
      config.wrench_reference.moment_velocity_gain.z()};
  std::vector<double> wrench_deadzone(
      config.wrench_reference.wrench_deadzone.data(),
      config.wrench_reference.wrench_deadzone.data() + lie::kTaskDof);
  std::vector<double> wrench_limit(config.wrench_reference.wrench_limit.data(),
                                   config.wrench_reference.wrench_limit.data() +
                                       lie::kTaskDof);
  std::vector<double> max_lateral_speed{
      config.wrench_reference.max_lateral_speed.x(),
      config.wrench_reference.max_lateral_speed.y()};
  std::vector<double> max_angular_speed{
      config.wrench_reference.max_angular_speed.x(),
      config.wrench_reference.max_angular_speed.y(),
      config.wrench_reference.max_angular_speed.z()};
  std::vector<double> max_lateral_offset{
      config.wrench_reference.max_lateral_offset.x(),
      config.wrench_reference.max_lateral_offset.y()};
  std::vector<double> max_angular_offset_degrees{
      config.wrench_reference.max_angular_offset.x() / kDegreesToRadians,
      config.wrench_reference.max_angular_offset.y() / kDegreesToRadians,
      config.wrench_reference.max_angular_offset.z() / kDegreesToRadians};
  if (!space_assembly_common::ros_params::readVectorParam(
          proposed_node, "force_velocity_gain", force_velocity_gain,
          &force_velocity_gain) ||
      !space_assembly_common::ros_params::readVectorParam(
          proposed_node, "moment_velocity_gain", moment_velocity_gain,
          &moment_velocity_gain) ||
      !space_assembly_common::ros_params::readVectorParam(
          proposed_node, "wrench_deadzone", wrench_deadzone,
          &wrench_deadzone) ||
      !space_assembly_common::ros_params::readVectorParam(
          proposed_node, "wrench_limit", wrench_limit, &wrench_limit) ||
      !space_assembly_common::ros_params::readVectorParam(
          proposed_node, "max_lateral_speed", max_lateral_speed,
          &max_lateral_speed) ||
      !space_assembly_common::ros_params::readVectorParam(
          proposed_node, "max_angular_speed", max_angular_speed,
          &max_angular_speed) ||
      !space_assembly_common::ros_params::readVectorParam(
          proposed_node, "max_lateral_offset", max_lateral_offset,
          &max_lateral_offset) ||
      !space_assembly_common::ros_params::readVectorParam(
          proposed_node, "max_angular_offset_deg", max_angular_offset_degrees,
          &max_angular_offset_degrees)) {
    throw std::runtime_error("online wrench reference vector size is invalid");
  }
  config.wrench_reference.force_velocity_gain =
      Eigen::Map<const Eigen::Vector2d>(force_velocity_gain.data());
  config.wrench_reference.moment_velocity_gain =
      Eigen::Map<const Eigen::Vector3d>(moment_velocity_gain.data());
  config.wrench_reference.wrench_deadzone =
      Eigen::Map<const lie::Vector6d>(wrench_deadzone.data());
  config.wrench_reference.wrench_limit =
      Eigen::Map<const lie::Vector6d>(wrench_limit.data());
  config.wrench_reference.max_lateral_speed =
      Eigen::Map<const Eigen::Vector2d>(max_lateral_speed.data());
  config.wrench_reference.max_angular_speed =
      Eigen::Map<const Eigen::Vector3d>(max_angular_speed.data());
  config.wrench_reference.max_lateral_offset =
      Eigen::Map<const Eigen::Vector2d>(max_lateral_offset.data());
  config.wrench_reference.max_angular_offset =
      kDegreesToRadians *
      Eigen::Map<const Eigen::Vector3d>(max_angular_offset_degrees.data());
  proposed_node.param("force_sign", config.wrench_reference.force_sign,
                      config.wrench_reference.force_sign);
  proposed_node.param("moment_sign", config.wrench_reference.moment_sign,
                      config.wrench_reference.moment_sign);

  if (registration_observations <= 0 || registration_iterations <= 0) {
    throw std::runtime_error("online contact manifold counts must be positive");
  }
  config.registration_observations =
      static_cast<std::size_t>(registration_observations);
  config.registration.iterations =
      static_cast<std::size_t>(registration_iterations);
  config.coverage_rotation_scale =
      coverage_rotation_scale_degrees * kDegreesToRadians;
  config.minimum_rotation_coverage =
      minimum_rotation_coverage_degrees * kDegreesToRadians;
  config.correction.max_rotation = max_rotation_degrees * kDegreesToRadians;

  if (config.manifold_path.empty() || config.exploration_profile.empty() ||
      config.trajectory_start_delay < 0.0 || config.preapproach_z <= 0.0 ||
      config.transfer_min_duration <= 0.0 ||
      config.transfer_max_duration < config.transfer_min_duration ||
      config.transfer_max_translation_speed <= 0.0 ||
      config.transfer_max_rotation_speed <= 0.0 ||
      config.approach_duration <= 0.0 ||
      config.contact_establish_duration <= 0.0 ||
      config.exploration_duration <= 0.0 ||
      config.observation_duration <= 0.0 ||
      config.observation_duration > config.exploration_duration ||
      config.min_observation_force_norm <= 0.0 ||
      config.max_observation_force_norm < config.min_observation_force_norm ||
      config.coverage_translation_scale <= 0.0 ||
      config.coverage_rotation_scale <= 0.0 ||
      config.minimum_translation_coverage <= 0.0 ||
      config.minimum_rotation_coverage <= 0.0 ||
      config.wrench_reference.motion_duration <= 0.0 ||
      config.paper_insertion_duration <= 0.0 ||
      config.correction.alpha <= 0.0 || config.correction.alpha > 1.0 ||
      config.correction.max_translation < 0.0 ||
      config.correction.max_rotation < 0.0) {
    throw std::runtime_error("online contact manifold task config is invalid");
  }
  return config;
}

struct ObservationSetMetrics {
  std::size_t raw_count = 0U;
  std::size_t unique_count = 0U;
  double translation_coverage = 0.0;
  double rotation_coverage = 0.0;
};

ObservationSetMetrics
observationSetMetrics(const estimation::TransformVector &observations) {
  ObservationSetMetrics metrics;
  metrics.raw_count = observations.size();
  const estimation::TransformVector unique =
      estimation::deduplicateObservations(observations);
  metrics.unique_count = unique.size();
  if (unique.empty()) {
    return metrics;
  }

  const Eigen::Matrix4d transform_first_base = unique.front().inverse();
  for (const Eigen::Matrix4d &observation : unique) {
    const lie::Vector6d delta =
        lie::logTransform(transform_first_base * observation);
    metrics.translation_coverage =
        std::max(metrics.translation_coverage, delta.head<3>().norm());
    metrics.rotation_coverage =
        std::max(metrics.rotation_coverage, delta.tail<3>().norm());
  }
  return metrics;
}

Eigen::Matrix4d
malePose(double x, double y, double z,
         const Eigen::Vector3d &rotation_vector = Eigen::Vector3d::Zero()) {
  Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
  transform.block<3, 3>(0, 0) = lie::expRotation(rotation_vector);
  transform.block<3, 1>(0, 3) = Eigen::Vector3d(x, y, z);
  return transform;
}

} // namespace

class ContactManifoldTaskNode {
public:
  ContactManifoldTaskNode(ros::NodeHandle node_handle,
                          ros::NodeHandle private_node_handle)
      : node_handle_(std::move(node_handle)),
        private_node_handle_(std::move(private_node_handle)) {
    loadParameters();
    manifold_ = std::make_unique<estimation::ContactManifold>(
        estimation::ContactManifold::loadCsv(config_.manifold_path));
    wrench_reference_generator_ =
        std::make_unique<estimation::WrenchReferenceGenerator>(
            config_.wrench_reference);

    ros::NodeHandle public_node(interface_namespace_);
    state_subscriber_ = node_handle_.subscribe(
        "franka_states", 1, &ContactManifoldTaskNode::stateCallback, this);
    contact_subscriber_ =
        public_node.subscribe(interface_names_.contact_state, 10,
                              &ContactManifoldTaskNode::contactCallback, this);
    wrench_subscriber_ =
        public_node.subscribe(interface_names_.contact_wrench, 1,
                              &ContactManifoldTaskNode::wrenchCallback, this,
                              ros::TransportHints().reliable().tcpNoDelay());
    command_publisher_ =
        public_node.advertise<space_assembly_msgs::TrajectoryCommand>(
            interface_names_.planner_command, 1, false);
    phase_publisher_ =
        public_node.advertise<std_msgs::String>("estimation/state", 1, true);
    reference_publisher_ =
        public_node.advertise<space_assembly_msgs::ContactManifoldReference>(
            interface_names_.contact_manifold_reference, 1, true);
    task_timer_ = node_handle_.createWallTimer(
        ros::WallDuration(0.05), &ContactManifoldTaskNode::taskTimerCallback,
        this);

    setPhase(Phase::kWaiting);
    publishInactiveReference();
    ROS_INFO_STREAM("contact_manifold_task: loaded "
                    << manifold_->size() << " unique poses from "
                    << manifold_->sourceSampleCount() << " samples in "
                    << config_.manifold_path);
  }

private:
  enum class Phase {
    kWaiting,
    kApproach,
    kExplore,
    kPaperInsert,
    kGuide,
    kHold,
    kFailed
  };

  void loadParameters() {
    private_node_handle_.param<std::string>(
        "interface_namespace", interface_namespace_, "/space_assembly");
    std::string detail;
    if (!space_assembly_common::makeInterfaceNames(
            interface_namespace_, &interface_names_, &detail)) {
      throw std::runtime_error("contact_manifold_task: " + detail);
    }

    std::string robot_config_root = "/space_assembly/config/robot";
    std::string experiment_config_root = "/space_assembly/config/experiment";
    private_node_handle_.param("robot_config_root", robot_config_root,
                               robot_config_root);
    private_node_handle_.param("experiment_config_root", experiment_config_root,
                               experiment_config_root);
    ros::NodeHandle robot_node(robot_config_root);
    ros::NodeHandle experiment_node(experiment_config_root);
    if (!space_assembly_common::loadRobotKinematicsProfile(
            robot_node, &robot_profile_, &detail)) {
      throw std::runtime_error("contact_manifold_task: " + detail);
    }
    if (!runtime_manifold::loadDockingInterfaceConfig(
            robot_node, robot_profile_.tcp.frame_id, &docking_interface_,
            &detail) ||
        !docking_interface_.complete()) {
      throw std::runtime_error("contact_manifold_task: " + detail);
    }

    Eigen::Matrix4d transform_base_aligned_attachment =
        Eigen::Matrix4d::Identity();
    if (!runtime_manifold::loadAlignedAttachmentPose(
            experiment_node, robot_profile_.base_frame_id,
            robot_profile_.tcp.frame_id, &transform_base_aligned_attachment,
            &detail)) {
      throw std::runtime_error("contact_manifold_task: " + detail);
    }
    const Eigen::Matrix4d taught_transform_base_female =
        runtime_manifold::deriveBaseFemaleTransform(
            transform_base_aligned_attachment,
            docking_interface_.transform_attachment_male);
    config_ = loadTaskConfig(private_node_handle_, experiment_node);
    std::string requested_bias_id;
    private_node_handle_.param<std::string>("bias_id", requested_bias_id, "");
    Eigen::Matrix4d transform_base_bias = Eigen::Matrix4d::Identity();
    if (!runtime_manifold::loadBenchmarkBiasTransform(
            experiment_node, robot_profile_.base_frame_id,
            transform_base_aligned_attachment, requested_bias_id, &bias_id_,
            &transform_base_bias, &detail)) {
      throw std::runtime_error("contact_manifold_task: " + detail);
    }
    transform_base_female_ = transform_base_bias * taught_transform_base_female;
    const lie::Vector6d initial_female_error = lie::logTransform(
        taught_transform_base_female.inverse() * transform_base_female_);
    ROS_INFO_STREAM(
        "contact_manifold_task: method="
        << taskMethodName(config_.method) << ", benchmark bias=" << bias_id_
        << ", initial_female_error=" << initial_female_error.transpose());
  }

  void stateCallback(const franka_msgs::FrankaStateConstPtr &message) {
    const Eigen::Matrix4d transform_base_ee =
        transformations::transformFromFrankaArray(message->O_T_EE);
    latest_transform_base_attachment_ = tcp_frame::transformBaseTcp(
        transform_base_ee, robot_profile_.tcp.transform_ee_tcp);
    has_state_ = true;
  }

  void taskTimerCallback(const ros::WallTimerEvent &) {
    if (phase_ == Phase::kWaiting) {
      if (!has_state_ || command_publisher_.getNumSubscribers() == 0U) {
        return;
      }
      startApproach();
      return;
    }
    if (phase_ == Phase::kPaperInsert) {
      if (ros::WallTime::now() >= paper_insertion_end_time_) {
        setPhase(Phase::kHold);
      }
      return;
    }
    if (phase_ != Phase::kExplore || registration_started_) {
      return;
    }
    const double elapsed =
        (ros::WallTime::now() - exploration_start_time_).toSec();
    if (elapsed < 0.0) {
      return;
    }
    if (!isPaperMethod(config_.method) && config_.proposed_early_registration &&
        observations_.size() >= config_.registration_observations) {
      const ObservationSetMetrics metrics =
          observationSetMetrics(observations_);
      if (observationSetReady(metrics)) {
        registration_started_ = true;
        ROS_INFO_STREAM(
            "contact_manifold_task: proposed observation budget reached after "
            << elapsed << " s; registering early with " << metrics.raw_count
            << " raw / " << metrics.unique_count
            << " unique observations, translation coverage="
            << 1000.0 * metrics.translation_coverage
            << " mm, rotation coverage="
            << metrics.rotation_coverage / kDegreesToRadians << " deg");
        runRegistration();
        return;
      }
    }
    if (elapsed < config_.observation_duration) {
      return;
    }
    registration_started_ = true;
    runRegistration();
  }

  void startApproach() {
    space_assembly_msgs::TrajectoryCommand command;
    command.header.stamp = ros::Time::now();
    command.header.frame_id = robot_profile_.base_frame_id;
    command.command_id = "contact_manifold_approach";
    command.mode = space_assembly_msgs::TrajectoryCommand::MODE_PROFILE;
    command.profile_name = "benchmark";
    command.bias_id = bias_id_;
    command.hold_last_point = true;
    command_publisher_.publish(command);
    publishInactiveReference();
    setPhase(Phase::kApproach);
  }

  void
  contactCallback(const space_assembly_msgs::ContactStateConstPtr &message) {
    if (!message->valid || !has_state_) {
      return;
    }
    const ros::WallTime now = ros::WallTime::now();
    if (phase_ == Phase::kExplore && now >= exploration_start_time_ &&
        (now - exploration_start_time_).toSec() <
            config_.observation_duration &&
        !message->in_contact) {
      ROS_WARN_STREAM_THROTTLE(
          1.0, "contact_manifold_task: contact interrupted during observation; "
               "pausing sample collection and retaining "
                   << observations_.size() << " valid observations");
      return;
    }
    if (!message->in_contact) {
      return;
    }
    if (phase_ == Phase::kApproach) {
      startExploration();
    }
    if (phase_ != Phase::kExplore ||
        (has_last_contact_source_frame_ &&
         message->source_frame_number == last_contact_source_frame_)) {
      return;
    }
    if (now < exploration_start_time_ ||
        (now - exploration_start_time_).toSec() >=
            config_.observation_duration ||
        message->force_norm < config_.min_observation_force_norm ||
        message->force_norm > config_.max_observation_force_norm) {
      return;
    }
    last_contact_source_frame_ = message->source_frame_number;
    has_last_contact_source_frame_ = true;

    const Eigen::Matrix4d observation =
        transformations::transformFromPose(message->paired_tcp_pose.pose) *
        docking_interface_.transform_attachment_male;
    observations_.push_back(observation);
    ROS_INFO_STREAM_THROTTLE(1.0, "contact_manifold_task: observations "
                                      << observations_.size() << "/"
                                      << config_.registration_observations);
  }

  void startExploration() {
    observations_.clear();
    has_last_contact_source_frame_ = false;
    registration_started_ = false;

    space_assembly_msgs::TrajectoryCommand command;
    command.header.stamp = ros::Time::now();
    command.header.frame_id = robot_profile_.base_frame_id;
    command.command_id = "contact_manifold_explore";
    command.mode = space_assembly_msgs::TrajectoryCommand::MODE_PROFILE;
    command.profile_name = config_.exploration_profile;
    command.bias_id = bias_id_;
    command.spiral_episode_count = 1U;
    command.hold_last_point = true;
    command_publisher_.publish(command);
    publishInactiveReference();

    double observation_start_delay =
        config_.trajectory_start_delay + config_.contact_establish_duration;
    if (!config_.exploration_starts_from_current_pose) {
      const Eigen::Matrix4d preapproach = attachmentTarget(
          transform_base_female_, malePose(0.0, 0.0, config_.preapproach_z));
      const double transfer_duration =
          space_assembly_runtime::adaptiveQuinticDuration(
              latest_transform_base_attachment_, preapproach,
              config_.transfer_min_duration, config_.transfer_max_duration,
              config_.transfer_max_translation_speed,
              config_.transfer_max_rotation_speed);
      observation_start_delay += transfer_duration + config_.approach_duration;
    }
    exploration_start_time_ =
        ros::WallTime::now() + ros::WallDuration(observation_start_delay);
    setPhase(Phase::kExplore);
    ROS_INFO_STREAM("contact_manifold_task: method="
                    << taskMethodName(config_.method) << " uses `"
                    << config_.exploration_profile << "` for "
                    << config_.observation_duration
                    << " s, observation window starts in "
                    << observation_start_delay << " s");
  }

  bool observationSetReady(const ObservationSetMetrics &metrics) const {
    return metrics.unique_count >= config_.registration_observations &&
           metrics.translation_coverage >=
               config_.minimum_translation_coverage &&
           metrics.rotation_coverage >= config_.minimum_rotation_coverage;
  }

  void runRegistration() {
    const ObservationSetMetrics metrics = observationSetMetrics(observations_);
    unique_observation_count_ = metrics.unique_count;
    selected_observations_ =
        isPaperMethod(config_.method)
            ? estimation::selectTemporalObservations(
                  observations_, config_.registration_observations)
            : estimation::selectCoverageObservations(
                  observations_, config_.registration_observations,
                  config_.coverage_translation_scale,
                  config_.coverage_rotation_scale);
    if (selected_observations_.size() != config_.registration_observations ||
        !observationSetReady(metrics)) {
      ROS_ERROR_STREAM(
          "contact_manifold_task: "
          << taskMethodName(config_.method) << " probe produced "
          << observations_.size() << " raw / " << unique_observation_count_
          << " unique observations; " << config_.registration_observations
          << " are required, translation coverage="
          << 1000.0 * metrics.translation_coverage << "/"
          << 1000.0 * config_.minimum_translation_coverage
          << " mm, rotation coverage="
          << metrics.rotation_coverage / kDegreesToRadians << "/"
          << config_.minimum_rotation_coverage / kDegreesToRadians << " deg");
      setPhase(Phase::kFailed);
      publishInactiveReference(true);
      return;
    }

    registration_result_ = estimation::correctFemalePose(
        selected_observations_, transform_base_female_, *manifold_,
        config_.registration, config_.correction);
    const estimation::CorrectionResult &result = registration_result_;
    transform_base_female_ = result.corrected_transform_base_female;

    ROS_INFO_STREAM(
        "contact_manifold_task: registration method="
        << taskMethodName(config_.method) << ", raw=" << observations_.size()
        << ", unique=" << unique_observation_count_
        << ", selected=" << selected_observations_.size()
        << ", translation_coverage=" << 1000.0 * metrics.translation_coverage
        << " mm" << ", rotation_coverage="
        << metrics.rotation_coverage / kDegreesToRadians << " deg"
        << ", iterations=" << result.registration.iterations
        << ", mean_distance=" << result.registration.mean_projection_distance
        << ", raw_delta=" << result.raw_delta.transpose()
        << ", applied_delta=" << result.applied_delta.transpose());

    if (isPaperMethod(config_.method)) {
      startPaperInsertion();
      return;
    }

    const Eigen::Matrix4d transform_base_reference_male =
        latest_transform_base_attachment_ *
        docking_interface_.transform_attachment_male;
    wrench_reference_generator_->reset(transform_base_female_,
                                       transform_base_reference_male,
                                       malePose(0.0, 0.0, config_.insertion_z));
    last_reference_sample_ =
        wrench_reference_generator_->update(0.0, lie::Vector6d::Zero());
    ++reference_generation_;
    if (reference_generation_ == 0U) {
      ++reference_generation_;
    }
    has_last_guidance_source_frame_ = false;
    has_last_guidance_time_ = false;
    setPhase(Phase::kGuide);
    publishReference(0U);
  }

  void startPaperInsertion() {
    const Eigen::Matrix4d inserted_male =
        malePose(0.0, 0.0, config_.insertion_z);

    space_assembly_msgs::TrajectoryCommand command;
    command.header.stamp = ros::Time::now();
    command.header.frame_id = robot_profile_.base_frame_id;
    command.command_id = "paper_direct_insert";
    command.mode = space_assembly_msgs::TrajectoryCommand::MODE_MULTI_CARTESIAN;
    command.target_type =
        space_assembly_msgs::TrajectoryCommand::TARGET_TYPE_ABSOLUTE;
    command.hold_last_point = true;
    const auto append_waypoint = [&command](const Eigen::Matrix4d &transform,
                                            double duration) {
      space_assembly_msgs::CartesianWaypoint waypoint;
      waypoint.pose = transformations::poseFromTransform(transform);
      waypoint.duration_from_previous = ros::Duration(duration);
      command.waypoints.push_back(waypoint);
    };
    append_waypoint(attachmentTarget(transform_base_female_, inserted_male),
                    config_.paper_insertion_duration);
    command_publisher_.publish(command);
    paper_insertion_end_time_ =
        ros::WallTime::now() +
        ros::WallDuration(config_.trajectory_start_delay +
                          config_.paper_insertion_duration);
    setPhase(Phase::kPaperInsert);
    publishInactiveReference(true);
    ROS_INFO_STREAM("contact_manifold_task: "
                    << taskMethodName(config_.method)
                    << " follows registration with direct compliant insertion");
  }

  void
  wrenchCallback(const space_assembly_msgs::FtWrenchStampedConstPtr &message) {
    if (phase_ != Phase::kGuide || message == nullptr ||
        message->header.frame_id != robot_profile_.tcp.frame_id ||
        message->paired_tcp_pose.header.frame_id !=
            robot_profile_.base_frame_id ||
        (has_last_guidance_source_frame_ &&
         message->source_frame_number == last_guidance_source_frame_)) {
      return;
    }
    last_guidance_source_frame_ = message->source_frame_number;
    has_last_guidance_source_frame_ = true;

    const Eigen::Matrix4d transform_base_actual_attachment =
        transformations::transformFromPose(message->paired_tcp_pose.pose);
    const Eigen::Matrix4d transform_base_actual_male =
        transform_base_actual_attachment *
        docking_interface_.transform_attachment_male;
    const Eigen::Matrix4d transform_actual_male_attachment =
        docking_interface_.transform_attachment_male.inverse();
    const Eigen::Matrix4d transform_reference_male_actual_male =
        last_reference_sample_.transform_base_reference_male.inverse() *
        transform_base_actual_male;
    const lie::Vector6d wrench_attachment =
        transformations::vectorFromWrench(message->wrench);
    const lie::Vector6d wrench_actual_male =
        transformations::wrenchInTargetFrame(transform_actual_male_attachment,
                                             wrench_attachment);
    const lie::Vector6d wrench_reference_male =
        transformations::wrenchInTargetFrame(
            transform_reference_male_actual_male, wrench_actual_male);

    const ros::WallTime now = ros::WallTime::now();
    const double dt = has_last_guidance_time_
                          ? std::clamp((now - last_guidance_time_).toSec(), 0.0,
                                       kMaxWrenchUpdateInterval)
                          : 0.0;
    last_guidance_time_ = now;
    has_last_guidance_time_ = true;
    last_reference_sample_ =
        wrench_reference_generator_->update(dt, wrench_reference_male);
    if (last_reference_sample_.motion_finished) {
      last_reference_sample_.reference_male_body_twist.setZero();
    }
    publishReference(message->source_frame_number);
    if (last_reference_sample_.motion_finished) {
      setPhase(Phase::kHold);
      ROS_INFO("contact_manifold_task: wrench-guided insertion finished; "
               "holding the final online reference");
    }
  }

  Eigen::Matrix4d
  attachmentTarget(const Eigen::Matrix4d &transform_base_female,
                   const Eigen::Matrix4d &transform_female_male) const {
    return transform_base_female * transform_female_male *
           docking_interface_.transform_attachment_male.inverse();
  }

  void fillRegistrationDiagnostics(
      space_assembly_msgs::ContactManifoldReference *message) const {
    message->raw_observation_count =
        static_cast<std::uint32_t>(observations_.size());
    message->unique_observation_count =
        static_cast<std::uint32_t>(unique_observation_count_);
    message->selected_observation_count =
        static_cast<std::uint32_t>(selected_observations_.size());
    message->mean_projection_distance =
        registration_result_.registration.mean_projection_distance;
    for (std::size_t axis = 0U; axis < lie::kTaskDof; ++axis) {
      message->raw_delta[axis] =
          registration_result_.raw_delta[static_cast<Eigen::Index>(axis)];
      message->applied_delta[axis] =
          registration_result_.applied_delta[static_cast<Eigen::Index>(axis)];
    }
  }

  void publishInactiveReference(bool include_registration = false) {
    space_assembly_msgs::ContactManifoldReference message;
    message.header.stamp = ros::Time::now();
    message.header.frame_id = robot_profile_.base_frame_id;
    message.method = taskMethodName(config_.method);
    message.generation = reference_generation_;
    message.active = false;
    if (include_registration) {
      fillRegistrationDiagnostics(&message);
    }
    reference_publisher_.publish(message);
  }

  void publishReference(std::uint64_t source_frame_number) {
    const Eigen::Matrix4d transform_base_reference_attachment =
        last_reference_sample_.transform_base_reference_male *
        docking_interface_.transform_attachment_male.inverse();
    const lie::Vector6d reference_attachment_body_twist =
        lie::adjoint(docking_interface_.transform_attachment_male) *
        last_reference_sample_.reference_male_body_twist;

    space_assembly_msgs::ContactManifoldReference message;
    message.header.stamp = ros::Time::now();
    message.header.frame_id = robot_profile_.base_frame_id;
    message.method = taskMethodName(config_.method);
    message.generation = reference_generation_;
    message.active = true;
    message.reference_pose =
        transformations::poseFromTransform(transform_base_reference_attachment);
    message.reference_body_twist.linear.x = reference_attachment_body_twist.x();
    message.reference_body_twist.linear.y = reference_attachment_body_twist.y();
    message.reference_body_twist.linear.z = reference_attachment_body_twist.z();
    message.reference_body_twist.angular.x = reference_attachment_body_twist[3];
    message.reference_body_twist.angular.y = reference_attachment_body_twist[4];
    message.reference_body_twist.angular.z = reference_attachment_body_twist[5];
    const lie::Vector6d &residual =
        last_reference_sample_.residual_wrench_reference_male;
    message.residual_wrench_reference_male.force.x = residual.x();
    message.residual_wrench_reference_male.force.y = residual.y();
    message.residual_wrench_reference_male.force.z = residual.z();
    message.residual_wrench_reference_male.torque.x = residual[3];
    message.residual_wrench_reference_male.torque.y = residual[4];
    message.residual_wrench_reference_male.torque.z = residual[5];
    message.source_frame_number = source_frame_number;
    fillRegistrationDiagnostics(&message);
    reference_publisher_.publish(message);
  }

  void setPhase(Phase phase) {
    phase_ = phase;
    std_msgs::String message;
    switch (phase_) {
    case Phase::kWaiting:
      message.data = "waiting";
      break;
    case Phase::kApproach:
      message.data = "approach";
      break;
    case Phase::kExplore:
      message.data = "explore";
      break;
    case Phase::kPaperInsert:
      message.data = "paper_direct_insert";
      break;
    case Phase::kGuide:
      message.data = "wrench_guide";
      break;
    case Phase::kHold:
      message.data = "hold";
      break;
    case Phase::kFailed:
      message.data = "failed";
      break;
    }
    phase_publisher_.publish(message);
    ROS_INFO_STREAM("contact_manifold_task: phase=" << message.data);
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  std::string interface_namespace_;
  std::string bias_id_;
  space_assembly_common::InterfaceNames interface_names_;
  space_assembly_common::RobotKinematicsProfile robot_profile_;
  runtime_manifold::DockingInterfaceConfig docking_interface_;
  TaskConfig config_;
  std::unique_ptr<estimation::ContactManifold> manifold_;
  std::unique_ptr<estimation::WrenchReferenceGenerator>
      wrench_reference_generator_;
  Eigen::Matrix4d transform_base_female_ = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d latest_transform_base_attachment_ =
      Eigen::Matrix4d::Identity();
  estimation::TransformVector observations_;
  estimation::TransformVector selected_observations_;
  estimation::CorrectionResult registration_result_;
  estimation::WrenchReferenceSample last_reference_sample_;
  std::size_t unique_observation_count_ = 0U;
  std::uint64_t last_contact_source_frame_ = 0U;
  std::uint64_t last_guidance_source_frame_ = 0U;
  std::uint32_t reference_generation_ = 0U;
  bool has_last_contact_source_frame_ = false;
  bool has_last_guidance_source_frame_ = false;
  bool has_last_guidance_time_ = false;
  bool registration_started_ = false;
  bool has_state_ = false;
  Phase phase_ = Phase::kWaiting;
  ros::WallTime exploration_start_time_;
  ros::WallTime paper_insertion_end_time_;
  ros::WallTime last_guidance_time_;
  ros::Subscriber state_subscriber_;
  ros::Subscriber contact_subscriber_;
  ros::Subscriber wrench_subscriber_;
  ros::Publisher command_publisher_;
  ros::Publisher phase_publisher_;
  ros::Publisher reference_publisher_;
  ros::WallTimer task_timer_;
};

int main(int argc, char **argv) {
  ros::init(argc, argv, "contact_manifold_task");
  try {
    ContactManifoldTaskNode node(ros::NodeHandle{}, ros::NodeHandle{"~"});
    ros::spin();
  } catch (const std::exception &error) {
    ROS_FATAL_STREAM("contact_manifold_task: " << error.what());
    return 1;
  }
  return 0;
}
