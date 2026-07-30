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
#include <space_assembly_msgs/ContactState.h>
#include <space_assembly_msgs/TrajectoryCommand.h>
#include <std_msgs/Bool.h>
#include <std_msgs/String.h>
#include <std_srvs/Trigger.h>

#include <space_assembly_runtime/contact_manifold.h>

#include "space_assembly_estimation/contact_manifold.h"
#include "space_assembly_estimation/registration.h"

namespace {

namespace lie = space_assembly_common::lie_group;
namespace tcp_frame = space_assembly_common::tcp_frame;
namespace transformations = space_assembly_common::transformations;
namespace runtime_manifold = space_assembly_runtime::contact_manifold;
namespace estimation = space_assembly_estimation;

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegreesToRadians = kPi / 180.0;
constexpr double kPreflightNoContactDurationSeconds = 0.5;

struct TaskConfig {
  std::string manifold_path;
  double preapproach_z = 0.10;
  double contact_target_z = 0.001;
  double transfer_duration = 10.0;
  double approach_duration = 10.0;
  double exploration_z = 0.0;
  double exploration_radius = 0.005;
  double exploration_revolutions = 2.0;
  Eigen::Vector3d exploration_rotation_amplitude =
      Eigen::Vector3d(1.0, 1.0, 2.0) * kDegreesToRadians;
  double exploration_duration = 20.0;
  std::size_t exploration_waypoints = 80U;
  std::size_t registration_observations = 120U;
  double dedup_translation = 0.0002;
  double dedup_rotation = 0.1 * kDegreesToRadians;
  estimation::RegistrationOptions registration;
  estimation::CorrectionOptions correction;
  double insertion_z = -0.03;
  double insertion_duration = 5.0;
};

std::vector<double> requiredVector(const ros::NodeHandle &node,
                                   const std::string &name,
                                   std::size_t expected_size) {
  std::vector<double> values;
  if (!node.getParam(name, values) || values.size() != expected_size) {
    throw std::runtime_error(node.getNamespace() + "/" + name +
                             " must contain " + std::to_string(expected_size) +
                             " values");
  }
  for (double value : values) {
    if (!std::isfinite(value)) {
      throw std::runtime_error(node.getNamespace() + "/" + name +
                               " must contain finite values");
    }
  }
  return values;
}

TaskConfig loadTaskConfig(const ros::NodeHandle &private_node,
                          const ros::NodeHandle &experiment_root) {
  const ros::NodeHandle node(experiment_root, "online_contact_manifold");
  TaskConfig config;
  if (!private_node.getParam("manifold_path", config.manifold_path) &&
      !node.getParam("manifold_path", config.manifold_path)) {
    throw std::runtime_error(
        "online_contact_manifold/manifold_path is missing");
  }

  node.param("preapproach_z", config.preapproach_z, config.preapproach_z);
  node.param("contact_target_z", config.contact_target_z,
             config.contact_target_z);
  node.param("transfer_duration", config.transfer_duration,
             config.transfer_duration);
  node.param("approach_duration", config.approach_duration,
             config.approach_duration);
  node.param("exploration_z", config.exploration_z, config.exploration_z);
  node.param("exploration_radius", config.exploration_radius,
             config.exploration_radius);
  node.param("exploration_revolutions", config.exploration_revolutions,
             config.exploration_revolutions);
  node.param("exploration_duration", config.exploration_duration,
             config.exploration_duration);
  int exploration_waypoints = static_cast<int>(config.exploration_waypoints);
  node.param("exploration_waypoints", exploration_waypoints,
             exploration_waypoints);
  int registration_observations =
      static_cast<int>(config.registration_observations);
  node.param("registration_observations", registration_observations,
             registration_observations);
  node.param("dedup_translation", config.dedup_translation,
             config.dedup_translation);
  double dedup_rotation_degrees = config.dedup_rotation / kDegreesToRadians;
  node.param("dedup_rotation_deg", dedup_rotation_degrees,
             dedup_rotation_degrees);
  int registration_iterations =
      static_cast<int>(config.registration.iterations);
  node.param("registration_iterations", registration_iterations,
             registration_iterations);
  node.param("correction_alpha", config.correction.alpha,
             config.correction.alpha);
  node.param("max_translation_correction", config.correction.max_translation,
             config.correction.max_translation);
  double max_rotation_degrees =
      config.correction.max_rotation / kDegreesToRadians;
  node.param("max_rotation_correction_deg", max_rotation_degrees,
             max_rotation_degrees);
  node.param("insertion_z", config.insertion_z, config.insertion_z);
  node.param("insertion_duration", config.insertion_duration,
             config.insertion_duration);

  const std::vector<double> rotation_amplitude_degrees =
      requiredVector(node, "exploration_rotation_amplitude_deg", 3U);
  config.exploration_rotation_amplitude =
      Eigen::Vector3d(rotation_amplitude_degrees[0],
                      rotation_amplitude_degrees[1],
                      rotation_amplitude_degrees[2]) *
      kDegreesToRadians;
  if (exploration_waypoints <= 0 || registration_observations <= 0 ||
      registration_iterations <= 0) {
    throw std::runtime_error("online contact manifold counts must be positive");
  }
  config.exploration_waypoints =
      static_cast<std::size_t>(exploration_waypoints);
  config.registration_observations =
      static_cast<std::size_t>(registration_observations);
  config.dedup_rotation = dedup_rotation_degrees * kDegreesToRadians;
  config.registration.iterations =
      static_cast<std::size_t>(registration_iterations);
  config.correction.max_rotation = max_rotation_degrees * kDegreesToRadians;

  if (config.manifold_path.empty() || config.transfer_duration <= 0.0 ||
      config.approach_duration <= 0.0 || config.exploration_duration <= 0.0 ||
      config.insertion_duration <= 0.0 || config.exploration_radius <= 0.0 ||
      config.exploration_revolutions <= 0.0 || config.dedup_translation < 0.0 ||
      config.dedup_rotation < 0.0 || config.correction.alpha <= 0.0 ||
      config.correction.alpha > 1.0 ||
      config.correction.max_translation < 0.0 ||
      config.correction.max_rotation < 0.0) {
    throw std::runtime_error("online contact manifold task config is invalid");
  }
  return config;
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

    ros::NodeHandle public_node(interface_namespace_);
    state_subscriber_ = node_handle_.subscribe(
        "franka_states", 1, &ContactManifoldTaskNode::stateCallback, this);
    contact_subscriber_ =
        public_node.subscribe(interface_names_.contact_state, 10,
                              &ContactManifoldTaskNode::contactCallback, this);
    tare_state_subscriber_ = public_node.subscribe(
        interface_names_.contact_wrench_tare_ready, 1,
        &ContactManifoldTaskNode::tareStateCallback, this);
    command_publisher_ =
        public_node.advertise<space_assembly_msgs::TrajectoryCommand>(
            interface_names_.planner_command, 1, false);
    tare_client_ = public_node.serviceClient<std_srvs::Trigger>(
        interface_names_.contact_wrench_tare, true);
    phase_publisher_ =
        public_node.advertise<std_msgs::String>("estimation/state", 1, true);
    task_timer_ = node_handle_.createWallTimer(
        ros::WallDuration(0.05), &ContactManifoldTaskNode::taskTimerCallback,
        this);

    setPhase(Phase::kWaiting);
    ROS_INFO_STREAM("contact_manifold_task: loaded "
                    << manifold_->size() << " unique poses from "
                    << manifold_->sourceSampleCount() << " samples in "
                    << config_.manifold_path);
  }

private:
  enum class Phase { kWaiting, kApproach, kExplore, kInsert };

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
    std::string bias_id;
    Eigen::Matrix4d transform_base_bias = Eigen::Matrix4d::Identity();
    if (!runtime_manifold::loadBenchmarkBiasTransform(
            experiment_node, robot_profile_.base_frame_id,
            transform_base_aligned_attachment, requested_bias_id, &bias_id,
            &transform_base_bias, &detail)) {
      throw std::runtime_error("contact_manifold_task: " + detail);
    }
    transform_base_female_ =
        transform_base_bias * taught_transform_base_female;
    const lie::Vector6d initial_female_error = lie::logTransform(
        taught_transform_base_female.inverse() * transform_base_female_);
    ROS_INFO_STREAM("contact_manifold_task: benchmark bias="
                    << bias_id << ", initial_female_error="
                    << initial_female_error.transpose());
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
      if (!tare_requested_) {
        if (!tare_client_.exists()) {
          ROS_WARN_STREAM_THROTTLE(
              1.0, "contact_manifold_task: waiting for session tare service "
                       << interface_names_.contact_wrench_tare);
          return;
        }
        std_srvs::Trigger request;
        if (!tare_client_.call(request) || !request.response.success) {
          ROS_WARN_STREAM_THROTTLE(
              1.0, "contact_manifold_task: failed to start session tare");
          return;
        }
        tare_requested_ = true;
        has_clean_no_contact_ = false;
        ROS_INFO_STREAM("contact_manifold_task: "
                        << request.response.message
                        << "; waiting for corrected no-contact state");
        return;
      }
      if (!tare_ready_ || !has_clean_no_contact_ ||
          (ros::WallTime::now() - clean_no_contact_start_).toSec() <
              kPreflightNoContactDurationSeconds) {
        return;
      }
      startApproach();
      return;
    }
    if (phase_ != Phase::kExplore || registration_started_) {
      return;
    }
    const double elapsed =
        (ros::WallTime::now() - exploration_start_time_).toSec();
    if (elapsed < config_.exploration_duration) {
      return;
    }
    if (observations_.size() < config_.registration_observations) {
      ROS_WARN_STREAM_THROTTLE(
          1.0, "contact_manifold_task: exploration finished with "
                   << observations_.size() << "/"
                   << config_.registration_observations
                   << " required observations");
      return;
    }
    registration_started_ = true;
    runRegistration();
  }

  void startApproach() {
    const Eigen::Matrix4d preapproach = attachmentTarget(
        transform_base_female_, malePose(0.0, 0.0, config_.preapproach_z));
    const Eigen::Matrix4d contact_target = attachmentTarget(
        transform_base_female_, malePose(0.0, 0.0, config_.contact_target_z));
    publishMotion("contact_manifold_approach", {preapproach, contact_target},
                  {config_.transfer_duration, config_.approach_duration});
    setPhase(Phase::kApproach);
  }

  void
  contactCallback(const space_assembly_msgs::ContactStateConstPtr &message) {
    if (phase_ == Phase::kWaiting) {
      if (!tare_requested_ || !tare_ready_ || !message->valid ||
          message->in_contact) {
        has_clean_no_contact_ = false;
      } else if (!has_clean_no_contact_) {
        clean_no_contact_start_ = ros::WallTime::now();
        has_clean_no_contact_ = true;
      }
      return;
    }
    if (!message->valid || !has_state_) {
      return;
    }
    if (phase_ == Phase::kApproach) {
      if (!message->rising_edge) {
        return;
      }
      startExploration();
      return;
    }
    if (phase_ != Phase::kExplore || !message->in_contact ||
        (has_last_contact_source_frame_ &&
         message->source_frame_number == last_contact_source_frame_)) {
      return;
    }
    last_contact_source_frame_ = message->source_frame_number;
    has_last_contact_source_frame_ = true;

    const Eigen::Matrix4d observation =
        latest_transform_base_attachment_ *
        docking_interface_.transform_attachment_male;
    if (!observations_.empty()) {
      const lie::Vector6d delta =
          lie::logTransform(observations_.back().inverse() * observation);
      if (delta.head<3>().norm() < config_.dedup_translation &&
          delta.tail<3>().norm() < config_.dedup_rotation) {
        return;
      }
    }
    observations_.push_back(observation);
    ROS_INFO_STREAM_THROTTLE(1.0, "contact_manifold_task: observations "
                                      << observations_.size() << "/"
                                      << config_.registration_observations);
  }

  void tareStateCallback(const std_msgs::BoolConstPtr &message) {
    tare_ready_ = tare_requested_ && message->data;
    if (!tare_ready_) {
      has_clean_no_contact_ = false;
    }
  }

  void startExploration() {
    observations_.clear();
    has_last_contact_source_frame_ = false;
    registration_started_ = false;
    estimation::TransformVector targets;
    std::vector<double> durations;
    targets.reserve(config_.exploration_waypoints);
    durations.reserve(config_.exploration_waypoints);
    const double segment_duration =
        config_.exploration_duration /
        static_cast<double>(config_.exploration_waypoints);
    for (std::size_t index = 1U; index <= config_.exploration_waypoints;
         ++index) {
      const double progress =
          static_cast<double>(index) /
          static_cast<double>(config_.exploration_waypoints);
      const double phase =
          2.0 * kPi * config_.exploration_revolutions * progress;
      const double radius = config_.exploration_radius * progress;
      Eigen::Vector3d rotation_vector;
      rotation_vector << config_.exploration_rotation_amplitude.x() *
                             std::sin(phase),
          config_.exploration_rotation_amplitude.y() *
              std::sin(phase + 2.0 * kPi / 3.0),
          config_.exploration_rotation_amplitude.z() *
              std::sin(phase + 4.0 * kPi / 3.0);
      const Eigen::Matrix4d transform_female_male =
          malePose(radius * std::cos(phase), radius * std::sin(phase),
                   config_.exploration_z, rotation_vector);
      targets.push_back(
          attachmentTarget(transform_base_female_, transform_female_male));
      durations.push_back(segment_duration);
    }
    publishMotion("contact_manifold_explore", targets, durations);
    exploration_start_time_ = ros::WallTime::now();
    setPhase(Phase::kExplore);
  }

  void runRegistration() {
    const estimation::CorrectionResult result = estimation::correctFemalePose(
        observations_, transform_base_female_, *manifold_, config_.registration,
        config_.correction);
    transform_base_female_ = result.corrected_transform_base_female;
    const Eigen::Matrix4d insertion_target = attachmentTarget(
        transform_base_female_, malePose(0.0, 0.0, config_.insertion_z));
    publishMotion("contact_manifold_insert", {insertion_target},
                  {config_.insertion_duration});
    setPhase(Phase::kInsert);

    ROS_INFO_STREAM("contact_manifold_task: registration obs="
                    << observations_.size() << ", iterations="
                    << result.registration.iterations << ", mean_distance="
                    << result.registration.mean_projection_distance
                    << ", raw_delta=" << result.raw_delta.transpose()
                    << ", applied_delta=" << result.applied_delta.transpose());
  }

  Eigen::Matrix4d
  attachmentTarget(const Eigen::Matrix4d &transform_base_female,
                   const Eigen::Matrix4d &transform_female_male) const {
    return transform_base_female * transform_female_male *
           docking_interface_.transform_attachment_male.inverse();
  }

  void publishMotion(const std::string &command_id,
                     const estimation::TransformVector &targets,
                     const std::vector<double> &durations) {
    if (targets.size() != durations.size()) {
      throw std::runtime_error("contact manifold motion size mismatch");
    }
    space_assembly_msgs::TrajectoryCommand command;
    command.header.stamp = ros::Time::now();
    command.header.frame_id = robot_profile_.base_frame_id;
    command.command_id = command_id;
    command.mode = space_assembly_msgs::TrajectoryCommand::MODE_MULTI_CARTESIAN;
    command.target_type =
        space_assembly_msgs::TrajectoryCommand::TARGET_TYPE_ABSOLUTE;
    command.hold_last_point = true;
    command.waypoints.reserve(targets.size());
    for (std::size_t index = 0U; index < targets.size(); ++index) {
      space_assembly_msgs::CartesianWaypoint waypoint;
      waypoint.pose = transformations::poseFromTransform(targets[index]);
      waypoint.duration_from_previous = ros::Duration(durations[index]);
      command.waypoints.push_back(waypoint);
    }
    command_publisher_.publish(command);
    ROS_INFO_STREAM("contact_manifold_task: published "
                    << command_id << " with " << targets.size()
                    << " waypoint(s)");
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
    case Phase::kInsert:
      message.data = "insert";
      break;
    }
    phase_publisher_.publish(message);
    ROS_INFO_STREAM("contact_manifold_task: phase=" << message.data);
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  std::string interface_namespace_;
  space_assembly_common::InterfaceNames interface_names_;
  space_assembly_common::RobotKinematicsProfile robot_profile_;
  runtime_manifold::DockingInterfaceConfig docking_interface_;
  TaskConfig config_;
  std::unique_ptr<estimation::ContactManifold> manifold_;
  Eigen::Matrix4d transform_base_female_ = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d latest_transform_base_attachment_ =
      Eigen::Matrix4d::Identity();
  estimation::TransformVector observations_;
  std::uint64_t last_contact_source_frame_ = 0U;
  bool has_last_contact_source_frame_ = false;
  bool registration_started_ = false;
  bool has_state_ = false;
  bool tare_requested_ = false;
  bool tare_ready_ = false;
  bool has_clean_no_contact_ = false;
  Phase phase_ = Phase::kWaiting;
  ros::WallTime clean_no_contact_start_;
  ros::WallTime exploration_start_time_;
  ros::Subscriber state_subscriber_;
  ros::Subscriber contact_subscriber_;
  ros::Subscriber tare_state_subscriber_;
  ros::Publisher command_publisher_;
  ros::Publisher phase_publisher_;
  ros::ServiceClient tare_client_;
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
