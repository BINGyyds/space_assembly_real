#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <franka_msgs/FrankaState.h>
#include <ros/ros.h>
#include <space_assembly_common/geometry.h>
#include <space_assembly_common/robot_config.h>
#include <space_assembly_common/ros_utils.h>
#include <space_assembly_msgs/PlannerStatus.h>
#include <space_assembly_msgs/ReferenceTrajectory.h>
#include <space_assembly_msgs/TrajectoryCommand.h>
#include <xmlrpcpp/XmlRpcValue.h>

#include "space_assembly_runtime/contact_manifold.h"
#include "space_assembly_runtime/trajectory.h"

namespace tcp_frame = space_assembly_common::tcp_frame;
namespace transformations = space_assembly_common::transformations;
namespace lie = space_assembly_common::lie_group;
namespace math_utils = space_assembly_common::math_utils;
namespace trajectory_internal = space_assembly_runtime::trajectory_internal;
namespace contact_manifold = space_assembly_runtime::contact_manifold;

namespace {
constexpr const char *kRobotConfigRoot = "/space_assembly/config/robot";
constexpr const char *kExperimentConfigRoot =
    "/space_assembly/config/experiment";

struct BenchmarkTrajectoryPlan {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  YAML::Node cartesian_profile;
  std::string bias_set;
  std::string bias_id;
  Eigen::Vector3d command_offset_base = Eigen::Vector3d::Zero();
  double approach_duration = 0.0;
  bool adaptive_approach_duration = false;
};

// One explicit episode of an auxiliary-interface collection or probe: the
// spiral phase, the three rotation phases and the radius scale (the random
// quantities of the simulation collector) replace the profile randomization.
void applyExplicitSpiral(const space_assembly_msgs::TrajectoryCommand &command,
                         bool spiral_profile, YAML::Node *profile) {
  const auto &rotation_phase = command.spiral_rotation_phase;
  if (!spiral_profile || command.spiral_episode_count != 1U ||
      command.spiral_episode_start_index >= command.spiral_sequence_size ||
      !std::isfinite(command.spiral_phase) ||
      !std::isfinite(command.spiral_radius_scale) ||
      command.spiral_radius_scale <= 0.0 ||
      !std::all_of(rotation_phase.begin(), rotation_phase.end(),
                   [](double value) { return std::isfinite(value); })) {
    throw std::runtime_error(
        "explicit spiral requires one episode of a spiral_exploration "
        "profile, finite phases and a positive radius scale");
  }
  YAML::Node spiral = (*profile)["spiral"];
  for (const char *stage : {"stage1", "stage2"}) {
    if (!spiral[stage] || !spiral[stage]["radius"]) {
      throw std::runtime_error("explicit spiral requires stage radii");
    }
    spiral[stage]["radius"] =
        spiral[stage]["radius"].as<double>() * command.spiral_radius_scale;
  }
  spiral["episode_sampling"] = "legacy_random";
  spiral["random_phase"] = false;
  spiral["amplitude_jitter_ratio"] = 0.0;
  spiral["center_jitter_ratio"] = 0.0;
  spiral["episode_phase_step"] = 0.0;
  spiral["spiral_phase"] = command.spiral_phase;
  spiral["rotation_phase"] =
      std::vector<double>(rotation_phase.begin(), rotation_phase.end());
}
} // namespace

class CartesianPlannerNode {
public:
  CartesianPlannerNode(ros::NodeHandle node_handle,
                       ros::NodeHandle private_node_handle)
      : node_handle_(std::move(node_handle)),
        private_node_handle_(std::move(private_node_handle)),
        robot_profile_(loadRobotProfile()) {
    loadParameters();
    ros::NodeHandle public_node_handle(interface_namespace_);
    state_subscriber_ = node_handle_.subscribe(
        "franka_states", 1, &CartesianPlannerNode::stateCallback, this);
    command_subscriber_ = public_node_handle.subscribe(
        interface_names_.planner_command, 10,
        &CartesianPlannerNode::commandCallback, this);
    trajectory_publisher_ =
        public_node_handle.advertise<space_assembly_msgs::ReferenceTrajectory>(
            interface_names_.trajectory, 1, false);
    status_publisher_ =
        public_node_handle.advertise<space_assembly_msgs::PlannerStatus>(
            interface_names_.planner_status, 10);
    status_timer_ = node_handle_.createTimer(
        ros::Duration(1.0 / status_publish_rate_),
        &CartesianPlannerNode::statusTimerCallback, this);

    publishStatus("idle", 0.0F, "planner_ready");
    ROS_INFO_STREAM(
        "cartesian_planner: default trajectory = " << default_profile_);
  }

private:
  static space_assembly_common::RobotKinematicsProfile loadRobotProfile() {
    std::string detail;
    ros::NodeHandle robot_profile_nh(kRobotConfigRoot);
    space_assembly_common::RobotKinematicsProfile robot_profile;
    if (!space_assembly_common::loadRobotKinematicsProfile(
            robot_profile_nh, &robot_profile, &detail)) {
      throw std::runtime_error(
          "cartesian_planner failed to read fixed robot.yaml: " + detail);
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
          "cartesian_planner interface_namespace is invalid: " + detail);
    }

    ros::NodeHandle experiment_node(kExperimentConfigRoot);
    int schema_version = 0;
    if (!experiment_node.getParam("schema_version", schema_version) ||
        schema_version != 2) {
      throw std::runtime_error(
          "cartesian_planner requires experiment.yaml schema_version=2");
    }

    ros::NodeHandle trajectory_node(experiment_node, "trajectory");
    ros::NodeHandle planner_node(trajectory_node, "planner");

    planner_node.param<std::string>("backend", builder_config_.backend,
                                    "decoupled");
    trajectory_node.param<std::string>("default_profile", default_profile_,
                                       "circle_test");
    planner_node.param("trajectory_dt", builder_config_.trajectory_dt,
                       builder_config_.trajectory_dt);
    planner_node.param("trajectory_start_delay",
                       builder_config_.trajectory_start_delay,
                       builder_config_.trajectory_start_delay);
    planner_node.param("hold_last_point", builder_config_.hold_last_point,
                       builder_config_.hold_last_point);
    planner_node.param("prepend_current_pose_to_target_commands",
                       builder_config_.prepend_current_pose_to_target_commands,
                       builder_config_.prepend_current_pose_to_target_commands);
    planner_node.param("max_translation_delta",
                       builder_config_.max_translation_delta,
                       builder_config_.max_translation_delta);
    planner_node.param("max_rotation_delta", builder_config_.max_rotation_delta,
                       builder_config_.max_rotation_delta);
    planner_node.param("status_publish_rate", status_publish_rate_,
                       status_publish_rate_);
    planner_node.getParam("default_segment_durations",
                          builder_config_.default_segment_durations);

    builder_config_.base_frame_id = robot_profile_.base_frame_id;
    status_publish_rate_ = std::max(0.1, status_publish_rate_);
    profiles_ =
        space_assembly_runtime::readYamlParameter(trajectory_node, "profiles");
    if (!profiles_ || !profiles_.IsMap()) {
      throw std::runtime_error(
          "cartesian_planner selected trajectory config requires a `profiles` "
          "map");
    }
    ros::NodeHandle robot_node(kRobotConfigRoot);
    if (!contact_manifold::loadDockingInterfaceConfig(
            robot_node, robot_profile_.tcp.frame_id, &docking_interface_,
            &detail)) {
      throw std::runtime_error("cartesian_planner: " + detail);
    }
    if (!contact_manifold::loadOfflineContactManifoldConfig(
            experiment_node, docking_interface_.male_frame_id,
            &contact_manifold_config_, &detail)) {
      throw std::runtime_error("cartesian_planner: " + detail);
    }
    if (!contact_manifold::loadAlignedAttachmentPose(
            experiment_node, robot_profile_.base_frame_id,
            robot_profile_.tcp.frame_id, &transform_base_aligned_attachment_,
            &detail)) {
      throw std::runtime_error("cartesian_planner: " + detail);
    }
  }

  BenchmarkTrajectoryPlan
  benchmarkTrajectoryPlan(const YAML::Node &profile,
                          const std::string &requested_bias_set,
                          const std::string &requested_bias_id,
                          const Eigen::Matrix4d &start_transform,
                          double camera_bias_scale) const {
    if (!profile || !profile.IsMap() || !profile["mode"] ||
        profile["mode"].as<std::string>() != "benchmark" ||
        !profile["preapproach_distance"]) {
      throw std::runtime_error(
          "benchmark profile requires preapproach_distance");
    }
    const bool preapproach_only =
        profile["preapproach_only"]
            ? profile["preapproach_only"].as<bool>()
            : false;
    const std::string preapproach_frame =
        profile["preapproach_frame"]
            ? profile["preapproach_frame"].as<std::string>()
            : "base_z";
    const double preapproach_distance =
        profile["preapproach_distance"].as<double>();
    const bool has_fixed_approach_duration =
        static_cast<bool>(profile["approach_duration"]);
    const bool has_approach_min_duration =
        static_cast<bool>(profile["approach_min_duration"]);
    const bool has_approach_max_duration =
        static_cast<bool>(profile["approach_max_duration"]);
    const bool has_approach_max_translation_speed =
        static_cast<bool>(profile["approach_max_translation_speed"]);
    const bool has_approach_max_rotation_speed =
        static_cast<bool>(profile["approach_max_rotation_speed"]);
    const bool has_any_adaptive_approach_parameter =
        has_approach_min_duration || has_approach_max_duration ||
        has_approach_max_translation_speed || has_approach_max_rotation_speed;
    const bool has_adaptive_approach_timing =
        has_approach_min_duration && has_approach_max_duration &&
        has_approach_max_translation_speed && has_approach_max_rotation_speed;
    if ((has_any_adaptive_approach_parameter &&
         !has_adaptive_approach_timing) ||
        (has_fixed_approach_duration == has_adaptive_approach_timing)) {
      throw std::runtime_error(
          "benchmark profile requires exactly one complete approach timing "
          "mode: approach_duration or the four adaptive approach parameters");
    }
    double approach_duration = has_fixed_approach_duration
                                   ? profile["approach_duration"].as<double>()
                                   : 0.0;
    const double insertion_duration = profile["insertion_duration"]
                                          ? profile["insertion_duration"]
                                                .as<double>()
                                          : 0.0;
    const Eigen::Vector3d command_offset_base =
        profile["command_offset_base"]
            ? trajectory_internal::yamlVector3(
                  profile["command_offset_base"],
                  "benchmark profile command_offset_base")
            : Eigen::Vector3d::Zero();
    if ((preapproach_frame != "base_z" &&
         preapproach_frame != "female_z") ||
        !std::isfinite(preapproach_distance) || preapproach_distance <= 0.0 ||
        (has_fixed_approach_duration &&
         (!std::isfinite(approach_duration) || approach_duration <= 0.0)) ||
        !std::isfinite(insertion_duration) ||
        (!preapproach_only && insertion_duration <= 0.0) ||
        !command_offset_base.allFinite()) {
      throw std::runtime_error(
          "benchmark motion durations, preapproach settings and command "
          "offset are invalid");
    }

    if (!docking_interface_.complete()) {
      throw std::runtime_error(
          "benchmark requires measured "
          "robot.yaml/docking_interface/position_attachment_male");
    }
    const Eigen::Matrix4d transform_base_taught_female =
        contact_manifold::deriveBaseFemaleTransform(
            transform_base_aligned_attachment_,
            docking_interface_.transform_attachment_male);
    std::string bias_set;
    std::string bias_id;
    Eigen::Matrix4d transform_target_bias = Eigen::Matrix4d::Identity();
    std::string detail;
    if (!contact_manifold::loadBenchmarkTargetBiasTransform(
            ros::NodeHandle(kExperimentConfigRoot),
            robot_profile_.base_frame_id, transform_base_aligned_attachment_,
            transform_base_taught_female, requested_bias_set,
            requested_bias_id, &bias_set, &bias_id, &transform_target_bias,
            &detail, camera_bias_scale)) {
      throw std::runtime_error("cartesian_planner: " + detail);
    }
    // Bxx 在female目标系中右乘；再用同一安装外参反推attachment控制目标。
    const Eigen::Matrix4d transform_base_estimated_aligned_attachment =
        transform_base_taught_female * transform_target_bias *
        docking_interface_.transform_attachment_male.inverse();

    // Keep aligned_attachment_pose as the physical/evaluation target. This
    // base-frame offset affects only the command trajectory.
    Eigen::Matrix4d transform_base_commanded_attachment =
        transform_base_estimated_aligned_attachment;
    transform_base_commanded_attachment.block<3, 1>(0, 3) +=
        command_offset_base;

    Eigen::Matrix4d transform_base_preapproach = Eigen::Matrix4d::Identity();
    if (preapproach_frame == "female_z") {
      Eigen::Matrix4d transform_female_preapproach_male =
          Eigen::Matrix4d::Identity();
      transform_female_preapproach_male(2, 3) = preapproach_distance;
      transform_base_preapproach =
          transform_base_taught_female * transform_target_bias *
          transform_female_preapproach_male *
          docking_interface_.transform_attachment_male.inverse();
      transform_base_preapproach.block<3, 1>(0, 3) += command_offset_base;
    } else {
      // 普通benchmark保持原有语义：沿base +z移动到预接近点。
      transform_base_preapproach = transform_base_commanded_attachment;
      transform_base_preapproach(2, 3) += preapproach_distance;
    }

    if (has_adaptive_approach_timing) {
      approach_duration = space_assembly_runtime::adaptiveQuinticDuration(
          start_transform, transform_base_preapproach,
          profile["approach_min_duration"].as<double>(),
          profile["approach_max_duration"].as<double>(),
          profile["approach_max_translation_speed"].as<double>(),
          profile["approach_max_rotation_speed"].as<double>());
    }

    YAML::Node cartesian_profile(YAML::NodeType::Map);
    cartesian_profile["mode"] = "multi_cartesian";
    cartesian_profile["frame_id"] = robot_profile_.base_frame_id;
    cartesian_profile["orientation_type"] = "rotation_vector";
    cartesian_profile["prepend_current_pose"] = true;
    cartesian_profile["segment_durations"].push_back(approach_duration);
    if (!preapproach_only) {
      cartesian_profile["segment_durations"].push_back(insertion_duration);
    }
    if (profile["hold_last_point"]) {
      cartesian_profile["hold_last_point"] =
          profile["hold_last_point"].as<bool>();
    }
    if (profile["trajectory_dt"]) {
      cartesian_profile["trajectory_dt"] =
          profile["trajectory_dt"].as<double>();
    }
    std::vector<Eigen::Matrix4d, Eigen::aligned_allocator<Eigen::Matrix4d>>
        waypoints{transform_base_preapproach};
    if (!preapproach_only) {
      waypoints.push_back(transform_base_commanded_attachment);
    }
    for (const Eigen::Matrix4d &waypoint : waypoints) {
      YAML::Node waypoint_node(YAML::NodeType::Map);
      waypoint_node["position"] =
          math_utils::vectorToStd(waypoint.block<3, 1>(0, 3));
      waypoint_node["orientation"] =
          math_utils::vectorToStd(lie::logRotation(waypoint.block<3, 3>(0, 0)));
      cartesian_profile["waypoints"].push_back(waypoint_node);
    }

    BenchmarkTrajectoryPlan plan;
    plan.cartesian_profile = cartesian_profile;
    plan.bias_set = bias_set;
    plan.bias_id = bias_id;
    plan.command_offset_base = command_offset_base;
    plan.approach_duration = approach_duration;
    plan.adaptive_approach_duration = has_adaptive_approach_timing;
    return plan;
  }

  void stateCallback(const franka_msgs::FrankaStateConstPtr &message) {
    latest_state_ = *message;
    has_state_ = true;
  }

  void commandCallback(
      const space_assembly_msgs::TrajectoryCommandConstPtr &message) {
    active_command_id_ = message->command_id.empty() ? "trajectory_command"
                                                     : message->command_id;
    publishStatus("planning", 0.1F, "command_received");
    if (!has_state_) {
      publishStatus("error", 0.0F, "missing_franka_state");
      return;
    }

    try {
      space_assembly_runtime::CartesianTrajectoryRequest request;
      request.command = *message;
      request.start_transform = currentTcpTransform();
      std::string resolved_profile_name;
      bool spiral_collection_profile = false;
      bool benchmark_profile = false;
      std::uint32_t spiral_sequence_size = 0U;
      std::uint32_t spiral_sequence_index = 0U;
      if (message->mode ==
          space_assembly_msgs::TrajectoryCommand::MODE_PROFILE) {
        const std::string profile_name = message->profile_name.empty()
                                             ? default_profile_
                                             : message->profile_name;
        resolved_profile_name = profile_name;
        const YAML::Node configured_profile = profiles_[profile_name];
        if (!configured_profile) {
          throw std::runtime_error("unknown trajectory profile: " +
                                   profile_name);
        }
        spiral_collection_profile =
            configured_profile["mode"] &&
            configured_profile["mode"].as<std::string>() ==
                "spiral_exploration";
        benchmark_profile =
            configured_profile["mode"] &&
            configured_profile["mode"].as<std::string>() == "benchmark";
        request.profile = YAML::Clone(configured_profile);
        if (message->spiral_explicit) {
          applyExplicitSpiral(*message, spiral_collection_profile,
                              &request.profile);
        }
        if (message->spiral_episode_count > 0U) {
          if (!spiral_collection_profile) {
            throw std::runtime_error(
                "spiral_episode_count requires a spiral_exploration profile");
          }
          const int configured_episodes =
              message->spiral_explicit
                  ? static_cast<int>(message->spiral_sequence_size)
                  : request.profile["spiral"]["episodes"].as<int>();
          if (configured_episodes <= 0 ||
              message->spiral_episode_start_index >=
                  static_cast<std::uint32_t>(configured_episodes) ||
              message->spiral_episode_count >
                  static_cast<std::uint32_t>(configured_episodes) -
                      message->spiral_episode_start_index) {
            throw std::runtime_error("spiral episode chunk is out of range");
          }
          request.profile["spiral"]["episodes"] = message->spiral_episode_count;
          request.profile["spiral"]["episode_schedule_size"] =
              configured_episodes;
          request.profile["spiral"]["episode_start_index"] =
              message->spiral_episode_start_index;
          request.profile["spiral"]["include_entry"] =
              message->spiral_episode_start_index == 0U;
          spiral_sequence_size =
              static_cast<std::uint32_t>(configured_episodes);
          spiral_sequence_index = message->spiral_episode_start_index;
        }
        if (benchmark_profile) {
          const BenchmarkTrajectoryPlan benchmark_plan =
              benchmarkTrajectoryPlan(request.profile, message->bias_set,
                                      message->bias_id,
                                      request.start_transform,
                                      message->camera_bias_scale == 0.0 ? 1.0 : message->camera_bias_scale);
          request.profile = benchmark_plan.cartesian_profile;
          ROS_INFO_STREAM("cartesian_planner: applied benchmark "
                          "bias=" << benchmark_plan.bias_set << "/"
                          << benchmark_plan.bias_id << ", command_offset_base=["
                          << benchmark_plan.command_offset_base.transpose()
                          << "] m, approach_duration="
                          << benchmark_plan.approach_duration << " s ("
                          << (benchmark_plan.adaptive_approach_duration
                                  ? "adaptive"
                                  : "fixed")
                          << ")");
        } else if ((!message->bias_set.empty() || !message->bias_id.empty()) &&
                   !spiral_collection_profile) {
          throw std::runtime_error(
              "bias_set/bias_id are only supported by benchmark and "
              "spiral_exploration profiles");
        }
        if (spiral_collection_profile) {
          if (!docking_interface_.complete()) {
            throw std::runtime_error(
                profile_name +
                " requires measured "
                "robot.yaml/docking_interface/position_attachment_male");
          }
          request.spiral_interface_frames_configured = true;
          request.transform_attachment_male =
              docking_interface_.transform_attachment_male;
          const Eigen::Matrix4d taught_transform_base_female =
              contact_manifold::deriveBaseFemaleTransform(
                  transform_base_aligned_attachment_,
                  docking_interface_.transform_attachment_male);
          request.transform_base_female = taught_transform_base_female;
          if (!message->bias_set.empty() || !message->bias_id.empty()) {
            std::string resolved_bias_set;
            std::string resolved_bias_id;
            Eigen::Matrix4d transform_target_bias = Eigen::Matrix4d::Identity();
            std::string detail;
            if (!contact_manifold::loadBenchmarkTargetBiasTransform(
                    ros::NodeHandle(kExperimentConfigRoot),
                    robot_profile_.base_frame_id,
                    transform_base_aligned_attachment_,
                    taught_transform_base_female, message->bias_set,
                    message->bias_id, &resolved_bias_set, &resolved_bias_id,
                    &transform_target_bias, &detail,
                    message->camera_bias_scale == 0.0 ? 1.0 : message->camera_bias_scale)) {
              throw std::runtime_error("cartesian_planner: " + detail);
            }
            request.transform_base_female =
                taught_transform_base_female * transform_target_bias;
            ROS_INFO_STREAM("cartesian_planner: applied spiral bias="
                            << resolved_bias_set << "/" << resolved_bias_id);
          }
        }
      } else if (!message->bias_set.empty() || !message->bias_id.empty() ||
                 message->spiral_episode_count > 0U) {
        throw std::runtime_error(
            "bias_set, bias_id and spiral_episode_count require mode=profile");
      }

      const space_assembly_runtime::CartesianTrajectoryBuilder builder(
          builder_config_);
      auto trajectory = builder.build(request);
      if (spiral_collection_profile) {
        trajectory.trajectory_id = resolved_profile_name;
        trajectory.sequence_index = spiral_sequence_index;
        trajectory.sequence_size = spiral_sequence_size;
      }
      trajectory_publisher_.publish(trajectory);
      publishStatus("ready", 1.0F, "trajectory_published");
      ROS_INFO_STREAM("cartesian_planner: published `"
                      << trajectory.trajectory_id << "` with "
                      << trajectory.points.size() << " points");
    } catch (const std::exception &error) {
      publishStatus("error", 0.0F, error.what());
      ROS_ERROR_STREAM("cartesian_planner: " << error.what());
    }
  }

  Eigen::Matrix4d currentTcpTransform() const {
    const Eigen::Matrix4d transform_base_ee =
        transformations::transformFromFrankaArray(latest_state_.O_T_EE);
    return tcp_frame::transformBaseTcp(transform_base_ee,
                                       robot_profile_.tcp.transform_ee_tcp);
  }

  void statusTimerCallback(const ros::TimerEvent &) {
    publishStatus(status_state_, status_progress_, status_detail_);
  }

  void publishStatus(const std::string &state, float progress,
                     const std::string &detail) {
    status_state_ = state;
    status_progress_ = std::max(0.0F, std::min(1.0F, progress));
    status_detail_ = detail;
    space_assembly_msgs::PlannerStatus message;
    message.header.stamp = ros::Time::now();
    message.state = status_state_;
    message.progress = status_progress_;
    message.active_command_id = active_command_id_;
    message.detail = status_detail_;
    status_publisher_.publish(message);
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  std::string interface_namespace_;
  space_assembly_common::InterfaceNames interface_names_;
  const space_assembly_common::RobotKinematicsProfile robot_profile_;
  std::string default_profile_;
  double status_publish_rate_ = 2.0;
  space_assembly_runtime::CartesianTrajectoryBuilderConfig builder_config_;
  YAML::Node profiles_;
  contact_manifold::DockingInterfaceConfig docking_interface_;
  contact_manifold::OfflineContactManifoldConfig contact_manifold_config_;
  Eigen::Matrix4d transform_base_aligned_attachment_ =
      Eigen::Matrix4d::Identity();
  franka_msgs::FrankaState latest_state_;
  bool has_state_ = false;
  std::string active_command_id_;
  std::string status_state_ = "idle";
  float status_progress_ = 0.0F;
  std::string status_detail_ = "planner_ready";
  ros::Subscriber state_subscriber_;
  ros::Subscriber command_subscriber_;
  ros::Publisher trajectory_publisher_;
  ros::Publisher status_publisher_;
  ros::Timer status_timer_;
};

int main(int argc, char **argv) {
  ros::init(argc, argv, "cartesian_planner");
  try {
    CartesianPlannerNode node(ros::NodeHandle{}, ros::NodeHandle{"~"});
    ros::spin();
  } catch (const std::exception &error) {
    ROS_FATAL_STREAM("cartesian_planner: " << error.what());
    return 1;
  }
  return 0;
}
