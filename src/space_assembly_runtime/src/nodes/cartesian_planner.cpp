#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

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
constexpr double kDegreesToRadians = 3.14159265358979323846 / 180.0;

Eigen::Matrix4d
transformFromPositionRotationVector(const Eigen::Vector3d &position,
                                    const Eigen::Vector3d &rotation_vector) {
  Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
  transform.block<3, 3>(0, 0) = lie::expRotation(rotation_vector);
  transform.block<3, 1>(0, 3) = position;
  return transform;
}

Eigen::Matrix4d
transformFromPositionRpyDegrees(const Eigen::Vector3d &position,
                                const Eigen::Vector3d &rpy_degrees) {
  Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
  transform.block<3, 3>(0, 0) = trajectory_internal::rotationFromRollPitchYaw(
      rpy_degrees * kDegreesToRadians);
  transform.block<3, 1>(0, 3) = position;
  return transform;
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
        schema_version != 1) {
      throw std::runtime_error(
          "cartesian_planner requires experiment.yaml schema_version=1");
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
    benchmark_config_ =
        space_assembly_runtime::readYamlParameter(experiment_node, "benchmark");

    ros::NodeHandle robot_node(kRobotConfigRoot);
    if (!contact_manifold::loadDockingInterfaceConfig(
            robot_node, robot_profile_.tcp.frame_id, &docking_interface_,
            &detail)) {
      throw std::runtime_error("cartesian_planner: " + detail);
    }
    if (!contact_manifold::loadOfflineContactManifoldConfig(
            experiment_node, docking_interface_.peg_frame_id,
            &contact_manifold_config_, &detail)) {
      throw std::runtime_error("cartesian_planner: " + detail);
    }
    if (!contact_manifold::loadApprovedAttachmentTarget(
            experiment_node, robot_profile_.base_frame_id,
            robot_profile_.tcp.frame_id, &transform_base_attachment_target_,
            &detail)) {
      throw std::runtime_error("cartesian_planner: " + detail);
    }
  }

  YAML::Node biasedBenchmarkProfile(const YAML::Node &profile,
                                    const std::string &requested_bias_id,
                                    std::string *resolved_bias_id) const {
    if (!benchmark_config_ || !benchmark_config_.IsMap()) {
      throw std::runtime_error("benchmark configuration is missing");
    }
    if (!profile["frame_id"] ||
        profile["frame_id"].as<std::string>() != robot_profile_.base_frame_id ||
        !profile["orientation_type"] ||
        profile["orientation_type"].as<std::string>() != "rotation_vector" ||
        !profile["waypoints"] || !profile["waypoints"].IsSequence() ||
        profile["waypoints"].size() == 0U) {
      throw std::runtime_error(
          "benchmark profile requires absolute rotation-vector waypoints");
    }

    const YAML::Node last_waypoint =
        profile["waypoints"][profile["waypoints"].size() - 1U];
    const Eigen::Vector3d profile_target_position =
        trajectory_internal::yamlVector3(last_waypoint["position"],
                                         "benchmark final position");
    const Eigen::Vector3d profile_target_rotation =
        trajectory_internal::yamlVector3(last_waypoint["orientation"],
                                         "benchmark final orientation");
    if (!profile_target_position.allFinite() ||
        !profile_target_rotation.allFinite()) {
      throw std::runtime_error("benchmark final waypoint must be finite");
    }
    const Eigen::Matrix4d transform_base_profile_target =
        transformFromPositionRotationVector(profile_target_position,
                                            profile_target_rotation);
    if (lie::logTransform(transform_base_attachment_target_.inverse() *
                          transform_base_profile_target)
            .norm() > 1.0e-6) {
      throw std::runtime_error(
          "benchmark final waypoint does not match ground_truth_target");
    }

    const YAML::Node camera = benchmark_config_["virtual_camera"];
    if (!camera || !camera.IsMap() || !camera["frame_id"] ||
        camera["frame_id"].as<std::string>() !=
            robot_profile_.base_frame_id ||
        !camera["observation_height"] ||
        !camera["orientation_rpy_deg"]) {
      throw std::runtime_error(
          "benchmark virtual_camera must define a base-frame observation");
    }
    const double observation_height = camera["observation_height"].as<double>();
    const Eigen::Vector3d camera_rpy_degrees =
        trajectory_internal::yamlVector3(
            camera["orientation_rpy_deg"],
            "benchmark.virtual_camera.orientation_rpy_deg");
    if (!std::isfinite(observation_height) || observation_height <= 0.0 ||
        !camera_rpy_degrees.allFinite()) {
      throw std::runtime_error("benchmark virtual_camera must be finite");
    }
    Eigen::Vector3d camera_position =
        transform_base_attachment_target_.block<3, 1>(0, 3);
    camera_position.z() += observation_height;
    const Eigen::Matrix4d transform_base_camera =
        transformFromPositionRpyDegrees(camera_position, camera_rpy_degrees);

    const std::string default_bias_id =
        benchmark_config_["default_bias_id"]
            ? benchmark_config_["default_bias_id"].as<std::string>()
            : std::string{"B00"};
    const std::string bias_id =
        requested_bias_id.empty() ? default_bias_id : requested_bias_id;
    const YAML::Node bias_profiles = benchmark_config_["bias_profiles"];
    if (!bias_profiles || !bias_profiles.IsMap()) {
      throw std::runtime_error("benchmark bias_profiles map is missing");
    }
    const YAML::Node bias = bias_profiles[bias_id];
    if (!bias || !bias.IsMap()) {
      throw std::runtime_error("unknown benchmark bias profile: " + bias_id);
    }
    const Eigen::Vector3d bias_translation = trajectory_internal::yamlVector3(
        bias["translation_camera"],
        "benchmark.bias_profiles." + bias_id + ".translation_camera");
    const Eigen::Vector3d bias_rpy_degrees = trajectory_internal::yamlVector3(
        bias["rpy_camera_deg"],
        "benchmark.bias_profiles." + bias_id + ".rpy_camera_deg");
    if (!bias_translation.allFinite() || !bias_rpy_degrees.allFinite()) {
      throw std::runtime_error("benchmark bias profile must be finite");
    }
    if (resolved_bias_id != nullptr) {
      *resolved_bias_id = bias_id;
    }
    if (bias_translation.isZero(0.0) && bias_rpy_degrees.isZero(0.0)) {
      return YAML::Clone(profile);
    }

    const Eigen::Matrix4d transform_camera_bias =
        transformFromPositionRpyDegrees(bias_translation, bias_rpy_degrees);
    // 虚拟相机固定在真实 attachment 目标原点的世界 +z 上方，光轴方向由配置
    // 给定。在相机 frame 左乘视线偏差，先得到唯一的估计 attachment 目标。
    const Eigen::Matrix4d transform_base_observation_bias =
        transform_base_camera * transform_camera_bias *
        transform_base_camera.inverse();
    const Eigen::Matrix4d transform_base_estimated_target =
        transform_base_observation_bias * transform_base_attachment_target_;

    YAML::Node output = YAML::Clone(profile);
    for (std::size_t index = 0; index < output["waypoints"].size(); ++index) {
      YAML::Node waypoint = output["waypoints"][index];
      const Eigen::Vector3d waypoint_position =
          trajectory_internal::yamlVector3(waypoint["position"],
                                           "benchmark waypoint position");
      const Eigen::Vector3d waypoint_rotation =
          trajectory_internal::yamlVector3(waypoint["orientation"],
                                           "benchmark waypoint orientation");
      if (!waypoint_position.allFinite() || !waypoint_rotation.allFinite()) {
        throw std::runtime_error("benchmark waypoints must be finite");
      }
      const Eigen::Matrix4d transform_base_waypoint =
          transformFromPositionRotationVector(waypoint_position,
                                              waypoint_rotation);
      // 保留 waypoint 相对真实最终目标的世界系位置偏移，避免相机角度偏差
      // 旋转当前 benchmark 的世界 z 接近方向；姿态相对量仍跟随估计目标。
      Eigen::Matrix4d transform_base_estimated_waypoint =
          Eigen::Matrix4d::Identity();
      transform_base_estimated_waypoint.block<3, 3>(0, 0) =
          transform_base_estimated_target.block<3, 3>(0, 0) *
          transform_base_attachment_target_.block<3, 3>(0, 0).transpose() *
          transform_base_waypoint.block<3, 3>(0, 0);
      transform_base_estimated_waypoint.block<3, 1>(0, 3) =
          transform_base_estimated_target.block<3, 1>(0, 3) +
          waypoint_position - profile_target_position;
      waypoint["position"] = math_utils::vectorToStd(
          transform_base_estimated_waypoint.block<3, 1>(0, 3));
      waypoint["orientation"] = math_utils::vectorToStd(lie::logRotation(
          transform_base_estimated_waypoint.block<3, 3>(0, 0)));
    }
    return output;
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
        request.profile = YAML::Clone(configured_profile);
        if (profile_name == "benchmark") {
          std::string resolved_bias_id;
          request.profile =
              biasedBenchmarkProfile(request.profile, message->bias_id,
                                     &resolved_bias_id);
          ROS_INFO_STREAM(
              "cartesian_planner: applied fixed benchmark camera "
              "observation, bias="
              << resolved_bias_id);
        } else if (!message->bias_id.empty()) {
          throw std::runtime_error(
              "bias_id is only supported by the benchmark profile");
        }
        if (spiral_collection_profile) {
          if (!docking_interface_.complete()) {
            throw std::runtime_error(
                profile_name +
                " requires measured "
                "robot.yaml/docking_interface/position_attachment_peg");
          }
          request.spiral_interface_frames_configured = true;
          request.transform_attachment_peg =
              docking_interface_.transform_attachment_peg;
          request.spiral_reference_transform =
              contact_manifold::deriveBaseHoleTransform(
                  transform_base_attachment_target_,
                  docking_interface_.transform_attachment_peg);
        }
      } else if (!message->bias_id.empty()) {
        throw std::runtime_error(
            "bias_id requires mode=profile and profile_name=benchmark");
      }

      const space_assembly_runtime::CartesianTrajectoryBuilder builder(
          builder_config_);
      auto trajectory = builder.build(request);
      if (spiral_collection_profile) {
        trajectory.trajectory_id = resolved_profile_name;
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
  YAML::Node benchmark_config_;
  contact_manifold::DockingInterfaceConfig docking_interface_;
  contact_manifold::OfflineContactManifoldConfig contact_manifold_config_;
  Eigen::Matrix4d transform_base_attachment_target_ =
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
