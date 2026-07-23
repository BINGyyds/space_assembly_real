#include <algorithm>
#include <cmath>
#include <memory>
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
#include "space_assembly_runtime/joint_ptp.h"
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
constexpr const char *kAdmittanceConfigRoot =
    "/space_assembly/config/control/admittance";
constexpr double kDegreesToRadians = 3.14159265358979323846 / 180.0;

struct BenchmarkTrajectoryPlan {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  YAML::Node cartesian_profile;
  Eigen::Matrix4d preapproach_transform = Eigen::Matrix4d::Identity();
  space_assembly_runtime::JointVector7d ik_seed =
      space_assembly_runtime::JointVector7d::Zero();
  double joint_ptp_duration = 0.0;
  std::string bias_id;
};

template <typename ArrayLike>
space_assembly_runtime::JointVector7d jointVector(const ArrayLike &values) {
  space_assembly_runtime::JointVector7d result;
  for (std::size_t index = 0; index < 7U; ++index) {
    result[static_cast<Eigen::Index>(index)] = values[index];
  }
  return result;
}

space_assembly_runtime::JointVector7d
jointVectorParameter(const ros::NodeHandle &node_handle,
                     const std::string &name) {
  std::vector<double> values;
  if (!node_handle.getParam(name, values) || values.size() != 7U) {
    throw std::runtime_error(node_handle.getNamespace() + "/" + name +
                             " must contain seven values");
  }
  const auto result = jointVector(values);
  if (!result.allFinite()) {
    throw std::runtime_error(node_handle.getNamespace() + "/" + name +
                             " must be finite");
  }
  return result;
}

space_assembly_runtime::JointVector7d
yamlJointVector(const YAML::Node &node, const std::string &field_name) {
  if (!node || !node.IsSequence() || node.size() != 7U) {
    throw std::runtime_error(field_name + " must contain seven values");
  }
  space_assembly_runtime::JointVector7d result;
  for (std::size_t index = 0; index < 7U; ++index) {
    result[static_cast<Eigen::Index>(index)] = node[index].as<double>();
  }
  if (!result.allFinite()) {
    throw std::runtime_error(field_name + " must be finite");
  }
  return result;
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
    benchmark_config_ =
        space_assembly_runtime::readYamlParameter(experiment_node, "benchmark");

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

    std::string robot_description;
    if (!node_handle_.getParam("/robot_description", robot_description) ||
        robot_description.empty()) {
      throw std::runtime_error(
          "cartesian_planner requires /robot_description for benchmark IK");
    }
    ros::NodeHandle joint_reference_node(kAdmittanceConfigRoot);
    space_assembly_runtime::JointPtpPlannerConfig joint_ptp_config;
    joint_ptp_config.base_frame_id = robot_profile_.base_frame_id;
    joint_ptp_config.kinematic_tip_frame_id =
        robot_profile_.kinematic_tip_frame_id;
    joint_ptp_config.joint_names.assign(robot_profile_.joint_names.begin(),
                                        robot_profile_.joint_names.end());
    joint_ptp_config.transform_ee_tcp = robot_profile_.tcp.transform_ee_tcp;
    joint_ptp_config.position_lower = jointVectorParameter(
        joint_reference_node, "joint_reference/position_lower");
    joint_ptp_config.position_upper = jointVectorParameter(
        joint_reference_node, "joint_reference/position_upper");
    joint_ptp_planner_ =
        std::make_unique<space_assembly_runtime::JointPtpPlanner>(
            robot_description, std::move(joint_ptp_config));
  }

  BenchmarkTrajectoryPlan
  benchmarkTrajectoryPlan(const YAML::Node &profile,
                          const std::string &requested_bias_id) const {
    if (!benchmark_config_ || !benchmark_config_.IsMap()) {
      throw std::runtime_error("benchmark configuration is missing");
    }
    if (!profile || !profile.IsMap() || !profile["mode"] ||
        profile["mode"].as<std::string>() != "benchmark" ||
        !profile["preapproach_distance"] || !profile["joint_ptp_duration"] ||
        !profile["insertion_duration"] || !profile["ik_seed_joint_position"]) {
      throw std::runtime_error(
          "benchmark profile requires preapproach_distance, "
          "joint_ptp_duration, insertion_duration and "
          "ik_seed_joint_position");
    }
    const double preapproach_distance =
        profile["preapproach_distance"].as<double>();
    const double joint_ptp_duration =
        profile["joint_ptp_duration"].as<double>();
    const double insertion_duration =
        profile["insertion_duration"].as<double>();
    const auto ik_seed = yamlJointVector(profile["ik_seed_joint_position"],
                                         "benchmark.ik_seed_joint_position");
    if (!std::isfinite(preapproach_distance) || preapproach_distance <= 0.0 ||
        !std::isfinite(joint_ptp_duration) || joint_ptp_duration <= 0.0 ||
        !std::isfinite(insertion_duration) || insertion_duration <= 0.0) {
      throw std::runtime_error(
          "benchmark motion durations and preapproach distance must be "
          "finite and positive");
    }

    const YAML::Node camera = benchmark_config_["virtual_camera"];
    if (!camera || !camera.IsMap() || !camera["frame_id"] ||
        camera["frame_id"].as<std::string>() != robot_profile_.base_frame_id ||
        !camera["observation_height"] || !camera["orientation_rpy_deg"]) {
      throw std::runtime_error(
          "benchmark virtual_camera must define a base-frame observation");
    }
    const double observation_height = camera["observation_height"].as<double>();
    const Eigen::Vector3d camera_rpy_degrees = trajectory_internal::yamlVector3(
        camera["orientation_rpy_deg"],
        "benchmark.virtual_camera.orientation_rpy_deg");
    if (!std::isfinite(observation_height) || observation_height <= 0.0 ||
        !camera_rpy_degrees.allFinite()) {
      throw std::runtime_error("benchmark virtual_camera must be finite");
    }
    Eigen::Vector3d camera_position =
        transform_base_aligned_attachment_.block<3, 1>(0, 3);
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
    const Eigen::Matrix4d transform_camera_bias =
        transformFromPositionRpyDegrees(bias_translation, bias_rpy_degrees);
    // 虚拟相机固定在示教对准 attachment 原点的世界 +z 上方，光轴方向由配置
    // 给定。在相机 frame 左乘视线偏差，得到估计的对准 attachment 位姿。
    const Eigen::Matrix4d transform_base_observation_bias =
        transform_base_camera * transform_camera_bias *
        transform_base_camera.inverse();
    const Eigen::Matrix4d transform_base_estimated_aligned_attachment =
        transform_base_observation_bias * transform_base_aligned_attachment_;

    // 预接近点只由本轮 bias 对应的估计目标生成：世界 +z
    // 上方固定距离，姿态与估计目标相同。
    Eigen::Matrix4d transform_base_preapproach =
        transform_base_estimated_aligned_attachment;
    transform_base_preapproach(2, 3) += preapproach_distance;

    YAML::Node cartesian_profile(YAML::NodeType::Map);
    cartesian_profile["mode"] = "multi_cartesian";
    cartesian_profile["frame_id"] = robot_profile_.base_frame_id;
    cartesian_profile["orientation_type"] = "rotation_vector";
    cartesian_profile["prepend_current_pose"] = false;
    cartesian_profile["segment_durations"].push_back(insertion_duration);
    if (profile["hold_last_point"]) {
      cartesian_profile["hold_last_point"] =
          profile["hold_last_point"].as<bool>();
    }
    if (profile["trajectory_dt"]) {
      cartesian_profile["trajectory_dt"] =
          profile["trajectory_dt"].as<double>();
    }
    for (const Eigen::Matrix4d &waypoint :
         {transform_base_preapproach,
          transform_base_estimated_aligned_attachment}) {
      YAML::Node waypoint_node(YAML::NodeType::Map);
      waypoint_node["position"] =
          math_utils::vectorToStd(waypoint.block<3, 1>(0, 3));
      waypoint_node["orientation"] =
          math_utils::vectorToStd(lie::logRotation(waypoint.block<3, 3>(0, 0)));
      cartesian_profile["waypoints"].push_back(waypoint_node);
    }

    BenchmarkTrajectoryPlan plan;
    plan.cartesian_profile = cartesian_profile;
    plan.preapproach_transform = transform_base_preapproach;
    plan.ik_seed = ik_seed;
    plan.joint_ptp_duration = joint_ptp_duration;
    plan.bias_id = bias_id;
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
      BenchmarkTrajectoryPlan benchmark_plan;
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
          benchmark_profile = true;
          benchmark_plan =
              benchmarkTrajectoryPlan(request.profile, message->bias_id);
          request.profile = benchmark_plan.cartesian_profile;
          ROS_INFO_STREAM("cartesian_planner: applied fixed benchmark camera "
                          "observation, bias="
                          << benchmark_plan.bias_id);
        } else if (!message->bias_id.empty()) {
          throw std::runtime_error(
              "bias_id is only supported by the benchmark profile");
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
          request.transform_base_female =
              contact_manifold::deriveBaseFemaleTransform(
                  transform_base_aligned_attachment_,
                  docking_interface_.transform_attachment_male);
        }
      } else if (!message->bias_id.empty()) {
        throw std::runtime_error(
            "bias_id requires mode=profile and profile_name=benchmark");
      }

      const space_assembly_runtime::CartesianTrajectoryBuilder builder(
          builder_config_);
      auto trajectory = builder.build(request);
      if (benchmark_profile) {
        if (joint_ptp_planner_ == nullptr) {
          throw std::runtime_error(
              "benchmark joint PTP planner is unavailable");
        }

        std::string detail;
        const auto measured_joint_position = jointVector(latest_state_.q);
        if (!joint_ptp_planner_->modelMatches(
                measured_joint_position, request.start_transform, &detail)) {
          throw std::runtime_error(detail);
        }
        const auto joint_start = jointVector(latest_state_.q_d);
        space_assembly_runtime::JointVector7d joint_goal;
        if (!joint_ptp_planner_->solve(benchmark_plan.ik_seed,
                                       benchmark_plan.preapproach_transform,
                                       &joint_goal, &detail)) {
          throw std::runtime_error(detail);
        }

        auto cartesian_points = std::move(trajectory.points);
        trajectory.points.clear();
        const double trajectory_dt = trajectory_internal::resolveTrajectoryDt(
            builder_config_, request.profile);
        if (!joint_ptp_planner_->appendReference(
                joint_start, joint_goal, benchmark_plan.joint_ptp_duration,
                trajectory_dt, &trajectory, &detail)) {
          throw std::runtime_error(detail);
        }
        for (std::size_t index = 1; index < cartesian_points.size(); ++index) {
          auto point = std::move(cartesian_points[index]);
          point.time_from_start +=
              ros::Duration(benchmark_plan.joint_ptp_duration);
          trajectory.points.push_back(std::move(point));
        }
        ROS_INFO_STREAM(
            "cartesian_planner: benchmark joint-PTP-derived TCP goal = ["
            << joint_goal.transpose() << "], duration="
            << benchmark_plan.joint_ptp_duration
            << " s, execution=admittance_dls");
      }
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
  std::unique_ptr<space_assembly_runtime::JointPtpPlanner> joint_ptp_planner_;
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
