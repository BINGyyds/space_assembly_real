#pragma once

// 解耦轨迹

#include <cstdint>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "space_assembly_common/geometry.h"

namespace space_assembly_runtime {

enum class SpiralEpisodeSamplingMode {
  kLegacyRandom,
  kStratified,
};

SpiralEpisodeSamplingMode
spiralEpisodeSamplingModeFromString(const std::string &value);
const char *
spiralEpisodeSamplingModeName(SpiralEpisodeSamplingMode sampling_mode);

struct SpiralEpisodeParameters {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  double spiral_phase = 0.0;
  Eigen::Vector3d rotation_phase = Eigen::Vector3d::Zero();
  double radius_scale = 1.0;
  Eigen::Vector3d rotation_scale = Eigen::Vector3d::Ones();
  Eigen::Vector2d center_offset_xy = Eigen::Vector2d::Zero();
};

struct SpiralEpisodeRandomization {
  std::size_t episodes = 1U;
  // 0 表示使用 episodes；分段生成时显式设为完整调度长度。
  std::size_t schedule_size = 0U;
  SpiralEpisodeSamplingMode sampling_mode =
      SpiralEpisodeSamplingMode::kLegacyRandom;
  bool random_phase = false;
  std::uint64_t seed = 0U;
  double amplitude_jitter_ratio = 0.0;
  double center_jitter_ratio = 0.0;
  double radius = 0.0;
  double spiral_phase = 0.0;
  double episode_phase_step = 0.0;
  Eigen::Vector3d rotation_phase = Eigen::Vector3d::Zero();
};

using SpiralEpisodeParameterVector =
    std::vector<SpiralEpisodeParameters,
                Eigen::aligned_allocator<SpiralEpisodeParameters>>;

/** 生成随机复现或确定性分层覆盖的 episode 参数。 */
SpiralEpisodeParameterVector
generateSpiralEpisodeParameters(const SpiralEpisodeRandomization &config);

struct DecoupledTrajectorySample {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
  space_assembly_common::lie_group::Vector6d body_twist =
      space_assembly_common::lie_group::Vector6d::Zero();
  space_assembly_common::lie_group::Vector6d body_acceleration =
      space_assembly_common::lie_group::Vector6d::Zero();
  bool finished = false;
};

class DecoupledTrajectory {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  using TransformVector =
      std::vector<Eigen::Matrix4d, Eigen::aligned_allocator<Eigen::Matrix4d>>;

  DecoupledTrajectory(const TransformVector &waypoints,
                      const std::vector<double> &segment_durations);

  double duration() const;

  DecoupledTrajectorySample sample(double time) const;

private:
  struct Segment {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    Eigen::Matrix4d start = Eigen::Matrix4d::Identity();
    Eigen::Matrix4d goal = Eigen::Matrix4d::Identity();
    Eigen::Vector3d position_delta = Eigen::Vector3d::Zero();
    Eigen::Vector3d rotation_axis = Eigen::Vector3d::UnitX();
    double rotation_angle = 0.0;
    double duration = 0.0;
    double start_time = 0.0;
  };

  using SegmentVector = std::vector<Segment, Eigen::aligned_allocator<Segment>>;

  SegmentVector segments_;
  double total_duration_ = 0.0;
};

// 按笛卡尔平移/转动距离和五次时间律峰值斜率计算运动时长。
double adaptiveQuinticDuration(const Eigen::Matrix4d &start,
                               const Eigen::Matrix4d &target,
                               double minimum_duration, double maximum_duration,
                               double maximum_translation_speed,
                               double maximum_rotation_speed);

} // namespace space_assembly_runtime
// 笛卡尔轨迹构建器

#include <string>
#include <vector>

#include <Eigen/Core>
#include <yaml-cpp/yaml.h>

#include <space_assembly_msgs/ReferenceTrajectory.h>
#include <space_assembly_msgs/TrajectoryCommand.h>

namespace space_assembly_runtime {

/**
 * @brief 笛卡尔轨迹生成器的固定配置。
 *
 * 该配置来自 experiment.yaml，由 ROS 节点在启动时读取。Builder
 * 只负责根据这些配置 和 TrajectoryCommand 生成 ReferenceTrajectory，不订阅
 * topic，也不连接 Franka。
 */
struct CartesianTrajectoryBuilderConfig {
  std::string base_frame_id;
  std::string backend = "decoupled";
  double trajectory_dt = 0.001;
  double trajectory_start_delay = 0.1;
  bool hold_last_point = true;
  bool prepend_current_pose_to_target_commands = true;
  double max_translation_delta = 0.0;
  double max_rotation_delta = 0.0;
  std::vector<double> default_segment_durations{10.0};
};

/**
 * @brief 单次规划请求。
 *
 * start_transform 是收到命令时的当前 attachment/TCP 位姿。command 和 profile
 * 决定生成单点笛卡尔、多点笛卡尔、圆轨迹或螺旋探索轨迹。多点 profile
 * 可用 frame_id 显式声明 base-frame 绝对 waypoint，避免继承命令的相对目标语义。
 */
struct CartesianTrajectoryRequest {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  space_assembly_msgs::TrajectoryCommand command;
  YAML::Node profile;
  Eigen::Matrix4d start_transform = Eigen::Matrix4d::Identity();
  // spiral_exploration 在 female/male frame 中生成，再换算成 attachment 目标。
  bool spiral_interface_frames_configured = false;
  Eigen::Matrix4d transform_base_female = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d transform_attachment_male = Eigen::Matrix4d::Identity();
};

/**
 * @brief 生成单点笛卡尔、多点笛卡尔、圆轨迹和螺旋探索轨迹的统一入口。
 */
class CartesianTrajectoryBuilder {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  explicit CartesianTrajectoryBuilder(CartesianTrajectoryBuilderConfig config);

  /**
   * @brief 根据请求生成 ReferenceTrajectory。
   * @param request 当前规划命令、配置 profile 和起点位姿。
   * @return 可直接发布给 controller 的 ReferenceTrajectory。
   */
  space_assembly_msgs::ReferenceTrajectory
  build(const CartesianTrajectoryRequest &request) const;

private:
  CartesianTrajectoryBuilderConfig config_;
};

} // namespace space_assembly_runtime
// 轨迹基元

#include <string>

#include <Eigen/Core>
#include <yaml-cpp/yaml.h>

#include <space_assembly_msgs/ReferenceTrajectory.h>
#include <space_assembly_msgs/ReferenceTrajectoryPoint.h>
#include <space_assembly_msgs/TrajectoryCommand.h>

namespace space_assembly_runtime {
namespace trajectory_internal {

std::string resolveMode(const space_assembly_msgs::TrajectoryCommand &command,
                        const YAML::Node &profile);
bool resolveHoldLastPoint(const CartesianTrajectoryBuilderConfig &config,
                          const space_assembly_msgs::TrajectoryCommand &command,
                          const YAML::Node &profile);

double yamlDoubleOrDefault(const YAML::Node &node, const std::string &name,
                           double default_value);
std::string yamlStringOrDefault(const YAML::Node &node, const std::string &name,
                                const std::string &default_value);
bool yamlBoolOrDefault(const YAML::Node &node, const std::string &name,
                       bool default_value);
Eigen::Vector3d yamlVector3(const YAML::Node &node,
                            const std::string &field_name);
double resolveTrajectoryDt(const CartesianTrajectoryBuilderConfig &config,
                           const YAML::Node &profile,
                           const YAML::Node &primitive = YAML::Node());
void checkDelta(const CartesianTrajectoryBuilderConfig &config,
                const space_assembly_common::lie_group::Vector6d &delta_body);
space_assembly_msgs::ReferenceTrajectoryPoint
makeTrajectoryPoint(double time_from_start,
                    const DecoupledTrajectorySample &sample,
                    bool axial_contact_support = false);
Eigen::Matrix3d rotationFromRollPitchYaw(const Eigen::Vector3d &rpy);
Eigen::Vector3d
angularVelocityFromFiniteDifference(const Eigen::Matrix3d &rotation_prev,
                                    const Eigen::Matrix3d &rotation_current,
                                    const Eigen::Matrix3d &rotation_next,
                                    double dt);
double quinticBlend(double normalized_time);

void appendCartesian(const CartesianTrajectoryBuilderConfig &config,
                     const space_assembly_msgs::TrajectoryCommand &command,
                     const YAML::Node &profile,
                     const Eigen::Matrix4d &start_transform,
                     space_assembly_msgs::ReferenceTrajectory *trajectory);
void appendCircle(const CartesianTrajectoryBuilderConfig &config,
                  const YAML::Node &profile,
                  const Eigen::Matrix4d &start_transform,
                  space_assembly_msgs::ReferenceTrajectory *trajectory);
void appendSpiral(const CartesianTrajectoryBuilderConfig &config,
                  const YAML::Node &profile,
                  const Eigen::Matrix4d &start_transform,
                  const Eigen::Matrix4d &transform_base_female,
                  const Eigen::Matrix4d &transform_attachment_male,
                  space_assembly_msgs::ReferenceTrajectory *trajectory);

} // namespace trajectory_internal
} // namespace space_assembly_runtime
// 轨迹配置加载

#include <string>

#include <ros/node_handle.h>
#include <yaml-cpp/yaml.h>

namespace space_assembly_runtime {

YAML::Node readYamlParameter(const ros::NodeHandle &node_handle,
                             const std::string &name);

} // namespace space_assembly_runtime
