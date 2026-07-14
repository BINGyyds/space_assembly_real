#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <string>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <xmlrpcpp/XmlRpcValue.h>

#include "space_assembly_common/robot_config.h"

namespace space_assembly_runtime {
namespace benchmark {

/** 相机 frame 下施加的单组固定测量偏置。 */
struct BenchmarkBias {
  std::string id;
  Eigen::Vector3d translation_camera = Eigen::Vector3d::Zero();
  Eigen::Vector3d rpy_camera_deg = Eigen::Vector3d::Zero();
};

/** 单次 trial 的成功、失败和软件中止阈值。 */
struct BenchmarkCriteria {
  double axial_tolerance = 0.001;
  double stable_duration = 2.0;
  double success_force_limit = 15.0;
  double abort_force_limit = 30.0;
  double post_trajectory_timeout = 5.0;
};

/** 从 experiment.yaml 一次性解析的 benchmark 固定配置。 */
struct BenchmarkConfiguration {
  bool true_target_approved = false;
  std::string true_target_frame_id;
  Eigen::Matrix4d transform_base_true_target = Eigen::Matrix4d::Identity();
  std::string camera_parent_frame_id;
  Eigen::Matrix4d transform_tcp_camera = Eigen::Matrix4d::Identity();
  Eigen::Vector3d nominal_translation_accuracy = Eigen::Vector3d::Zero();
  Eigen::Vector3d nominal_rpy_accuracy_deg = Eigen::Vector3d::Zero();
  double home_joint_tolerance = 0.03;
  double approach_distance = 0.10;
  double approach_duration = 20.0;
  double insertion_duration = 11.0;
  double wait_timeout = 30.0;
  double state_timeout = 0.10;
  double wrench_timeout = 0.10;
  double controller_status_timeout = 0.20;
  double planner_status_timeout = 1.50;
  double status_publish_rate = 20.0;
  double terminal_publish_duration = 1.0;
  BenchmarkCriteria criteria;
  std::map<std::string, BenchmarkBias> biases;
};

bool parseBenchmarkConfiguration(const XmlRpc::XmlRpcValue &value,
                                 BenchmarkConfiguration *configuration,
                                 std::string *detail);
bool validateBenchmarkExecutionConfiguration(
    const BenchmarkConfiguration &configuration,
    const space_assembly_common::RobotKinematicsProfile &robot_profile,
    std::string *detail);
const BenchmarkBias *findBias(const BenchmarkConfiguration &configuration,
                              const std::string &bias_id) noexcept;

/** 在 home 冻结观测并施加相机偏置后得到的规划目标。 */
struct BenchmarkTargets {
  Eigen::Matrix4d transform_camera_true_target = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d transform_base_estimated_target = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d transform_base_approach = Eigen::Matrix4d::Identity();
  double home_camera_target_distance = 0.0;
};

BenchmarkTargets
computeBenchmarkTargets(const Eigen::Matrix4d &transform_base_camera,
                        const Eigen::Matrix4d &transform_base_true_target,
                        const BenchmarkBias &bias, double approach_distance);
double computeAxialError(const Eigen::Matrix4d &transform_base_true_target,
                         const Eigen::Matrix4d &transform_base_actual_tcp);
bool homeJointPositionMatches(const Eigen::Matrix<double, 7, 1> &actual,
                              const Eigen::Matrix<double, 7, 1> &home,
                              double tolerance);

/** 仅接受静止样本，并对 TCP 平移和四元数做稳健平均。 */
class StableTcpPoseAccumulator {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  StableTcpPoseAccumulator(std::size_t sample_count, double max_joint_speed);
  bool add(const Eigen::Matrix<double, 7, 1> &dq,
           const Eigen::Matrix4d &transform_base_tcp);
  bool ready() const noexcept;
  Eigen::Matrix4d meanTransform() const;
  void reset() noexcept;

private:
  std::size_t sample_count_;
  double max_joint_speed_;
  std::size_t accepted_count_ = 0;
  Eigen::Vector3d position_sum_ = Eigen::Vector3d::Zero();
  Eigen::Vector4d quaternion_sum_ = Eigen::Vector4d::Zero();
  Eigen::Vector4d quaternion_reference_ = Eigen::Vector4d::Zero();
};

enum class TrialState : std::uint8_t {
  kWaitingReady,
  kCheckingHome,
  kCapturingObservation,
  kExecuting,
  kStabilizing,
  kSuccess,
  kFailed,
  kAborted,
};

/** 当前 steady-clock 时刻对应的判定输入。 */
struct TrialObservation {
  double steady_time = 0.0;
  bool state_valid = false;
  bool wrench_valid = false;
  bool controller_valid = false;
  bool planner_valid = false;
  bool controller_fault = false;
  bool planner_error = false;
  double axial_error = 0.0;
  double force_norm = 0.0;
};

/** 状态机本周期输出；request_cancel 表示应取消 controller 当前轨迹。 */
struct TrialDecision {
  TrialState state = TrialState::kWaitingReady;
  bool terminal = false;
  bool success = false;
  bool request_cancel = false;
  std::string failure_reason = "none";
  double stable_elapsed_time = 0.0;
};

/** 使用 steady-clock 时间执行连续稳定窗口和 fail-closed 判定。 */
class BenchmarkTrialEvaluator {
public:
  explicit BenchmarkTrialEvaluator(BenchmarkCriteria criteria);
  void reset() noexcept;
  bool startExecution(double trajectory_end_steady_time) noexcept;
  TrialDecision update(const TrialObservation &observation) noexcept;
  TrialDecision abort(const std::string &failure_reason);

private:
  TrialDecision terminate(TrialState state, bool success,
                          const std::string &failure_reason) noexcept;

  BenchmarkCriteria criteria_;
  TrialDecision decision_;
  bool criteria_valid_ = false;
  bool execution_started_ = false;
  double trajectory_end_steady_time_ = 0.0;
  double stable_start_time_ = 0.0;
  bool stable_started_ = false;
};

} // namespace benchmark
} // namespace space_assembly_runtime
