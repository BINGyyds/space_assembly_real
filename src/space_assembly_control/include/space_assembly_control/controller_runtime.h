#pragma once

#include <atomic>
#include <geometry_msgs/WrenchStamped.h>
#include <memory>
#include <realtime_tools/realtime_buffer.h>
#include <realtime_tools/realtime_publisher.h>
#include <ros/node_handle.h>
#include <ros/subscriber.h>
#include <space_assembly_msgs/ControllerDiagnostics.h>
#include <space_assembly_msgs/ControllerStatus.h>
#include <space_assembly_msgs/ReferenceTrajectory.h>
#include <string>

#include "space_assembly_common/tcp_frame.h"
#include "space_assembly_control/franka_model.h"
#include "space_assembly_control/trajectory_command_mailbox.h"

namespace space_assembly_control {

/**
 * @brief 控制器运行时管线。
 *
 * 该类集中管理非算法职责：轨迹 reference 缓存与采样、六维外力反馈、
 * 无 reference 时的关节保持 fallback，以及低频状态发布。它不直接访问
 * Franka hardware handle，也不调用阻抗算法。
 */
class ControllerRuntime {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  struct DesiredState {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    bool active_reference = false;
    Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
    math::Vector6d body_twist = math::Vector6d::Zero();
    math::Vector6d body_acceleration = math::Vector6d::Zero();
    math::Vector6d external_wrench = math::Vector6d::Zero();
    math::Vector7d q_nominal = math::Vector7d::Zero();
    double trajectory_elapsed_time = 0.0;
    const char *detail = "hold_joint_position";
  };

  struct ExternalWrenchFeedback {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    bool active = false;
    math::Vector6d wrench = math::Vector6d::Zero();
  };

  struct Diagnostics {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    math::Vector6d desired_body_twist = math::Vector6d::Zero();
    math::Vector6d current_body_twist = math::Vector6d::Zero();
    math::Vector7d task_torque = math::Vector7d::Zero();
    math::Vector7d nullspace_torque = math::Vector7d::Zero();
    math::Vector7d coriolis_torque = math::Vector7d::Zero();
    math::Vector7d pre_limit_torque = math::Vector7d::Zero();
    math::Vector7d commanded_torque = math::Vector7d::Zero();
    math::Vector6d jacobian_dot_q_dot = math::Vector6d::Zero();
    double trajectory_elapsed_time = 0.0;
  };

  /**
   * @brief 读取运行时参数并初始化 ROS topic 接口。
   * @param node_handle 控制器私有 NodeHandle。
   * @param tcp_frame 控制器统一使用的 TCP frame 配置。
   * @return 初始化成功返回 true。
   */
  bool init(ros::NodeHandle &node_handle,
            const space_assembly_common::tcp_frame::TcpFrameConfig &tcp_frame);

  /**
   * @brief 控制器启动时重置运行时状态。
   * @param time 控制器启动时间。
   * @param model_data 启动瞬间的 Franka 模型数据。
   */
  void starting(const ros::Time &time, const math::ModelData &model_data);

  /**
   * @brief 根据当前缓存轨迹选择本周期控制目标。
   * @param time 当前控制周期时间。
   * @param model_data 当前 Franka 模型数据，用于 reference 安全检查。
   * @return 本周期 desired state；无有效 reference 时 active_reference=false。
   */
  DesiredState selectDesiredState(const ros::Time &time,
                                  const math::ModelData &model_data);

  DesiredState selectDesiredStateAtSteadyTime(
      const TrajectorySteadyClock::time_point &steady_now,
      const math::ModelData &model_data);

  /**
   * @brief 选择当前可用的外部六维力反馈。
   * @param time 当前控制周期时间。
   * @return 未启用、超时或无有效数据时 active=false。
   */
  ExternalWrenchFeedback selectExternalWrenchFeedback(const ros::Time &time);

  /**
   * @brief 在无 reference 分支中更新关节保持目标。
   * @param model_data 当前 Franka 模型数据。
   */
  void prepareNoReferenceHold(const math::ModelData &model_data);

  /**
   * @brief 计算无 reference 时的关节空间保持力矩。
   * @param model_data 当前 Franka 模型数据。
   * @return Coriolis + 关节 PD 保持力矩。
   */
  math::Vector7d
  computeNoReferenceHoldTorque(const math::ModelData &model_data) const;

  /**
   * @brief 记录本周期是否使用有效 reference。
   * @param active_reference 本周期最终是否进入 reference 跟踪。
   */
  void finishCycle(bool active_reference);

  /**
   * @brief 低频发布控制器状态。
   */
  void publishStatus(const ros::Time &time, const DesiredState &desired,
                     const math::Vector6d &error,
                     const math::Vector6d &error_dot,
                     const math::Vector7d &commanded_torque,
                     bool torque_rate_saturated,
                     const math::ModelData &model_data,
                     const math::Vector6d &effective_external_wrench,
                     bool external_wrench_feedback_active);

  /**
   * @brief 按配置的低频速率发布控制链路诊断量。
   */
  void publishDiagnostics(const ros::Time &time,
                          const Diagnostics &diagnostics);

  /**
   * @brief 返回 trajectory topic 名称，用于启动日志。
   */
  const std::string &trajectoryTopic() const;

  /**
   * @brief 返回 status topic 名称，用于启动日志。
   */
  const std::string &statusTopic() const;

  /**
   * @brief 返回是否启用外部六维力反馈。
   */
  bool externalWrenchFeedbackEnabled() const;

  /**
   * @brief 返回外部六维力反馈 topic 名称。
   */
  const std::string &externalWrenchTopic() const;

private:
  struct ExternalWrenchSample {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    bool valid = false;
    ros::Time stamp;
    math::Vector6d wrench = math::Vector6d::Zero();
  };

  void trajectoryCallback(
      const space_assembly_msgs::ReferenceTrajectoryConstPtr &message);
  void
  externalWrenchCallback(const geometry_msgs::WrenchStampedConstPtr &message);
  const math::Vector7d &nominalJointPosition() const;

  space_assembly_common::tcp_frame::TcpFrameConfig tcp_frame_;
  std::string base_frame_id_;
  std::string trajectory_topic_{"/space_assembly/control/trajectory"};
  std::string status_topic_{"/space_assembly/control/status"};
  double command_timeout_{0.25};
  double status_publish_rate_{50.0};
  double max_position_error_{0.05};
  double max_orientation_error_{0.35};
  double no_reference_joint_stiffness_{20.0};
  double no_reference_joint_damping_{5.0};
  bool diagnostics_enabled_{false};
  std::string diagnostics_topic_{"/space_assembly/control/diagnostics"};
  double diagnostics_publish_rate_{100.0};
  bool external_wrench_feedback_enabled_{false};
  std::string external_wrench_topic_{
      "/space_assembly/ft_sensor/contact_wrench"};
  double external_wrench_timeout_{0.05};
  math::Vector6d external_wrench_scale_ = math::Vector6d::Ones();
  math::Vector6d external_wrench_max_abs_ = math::Vector6d::Zero();

  math::Vector7d startup_joint_position_ = math::Vector7d::Zero();
  math::Vector7d home_joint_position_ = math::Vector7d::Zero();
  math::Vector7d no_reference_hold_joint_position_ = math::Vector7d::Zero();
  Eigen::Matrix4d startup_transform_ = Eigen::Matrix4d::Identity();
  bool has_home_joint_position_{false};
  bool no_reference_hold_initialized_{false};
  bool had_active_reference_last_cycle_{false};

  TrajectoryValidationLimits trajectory_validation_limits_;
  TrajectoryContinuityLimits trajectory_continuity_limits_;
  std::atomic<std::uint64_t> receipt_generation_{0};
  TrajectoryCommandMailbox trajectory_mailbox_;
  realtime_tools::RealtimeBuffer<ExternalWrenchSample> external_wrench_buffer_;
  ros::Subscriber trajectory_subscriber_;
  ros::Subscriber external_wrench_subscriber_;
  std::unique_ptr<
      realtime_tools::RealtimePublisher<space_assembly_msgs::ControllerStatus>>
      status_publisher_;
  std::unique_ptr<realtime_tools::RealtimePublisher<
      space_assembly_msgs::ControllerDiagnostics>>
      diagnostics_publisher_;
  ros::Time last_status_publish_time_;
  ros::Time last_diagnostics_publish_time_;
};

} // namespace space_assembly_control
