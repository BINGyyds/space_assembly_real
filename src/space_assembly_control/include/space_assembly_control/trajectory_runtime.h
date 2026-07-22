#pragma once

#include <atomic>
#include <cstdint>
#include <string>

#include <ros/node_handle.h>
#include <ros/subscriber.h>
#include <space_assembly_msgs/ReferenceTrajectory.h>
#include <std_msgs/Empty.h>

#include "space_assembly_common/ros_utils.h"
#include "space_assembly_control/control_types.h"
#include "space_assembly_control/trajectory_command.h"

namespace space_assembly_control {

enum class AdmittanceTrajectoryEvent : std::uint8_t {
  kNone = 0,
  kFreshTrajectory,
  kPreempt,
  kCompleted,
  kCancelled,
  kReferenceFault,
};

struct AdmittanceTrajectorySelection {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Eigen::Matrix4d transform_base_reference_attachment =
      Eigen::Matrix4d::Identity();
  math::Vector6d reference_body_twist = math::Vector6d::Zero();
  math::Vector7d joint_position = math::Vector7d::Zero();
  AdmittanceTrajectoryEvent event = AdmittanceTrajectoryEvent::kNone;
  std::uint64_t generation = 0;
  double elapsed = 0.0;
  bool active = false;
  bool joint_position_control = false;
};

/**
 * @brief 导纳控制器使用的最小轨迹邮箱和稳态时钟采样器。
 *
 * ROS 回调只负责校验并提交完整轨迹；实时周期只切换已就绪的邮箱槽位
 * 并采样 reference pose/twist。类不处理导纳状态或关节命令。
 */
class AdmittanceTrajectoryRuntime {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  bool init(ros::NodeHandle &public_node_handle,
            const std::string &base_frame_id,
            const space_assembly_common::InterfaceNames &interface_names);
  void starting() noexcept;

  AdmittanceTrajectorySelection
  select(const TrajectorySteadyClock::time_point &steady_now,
         const math::KinematicData &model_data,
         const math::Vector7d &current_joint_position,
         const Eigen::Matrix4d &fallback_reference_transform);

  const std::string &trajectoryTopic() const noexcept;
  const std::string &cancelTopic() const noexcept;

private:
  void trajectoryCallback(
      const space_assembly_msgs::ReferenceTrajectoryConstPtr &message);
  void cancelCallback(const std_msgs::EmptyConstPtr &message);

  std::string base_frame_id_;
  space_assembly_common::InterfaceNames interface_names_;
  TrajectoryValidationLimits validation_limits_;
  TrajectoryContinuityLimits continuity_limits_;
  TrajectoryReceiptCounter receipt_counter_;
  TrajectoryCommandMailbox trajectory_mailbox_;
  std::atomic<std::uint64_t> cancel_generation_{0};
  std::atomic<bool> cancel_requested_{false};
  ros::Subscriber trajectory_subscriber_;
  ros::Subscriber cancel_subscriber_;
};

} // namespace space_assembly_control
