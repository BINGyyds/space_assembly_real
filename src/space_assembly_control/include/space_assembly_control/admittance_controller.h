#pragma once

#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include <controller_interface/multi_interface_controller.h>
#include <franka_hw/franka_model_interface.h>
#include <franka_hw/franka_state_interface.h>
#include <hardware_interface/joint_command_interface.h>
#include <realtime_tools/realtime_buffer.h>
#include <ros/node_handle.h>
#include <ros/subscriber.h>
#include <space_assembly_msgs/FtWrenchStamped.h>

#include "space_assembly_common/robot_config.h"
#include "space_assembly_common/ros_utils.h"
#include "space_assembly_control/admittance_algorithm.h"
#include "space_assembly_control/controller_config.h"
#include "space_assembly_control/franka_kinematics.h"
#include "space_assembly_control/hardware_startup_gate.h"
#include "space_assembly_control/joint_reference.h"
#include "space_assembly_control/trajectory_runtime.h"

namespace space_assembly_control {

/**
 * @brief 使用静态或轨迹 TCP 平衡点的关节位置导纳控制器。
 *
 * 普通笛卡尔阶段的实时路径仅包含轻量运动学读取、wrench 坐标变换、
 * 导纳算法、固定阻尼 DLS、关节参考积分和 PositionJointInterface 下发。
 * benchmark 可以先执行 planner 给定的关节 PTP，该阶段不经过导纳和 DLS。
 */
class AdmittanceController
    : public controller_interface::MultiInterfaceController<
          franka_hw::FrankaModelInterface, franka_hw::FrankaStateInterface,
          hardware_interface::PositionJointInterface> {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  bool init(hardware_interface::RobotHW *robot_hw,
            ros::NodeHandle &node_handle) override;
  void starting(const ros::Time &time) override;
  void update(const ros::Time &time, const ros::Duration &period) override;
  void stopping(const ros::Time &time) override;

private:
  using SteadyClock = std::chrono::steady_clock;

  struct WrenchSample {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    math::Vector6d wrench_body = math::Vector6d::Zero();
    SteadyClock::time_point receipt_steady{};
    bool valid = false;
  };

  bool loadParameters(ros::NodeHandle &node_handle);
  bool verifyHardwareSafetyStatus(ros::NodeHandle &node_handle);
  bool initHandles(hardware_interface::RobotHW *robot_hw);
  void
  wrenchCallback(const space_assembly_msgs::FtWrenchStampedConstPtr &message);
  bool solveDifferentialIk(const math::KinematicData &model_data,
                           const Eigen::Matrix4d &desired_transform,
                           const math::Vector6d &desired_body_twist,
                           math::Vector7d *joint_velocity) const noexcept;
  void freezeJointReference() noexcept;
  void writeLastCommand() noexcept;

  std::string interface_namespace_;
  space_assembly_common::InterfaceNames interface_names_;
  space_assembly_common::RobotKinematicsProfile robot_profile_;
  AdmittanceControllerConfiguration configuration_;
  HardwareSafetyExpectation hardware_safety_expectation_;

  std::unique_ptr<AdmittanceAlgorithm> admittance_algorithm_;
  std::unique_ptr<JointReferenceLimiter> joint_reference_limiter_;
  AdmittanceTrajectoryRuntime trajectory_runtime_;

  std::vector<hardware_interface::JointHandle> joint_handles_;
  std::unique_ptr<franka_hw::FrankaModelHandle> model_handle_;
  std::unique_ptr<franka_hw::FrankaStateHandle> state_handle_;

  realtime_tools::RealtimeBuffer<WrenchSample> wrench_buffer_;
  ros::Subscriber wrench_subscriber_;

  Eigen::Matrix4d hold_transform_ = Eigen::Matrix4d::Identity();
  AdmittanceOutput admittance_output_;
  math::Vector7d last_joint_command_ = math::Vector7d::Zero();
  bool initialized_ = false;
  bool wrench_required_ = false;
  bool joint_hold_only_ = false;
  bool joint_ptp_active_ = false;
};

} // namespace space_assembly_control
