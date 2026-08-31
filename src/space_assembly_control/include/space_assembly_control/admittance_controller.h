#pragma once

#include <chrono>
#include <cstdint>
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
#include <space_assembly_msgs/ContactManifoldReference.h>
#include <space_assembly_msgs/ContactState.h>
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
 * 实时路径仅包含轻量运动学读取、wrench 坐标变换、导纳算法、固定阻尼
 * DLS、关节参考积分和 PositionJointInterface 下发。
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

    math::Vector6d measured_wrench_attachment = math::Vector6d::Zero();
    SteadyClock::time_point receipt_steady{};
    bool valid = false;
  };

  struct OnlineReferenceSample {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    Eigen::Matrix4d transform_base_reference_attachment =
        Eigen::Matrix4d::Identity();
    math::Vector6d reference_body_twist = math::Vector6d::Zero();
    SteadyClock::time_point receipt_steady{};
    std::uint32_t generation = 0U;
    bool active = false;
  };

  struct ContactStateSample {
    SteadyClock::time_point receipt_steady{};
    double force_norm = 0.0;
    std::uint64_t source_frame_number = 0U;
    bool valid = false;
    bool in_contact = false;
  };

  bool loadParameters(ros::NodeHandle &node_handle);
  bool verifyHardwareSafetyStatus(ros::NodeHandle &node_handle);
  bool initHandles(hardware_interface::RobotHW *robot_hw);
  void
  wrenchCallback(const space_assembly_msgs::FtWrenchStampedConstPtr &message);
  void contactStateCallback(
      const space_assembly_msgs::ContactStateConstPtr &message);
  void onlineReferenceCallback(
      const space_assembly_msgs::ContactManifoldReferenceConstPtr &message);
  bool solveDifferentialIk(
      const math::KinematicData &model_data,
      const Eigen::Matrix4d &transform_base_compliant_attachment,
      const math::Vector6d &compliant_body_twist,
      math::Vector7d *joint_velocity) const noexcept;
  void freezeJointReference() noexcept;
  void writeLastCommand() noexcept;

  std::string interface_namespace_;
  space_assembly_common::InterfaceNames interface_names_;
  space_assembly_common::RobotKinematicsProfile robot_profile_;
  AdmittanceControllerConfiguration configuration_;
  HardwareSafetyExpectation hardware_safety_expectation_;

  std::unique_ptr<AdmittanceAlgorithm> admittance_algorithm_;
  std::unique_ptr<AxialContactSupport> axial_contact_support_;
  std::unique_ptr<JointReferenceLimiter> joint_reference_limiter_;
  TrajectoryRuntime trajectory_runtime_;

  std::vector<hardware_interface::JointHandle> joint_handles_;
  std::unique_ptr<franka_hw::FrankaModelHandle> model_handle_;
  std::unique_ptr<franka_hw::FrankaStateHandle> state_handle_;

  realtime_tools::RealtimeBuffer<WrenchSample> wrench_buffer_;
  ros::Subscriber wrench_subscriber_;
  realtime_tools::RealtimeBuffer<ContactStateSample> contact_state_buffer_;
  ros::Subscriber contact_state_subscriber_;
  realtime_tools::RealtimeBuffer<OnlineReferenceSample>
      online_reference_buffer_;
  ros::Subscriber online_reference_subscriber_;

  Eigen::Matrix4d static_reference_transform_ = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d transform_attachment_male_ = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d last_online_reference_transform_ =
      Eigen::Matrix4d::Identity();
  AdmittanceOutput admittance_output_;
  math::Vector7d last_joint_command_ = math::Vector7d::Zero();
  std::uint32_t online_reference_generation_ = 0U;
  bool initialized_ = false;
  bool wrench_required_ = false;
  bool joint_hold_only_ = false;
  bool online_reference_active_ = false;
};

} // namespace space_assembly_control
