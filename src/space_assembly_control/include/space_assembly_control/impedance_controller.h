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
#include <ros/subscriber.h>
#include <space_assembly_msgs/ContactManifoldReference.h>

#include "space_assembly_common/robot_config.h"
#include "space_assembly_common/ros_utils.h"
#include "space_assembly_control/controller_config.h"
#include "space_assembly_control/franka_kinematics.h"
#include "space_assembly_control/hardware_startup_gate.h"
#include "space_assembly_control/trajectory_runtime.h"

namespace space_assembly_control {

/** @brief 以 attachment body frame 表达的直接笛卡尔力矩阻抗控制器。 */
class ImpedanceController
    : public controller_interface::MultiInterfaceController<
          franka_hw::FrankaModelInterface, franka_hw::FrankaStateInterface,
          hardware_interface::EffortJointInterface> {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  bool init(hardware_interface::RobotHW *robot_hw,
            ros::NodeHandle &node_handle) override;
  void starting(const ros::Time &time) override;
  void update(const ros::Time &time, const ros::Duration &period) override;
  void stopping(const ros::Time &time) override;

private:
  using SteadyClock = std::chrono::steady_clock;

  struct OnlineReferenceSample {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    Eigen::Matrix4d transform_base_reference_attachment =
        Eigen::Matrix4d::Identity();
    math::Vector6d reference_body_twist = math::Vector6d::Zero();
    SteadyClock::time_point receipt_steady{};
    bool active = false;
  };

  struct Reference {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    Eigen::Matrix4d transform_base_reference_attachment =
        Eigen::Matrix4d::Identity();
    math::Vector6d reference_body_twist = math::Vector6d::Zero();
  };

  bool loadParameters();
  bool verifyHardwareSafetyStatus(ros::NodeHandle &node_handle);
  bool initHandles(hardware_interface::RobotHW *robot_hw);
  void onlineReferenceCallback(
      const space_assembly_msgs::ContactManifoldReferenceConstPtr &message);
  Reference selectReference(const math::KinematicData &model_data);
  bool computeTorque(const math::KinematicData &model_data,
                     const math::Vector7d &q, const math::Vector7d &dq,
                     const math::Vector7d &coriolis, const Reference &reference,
                     math::Vector7d *desired_torque) const noexcept;
  bool limitTorque(const math::Vector7d &desired_torque, double dt,
                   math::Vector7d *command) const noexcept;
  void writeLastCommand() noexcept;

  std::string interface_namespace_;
  space_assembly_common::InterfaceNames interface_names_;
  space_assembly_common::RobotKinematicsProfile robot_profile_;
  ImpedanceControllerConfiguration configuration_;
  HardwareSafetyExpectation hardware_safety_expectation_;
  TrajectoryRuntime trajectory_runtime_;

  std::vector<hardware_interface::JointHandle> joint_handles_;
  std::unique_ptr<franka_hw::FrankaModelHandle> model_handle_;
  std::unique_ptr<franka_hw::FrankaStateHandle> state_handle_;

  realtime_tools::RealtimeBuffer<OnlineReferenceSample>
      online_reference_buffer_;
  ros::Subscriber online_reference_subscriber_;

  Eigen::Matrix4d static_reference_transform_ = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d last_online_reference_transform_ =
      Eigen::Matrix4d::Identity();
  math::Vector7d nominal_joint_position_ = math::Vector7d::Zero();
  math::Vector7d last_torque_command_ = math::Vector7d::Zero();
  bool initialized_ = false;
  bool online_reference_active_ = false;
};

} // namespace space_assembly_control
