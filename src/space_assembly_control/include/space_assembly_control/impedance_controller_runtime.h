#pragma once

namespace space_assembly_control {

class ControllerStatusPublishGate {
public:
  void reset() noexcept;
  bool shouldAttempt(bool hard_fault_stop_requested, double control_period,
                     double publish_interval) noexcept;
  void recordPublished(bool hard_fault_stop_requested) noexcept;

private:
  double accumulated_period_{0.0};
  bool hard_fault_status_published_{false};
};

} // namespace space_assembly_control

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>

#include <realtime_tools/realtime_publisher.h>
#include <ros/node_handle.h>
#include <ros/subscriber.h>
#include <space_assembly_msgs/ControllerDiagnostics.h>
#include <space_assembly_msgs/ControllerStatus.h>
#include <space_assembly_msgs/ReferenceTrajectory.h>
#include <std_msgs/Empty.h>

#include "space_assembly_common/robot_config.h"
#include "space_assembly_common/ros_utils.h"
#include "space_assembly_control/franka_model.h"
#include "space_assembly_control/impedance_controller_configuration.h"
#include "space_assembly_control/torque_controller_core.h"
#include "space_assembly_control/trajectory_command.h"

namespace space_assembly_control {

struct ImpedanceControllerIdentity {
  ImpedanceAlgorithmType algorithm_type =
      ImpedanceAlgorithmType::kClassicalImpedance;
};

class ImpedanceControllerRuntime {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  using DesiredState = ReferenceDesiredState;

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

  bool init(ros::NodeHandle &private_node_handle,
            ros::NodeHandle &public_node_handle,
            const space_assembly_common::RobotKinematicsProfile &robot_profile,
            const space_assembly_common::InterfaceNames &interface_names,
            const ImpedanceControllerIdentity &identity,
            const ImpedanceRuntimeConfiguration &configuration);
  void starting(const ros::Time &time, const math::ModelData &model_data);

  ReferenceSelectionResult selectReference(const ros::Time &time,
                                           const math::ModelData &model_data);
  ReferenceSelectionResult selectReferenceAtSteadyTime(
      const TrajectorySteadyClock::time_point &steady_now,
      const math::ModelData &model_data);

  void captureHoldTarget(const math::ModelData &model_data) noexcept;
  math::Vector7d
  computeHoldTorque(const math::ModelData &model_data) const noexcept;
  bool clearActiveReference() noexcept;

  void publishStatus(const ros::Time &time,
                     const ReferenceSelectionResult &selection,
                     const ControllerCoreOutput &core_output,
                     const math::Vector6d &error,
                     const math::Vector6d &error_dot,
                     const math::ModelData &model_data, double control_period,
                     std::uint64_t deadline_overrun_count);
  void publishDiagnostics(const ros::Time &time,
                          const Diagnostics &diagnostics);

  const std::string &trajectoryTopic() const noexcept;
  const std::string &statusTopic() const noexcept;
  const std::string &cancelTopic() const noexcept;

private:
  void trajectoryCallback(
      const space_assembly_msgs::ReferenceTrajectoryConstPtr &message);
  void cancelCallback(const std_msgs::EmptyConstPtr &message);
  const math::Vector7d &nominalJointPosition() const noexcept;

  std::string base_frame_id_;
  space_assembly_common::InterfaceNames interface_names_;
  double command_timeout_{0.25};
  double status_publish_rate_{50.0};
  double max_position_error_{0.05};
  double max_orientation_error_{0.35};
  double no_reference_joint_stiffness_{20.0};
  double no_reference_joint_damping_{5.0};
  bool diagnostics_enabled_{false};
  double diagnostics_publish_rate_{100.0};

  math::Vector7d home_joint_position_ = math::Vector7d::Zero();
  math::Vector7d hold_joint_position_ = math::Vector7d::Zero();
  Eigen::Matrix4d startup_transform_ = Eigen::Matrix4d::Identity();

  TrajectoryValidationLimits trajectory_validation_limits_;
  TrajectoryContinuityLimits trajectory_continuity_limits_;
  TrajectoryReceiptCounter receipt_counter_;
  TrajectoryCommandMailbox trajectory_mailbox_;
  std::atomic<std::uint64_t> cancel_generation_{0};
  std::atomic<bool> cancel_requested_{false};
  ros::Subscriber trajectory_subscriber_;
  ros::Subscriber cancel_subscriber_;
  std::unique_ptr<
      realtime_tools::RealtimePublisher<space_assembly_msgs::ControllerStatus>>
      status_publisher_;
  std::unique_ptr<realtime_tools::RealtimePublisher<
      space_assembly_msgs::ControllerDiagnostics>>
      diagnostics_publisher_;
  ControllerStatusPublishGate status_publish_gate_;
  ros::Time last_diagnostics_publish_time_;
};

} // namespace space_assembly_control
