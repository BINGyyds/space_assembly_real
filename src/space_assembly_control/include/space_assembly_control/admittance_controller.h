#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <controller_interface/multi_interface_controller.h>
#include <franka_hw/franka_model_interface.h>
#include <franka_hw/franka_state_interface.h>
#include <hardware_interface/joint_command_interface.h>
#include <realtime_tools/realtime_buffer.h>
#include <realtime_tools/realtime_publisher.h>
#include <ros/node_handle.h>
#include <ros/subscriber.h>
#include <space_assembly_msgs/AdmittanceDiagnostics.h>
#include <space_assembly_msgs/ControllerStatus.h>
#include <space_assembly_msgs/FtWrenchStamped.h>
#include <space_assembly_msgs/ReferenceTrajectory.h>
#include <std_msgs/Empty.h>

#include "space_assembly_common/robot_config.h"
#include "space_assembly_common/ros_utils.h"
#include "space_assembly_control/admittance_controller_configuration.h"
#include "space_assembly_control/franka_model.h"
#include "space_assembly_control/hardware_safety.h"
#include "space_assembly_control/joint_reference_limiter.h"
#include "space_assembly_control/se3_admittance_algorithm.h"
#include "space_assembly_control/trajectory_command.h"

namespace space_assembly_control {

/**
 * @brief 以 SE(3) 导纳产生虚拟 TCP，再通过微分 IK 下发关节位置的控制器。
 *
 * 插件运行在 franka_control 的实时循环内，不建立第二个 FCI 连接。外层只使用
 * PositionJointInterface；导纳、IK 和关节参考限制均采用固定尺寸状态。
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
  enum class RuntimeState : std::uint8_t {
    kHold = 0,
    kTracking = 1,
    kWrenchDegraded = 2,
    kHardFault = 4,
  };

  struct WrenchSample {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    math::Vector6d wrench_body = math::Vector6d::Zero();
    TrajectorySteadyClock::time_point receipt_steady{};
    bool valid = false;
  };

  struct NominalReference {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
    math::Vector6d body_twist = math::Vector6d::Zero();
    math::Vector6d body_acceleration = math::Vector6d::Zero();
    math::Vector6d desired_wrench = math::Vector6d::Zero();
    std::uint64_t generation = 0;
    double command_age = 0.0;
    double elapsed = 0.0;
    bool active = false;
  };

  struct DifferentialIkResult {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    math::Vector7d joint_velocity = math::Vector7d::Zero();
    math::Vector6d pose_error = math::Vector6d::Zero();
    math::Vector6d command_body_twist = math::Vector6d::Zero();
    double minimum_singular_value = -1.0;
    double damping = 0.0;
    double task_scale = 1.0;
    bool task_velocity_saturated = false;
    bool near_singularity = false;
  };

  bool loadParameters(ros::NodeHandle &node_handle);
  bool verifyHardwareSafetyStatus(ros::NodeHandle &node_handle);
  bool initHandles(hardware_interface::RobotHW *robot_hw);
  void trajectoryCallback(
      const space_assembly_msgs::ReferenceTrajectoryConstPtr &message);
  void cancelCallback(const std_msgs::EmptyConstPtr &message);
  void
  wrenchCallback(const space_assembly_msgs::FtWrenchStampedConstPtr &message);
  bool
  selectNominalReference(const TrajectorySteadyClock::time_point &steady_now,
                         const math::KinematicData &model_data,
                         NominalReference *reference);
  bool solveDifferentialIk(const math::KinematicData &model_data,
                           const Eigen::Matrix4d &desired_transform,
                           const math::Vector6d &desired_body_twist,
                           DifferentialIkResult *result) const noexcept;
  void latchHardFault(std::uint16_t fault_code) noexcept;
  void resetToMeasuredHold(const math::KinematicData &model_data) noexcept;
  void publishStatus(const ros::Time &time, RuntimeState state,
                     const NominalReference &reference,
                     const DifferentialIkResult &ik_output,
                     const math::KinematicData &model_data,
                     double control_period, bool hard_fault);
  void publishDiagnostics(const ros::Time &time, RuntimeState state,
                          const NominalReference &reference,
                          const math::Vector6d &measured_wrench_desired_frame,
                          const DifferentialIkResult &ik_output,
                          const JointReferenceLimiterOutput &joint_output,
                          const math::KinematicData &model_data,
                          double wrench_age, bool wrench_fresh,
                          double control_period);

  std::string interface_namespace_;
  space_assembly_common::InterfaceNames interface_names_;
  space_assembly_common::RobotKinematicsProfile robot_profile_;
  AdmittanceControllerConfiguration configuration_;
  HardwareSafetyExpectation hardware_safety_expectation_;

  std::unique_ptr<Se3AdmittanceAlgorithm> admittance_algorithm_;
  std::unique_ptr<JointReferenceLimiter> joint_reference_limiter_;

  std::vector<hardware_interface::JointHandle> joint_handles_;
  std::unique_ptr<franka_hw::FrankaModelHandle> model_handle_;
  std::unique_ptr<franka_hw::FrankaStateHandle> state_handle_;

  TrajectoryValidationLimits trajectory_validation_limits_;
  TrajectoryContinuityLimits trajectory_continuity_limits_;
  TrajectoryReceiptCounter receipt_counter_;
  TrajectoryCommandMailbox trajectory_mailbox_;
  std::atomic<std::uint64_t> cancel_generation_{0};
  std::atomic<bool> cancel_requested_{false};
  realtime_tools::RealtimeBuffer<WrenchSample> wrench_buffer_;
  ros::Subscriber trajectory_subscriber_;
  ros::Subscriber cancel_subscriber_;
  ros::Subscriber wrench_subscriber_;

  std::unique_ptr<
      realtime_tools::RealtimePublisher<space_assembly_msgs::ControllerStatus>>
      status_publisher_;
  std::unique_ptr<realtime_tools::RealtimePublisher<
      space_assembly_msgs::AdmittanceDiagnostics>>
      diagnostics_publisher_;

  Eigen::Matrix4d hold_transform_ = Eigen::Matrix4d::Identity();
  Se3AdmittanceOutput admittance_output_;
  math::Vector7d last_joint_command_ = math::Vector7d::Zero();
  double status_elapsed_ = 0.0;
  double diagnostics_elapsed_ = 0.0;
  std::uint64_t period_overrun_count_ = 0;
  std::uint64_t algorithm_failure_count_ = 0;
  std::uint16_t hard_fault_code_ =
      space_assembly_msgs::ControllerStatus::FAULT_NONE;
  bool initialized_ = false;
  bool hard_fault_ = false;
  bool wrench_required_ = false;
};

} // namespace space_assembly_control
