#pragma once

#include <memory>
#include <cstdint>
#include <string>
#include <vector>

#include <controller_interface/multi_interface_controller.h>
#include <franka_hw/franka_model_interface.h>
#include <franka_hw/franka_state_interface.h>
#include <hardware_interface/joint_command_interface.h>
#include <ros/node_handle.h>

#include "space_assembly_common/tcp_frame.h"
#include "space_assembly_control/classical_impedance_algorithm.h"
#include "space_assembly_control/controller_core.h"
#include "space_assembly_control/controller_runtime.h"
#include "space_assembly_control/franka_model.h"
#include "space_assembly_control/robot_health_gate.h"
#include "space_assembly_control/se3_impedance_algorithm.h"

namespace space_assembly_control {

/**
 * @brief Space Assembly 通用 ROS-control 控制层。
 *
 * 控制器负责 ROS/hardware 集成、reference 选择和限幅，并把力矩计算委托给
 * 选定的阻抗算法。导纳控制接口先预留，后续再实现。
 */
class Controller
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
  enum class ImpedanceType {
    kClassical,
    kSe3,
  };

  struct CommandResult {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    math::Vector7d torque = math::Vector7d::Zero();
    math::Vector6d error = math::Vector6d::Zero();
    math::Vector6d error_dot = math::Vector6d::Zero();
    math::Vector7d task_torque = math::Vector7d::Zero();
    math::Vector7d nullspace_torque = math::Vector7d::Zero();
    math::Vector6d jacobian_dot_q_dot = math::Vector6d::Zero();
  };

  bool loadParameters(ros::NodeHandle &node_handle);
  bool initHandles(hardware_interface::RobotHW *robot_hw,
                   const std::vector<std::string> &joint_names);
  bool computeImpedanceCommand(const math::ModelData &model_data,
                               const ControllerRuntime::DesiredState &desired,
                               const ros::Duration &period,
                               CommandResult *result);
  void resetSelectedAlgorithm();
  const char *impedanceTypeName() const;

  std::string arm_id_;
  ImpedanceType impedance_type_{ImpedanceType::kClassical};
  space_assembly_common::tcp_frame::TcpFrameConfig tcp_frame_;
  TorqueSafetyLimits torque_safety_limits_;
  ClassicalImpedanceParameters classical_impedance_parameters_;
  Se3ImpedanceParameters se3_impedance_parameters_;

  ControllerRuntime runtime_;
  std::unique_ptr<ControllerCore> controller_core_;
  ClassicalImpedanceAlgorithm classical_impedance_algorithm_;
  Se3ImpedanceAlgorithm se3_impedance_algorithm_;
  RobotHealthGate robot_health_gate_;

  std::vector<hardware_interface::JointHandle> joint_handles_;
  std::unique_ptr<franka_hw::FrankaModelHandle> model_handle_;
  std::unique_ptr<franka_hw::FrankaStateHandle> state_handle_;
  std::uint64_t deadline_overrun_count_{0};
};

} // namespace space_assembly_control
