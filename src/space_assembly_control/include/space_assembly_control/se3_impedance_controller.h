#pragma once

#include <memory>
#include <string>
#include <vector>

#include <controller_interface/multi_interface_controller.h>
#include <franka_hw/franka_model_interface.h>
#include <hardware_interface/joint_command_interface.h>
#include <ros/node_handle.h>

namespace space_assembly_control {

/**
 * @brief Minimal Franka torque controller that commands Coriolis compensation only.
 *
 * This temporary diagnostic controller intentionally does not subscribe to
 * references, publish status, or run Cartesian/SE(3) control logic.
 */
class Se3ImpedanceController
    : public controller_interface::MultiInterfaceController<
          franka_hw::FrankaModelInterface,
          hardware_interface::EffortJointInterface>
{
public:
    bool init(hardware_interface::RobotHW* robot_hw, ros::NodeHandle& node_handle) override;
    void starting(const ros::Time& time) override;
    void update(const ros::Time& time, const ros::Duration& period) override;
    void stopping(const ros::Time& time) override;

private:
    bool initHandles(hardware_interface::RobotHW* robot_hw,
                     const std::vector<std::string>& joint_names);
    void writeCoriolisCommand();

    std::string arm_id_;
    std::vector<hardware_interface::JointHandle> joint_handles_;
    std::unique_ptr<franka_hw::FrankaModelHandle> model_handle_;
};

}  // namespace space_assembly_control
