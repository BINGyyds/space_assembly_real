#include "space_assembly_control/se3_impedance_controller.h"

#include <pluginlib/class_list_macros.h>
#include <ros/console.h>

namespace space_assembly_control {

namespace {

constexpr std::size_t kJointDof = 7;

}  // namespace

bool Se3ImpedanceController::init(hardware_interface::RobotHW* robot_hw, ros::NodeHandle& node_handle)
{
    if (!node_handle.getParam("arm_id", arm_id_) || arm_id_.empty()) {
        ROS_ERROR_STREAM("Se3ImpedanceController: missing required parameter `arm_id`");
        return false;
    }

    std::vector<std::string> joint_names;
    if (!node_handle.getParam("joint_names", joint_names) || joint_names.size() != kJointDof) {
        ROS_ERROR_STREAM("Se3ImpedanceController: expected 7 `joint_names` entries");
        return false;
    }

    if (!initHandles(robot_hw, joint_names)) {
        return false;
    }

    ROS_WARN_STREAM("Se3ImpedanceController: minimal Coriolis-only torque controller enabled");
    return true;
}

bool Se3ImpedanceController::initHandles(hardware_interface::RobotHW* robot_hw,
                                         const std::vector<std::string>& joint_names)
{
    auto* model_interface = robot_hw->get<franka_hw::FrankaModelInterface>();
    auto* effort_interface = robot_hw->get<hardware_interface::EffortJointInterface>();
    if (model_interface == nullptr || effort_interface == nullptr) {
        ROS_ERROR_STREAM("Se3ImpedanceController: required Franka model/effort interfaces are unavailable");
        return false;
    }

    try {
        model_handle_ = std::make_unique<franka_hw::FrankaModelHandle>(
            model_interface->getHandle(arm_id_ + "_model"));
        joint_handles_.clear();
        joint_handles_.reserve(joint_names.size());
        for (const auto& joint_name : joint_names) {
            joint_handles_.push_back(effort_interface->getHandle(joint_name));
        }
    } catch (const hardware_interface::HardwareInterfaceException& error) {
        ROS_ERROR_STREAM("Se3ImpedanceController: failed to acquire hardware handle: " << error.what());
        return false;
    }

    return true;
}

void Se3ImpedanceController::starting(const ros::Time& /*time*/)
{
    writeCoriolisCommand();
}

void Se3ImpedanceController::update(const ros::Time& /*time*/, const ros::Duration& /*period*/)
{
    writeCoriolisCommand();
}

void Se3ImpedanceController::stopping(const ros::Time& /*time*/)
{
    writeCoriolisCommand();
}

void Se3ImpedanceController::writeCoriolisCommand()
{
    const auto coriolis = model_handle_->getCoriolis();
    for (std::size_t index = 0; index < joint_handles_.size(); ++index) {
        joint_handles_[index].setCommand(coriolis[index]);
    }
}

}  // namespace space_assembly_control

PLUGINLIB_EXPORT_CLASS(space_assembly_control::Se3ImpedanceController, controller_interface::ControllerBase)
