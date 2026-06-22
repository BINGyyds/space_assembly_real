#pragma once

#include "on_orbit_control/base_controller.h"

namespace on_orbit_control {

class ImpedanceController : public BaseController
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    ImpedanceController();
    ~ImpedanceController() override;
    bool init(hardware_interface::RobotHW* robot_hw, ros::NodeHandle& node_handle) override;

protected:
    const char*      controllerName() const override;
    ControllerTuning defaultTuning() const override;
    void             onStarting(const franka::RobotState& initial_state) override;
    void updateCommand(const ros::Time& time, const ros::Duration& period, const control::FrankaModelData& model_data,
                       const ReferenceCommand& reference, const ReferencePointCommand& active_point,
                       CommandOutput* command_output) override;

private:
    struct PinocchioMassContext;

    std::unique_ptr<PinocchioMassContext> pinocchio_mass_context_;
    control::Vector6d integrated_error_ = control::Vector6d::Zero();
    double            translational_error_clip_ = 0.2;
    double            rotational_error_clip_ = 0.3;
};

}   // namespace on_orbit_control
