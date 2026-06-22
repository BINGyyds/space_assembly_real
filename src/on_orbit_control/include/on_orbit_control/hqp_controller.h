#pragma once

#include <memory>

#include "on_orbit_control/base_controller.h"
#ifdef ON_ORBIT_HAS_HQP_SOLVER
#include "on_orbit_control/hqp_solver.h"
#endif

namespace on_orbit_control {

class HqpController : public BaseController
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    HqpController();
    ~HqpController() override;

    bool init(hardware_interface::RobotHW* robot_hw, ros::NodeHandle& node_handle) override;

protected:
    const char*      controllerName() const override;
    ControllerTuning defaultTuning() const override;
    void             onStarting(const franka::RobotState& initial_state) override;
    void             updateCommand(const ros::Time& time, const ros::Duration& period,
                                   const control::FrankaModelData& model_data,
                                   const ReferenceCommand& reference,
                                   const ReferencePointCommand& active_point,
                                   CommandOutput* command_output) override;

private:
    struct PinocchioMassContext;

#ifdef ON_ORBIT_HAS_HQP_SOLVER
    std::unique_ptr<::HQPSolver> hqp_solver_;
#endif
    std::unique_ptr<PinocchioMassContext> pinocchio_mass_context_;

    control::Matrix6x7d previous_body_jacobian_ = control::Matrix6x7d::Zero();
    control::Matrix6x7d filtered_body_jacobian_dot_ = control::Matrix6x7d::Zero();
    control::Vector7d   q_min_ = control::Vector7d::Zero();
    control::Vector7d   q_max_ = control::Vector7d::Zero();
    control::Vector7d   v_min_ = control::Vector7d::Zero();
    control::Vector7d   v_max_ = control::Vector7d::Zero();
    control::Vector7d   tau_min_ = control::Vector7d::Zero();
    control::Vector7d   tau_max_ = control::Vector7d::Zero();
    bool                has_previous_body_jacobian_ = false;

    control::Vector6d integrated_error_ = control::Vector6d::Zero();
};

}   // namespace on_orbit_control
