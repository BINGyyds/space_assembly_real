#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <controller_interface/multi_interface_controller.h>
#include <franka/robot_state.h>
#include <franka_hw/franka_model_interface.h>
#include <franka_hw/franka_state_interface.h>
#include <hardware_interface/joint_command_interface.h>
#include <hardware_interface/robot_hw.h>
#include <on_orbit_msgs/ControllerDebug.h>
#include <on_orbit_msgs/ReferenceTrajectory.h>
#include <realtime_tools/realtime_buffer.h>
#include <ros/duration.h>
#include <ros/node_handle.h>
#include <ros/publisher.h>
#include <ros/subscriber.h>
#include <ros/time.h>
#include <ros/timer.h>

#include "on_orbit_control/lib_class.h"
#include "on_orbit_control/pinocchio_comparison_logger.h"

namespace on_orbit_control {

struct ReferencePointCommand
{
    ros::Duration time_from_start;
    std::string   frame_id;
    std::string   detail;

    bool                  has_pose = false;
    std::array<double, 3> position{{0.0, 0.0, 0.0}};
    std::array<double, 4> orientation_xyzw{{0.0, 0.0, 0.0, 1.0}};

    bool                  has_twist = false;
    std::array<double, 6> twist{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};

    bool                  has_body_twist = false;
    std::array<double, 6> body_twist{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};

    bool                  has_acceleration = false;
    std::array<double, 6> acceleration{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};

    bool                  has_body_acceleration = false;
    std::array<double, 6> body_acceleration{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};

    bool                  has_wrench = false;
    std::array<double, 6> wrench{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};

    bool                  has_joint_position = false;
    std::array<double, 7> joint_position{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};

    bool                  has_joint_velocity = false;
    std::array<double, 7> joint_velocity{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
};

struct ReferenceCommand
{
    bool                               valid = false;
    ros::Time                          stamp;
    std::string                        source;
    std::string                        control_mode;
    std::string                        trajectory_id;
    bool                               hold_last_point = false;
    std::vector<ReferencePointCommand> points;
};

class BaseController
    : public controller_interface::MultiInterfaceController<
          franka_hw::FrankaModelInterface, franka_hw::FrankaStateInterface, hardware_interface::EffortJointInterface>
{
public:
    explicit BaseController(std::string expected_control_mode);

    bool init(hardware_interface::RobotHW* robot_hw, ros::NodeHandle& node_handle) override;
    void starting(const ros::Time& time) override;
    void update(const ros::Time& time, const ros::Duration& period) override;
    void stopping(const ros::Time& time) override;

protected:
    struct ControllerTuning
    {
        // Shared Cartesian torque-tracking tuning used by both imp and hqp.
        double translational_stiffness_xy = 300.0;
        double translational_stiffness_z  = 300.0;
        double rotational_stiffness       = 50.0;
        double translational_damping      = 50.0;
        double rotational_damping         = 10.0;
        double nullspace_damping          = 0.2;
        double nullspace_stiffness        = 2.0;
        double pseudoinverse_damping      = 1e-4;
        double translational_integral_limit = 0.2;
        double rotational_integral_limit    = 0.2;
        double translational_integral_gain  = 1.0;
        double rotational_integral_gain     = 1.0;
        double contact_alpha_gain           = 0.003;
        double contact_alpha_limit          = 0.4;

        // Optional wrench feedforward used where the active control law supports it.
        double wrench_feedforward_scale = 0.0;

        // HQP-specific tuning.
        double external_force_filter_alpha          = 0.6;
        double body_jacobian_dot_filter_alpha       = 0.2;
        double hqp_solver_dt                        = 1e-3;
        double hqp_manipulability_threshold         = 0.1;
        double hqp_sigma_threshold                  = 0.1;
        double hqp_sigma_gradient_step              = 1e-5;
        double hqp_singularity_gain_scale           = 2000.0;
        double hqp_high_manipulability_damping_gain = 10.0;
        double hqp_near_singularity_damping_gain    = 1.0;

        // Joint-space impedance used when no valid reference is active.
        double no_reference_joint_stiffness = 500.0;
        double no_reference_joint_damping   = 30.0;
    };

    struct CommandOutput
    {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW

        control::Vector7d desired_joint_velocity = control::Vector7d::Zero();
        control::Vector7d desired_joint_torque   = control::Vector7d::Zero();
        bool              use_direct_torque      = false;
        bool              has_hqp_solver_state   = false;
        bool              hqp_solver_available   = false;
        int32_t           hqp_solve_status       = -1;
        std::string       hqp_solve_status_text;
        bool              hqp_degraded           = false;
        int32_t           hqp_level0_qp_status   = -1;
        int32_t           hqp_level1_qp_status   = -1;
    };

    virtual const char*      controllerName() const = 0;
    virtual ControllerTuning defaultTuning() const  = 0;

    virtual void onStarting(const franka::RobotState& initial_state);
    virtual void updateCommand(const ros::Time& time, const ros::Duration& period,
                               const control::FrankaModelData& model_data, const ReferenceCommand& reference,
                               const ReferencePointCommand& active_point, CommandOutput* command_output);

    void                              initializeJointPostureTargets(const control::Vector7d& startup_joint_position);
    control::CartesianReference       buildCartesianReference(const ReferencePointCommand& active_point) const;
    void                              loadSharedTrackingTuning(ros::NodeHandle& node_handle);
    control::VelocityProjectionConfig projectionConfig() const;
    control::Vector6d                 estimateExternalWrench(const control::FrankaModelData& model_data);
    const control::Vector6d&          externalWrench() const;
    double                            contactAlpha() const;
    Eigen::Vector3d                   translationalStiffnessVector() const;
    void writeJointVelocityCommand(const control::Vector7d& command, CommandOutput* command_output) const;
    void writeNoReferenceHoldCommand(const control::FrankaModelData& model_data, CommandOutput* command_output) const;
    bool hasCartesianReference(const ReferencePointCommand& active_point) const;
    ControllerTuning& mutableTuning();
    const ControllerTuning&             tuning() const;
    const franka_hw::FrankaModelHandle& modelHandle() const;


    control::Vector7d startup_joint_position_ = control::Vector7d::Zero();
    control::Vector7d configured_home_joint_position_ = control::Vector7d::Zero();
    control::Vector7d nullspace_target_joint_position_ = control::Vector7d::Zero();
    control::Vector7d no_reference_hold_joint_position_ = control::Vector7d::Zero();
    bool              has_configured_home_joint_position_ = false;

private:
    struct DebugSnapshot
    {
        ros::Time             stamp;
        bool                  has_trajectory               = false;
        bool                  mode_matches                 = false;
        bool                  has_active_point             = false;
        bool                  hold_last_point              = false;
        bool                  has_joint_velocity_reference = false;
        bool                  has_pose_reference           = false;
        bool                  has_twist_reference          = false;
        double                reference_age                = 0.0;
        double                sample_time_from_start       = 0.0;
        double                last_point_time              = 0.0;
        double                command_velocity_norm        = 0.0;
        double                command_torque_norm          = 0.0;
        bool                  has_measured_pose            = false;
        bool                  has_pose_error               = false;
        std::array<double, 7> desired_joint_velocity{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
        std::array<double, 7> commanded_joint_torque{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
        std::array<double, 7> measured_joint_velocity{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
        std::array<double, 7> measured_joint_torque_external{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
        std::array<double, 3> measured_position{{0.0, 0.0, 0.0}};
        std::array<double, 4> measured_orientation_xyzw{{0.0, 0.0, 0.0, 1.0}};
        std::array<double, 3> reference_position{{0.0, 0.0, 0.0}};
        std::array<double, 4> reference_orientation_xyzw{{0.0, 0.0, 0.0, 1.0}};
        std::array<double, 3> position_error{{0.0, 0.0, 0.0}};
        std::array<double, 3> orientation_error_axis_angle{{0.0, 0.0, 0.0}};
        double                position_error_norm          = 0.0;
        double                orientation_error_norm       = 0.0;
        bool                  has_contact_wrench           = false;
        std::array<double, 6> contact_wrench{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
        bool                  has_raw_eef_force           = false;
        std::array<double, 6> raw_eef_force{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
        bool                  has_contact_alpha            = false;
        double                contact_alpha                = 0.0;
        bool                  has_hqp_solver_state         = false;
        bool                  hqp_solver_available         = false;
        int32_t               hqp_solve_status             = -1;
        std::string           hqp_solve_status_text;
        bool                  hqp_degraded                 = false;
        int32_t               hqp_level0_qp_status         = -1;
        int32_t               hqp_level1_qp_status         = -1;
    };

    bool acceptsControlMode(const std::string& control_mode) const;
    bool sampleReferencePoint(const ReferenceCommand& reference,
                              const ros::Time&        time,
                              ReferencePointCommand*  sampled_point) const;
    bool configureCollisionBehavior(ros::NodeHandle& node_handle);
    void resetExternalWrenchState();
    void referenceCallback(const on_orbit_msgs::ReferenceTrajectoryConstPtr& msg);
    void publishDebug(const ros::TimerEvent& event);

    std::string expected_control_mode_;
    std::string arm_id_;
    std::string reference_pose_frame_id_;
    std::string reference_topic_;
    std::string shared_debug_topic_;
    std::string shared_active_reference_pose_topic_;
    double      command_timeout_{0.25};
    double      max_joint_velocity_{0.5};
    double      joint_velocity_feedback_gain_{25.0};
    double      max_delta_torque_{1.0};
    bool        external_wrench_bias_enabled_{true};
    int         external_wrench_bias_samples_{50};
    bool        debug_enabled_{true};
    double      debug_publish_rate_{10.0};
    double      debug_snapshot_interval_{0.1};
    ros::Time   last_debug_snapshot_time_;

    ros::Subscriber                                  reference_sub_;
    ros::Publisher                                   shared_debug_pub_;
    ros::Publisher                                   active_reference_pose_pub_;
    ros::Publisher                                   shared_active_reference_pose_pub_;
    ros::Timer                                       debug_timer_;
    std::vector<hardware_interface::JointHandle>     joint_handles_;
    std::unique_ptr<franka_hw::FrankaStateHandle>    state_handle_;
    std::unique_ptr<franka_hw::FrankaModelHandle>    model_handle_;
    realtime_tools::RealtimeBuffer<ReferenceCommand> reference_buffer_;
    realtime_tools::RealtimeBuffer<DebugSnapshot>    debug_buffer_;
    ControllerTuning                                 tuning_;
    std::unique_ptr<PinocchioComparisonLogger>       pinocchio_comparison_logger_;
    bool                                             no_reference_hold_initialized_{false};
    bool                                             had_active_reference_last_cycle_{false};
    bool                                             external_wrench_bias_initialized_{false};
    int                                              external_wrench_bias_sample_count_{0};
    control::Vector6d                                external_wrench_bias_sum_ = control::Vector6d::Zero();
    control::Vector6d                                external_wrench_bias_ = control::Vector6d::Zero();
    bool                                             external_wrench_filter_initialized_{false};
    control::Vector6d                                current_raw_external_wrench_ = control::Vector6d::Zero();
    control::Vector6d                                filtered_external_wrench_prev_ = control::Vector6d::Zero();
    control::Vector6d                                current_external_wrench_ = control::Vector6d::Zero();
    double                                           current_contact_alpha_{0.0};
};

}   // namespace on_orbit_control
