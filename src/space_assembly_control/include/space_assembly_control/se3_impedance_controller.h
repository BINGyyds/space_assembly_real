#pragma once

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
#include <space_assembly_msgs/Se3ControllerStatus.h>
#include <space_assembly_msgs/Se3Reference.h>

#include "space_assembly_control/se3_math.h"

namespace space_assembly_control {

class Se3ImpedanceController
    : public controller_interface::MultiInterfaceController<
        franka_hw::FrankaModelInterface,
        franka_hw::FrankaStateInterface,
        hardware_interface::EffortJointInterface>
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    bool init(hardware_interface::RobotHW* robot_hw, ros::NodeHandle& node_handle) override;
    void starting(const ros::Time& time) override;
    void update(const ros::Time& time, const ros::Duration& period) override;
    void stopping(const ros::Time& time) override;

private:
    struct Reference
    {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW

        bool valid = false;
        ros::Time stamp;
        Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
        math::Vector6d body_twist = math::Vector6d::Zero();
        math::Vector6d body_acceleration = math::Vector6d::Zero();
        math::Vector6d external_wrench = math::Vector6d::Zero();
        math::Vector7d q_nominal = math::Vector7d::Zero();
        bool has_q_nominal = false;
        std::string detail;
    };

    struct DesiredState
    {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW

        bool active_reference = false;
        Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
        math::Vector6d body_twist = math::Vector6d::Zero();
        math::Vector6d body_acceleration = math::Vector6d::Zero();
        math::Vector6d external_wrench = math::Vector6d::Zero();
        math::Vector7d q_nominal = math::Vector7d::Zero();
        std::string detail;
    };

    struct TorqueResult
    {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW

        math::Vector7d torque = math::Vector7d::Zero();
        math::Vector6d error = math::Vector6d::Zero();
        math::Vector6d error_dot = math::Vector6d::Zero();
    };

    bool loadParameters(ros::NodeHandle& node_handle);
    bool initHandles(hardware_interface::RobotHW* robot_hw, const std::vector<std::string>& joint_names);
    void referenceCallback(const space_assembly_msgs::Se3ReferenceConstPtr& message);
    DesiredState selectDesiredState(const ros::Time& time, const math::ModelData& model_data);
    TorqueResult computeTorque(const math::ModelData& model_data,
                               const DesiredState& desired,
                               const ros::Duration& period);
    void publishStatus(const ros::Time& time,
                       const DesiredState& desired,
                       const TorqueResult& result,
                       const math::Vector7d& commanded_torque,
                       bool torque_rate_saturated,
                       const math::ModelData& model_data);

    std::string arm_id_;
    std::string reference_topic_{"/space_assembly/se3/reference"};
    std::string status_topic_{"/space_assembly/se3/status"};
    double command_timeout_{0.25};
    double status_publish_rate_{50.0};
    double max_delta_torque_{1.0};
    double absolute_torque_limit_{60.0};
    double max_position_error_{0.05};
    double max_orientation_error_{0.35};
    double operational_space_damping_{1.0e-5};
    double body_jacobian_dot_filter_alpha_{0.2};
    double nullspace_stiffness_{1.0};
    double nullspace_damping_{0.5};

    math::Matrix6d apparent_inertia_ = math::Matrix6d::Identity();
    math::Matrix6d stiffness_ = math::Matrix6d::Identity();
    math::Matrix6d damping_ = math::Matrix6d::Identity();

    math::Vector7d startup_joint_position_ = math::Vector7d::Zero();
    Eigen::Matrix4d startup_transform_ = Eigen::Matrix4d::Identity();
    math::Matrix6x7d previous_body_jacobian_ = math::Matrix6x7d::Zero();
    math::Matrix6x7d filtered_body_jacobian_dot_ = math::Matrix6x7d::Zero();
    bool has_previous_body_jacobian_{false};

    std::vector<hardware_interface::JointHandle> joint_handles_;
    std::unique_ptr<franka_hw::FrankaModelHandle> model_handle_;
    std::unique_ptr<franka_hw::FrankaStateHandle> state_handle_;
    realtime_tools::RealtimeBuffer<Reference> reference_buffer_;
    ros::Subscriber reference_subscriber_;
    std::unique_ptr<realtime_tools::RealtimePublisher<space_assembly_msgs::Se3ControllerStatus>> status_publisher_;
    ros::Time last_status_publish_time_;
};

}  // 命名空间 space_assembly_control
