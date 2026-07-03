#pragma once

#include <memory>
#include <string>
#include <vector>

#include <controller_interface/multi_interface_controller.h>
#include <Eigen/StdVector>
#include <franka_hw/franka_model_interface.h>
#include <franka_hw/franka_state_interface.h>
#include <geometry_msgs/WrenchStamped.h>
#include <hardware_interface/joint_command_interface.h>
#include <realtime_tools/realtime_buffer.h>
#include <realtime_tools/realtime_publisher.h>
#include <ros/node_handle.h>
#include <ros/subscriber.h>
#include <space_assembly_msgs/ControllerStatus.h>
#include <space_assembly_msgs/ReferenceTrajectory.h>

#include "space_assembly_common/tcp_frame.h"
#include "space_assembly_control/classical_impedance_algorithm.h"
#include "space_assembly_control/franka_model.h"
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
    enum class ImpedanceType
    {
        kClassical,
        kSe3,
    };

    struct TrajectoryPoint
    {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW

        ros::Duration time_from_start;
        bool has_pose = false;
        Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
        bool has_body_twist = false;
        math::Vector6d body_twist = math::Vector6d::Zero();
        bool has_body_acceleration = false;
        math::Vector6d body_acceleration = math::Vector6d::Zero();
        bool has_external_wrench = false;
        math::Vector6d external_wrench = math::Vector6d::Zero();
        bool has_q_nominal = false;
        math::Vector7d q_nominal = math::Vector7d::Zero();
    };

    using TrajectoryPointVector = std::vector<TrajectoryPoint, Eigen::aligned_allocator<TrajectoryPoint>>;

    struct TrajectoryCommand
    {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW

        bool valid = false;
        ros::Time stamp;
        bool hold_last_point = false;
        TrajectoryPointVector points;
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
        const char* detail = "hold_joint_position";
    };

    struct ExternalWrenchSample
    {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW

        bool valid = false;
        ros::Time stamp;
        math::Vector6d wrench = math::Vector6d::Zero();
    };

    struct ExternalWrenchFeedback
    {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW

        bool active = false;
        math::Vector6d wrench = math::Vector6d::Zero();
    };

    bool loadParameters(ros::NodeHandle& node_handle);
    bool initHandles(hardware_interface::RobotHW* robot_hw,
                     const std::vector<std::string>& joint_names);
    void trajectoryCallback(const space_assembly_msgs::ReferenceTrajectoryConstPtr& message);
    void externalWrenchCallback(const geometry_msgs::WrenchStampedConstPtr& message);
    bool sampleTrajectory(const TrajectoryCommand& trajectory,
                          const ros::Time& time,
                          TrajectoryPoint* sample) const;
    DesiredState selectDesiredState(const ros::Time& time, const math::ModelData& model_data);
    ExternalWrenchFeedback selectExternalWrenchFeedback(const ros::Time& time);
    bool computeImpedanceCommand(const ImpedanceInput& input, ImpedanceOutput& output);
    math::Vector7d computeNoReferenceHoldTorque(const math::ModelData& model_data) const;
    const char* impedanceTypeName() const;
    void publishStatus(const ros::Time& time,
                       const DesiredState& desired,
                       const ImpedanceOutput& output,
                       const math::Vector7d& commanded_torque,
                       bool torque_rate_saturated,
                       const math::ModelData& model_data,
                       const math::Vector6d& effective_external_wrench,
                       bool external_wrench_feedback_active);

    std::string arm_id_;
    ImpedanceType impedance_type_{ImpedanceType::kClassical};
    space_assembly_common::tcp_frame::TcpFrameConfig tcp_frame_;
    std::string trajectory_topic_{"/space_assembly/control/trajectory"};
    std::string status_topic_{"/space_assembly/control/status"};
    double command_timeout_{0.25};
    double status_publish_rate_{50.0};
    double max_delta_torque_{1.0};
    double absolute_torque_limit_{60.0};
    double max_position_error_{0.05};
    double max_orientation_error_{0.35};
    double no_reference_joint_stiffness_{20.0};
    double no_reference_joint_damping_{5.0};
    ImpedanceParameters impedance_parameters_;
    bool external_wrench_feedback_enabled_{false};
    std::string external_wrench_topic_{"/space_assembly/ft_sensor/contact_wrench"};
    double external_wrench_timeout_{0.05};
    math::Vector6d external_wrench_scale_ = math::Vector6d::Ones();
    math::Vector6d external_wrench_max_abs_ = math::Vector6d::Zero();

    math::Vector7d startup_joint_position_ = math::Vector7d::Zero();
    math::Vector7d no_reference_hold_joint_position_ = math::Vector7d::Zero();
    Eigen::Matrix4d startup_transform_ = Eigen::Matrix4d::Identity();
    bool no_reference_hold_initialized_{false};
    bool had_active_reference_last_cycle_{false};
    ClassicalImpedanceAlgorithm classical_impedance_algorithm_;
    Se3ImpedanceAlgorithm se3_impedance_algorithm_;

    std::vector<hardware_interface::JointHandle> joint_handles_;
    std::unique_ptr<franka_hw::FrankaModelHandle> model_handle_;
    std::unique_ptr<franka_hw::FrankaStateHandle> state_handle_;
    realtime_tools::RealtimeBuffer<TrajectoryCommand> trajectory_buffer_;
    realtime_tools::RealtimeBuffer<ExternalWrenchSample> external_wrench_buffer_;
    ros::Subscriber trajectory_subscriber_;
    ros::Subscriber external_wrench_subscriber_;
    std::unique_ptr<realtime_tools::RealtimePublisher<space_assembly_msgs::ControllerStatus>> status_publisher_;
    ros::Time last_status_publish_time_;
};

}  // 命名空间 space_assembly_control
