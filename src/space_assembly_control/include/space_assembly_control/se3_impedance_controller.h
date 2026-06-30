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

#include "space_assembly_control/franka_model.h"
#include "space_assembly_common/tcp_frame.h"

namespace space_assembly_control {

/**
 * @brief Franka ros_control SE(3) 笛卡尔阻抗控制器插件。
 *
 * 该控制器运行在 EffortJointInterface 上。实时控制逻辑位于 update()，
 * 非实时 reference 通过 RealtimeBuffer 传入。
 */
class Se3ImpedanceController
    : public controller_interface::MultiInterfaceController<
        franka_hw::FrankaModelInterface,
        franka_hw::FrankaStateInterface,
        hardware_interface::EffortJointInterface>
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    /**
     * @brief ros_control 初始化入口。
     * @param robot_hw ros_control 硬件抽象指针。
     * @param node_handle 控制器私有命名空间 NodeHandle。
     * @return 初始化成功返回 true，否则返回 false。
     */
    bool init(hardware_interface::RobotHW* robot_hw, ros::NodeHandle& node_handle) override;

    /**
     * @brief 控制器启动回调。
     * @param time 启动时间戳。
     */
    void starting(const ros::Time& time) override;

    /**
     * @brief 1 kHz 实时控制周期。
     * @param time 当前控制周期时间戳。
     * @param period 与上一周期的时间间隔。
     */
    void update(const ros::Time& time, const ros::Duration& period) override;

    /**
     * @brief 控制器停止回调。
     * @param time 停止时间戳。
     */
    void stopping(const ros::Time& time) override;

private:
    /**
     * @brief 非实时订阅到的目标 reference。
     *
     * 该结构体写入 realtime buffer 后供 update() 读取。
     */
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

    /**
     * @brief 当前控制周期实际采用的目标。
     *
     * reference 过期或超限时会退回 hold 当前状态。
     */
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

    /**
     * @brief 力矩计算结果及用于状态发布的 SE(3) 误差。
     */
    struct TorqueResult
    {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW

        math::Vector7d torque = math::Vector7d::Zero();
        math::Vector6d error = math::Vector6d::Zero();
        math::Vector6d error_dot = math::Vector6d::Zero();
    };

    /**
     * @brief 读取 YAML 参数并构造惯量、刚度和阻尼矩阵。
     * @param node_handle 控制器私有命名空间 NodeHandle。
     * @return 参数读取和检查成功返回 true。
     */
    bool loadParameters(ros::NodeHandle& node_handle);

    /**
     * @brief 获取实时控制所需硬件 handle。
     * @param robot_hw ros_control 硬件抽象指针。
     * @param joint_names 7 个 Panda 关节名称。
     * @return handle 获取成功返回 true。
     */
    bool initHandles(hardware_interface::RobotHW* robot_hw, const std::vector<std::string>& joint_names);

    /**
     * @brief reference topic 的非实时回调。
     * @param message 输入的 SE(3) reference 消息。
     */
    void referenceCallback(const space_assembly_msgs::Se3ReferenceConstPtr& message);

    /**
     * @brief 根据 reference 有效性、超时和误差阈值选择本周期目标。
     * @param time 当前控制周期时间戳。
     * @param model_data 当前机器人模型数据。
     * @return 本周期实际用于控制的目标状态。
     */
    DesiredState selectDesiredState(const ros::Time& time, const math::ModelData& model_data);

    /**
     * @brief 在没有有效 SE(3) reference 时执行关节空间力矩保持。
     * @param model_data 当前机器人模型数据。
     * @return 保持启动关节角所需的 7 维关节力矩。
     */
    TorqueResult computeJointSpaceHoldTorque(const math::ModelData& model_data);

    /**
     * @brief 执行 SE(3) 阻抗控制律和 nullspace 项。
     * @param model_data 当前机器人模型数据。
     * @param desired 本周期目标状态。
     * @param period 与上一周期的时间间隔。
     * @return 7 维关节力矩以及用于状态发布的误差。
     */
    TorqueResult computeTorque(const math::ModelData& model_data,
                               const DesiredState& desired,
                               const ros::Duration& period);

    /**
     * @brief 非实时节流发布控制状态。
     * @param time 当前控制周期时间戳。
     * @param desired 本周期目标状态。
     * @param result 力矩计算结果。
     * @param commanded_torque 实际下发到关节接口的力矩。
     * @param torque_rate_saturated 本周期是否触发力矩变化率限制。
     * @param model_data 当前机器人模型数据。
     */
    void publishStatus(const ros::Time& time,
                       const DesiredState& desired,
                       const TorqueResult& result,
                       const math::Vector7d& commanded_torque,
                       bool torque_rate_saturated,
                       const math::ModelData& model_data);

    std::string arm_id_;
    space_assembly_common::tcp_frame::TcpFrameConfig tcp_frame_;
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

    math::Vector7d joint_hold_stiffness_ = math::Vector7d::Zero();
    math::Vector7d joint_hold_damping_ = math::Vector7d::Zero();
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
