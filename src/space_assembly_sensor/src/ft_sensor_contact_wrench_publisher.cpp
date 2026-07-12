#include <algorithm>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Geometry>
#include <franka_msgs/FrankaState.h>
#include <geometry_msgs/WrenchStamped.h>
#include <ros/ros.h>
#include <space_assembly_common/interface_names.h>
#include <space_assembly_common/tcp_frame.h>
#include <space_assembly_common/transformations.h>

#include "space_assembly_sensor/ft_sensor_calibration.h"
#include "space_assembly_sensor/ft_sensor_profile.h"

namespace {

namespace transformations = space_assembly_common::transformations;
namespace tcp_frame = space_assembly_common::tcp_frame;

using space_assembly_sensor::FtSensorCalibrationConfig;
using space_assembly_sensor::FtSensorCalibrationResult;
using space_assembly_sensor::FtSensorProfile;
using space_assembly_sensor::FtSensorWrenchTcp;

/**
 * @brief FT sensor 运行时补偿节点。
 *
 * 节点订阅 raw wrench 和 Franka state，按当前 attachment TCP 姿态扣除零偏与工具重力，
 * 并发布表达在 attachment 坐标系中的接触 wrench。
 */
class FtSensorCompensator {
public:
    /**
     * @brief 构造补偿器。
     * @param config 固定的传感器安装几何参数。
     * @param calibration 多姿态静态标定结果。
     * @param tcp_config Franka O_T_EE 到正式 TCP frame 的固定变换。
     * @param filter_alpha 一阶低通滤波系数，1.0 表示不滤波。
     * @param output_frame_id 输出 WrenchStamped 使用的 frame_id。
     */
    FtSensorCompensator(FtSensorCalibrationConfig config, FtSensorCalibrationResult calibration,
                        tcp_frame::TcpFrameConfig tcp_config, double filter_alpha, std::string output_frame_id,
                        std::string sensor_frame_id)
        : config_(std::move(config)), calibration_(std::move(calibration)), tcp_config_(std::move(tcp_config)),
          filter_alpha_(std::max(0.0, std::min(1.0, filter_alpha))), output_frame_id_(std::move(output_frame_id)),
          sensor_frame_id_(std::move(sensor_frame_id)) {}

    /**
     * @brief 缓存最新 raw wrench。
     * @param message 传感器原始六维力消息。
     */
    void wrenchCallback(const geometry_msgs::WrenchStampedConstPtr &message) {
        if (message->header.frame_id != sensor_frame_id_) {
            ROS_ERROR_STREAM_THROTTLE(1.0, "ft_sensor_contact_wrench_publisher: raw wrench frame `"
                                               << message->header.frame_id << "` does not match canonical sensor frame `"
                                               << sensor_frame_id_ << "`");
            return;
        }
        std::lock_guard<std::mutex> lock(mutex_);
        latest_wrench_ = *message;
        has_wrench_ = true;
    }

    /**
     * @brief 缓存最新 Franka state。
     * @param message Franka 状态消息，用于获得当前 O_T_EE 并转换到 attachment。
     */
    void stateCallback(const franka_msgs::FrankaStateConstPtr &message) {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_state_ = *message;
        has_state_ = true;
    }

    /**
     * @brief 设置补偿后接触力发布器。
     * @param publisher 已由 ROS NodeHandle 创建的 WrenchStamped publisher。
     */
    void setPublisher(const ros::Publisher &publisher) { publisher_ = publisher; }

    /**
     * @brief 定时计算并发布补偿后的接触 wrench。
     * @param event ROS 定时器事件，本函数不依赖其中的时间信息。
     */
    void timerCallback(const ros::TimerEvent &) {
        geometry_msgs::WrenchStamped wrench_snapshot;
        franka_msgs::FrankaState state_snapshot;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!has_wrench_ || !has_state_) {
                return;
            }
            wrench_snapshot = latest_wrench_;
            state_snapshot = latest_state_;
        }

        const Eigen::Matrix4d transform_base_ee = transformations::transformFromFrankaArray(state_snapshot.O_T_EE);
        const Eigen::Matrix3d rotation_base_tcp =
            tcp_frame::transformBaseTcp(transform_base_ee, tcp_config_.transform_ee_tcp).block<3, 3>(0, 0);

        // 使用当前 TCP 姿态计算工具重力项，再从 raw wrench 中扣除。
        const Eigen::Vector3d raw_force_sensor = transformations::forceFromWrenchStamped(wrench_snapshot);
        const Eigen::Vector3d raw_torque_sensor = transformations::torqueFromWrenchStamped(wrench_snapshot);
        const auto contact = space_assembly_sensor::compensateFtSensorWrench(config_, calibration_, rotation_base_tcp,
                                                                             raw_force_sensor, raw_torque_sensor);
        const auto filtered_contact = filterContactWrench(contact);

        geometry_msgs::WrenchStamped output;
        output.header.stamp = ros::Time::now();
        output.header.frame_id = output_frame_id_;
        output.wrench.force.x = filtered_contact.force.x();
        output.wrench.force.y = filtered_contact.force.y();
        output.wrench.force.z = filtered_contact.force.z();
        output.wrench.torque.x = filtered_contact.torque.x();
        output.wrench.torque.y = filtered_contact.torque.y();
        output.wrench.torque.z = filtered_contact.torque.z();
        publisher_.publish(output);
    }

private:
    /**
     * @brief 对补偿后的接触 wrench 执行一阶低通滤波。
     * @param contact 当前周期补偿后的接触 wrench。
     * @return 滤波后的接触 wrench。
     */
    FtSensorWrenchTcp filterContactWrench(const FtSensorWrenchTcp &contact) {
        if (!has_filtered_contact_ || filter_alpha_ >= 1.0) {
            filtered_force_ = contact.force;
            filtered_torque_ = contact.torque;
            has_filtered_contact_ = true;
        } else {
            filtered_force_ = filter_alpha_ * contact.force + (1.0 - filter_alpha_) * filtered_force_;
            filtered_torque_ = filter_alpha_ * contact.torque + (1.0 - filter_alpha_) * filtered_torque_;
        }

        FtSensorWrenchTcp filtered;
        filtered.force = filtered_force_;
        filtered.torque = filtered_torque_;
        return filtered;
    }

    FtSensorCalibrationConfig config_;
    FtSensorCalibrationResult calibration_;
    tcp_frame::TcpFrameConfig tcp_config_;
    double filter_alpha_ = 0.2;
    std::string output_frame_id_;
    std::string sensor_frame_id_;
    ros::Publisher publisher_;
    Eigen::Vector3d filtered_force_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d filtered_torque_ = Eigen::Vector3d::Zero();
    bool has_filtered_contact_ = false;

    std::mutex mutex_;
    geometry_msgs::WrenchStamped latest_wrench_;
    franka_msgs::FrankaState latest_state_;
    bool has_wrench_ = false;
    bool has_state_ = false;
};

} // namespace

/**
 * @brief FT sensor 运行时补偿节点入口。
 * @param argc 命令行参数数量。
 * @param argv 命令行参数数组。
 * @return 节点正常退出返回 0，参数错误返回非零。
 */
int main(int argc, char **argv) {
    ros::init(argc, argv, "ft_sensor_contact_wrench_publisher");
    ros::NodeHandle nh;
    ros::NodeHandle private_nh("~");

    std::string interface_namespace;
    std::string robot_config_ns;
    std::string output_frame_id;
    double publish_rate = 100.0;
    double filter_alpha = 0.2;

    private_nh.param<std::string>("interface_namespace", interface_namespace,
                                  "/space_assembly");
    space_assembly_common::InterfaceNames interface_names;
    std::string detail;
    if (!space_assembly_common::makeInterfaceNames(
            interface_namespace, &interface_names, &detail)) {
        ROS_FATAL_STREAM("ft_sensor_contact_wrench_publisher: invalid "
                         "`interface_namespace`: " << detail);
        return 1;
    }
    ros::NodeHandle public_node_handle(interface_namespace);
    if (!private_nh.getParam("robot_config_ns", robot_config_ns)) {
        ROS_FATAL("ft_sensor_contact_wrench_publisher: required private parameter "
                  "`robot_config_ns` is missing");
        return 1;
    }
    if (!space_assembly_common::validateAbsoluteRobotConfigNamespace(robot_config_ns, &detail)) {
        ROS_FATAL_STREAM("ft_sensor_contact_wrench_publisher: invalid `robot_config_ns`: " << detail);
        return 1;
    }
    ros::NodeHandle robot_profile_nh(robot_config_ns);
    FtSensorProfile sensor_profile;
    if (!space_assembly_sensor::loadFtSensorProfile(robot_profile_nh, &sensor_profile, &detail)) {
        ROS_FATAL_STREAM("ft_sensor_contact_wrench_publisher: failed to load robot profile from `"
                         << robot_config_ns << "`: " << detail);
        return 1;
    }
    if (!space_assembly_sensor::validateFtSensorCompensationReadiness(
            sensor_profile, space_assembly_sensor::defaultFtSensorCompensationLimits(), &detail)) {
        ROS_FATAL_STREAM("ft_sensor_contact_wrench_publisher: calibration is not ready: " << detail);
        return 1;
    }
    tcp_frame::TcpFrameConfig tcp_config = sensor_profile.robot.tcp;
    output_frame_id = sensor_profile.robot.tcp.frame_id;

    ros::NodeHandle publisher_nh(private_nh, "publisher");

    publisher_nh.param("publish_rate", publish_rate, publish_rate);
    publisher_nh.param("filter_alpha", filter_alpha, filter_alpha);

    FtSensorCalibrationConfig config;
    config.sensor_id = sensor_profile.sensor_id;
    config.rotation_tcp_sensor = sensor_profile.rotation_tcp_sensor;
    config.position_tcp_sensor = sensor_profile.position_tcp_sensor;
    config.gravity_base = sensor_profile.gravity_base;
    const FtSensorCalibrationResult calibration = sensor_profile.calibration;

    FtSensorCompensator compensator(config, calibration, tcp_config, filter_alpha, output_frame_id,
                                    sensor_profile.sensor_frame_id);
    ros::Subscriber wrench_subscriber =
        public_node_handle.subscribe(interface_names.raw_wrench, 20,
                                     &FtSensorCompensator::wrenchCallback,
                                     &compensator);
    ros::Subscriber state_subscriber =
        nh.subscribe("franka_states", 20, &FtSensorCompensator::stateCallback,
                     &compensator);
    ros::Publisher publisher =
        public_node_handle.advertise<geometry_msgs::WrenchStamped>(
            interface_names.contact_wrench, 10);
    compensator.setPublisher(publisher);

    ros::Timer timer = nh.createTimer(ros::Duration(1.0 / std::max(1.0, publish_rate)),
                                      &FtSensorCompensator::timerCallback, &compensator);

    ROS_INFO_STREAM("ft_sensor_contact_wrench_publisher: raw wrench topic = "
                    << wrench_subscriber.getTopic());
    ROS_INFO_STREAM("ft_sensor_contact_wrench_publisher: Franka state topic = "
                    << state_subscriber.getTopic());
    ROS_INFO_STREAM("ft_sensor_contact_wrench_publisher: output topic = "
                    << publisher.getTopic());
    ROS_INFO_STREAM("ft_sensor_contact_wrench_publisher: contact wrench filter_alpha = "
                    << std::max(0.0, std::min(1.0, filter_alpha)));
    ros::spin();
    return 0;
}
