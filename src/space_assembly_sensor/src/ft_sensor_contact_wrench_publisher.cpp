#include <algorithm>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Geometry>
#include <franka_msgs/FrankaState.h>
#include <geometry_msgs/WrenchStamped.h>
#include <ros/ros.h>
#include <space_assembly_common/tcp_frame.h>
#include <space_assembly_common/transformations.h>

#include "space_assembly_sensor/ft_sensor_calibration.h"

namespace {

namespace transformations = space_assembly_common::transformations;
namespace tcp_frame = space_assembly_common::tcp_frame;

using space_assembly_sensor::FtSensorCalibrationConfig;
using space_assembly_sensor::FtSensorCalibrationResult;
using space_assembly_sensor::FtSensorWrenchTcp;

/**
 * @brief FT sensor 运行时补偿节点。
 *
 * 节点订阅 raw wrench 和 Franka state，按当前 attachment TCP 姿态扣除零偏与工具重力，
 * 并发布表达在 attachment 坐标系中的接触 wrench。
 */
class FtSensorCompensator
{
public:
    /**
     * @brief 构造补偿器。
     * @param config 固定的传感器安装几何参数。
     * @param calibration 多姿态静态标定结果。
     * @param tcp_config Franka O_T_EE 到正式 TCP frame 的固定变换。
     * @param filter_alpha 一阶低通滤波系数，1.0 表示不滤波。
     * @param output_frame_id 输出 WrenchStamped 使用的 frame_id。
     */
    FtSensorCompensator(FtSensorCalibrationConfig config,
                        FtSensorCalibrationResult calibration,
                        tcp_frame::TcpFrameConfig tcp_config,
                        double filter_alpha,
                        std::string output_frame_id)
        : config_(std::move(config)),
          calibration_(std::move(calibration)),
          tcp_config_(std::move(tcp_config)),
          filter_alpha_(std::max(0.0, std::min(1.0, filter_alpha))),
          output_frame_id_(std::move(output_frame_id))
    {
    }

    /**
     * @brief 缓存最新 raw wrench。
     * @param message 传感器原始六维力消息。
     */
    void wrenchCallback(const geometry_msgs::WrenchStampedConstPtr& message)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_wrench_ = *message;
        has_wrench_ = true;
    }

    /**
     * @brief 缓存最新 Franka state。
     * @param message Franka 状态消息，用于获得当前 O_T_EE 并转换到 attachment。
     */
    void stateCallback(const franka_msgs::FrankaStateConstPtr& message)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_state_ = *message;
        has_state_ = true;
    }

    /**
     * @brief 设置补偿后接触力发布器。
     * @param publisher 已由 ROS NodeHandle 创建的 WrenchStamped publisher。
     */
    void setPublisher(const ros::Publisher& publisher)
    {
        publisher_ = publisher;
    }

    /**
     * @brief 定时计算并发布补偿后的接触 wrench。
     * @param event ROS 定时器事件，本函数不依赖其中的时间信息。
     */
    void timerCallback(const ros::TimerEvent&)
    {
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
        const auto contact = space_assembly_sensor::compensateFtSensorWrench(config_,
                                                                              calibration_,
                                                                              rotation_base_tcp,
                                                                              raw_force_sensor,
                                                                              raw_torque_sensor);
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
    FtSensorWrenchTcp filterContactWrench(const FtSensorWrenchTcp& contact)
    {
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

}  // 匿名命名空间

/**
 * @brief FT sensor 运行时补偿节点入口。
 * @param argc 命令行参数数量。
 * @param argv 命令行参数数组。
 * @return 节点正常退出返回 0，参数错误返回非零。
 */
int main(int argc, char** argv)
{
    ros::init(argc, argv, "ft_sensor_contact_wrench_publisher");
    ros::NodeHandle nh;
    ros::NodeHandle private_nh("~");

    std::string raw_wrench_topic;
    std::string state_topic;
    std::string output_topic;
    std::string output_frame_id;
    double publish_rate = 100.0;
    double filter_alpha = 0.2;

    ros::NodeHandle topics_nh(private_nh, "topics");
    ros::NodeHandle frames_nh(private_nh, "frames");
    ros::NodeHandle tcp_nh(frames_nh, "tcp");
    ros::NodeHandle sensor_nh(frames_nh, "sensor");
    ros::NodeHandle gravity_nh(private_nh, "gravity");
    ros::NodeHandle publisher_nh(private_nh, "publisher");
    ros::NodeHandle calibration_nh(private_nh, "calibration");

    topics_nh.param<std::string>("raw_wrench", raw_wrench_topic, "/space_assembly/ft_sensor/raw");
    topics_nh.param<std::string>("state", state_topic, "/franka_state_controller/franka_states");
    topics_nh.param<std::string>("output", output_topic, "/space_assembly/ft_sensor/contact_wrench");
    frames_nh.param<std::string>("output_frame_id", output_frame_id, "attachment");
    publisher_nh.param("publish_rate", publish_rate, publish_rate);
    publisher_nh.param("filter_alpha", filter_alpha, filter_alpha);

    FtSensorCalibrationConfig config;
    FtSensorCalibrationResult calibration;
    tcp_frame::TcpFrameConfig tcp_config;

    // 这些参数通常由 ft_sensor_calibrator 的输出复制回 bringup 配置。
    if (!tcp_frame::readTcpFrameParameters(tcp_nh, &tcp_config) ||
        !transformations::readMatrix3Param(sensor_nh,
                                           "rotation_tcp_sensor",
                                           Eigen::Matrix3d::Identity(),
                                           &config.rotation_tcp_sensor) ||
        !transformations::readVector3Param(sensor_nh,
                                           "position_tcp_sensor",
                                           Eigen::Vector3d::Zero(),
                                           &config.position_tcp_sensor) ||
        !transformations::readVector3Param(gravity_nh,
                                           "base",
                                           Eigen::Vector3d(0.0, 0.0, -9.80665),
                                           &config.gravity_base) ||
        !transformations::readVector3Param(calibration_nh,
                                           "center_of_mass_tcp",
                                           Eigen::Vector3d::Zero(),
                                           &calibration.center_of_mass_tcp) ||
        !transformations::readVector3Param(calibration_nh,
                                           "force_bias_tcp",
                                           Eigen::Vector3d::Zero(),
                                           &calibration.force_bias_tcp) ||
        !transformations::readVector3Param(calibration_nh,
                                           "torque_bias_tcp",
                                           Eigen::Vector3d::Zero(),
                                           &calibration.torque_bias_tcp)) {
        return 1;
    }
    calibration_nh.param("mass", calibration.mass, calibration.mass);
    calibration.valid = calibration.mass > 0.0;
    if (!calibration.valid) {
        ROS_WARN("ft_sensor_contact_wrench_publisher: mass <= 0，当前只会做坐标变换和零偏扣除，"
                 "不会补偿工具重力。");
    }

    FtSensorCompensator compensator(config, calibration, tcp_config, filter_alpha, output_frame_id);
    ros::Subscriber wrench_subscriber =
        nh.subscribe(raw_wrench_topic, 20, &FtSensorCompensator::wrenchCallback, &compensator);
    ros::Subscriber state_subscriber =
        nh.subscribe(state_topic, 20, &FtSensorCompensator::stateCallback, &compensator);
    ros::Publisher publisher = nh.advertise<geometry_msgs::WrenchStamped>(output_topic, 10);
    compensator.setPublisher(publisher);

    ros::Timer timer = nh.createTimer(ros::Duration(1.0 / std::max(1.0, publish_rate)),
                                      &FtSensorCompensator::timerCallback,
                                      &compensator);

    ROS_INFO_STREAM("ft_sensor_contact_wrench_publisher: raw wrench topic = " << raw_wrench_topic);
    ROS_INFO_STREAM("ft_sensor_contact_wrench_publisher: output topic = " << output_topic);
    ROS_INFO_STREAM("ft_sensor_contact_wrench_publisher: contact wrench filter_alpha = "
                    << std::max(0.0, std::min(1.0, filter_alpha)));
    ros::spin();
    return 0;
}
