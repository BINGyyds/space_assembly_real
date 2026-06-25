#include <algorithm>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Geometry>
#include <franka_msgs/FrankaState.h>
#include <geometry_msgs/WrenchStamped.h>
#include <ros/ros.h>

#include "space_assembly_sensor/ft_sensor_calibration.h"

namespace {

using space_assembly_sensor::FtSensorCalibrationConfig;
using space_assembly_sensor::FtSensorCalibrationResult;

/**
 * @brief 将 FrankaState::O_T_EE 数组转换为 Eigen 齐次变换矩阵。
 * @param values Franka state 中按列主序存储的 4x4 末端位姿数组。
 * @return Eigen 4x4 齐次变换矩阵。
 */
Eigen::Matrix4d transformFromFrankaArray(const franka_msgs::FrankaState::_O_T_EE_type& values)
{
    return Eigen::Map<const Eigen::Matrix<double, 4, 4, Eigen::ColMajor>>(values.data());
}

/**
 * @brief 从 WrenchStamped 中取出传感器坐标系下的力。
 * @param message 原始六维力消息。
 * @return 传感器坐标系 {S} 下的三维力。
 */
Eigen::Vector3d forceFromMessage(const geometry_msgs::WrenchStamped& message)
{
    return Eigen::Vector3d(message.wrench.force.x, message.wrench.force.y, message.wrench.force.z);
}

/**
 * @brief 从 WrenchStamped 中取出传感器坐标系下的力矩。
 * @param message 原始六维力消息。
 * @return 传感器坐标系 {S} 下的三维力矩。
 */
Eigen::Vector3d torqueFromMessage(const geometry_msgs::WrenchStamped& message)
{
    return Eigen::Vector3d(message.wrench.torque.x, message.wrench.torque.y, message.wrench.torque.z);
}

/**
 * @brief 将 Eigen 三维向量转换为 std::vector。
 * @param value 输入 Eigen 三维向量。
 * @return 三元素数组。
 */
std::vector<double> eigenVectorToStd(const Eigen::Vector3d& value)
{
    return {value.x(), value.y(), value.z()};
}

/**
 * @brief 将 3x3 矩阵按行主序展开。
 * @param matrix 输入 3x3 矩阵。
 * @return 按 row-major 顺序排列的 9 个数。
 */
std::vector<double> eigenMatrixToRowMajorStd(const Eigen::Matrix3d& matrix)
{
    std::vector<double> values;
    values.reserve(9);
    for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 3; ++col) {
            values.push_back(matrix(row, col));
        }
    }
    return values;
}

/**
 * @brief 读取固定长度数组参数。
 * @param nh 参数所在 NodeHandle。
 * @param name 参数名。
 * @param default_value 参数不存在时使用的默认值，同时用于长度检查。
 * @param value 输出参数值。
 * @return 参数不存在或长度正确时返回 true，长度不匹配时返回 false。
 */
bool readVectorParam(const ros::NodeHandle& nh,
                     const std::string& name,
                     const std::vector<double>& default_value,
                     std::vector<double>* value)
{
    if (!nh.getParam(name, *value)) {
        *value = default_value;
        return true;
    }
    if (value->size() != default_value.size()) {
        ROS_ERROR_STREAM("参数 " << nh.getNamespace() << "/" << name << " 长度应为 " << default_value.size());
        return false;
    }
    return true;
}

/**
 * @brief 读取 3 维向量参数。
 * @param nh 参数所在 NodeHandle。
 * @param name 参数名。
 * @param default_value 参数不存在时使用的默认值。
 * @param value 输出 Eigen 三维向量。
 * @return 参数读取和长度检查成功返回 true。
 */
bool readVector3Param(const ros::NodeHandle& nh,
                      const std::string& name,
                      const Eigen::Vector3d& default_value,
                      Eigen::Vector3d* value)
{
    std::vector<double> values;
    if (!readVectorParam(nh, name, eigenVectorToStd(default_value), &values)) {
        return false;
    }
    *value = Eigen::Vector3d(values[0], values[1], values[2]);
    return true;
}

/**
 * @brief 读取 3x3 矩阵参数。
 * @param nh 参数所在 NodeHandle。
 * @param name 参数名。
 * @param default_value 参数不存在时使用的默认矩阵。
 * @param value 输出 Eigen 3x3 矩阵。
 * @return 参数读取和长度检查成功返回 true。
 */
bool readMatrix3Param(const ros::NodeHandle& nh,
                      const std::string& name,
                      const Eigen::Matrix3d& default_value,
                      Eigen::Matrix3d* value)
{
    std::vector<double> values;
    if (!readVectorParam(nh, name, eigenMatrixToRowMajorStd(default_value), &values)) {
        return false;
    }
    *value << values[0], values[1], values[2],
        values[3], values[4], values[5],
        values[6], values[7], values[8];
    return true;
}

/**
 * @brief FT sensor 运行时补偿节点。
 *
 * 节点订阅 raw wrench 和 Franka state，按当前末端姿态扣除零偏与工具重力，
 * 并发布表达在末端控制坐标系中的接触 wrench。
 */
class FtSensorCompensator
{
public:
    /**
     * @brief 构造补偿器。
     * @param config 固定的传感器安装几何参数。
     * @param calibration 多姿态静态标定结果。
     * @param output_frame_id 输出 WrenchStamped 使用的 frame_id。
     */
    FtSensorCompensator(FtSensorCalibrationConfig config,
                        FtSensorCalibrationResult calibration,
                        std::string output_frame_id)
        : config_(std::move(config)),
          calibration_(std::move(calibration)),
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
     * @param message Franka 状态消息，用于获得当前 O_T_EE 姿态。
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

        const Eigen::Matrix3d rotation_base_ee = transformFromFrankaArray(state_snapshot.O_T_EE).block<3, 3>(0, 0);

        // 使用当前末端姿态计算工具重力项，再从 raw wrench 中扣除。
        const auto contact = space_assembly_sensor::compensateFtSensorWrench(config_,
                                                                              calibration_,
                                                                              rotation_base_ee,
                                                                              forceFromMessage(wrench_snapshot),
                                                                              torqueFromMessage(wrench_snapshot));

        geometry_msgs::WrenchStamped output;
        output.header.stamp = ros::Time::now();
        output.header.frame_id = output_frame_id_;
        output.wrench.force.x = contact.force.x();
        output.wrench.force.y = contact.force.y();
        output.wrench.force.z = contact.force.z();
        output.wrench.torque.x = contact.torque.x();
        output.wrench.torque.y = contact.torque.y();
        output.wrench.torque.z = contact.torque.z();
        publisher_.publish(output);
    }

private:
    FtSensorCalibrationConfig config_;
    FtSensorCalibrationResult calibration_;
    std::string output_frame_id_;
    ros::Publisher publisher_;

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
    ros::init(argc, argv, "ft_sensor_compensator");
    ros::NodeHandle nh;
    ros::NodeHandle private_nh("~");

    std::string raw_wrench_topic;
    std::string state_topic;
    std::string output_topic;
    std::string output_frame_id;
    double publish_rate = 100.0;

    private_nh.param<std::string>("raw_wrench_topic", raw_wrench_topic, "/space_assembly/ft_sensor/raw");
    private_nh.param<std::string>("state_topic", state_topic, "/franka_state_controller/franka_states");
    private_nh.param<std::string>("output_topic", output_topic, "/space_assembly/ft_sensor/contact_wrench");
    private_nh.param<std::string>("output_frame_id", output_frame_id, "panda_EE");
    private_nh.param("publish_rate", publish_rate, publish_rate);

    FtSensorCalibrationConfig config;
    FtSensorCalibrationResult calibration;

    // 这些参数通常由 ft_sensor_calibrator 的输出复制回 bringup 配置。
    if (!readMatrix3Param(private_nh, "rotation_ee_sensor", Eigen::Matrix3d::Identity(), &config.rotation_ee_sensor) ||
        !readVector3Param(private_nh, "position_ee_sensor", Eigen::Vector3d::Zero(), &config.position_ee_sensor) ||
        !readVector3Param(private_nh, "gravity_base", Eigen::Vector3d(0.0, 0.0, -9.80665), &config.gravity_base) ||
        !readVector3Param(private_nh, "center_of_mass_ee", Eigen::Vector3d::Zero(), &calibration.center_of_mass_ee) ||
        !readVector3Param(private_nh, "force_bias_ee", Eigen::Vector3d::Zero(), &calibration.force_bias_ee) ||
        !readVector3Param(private_nh, "torque_bias_ee", Eigen::Vector3d::Zero(), &calibration.torque_bias_ee)) {
        return 1;
    }
    private_nh.param("mass", calibration.mass, calibration.mass);
    calibration.valid = calibration.mass > 0.0;
    if (!calibration.valid) {
        ROS_WARN("ft_sensor_compensator: mass <= 0，当前只会做坐标变换和零偏扣除，"
                 "不会补偿工具重力。");
    }

    FtSensorCompensator compensator(config, calibration, output_frame_id);
    ros::Subscriber wrench_subscriber =
        nh.subscribe(raw_wrench_topic, 20, &FtSensorCompensator::wrenchCallback, &compensator);
    ros::Subscriber state_subscriber =
        nh.subscribe(state_topic, 20, &FtSensorCompensator::stateCallback, &compensator);
    ros::Publisher publisher = nh.advertise<geometry_msgs::WrenchStamped>(output_topic, 10);
    compensator.setPublisher(publisher);

    ros::Timer timer = nh.createTimer(ros::Duration(1.0 / std::max(1.0, publish_rate)),
                                      &FtSensorCompensator::timerCallback,
                                      &compensator);

    ROS_INFO_STREAM("ft_sensor_compensator: raw wrench topic = " << raw_wrench_topic);
    ROS_INFO_STREAM("ft_sensor_compensator: output topic = " << output_topic);
    ros::spin();
    return 0;
}
