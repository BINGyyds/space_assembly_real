#include <algorithm>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <franka_msgs/FrankaState.h>
#include <geometry_msgs/WrenchStamped.h>
#include <ros/ros.h>

#include "space_assembly_sensor/ft_sensor_calibration.h"

namespace {

using space_assembly_sensor::FtSensorCalibrationConfig;
using space_assembly_sensor::FtSensorCalibrationResult;
using space_assembly_sensor::FtSensorStaticSample;

Eigen::Matrix4d transformFromFrankaArray(const franka_msgs::FrankaState::_O_T_EE_type& values)
{
    return Eigen::Map<const Eigen::Matrix<double, 4, 4, Eigen::ColMajor>>(values.data());
}

Eigen::Vector3d forceFromMessage(const geometry_msgs::WrenchStamped& message)
{
    return Eigen::Vector3d(message.wrench.force.x, message.wrench.force.y, message.wrench.force.z);
}

Eigen::Vector3d torqueFromMessage(const geometry_msgs::WrenchStamped& message)
{
    return Eigen::Vector3d(message.wrench.torque.x, message.wrench.torque.y, message.wrench.torque.z);
}

std::vector<double> eigenVectorToStd(const Eigen::Vector3d& value)
{
    return {value.x(), value.y(), value.z()};
}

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

std::string formatVector(const std::vector<double>& values)
{
    std::ostringstream stream;
    stream << "[";
    for (std::size_t i = 0; i < values.size(); ++i) {
        if (i > 0) {
            stream << ", ";
        }
        stream << values[i];
    }
    stream << "]";
    return stream.str();
}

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

class LatestMessages
{
public:
    void wrenchCallback(const geometry_msgs::WrenchStampedConstPtr& message)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_wrench_ = *message;
        ++wrench_sequence_;
    }

    void stateCallback(const franka_msgs::FrankaStateConstPtr& message)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_state_ = *message;
        ++state_sequence_;
    }

    bool collectMeanSample(int sample_count,
                           double sample_rate,
                           double wait_timeout,
                           FtSensorStaticSample* sample,
                           Eigen::Vector3d* mean_force_sensor,
                           Eigen::Vector3d* mean_torque_sensor)
    {
        ros::Rate rate(std::max(1.0, sample_rate));
        const ros::Time deadline = ros::Time::now() + ros::Duration(wait_timeout);
        std::uint64_t last_wrench_sequence = 0;
        int collected = 0;
        Eigen::Vector3d force_sum = Eigen::Vector3d::Zero();
        Eigen::Vector3d torque_sum = Eigen::Vector3d::Zero();
        franka_msgs::FrankaState state_snapshot;

        while (ros::ok() && collected < sample_count && ros::Time::now() < deadline) {
            ros::spinOnce();

            geometry_msgs::WrenchStamped wrench_snapshot;
            bool has_new_wrench = false;
            bool has_state = false;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                has_new_wrench = wrench_sequence_ > last_wrench_sequence;
                has_state = state_sequence_ > 0;
                if (has_new_wrench) {
                    wrench_snapshot = latest_wrench_;
                    last_wrench_sequence = wrench_sequence_;
                }
                if (has_state) {
                    state_snapshot = latest_state_;
                }
            }

            if (has_new_wrench && has_state) {
                force_sum += forceFromMessage(wrench_snapshot);
                torque_sum += torqueFromMessage(wrench_snapshot);
                ++collected;
            }
            rate.sleep();
        }

        if (collected <= 0) {
            return false;
        }

        *mean_force_sensor = force_sum / static_cast<double>(collected);
        *mean_torque_sensor = torque_sum / static_cast<double>(collected);
        sample->force_sensor = *mean_force_sensor;
        sample->torque_sensor = *mean_torque_sensor;
        sample->rotation_base_ee = transformFromFrankaArray(state_snapshot.O_T_EE).block<3, 3>(0, 0);
        return collected == sample_count;
    }

private:
    std::mutex mutex_;
    geometry_msgs::WrenchStamped latest_wrench_;
    franka_msgs::FrankaState latest_state_;
    std::uint64_t wrench_sequence_ = 0;
    std::uint64_t state_sequence_ = 0;
};

void writeSinglePoseResult(const std::string& output_path,
                           const Eigen::Vector3d& force_sensor,
                           const Eigen::Vector3d& torque_sensor)
{
    std::ofstream file(output_path);
    file << "# 单姿态 raw wrench 均值只用于通电检查，"
            "不能作为多姿态接触力补偿标定结果。\n";
    file << "single_pose_raw_force_sensor: " << formatVector(eigenVectorToStd(force_sensor)) << "\n";
    file << "single_pose_raw_torque_sensor: " << formatVector(eigenVectorToStd(torque_sensor)) << "\n";
}

void writeSamplesCsv(const std::string& csv_path, const std::vector<FtSensorStaticSample>& samples)
{
    std::ofstream file(csv_path);
    file << "index,force_x,force_y,force_z,torque_x,torque_y,torque_z";
    for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 3; ++col) {
            file << ",R_base_ee_" << row << col;
        }
    }
    file << "\n";

    for (std::size_t i = 0; i < samples.size(); ++i) {
        file << i << "," << samples[i].force_sensor.x() << "," << samples[i].force_sensor.y() << ","
             << samples[i].force_sensor.z() << "," << samples[i].torque_sensor.x() << ","
             << samples[i].torque_sensor.y() << "," << samples[i].torque_sensor.z();
        for (int row = 0; row < 3; ++row) {
            for (int col = 0; col < 3; ++col) {
                file << "," << samples[i].rotation_base_ee(row, col);
            }
        }
        file << "\n";
    }
}

void writeFtSensorCalibrationResult(const std::string& output_path,
                                    const FtSensorCalibrationConfig& config,
                                    const FtSensorCalibrationResult& result,
                                    const std::string& raw_wrench_topic,
                                    const std::string& state_topic,
                                    const std::string& output_topic,
                                    const std::string& output_frame_id)
{
    std::ofstream file(output_path);
    file << "# 由 ft_sensor_calibrator 生成。确认 frame 和符号后，再复制到 bringup 配置中使用。\n";
    file << "ft_sensor_compensator:\n";
    file << "  raw_wrench_topic: " << raw_wrench_topic << "\n";
    file << "  state_topic: " << state_topic << "\n";
    file << "  output_topic: " << output_topic << "\n";
    file << "  output_frame_id: " << output_frame_id << "\n";
    file << "  rotation_ee_sensor: " << formatVector(eigenMatrixToRowMajorStd(config.rotation_ee_sensor)) << "\n";
    file << "  position_ee_sensor: " << formatVector(eigenVectorToStd(config.position_ee_sensor)) << "\n";
    file << "  gravity_base: " << formatVector(eigenVectorToStd(config.gravity_base)) << "\n";
    file << "  mass: " << result.mass << "\n";
    file << "  center_of_mass_ee: " << formatVector(eigenVectorToStd(result.center_of_mass_ee)) << "\n";
    file << "  force_bias_ee: " << formatVector(eigenVectorToStd(result.force_bias_ee)) << "\n";
    file << "  torque_bias_ee: " << formatVector(eigenVectorToStd(result.torque_bias_ee)) << "\n";
    file << "  ft_sensor_calibration_detail: " << result.detail << "\n";
    file << "  force_rmse: " << result.force_rmse << "\n";
    file << "  torque_rmse: " << result.torque_rmse << "\n";
}

}  // 匿名命名空间

int main(int argc, char** argv)
{
    ros::init(argc, argv, "ft_sensor_calibrator");
    ros::NodeHandle nh;
    ros::NodeHandle private_nh("~");

    std::string mode;
    std::string raw_wrench_topic;
    std::string state_topic;
    std::string output_topic;
    std::string output_frame_id;
    std::string output_path;
    std::string samples_csv_path;
    int pose_count = 15;
    int sample_count = 100;
    double sample_rate = 100.0;
    double settle_time = 1.0;
    double wait_timeout = 30.0;

    private_nh.param<std::string>("mode", mode, "multi_pose_static");
    private_nh.param<std::string>("raw_wrench_topic", raw_wrench_topic, "/space_assembly/ft_sensor/raw");
    private_nh.param<std::string>("state_topic", state_topic, "/franka_state_controller/franka_states");
    private_nh.param<std::string>("output_topic", output_topic, "/space_assembly/ft_sensor/contact_wrench");
    private_nh.param<std::string>("output_frame_id", output_frame_id, "panda_EE");
    private_nh.param<std::string>("output_path", output_path, "/tmp/space_assembly_ft_sensor_calibration.yaml");
    private_nh.param<std::string>("samples_csv_path", samples_csv_path, "/tmp/space_assembly_ft_sensor_samples.csv");
    private_nh.param("pose_count", pose_count, pose_count);
    private_nh.param("sample_count", sample_count, sample_count);
    private_nh.param("sample_rate", sample_rate, sample_rate);
    private_nh.param("settle_time", settle_time, settle_time);
    private_nh.param("wait_timeout", wait_timeout, wait_timeout);

    FtSensorCalibrationConfig config;
    if (!readMatrix3Param(private_nh, "rotation_ee_sensor", Eigen::Matrix3d::Identity(), &config.rotation_ee_sensor) ||
        !readVector3Param(private_nh, "position_ee_sensor", Eigen::Vector3d::Zero(), &config.position_ee_sensor) ||
        !readVector3Param(private_nh, "gravity_base", Eigen::Vector3d(0.0, 0.0, -9.80665), &config.gravity_base)) {
        return 1;
    }

    LatestMessages latest_messages;
    ros::Subscriber wrench_subscriber =
        nh.subscribe(raw_wrench_topic, 20, &LatestMessages::wrenchCallback, &latest_messages);
    ros::Subscriber state_subscriber =
        nh.subscribe(state_topic, 20, &LatestMessages::stateCallback, &latest_messages);

    ROS_INFO_STREAM("ft_sensor_calibrator: raw wrench topic = " << raw_wrench_topic);
    ROS_INFO_STREAM("ft_sensor_calibrator: Franka state topic = " << state_topic);

    if (mode == "single_pose_bias") {
        FtSensorStaticSample sample;
        Eigen::Vector3d force_sensor;
        Eigen::Vector3d torque_sensor;
        ROS_WARN("single_pose_bias 只用于通电检查，不能作为正式多姿态接触力补偿标定。");
        if (!latest_messages.collectMeanSample(
                sample_count, sample_rate, wait_timeout, &sample, &force_sensor, &torque_sensor)) {
            ROS_FATAL("ft_sensor_calibrator: 单姿态采样失败，请检查 raw wrench 和 Franka state topic。");
            return 1;
        }
        writeSinglePoseResult(output_path, force_sensor, torque_sensor);
        ROS_INFO_STREAM("ft_sensor_calibrator: 单姿态 raw 均值已写入 " << output_path);
        return 0;
    }

    if (mode != "multi_pose_static") {
        ROS_FATAL_STREAM("ft_sensor_calibrator: unknown mode = " << mode);
        return 1;
    }

    std::vector<FtSensorStaticSample> samples;
    samples.reserve(static_cast<std::size_t>(pose_count));
    std::string line;
    for (int pose_index = 0; ros::ok() && pose_index < pose_count; ++pose_index) {
        std::cout << "\n请将机械臂移动到第 " << (pose_index + 1) << "/" << pose_count
                  << " 个静态标定位姿，确认末端无接触并静止后按 Enter。" << std::endl;
        if (!std::getline(std::cin, line)) {
            ROS_FATAL("ft_sensor_calibrator: 无法读取终端确认输入，"
                      "请在可交互的工控机现场终端中运行。");
            return 1;
        }
        ros::Duration(settle_time).sleep();

        FtSensorStaticSample sample;
        Eigen::Vector3d force_sensor;
        Eigen::Vector3d torque_sensor;
        if (!latest_messages.collectMeanSample(
                sample_count, sample_rate, wait_timeout, &sample, &force_sensor, &torque_sensor)) {
            ROS_FATAL_STREAM("ft_sensor_calibrator: 第 " << (pose_index + 1) << " 个姿态采样不足。");
            return 1;
        }
        samples.push_back(sample);
        ROS_INFO_STREAM("pose " << (pose_index + 1) << ": force_S = " << force_sensor.transpose()
                                << ", torque_S = " << torque_sensor.transpose());
    }

    const FtSensorCalibrationResult result = space_assembly_sensor::solveFtSensorStaticCalibration(samples, config);
    writeSamplesCsv(samples_csv_path, samples);
    writeFtSensorCalibrationResult(
        output_path, config, result, raw_wrench_topic, state_topic, output_topic, output_frame_id);

    ROS_INFO_STREAM("ft_sensor_calibrator: samples written to " << samples_csv_path);
    ROS_INFO_STREAM("ft_sensor_calibrator: calibration written to " << output_path);
    ROS_INFO_STREAM("ft_sensor_calibrator: mass = " << result.mass << " kg, center_of_mass_ee = "
                                                    << result.center_of_mass_ee.transpose());
    ROS_INFO_STREAM("ft_sensor_calibrator: force_rmse = " << result.force_rmse
                                                          << ", torque_rmse = " << result.torque_rmse);
    if (!result.valid) {
        ROS_WARN_STREAM("ft_sensor_calibrator: " << result.detail);
        return 2;
    }
    return 0;
}
