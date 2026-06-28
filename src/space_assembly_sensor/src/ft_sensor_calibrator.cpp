#include <algorithm>
#include <cstdint>
#include <exception>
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
#include <space_assembly_common/transformations.h>

#include "space_assembly_sensor/ft_sensor_calibration.h"

namespace {

namespace transformations = space_assembly_common::transformations;

using space_assembly_sensor::FtSensorCalibrationConfig;
using space_assembly_sensor::FtSensorCalibrationResult;
using space_assembly_sensor::FtSensorStaticSample;

/**
 * @brief 将 Eigen 三维向量转换为 std::vector。
 * @param value 输入 Eigen 三维向量。
 * @return 便于写入 YAML/CSV 的三元素数组。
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
 * @brief 将数值数组格式化为 YAML 一行数组。
 * @param values 输入数值数组。
 * @return 形如 "[a, b, c]" 的字符串。
 */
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

/**
 * @brief 按逗号切分一行 CSV 数值。
 * @param line CSV 数据行。
 * @param values 输出数值数组。
 * @return 全部字段解析成功返回 true。
 */
bool parseCsvNumbers(const std::string& line, std::vector<double>* values)
{
    values->clear();
    std::stringstream line_stream(line);
    std::string field;
    while (std::getline(line_stream, field, ',')) {
        try {
            values->push_back(std::stod(field));
        } catch (const std::exception&) {
            return false;
        }
    }
    return true;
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
 * @brief 保存标定期间最新的 raw wrench 和 Franka state。
 *
 * 标定节点使用 ros::spinOnce() 主动收消息，采样循环从该缓存中读取最新数据。
 */
class LatestMessages
{
public:
    /**
     * @brief 缓存最新 raw wrench。
     * @param message 传感器原始六维力消息。
     */
    void wrenchCallback(const geometry_msgs::WrenchStampedConstPtr& message)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_wrench_ = *message;
        ++wrench_sequence_;
    }

    /**
     * @brief 缓存最新 Franka state。
     * @param message Franka 状态消息，标定时主要使用 O_T_EE。
     */
    void stateCallback(const franka_msgs::FrankaStateConstPtr& message)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_state_ = *message;
        ++state_sequence_;
    }

    /**
     * @brief 在当前静态姿态下采集 raw wrench 均值。
     * @param sample_count 期望采集的样本数。
     * @param sample_rate 采样循环频率。
     * @param wait_timeout 等待足够样本的超时时间。
     * @param sample 输出静态标定样本。
     * @param mean_force_sensor 输出传感器坐标系下的平均力。
     * @param mean_torque_sensor 输出传感器坐标系下的平均力矩。
     * @return 完整采满 sample_count 返回 true；采到部分样本返回 false。
     */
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
                // 回调和采样循环共享最新消息，用 mutex 保证读取一致。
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
                force_sum += transformations::forceFromWrenchStamped(wrench_snapshot);
                torque_sum += transformations::torqueFromWrenchStamped(wrench_snapshot);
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
        sample->rotation_base_ee = transformations::transformFromFrankaArray(state_snapshot.O_T_EE).block<3, 3>(0, 0);
        return collected == sample_count;
    }

private:
    std::mutex mutex_;
    geometry_msgs::WrenchStamped latest_wrench_;
    franka_msgs::FrankaState latest_state_;
    std::uint64_t wrench_sequence_ = 0;
    std::uint64_t state_sequence_ = 0;
};

/**
 * @brief 写出单姿态 raw wrench 均值。
 * @param output_path 输出 YAML 路径。
 * @param force_sensor 传感器坐标系下的平均力。
 * @param torque_sensor 传感器坐标系下的平均力矩。
 */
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

/**
 * @brief 写出多姿态标定原始样本。
 * @param csv_path 输出 CSV 路径。
 * @param samples 多姿态静态采样结果。
 */
void writeSamplesCsvHeader(std::ostream& stream)
{
    stream << "index,force_x,force_y,force_z,torque_x,torque_y,torque_z";
    for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 3; ++col) {
            stream << ",R_base_ee_" << row << col;
        }
    }
    stream << "\n";
}

/**
 * @brief 写出单个静态样本 CSV 行。
 * @param stream 输出流。
 * @param index 样本序号。
 * @param sample 静态样本。
 */
void writeSampleCsvRow(std::ostream& stream, std::size_t index, const FtSensorStaticSample& sample)
{
    stream << index << "," << sample.force_sensor.x() << "," << sample.force_sensor.y() << ","
           << sample.force_sensor.z() << "," << sample.torque_sensor.x() << "," << sample.torque_sensor.y() << ","
           << sample.torque_sensor.z();
    for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 3; ++col) {
            stream << "," << sample.rotation_base_ee(row, col);
        }
    }
    stream << "\n";
}

/**
 * @brief 写出多姿态标定原始样本。
 * @param csv_path 输出 CSV 路径。
 * @param samples 多姿态静态采样结果。
 */
void writeSamplesCsv(const std::string& csv_path, const std::vector<FtSensorStaticSample>& samples)
{
    std::ofstream file(csv_path);
    writeSamplesCsvHeader(file);
    for (std::size_t i = 0; i < samples.size(); ++i) {
        writeSampleCsvRow(file, i, samples[i]);
    }
}

/**
 * @brief 读取当前 CSV 中已有样本数量。
 * @param csv_path 样本 CSV 路径。
 * @return 数据行数量，不包含表头。
 */
std::size_t countExistingSamples(const std::string& csv_path)
{
    std::ifstream file(csv_path);
    if (!file.good()) {
        return 0;
    }

    std::size_t count = 0;
    std::string line;
    bool header_skipped = false;
    while (std::getline(file, line)) {
        if (line.empty()) {
            continue;
        }
        if (!header_skipped) {
            header_skipped = true;
            continue;
        }
        ++count;
    }
    return count;
}

/**
 * @brief 判断 CSV 文件是否已经有内容。
 * @param csv_path 样本 CSV 路径。
 * @return 文件存在且非空时返回 true。
 */
bool csvHasContent(const std::string& csv_path)
{
    std::ifstream file(csv_path);
    return file.good() && file.peek() != std::ifstream::traits_type::eof();
}

/**
 * @brief 将当前静态姿态样本追加写入 CSV。
 * @param csv_path 样本 CSV 路径。
 * @param sample 当前静态样本。
 */
void appendSampleCsv(const std::string& csv_path, const FtSensorStaticSample& sample)
{
    const std::size_t existing_count = countExistingSamples(csv_path);
    const bool create_header = !csvHasContent(csv_path);
    std::ofstream file(csv_path, std::ios::app);
    if (create_header) {
        writeSamplesCsvHeader(file);
    }
    writeSampleCsvRow(file, existing_count, sample);
}

/**
 * @brief 从 CSV 读取分次采集的静态样本。
 * @param csv_path 样本 CSV 路径。
 * @param samples 输出静态样本列表。
 * @return 读取成功且至少读取到一个样本时返回 true。
 */
bool readSamplesCsv(const std::string& csv_path, std::vector<FtSensorStaticSample>* samples)
{
    samples->clear();
    std::ifstream file(csv_path);
    if (!file.good()) {
        ROS_ERROR_STREAM("无法打开样本文件: " << csv_path);
        return false;
    }

    std::string line;
    bool header_skipped = false;
    while (std::getline(file, line)) {
        if (line.empty()) {
            continue;
        }
        if (!header_skipped) {
            header_skipped = true;
            continue;
        }

        std::vector<double> values;
        if (!parseCsvNumbers(line, &values) || values.size() != 16) {
            ROS_ERROR_STREAM("样本 CSV 行格式错误: " << line);
            return false;
        }

        FtSensorStaticSample sample;
        sample.force_sensor = Eigen::Vector3d(values[1], values[2], values[3]);
        sample.torque_sensor = Eigen::Vector3d(values[4], values[5], values[6]);
        int value_index = 7;
        for (int row = 0; row < 3; ++row) {
            for (int col = 0; col < 3; ++col) {
                sample.rotation_base_ee(row, col) = values[value_index++];
            }
        }
        samples->push_back(sample);
    }

    return !samples->empty();
}

/**
 * @brief 写出可供补偿节点使用的 FT sensor 标定结果。
 * @param output_path 输出 YAML 路径。
 * @param config 固定的传感器安装几何参数。
 * @param result 多姿态静态标定结果。
 * @param raw_wrench_topic 原始六维力 topic。
 * @param state_topic Franka state topic。
 * @param output_topic 补偿后接触力 topic。
 * @param output_frame_id 补偿后消息使用的坐标系。
 */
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

/**
 * @brief FT sensor 标定节点入口。
 * @param argc 命令行参数数量。
 * @param argv 命令行参数数组。
 * @return 标定成功返回 0，采样或拟合失败返回非零。
 */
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

    private_nh.param<std::string>("mode", mode, "collect_static_sample");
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

    if (mode == "collect_static_sample") {
        // 方案 B 使用：Desk 摆好姿态、FCI 恢复后，只采当前静态姿态的一行样本。
        FtSensorStaticSample sample;
        Eigen::Vector3d force_sensor;
        Eigen::Vector3d torque_sensor;
        if (!latest_messages.collectMeanSample(
                sample_count, sample_rate, wait_timeout, &sample, &force_sensor, &torque_sensor)) {
            ROS_FATAL("ft_sensor_calibrator: 当前静态姿态采样失败，请检查 raw wrench 和 Franka state topic。");
            return 1;
        }
        appendSampleCsv(samples_csv_path, sample);
        ROS_INFO_STREAM("ft_sensor_calibrator: sample appended to " << samples_csv_path);
        ROS_INFO_STREAM("sample force_S = " << force_sensor.transpose() << ", torque_S = "
                                            << torque_sensor.transpose());
        return 0;
    }

    if (mode == "solve_static_calibration") {
        // 方案 B 使用：从多次单姿态采样生成的 CSV 中离线求解标定参数。
        std::vector<FtSensorStaticSample> samples;
        if (!readSamplesCsv(samples_csv_path, &samples)) {
            ROS_FATAL_STREAM("ft_sensor_calibrator: 无法读取有效样本: " << samples_csv_path);
            return 1;
        }

        const FtSensorCalibrationResult result = space_assembly_sensor::solveFtSensorStaticCalibration(samples, config);
        writeFtSensorCalibrationResult(
            output_path, config, result, raw_wrench_topic, state_topic, output_topic, output_frame_id);

        ROS_INFO_STREAM("ft_sensor_calibrator: loaded " << samples.size() << " samples from " << samples_csv_path);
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

    if (mode == "single_pose_bias") {
        // 只采一组静态平均值，不求质量和质心。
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
        // 姿态切换由现场操作者完成，避免标定工具直接控制机械臂运动。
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
