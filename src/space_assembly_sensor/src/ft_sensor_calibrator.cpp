#include <algorithm>
#include <chrono>
#include <cstdint>
#include <exception>
#include <iostream>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Geometry>
#include <franka_msgs/FrankaState.h>
#include <ros/ros.h>
#include <space_assembly_common/interface_names.h>
#include <space_assembly_common/tcp_frame.h>
#include <space_assembly_common/transformations.h>
#include <space_assembly_msgs/FtWrenchStamped.h>
#include <xmlrpcpp/XmlRpcValue.h>

#include "space_assembly_sensor/ft_sensor_calibration.h"
#include "space_assembly_sensor/ft_sensor_profile.h"
#include "space_assembly_sensor/ft_sample_pairer.h"

namespace {

namespace transformations = space_assembly_common::transformations;
namespace tcp_frame = space_assembly_common::tcp_frame;

using space_assembly_sensor::FtSensorCalibrationConfig;
using space_assembly_sensor::FtSensorCalibrationResult;
using space_assembly_sensor::FtSensorMountProfile;
using space_assembly_sensor::FtPairStatus;
using space_assembly_sensor::FtSamplePair;
using space_assembly_sensor::FtSamplePairer;
using space_assembly_sensor::FtSensorStaticSample;

/**
 * @brief 使用 source stamp 与 steady receipt time 配对标定消息。
 *
 * 标定节点使用 ros::spinOnce() 主动收消息；每个计数样本必须来自 pairer
 * 返回的一次 fresh raw/state pair。
 */
class LatestMessages {
public:
    explicit LatestMessages(std::string sensor_frame_id)
        : sensor_frame_id_(std::move(sensor_frame_id)) {}

    /**
     * @brief 缓存最新 raw wrench。
     * @param message 传感器原始六维力消息。
     */
    void wrenchCallback(
        const space_assembly_msgs::FtWrenchStampedConstPtr &message) {
        if (message->header.frame_id != sensor_frame_id_) {
            ROS_ERROR_STREAM_THROTTLE(
                1.0, "ft_sensor_calibrator: raw wrench frame `"
                         << message->header.frame_id
                         << "` does not match canonical sensor frame `"
                         << sensor_frame_id_ << "`");
            return;
        }
        static_cast<void>(pairer_.addRaw(
            *message, std::chrono::steady_clock::now()));
    }

    /**
     * @brief 缓存最新 Franka state。
     * @param message Franka 状态消息，标定时主要使用 O_T_EE 并转换到 attachment。
     */
    void stateCallback(const franka_msgs::FrankaStateConstPtr &message) {
        static_cast<void>(pairer_.addState(
            *message, std::chrono::steady_clock::now()));
    }

    /**
     * @brief 在当前静态姿态下采集 raw wrench 均值。
     * @param sample_count 期望采集的样本数。
     * @param sample_rate 采样循环频率。
     * @param wait_timeout 等待足够样本的超时时间。
     * @param tcp_config TCP frame 固定外参。
     * @param sample 输出静态标定样本。
     * @param mean_force_sensor 输出传感器坐标系下的平均力。
     * @param mean_torque_sensor 输出传感器坐标系下的平均力矩。
     * @return 完整采满 sample_count 返回 true；采到部分样本返回 false。
     */
    bool collectMeanSample(int sample_count, double sample_rate, double wait_timeout,
                           const tcp_frame::TcpFrameConfig &tcp_config, FtSensorStaticSample *sample,
                           Eigen::Vector3d *mean_force_sensor, Eigen::Vector3d *mean_torque_sensor) {
        // Drain and discard messages queued while the operator moved the arm;
        // only callbacks received after this pose-local reset may be counted.
        ros::spinOnce();
        pairer_.reset();
        ros::WallRate rate(std::max(1.0, sample_rate));
        const auto timeout = std::chrono::duration_cast<
            std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(std::max(0.0, wait_timeout)));
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        int collected = 0;
        Eigen::Vector3d force_sum = Eigen::Vector3d::Zero();
        Eigen::Vector3d torque_sum = Eigen::Vector3d::Zero();
        franka_msgs::FrankaState state_snapshot;

        while (ros::ok() && collected < sample_count &&
               std::chrono::steady_clock::now() < deadline) {
            ros::spinOnce();

            FtSamplePair pair;
            const auto steady_now = std::chrono::steady_clock::now();
            const FtPairStatus status =
                pairer_.takeNext(ros::Time::now(), steady_now, &pair);
            if (status == FtPairStatus::kReady) {
                const auto raw_wrench =
                    transformations::vectorFromWrench(pair.raw.wrench);
                force_sum += raw_wrench.head<3>();
                torque_sum += raw_wrench.tail<3>();
                state_snapshot = pair.state;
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
        const Eigen::Matrix4d transform_base_ee = transformations::transformFromFrankaArray(state_snapshot.O_T_EE);
        sample->rotation_base_tcp =
            tcp_frame::transformBaseTcp(transform_base_ee, tcp_config.transform_ee_tcp).block<3, 3>(0, 0);
        return collected == sample_count;
    }

private:
    const std::string sensor_frame_id_;
    FtSamplePairer pairer_;
};

} // namespace

/**
 * @brief FT sensor 标定节点入口。
 * @param argc 命令行参数数量。
 * @param argv 命令行参数数组。
 * @return 标定成功返回 0，采样或拟合失败返回非零。
 */
int main(int argc, char **argv) {
    ros::init(argc, argv, "ft_sensor_calibrator");
    ros::NodeHandle nh;
    ros::NodeHandle private_nh("~");

    std::string interface_namespace;
    std::string robot_config_ns;
    std::string mode;
    std::string output_path;
    std::string samples_csv_path;
    std::string sensor_id_override;
    int pose_count = 15;
    int sample_count = 100;
    double sample_rate = 100.0;
    double settle_time = 1.0;
    double wait_timeout = 30.0;

    private_nh.param<std::string>("interface_namespace", interface_namespace,
                                  "/space_assembly");
    space_assembly_common::InterfaceNames interface_names;
    std::string detail;
    if (!space_assembly_common::makeInterfaceNames(
            interface_namespace, &interface_names, &detail)) {
        ROS_FATAL_STREAM("ft_sensor_calibrator: invalid `interface_namespace`: "
                         << detail);
        return 1;
    }
    ros::NodeHandle public_node_handle(interface_namespace);
    if (!private_nh.getParam("robot_config_ns", robot_config_ns)) {
        ROS_FATAL("ft_sensor_calibrator: required private parameter `robot_config_ns` is missing");
        return 1;
    }
    if (!space_assembly_common::validateAbsoluteRobotConfigNamespace(robot_config_ns, &detail)) {
        ROS_FATAL_STREAM("ft_sensor_calibrator: invalid `robot_config_ns`: " << detail);
        return 1;
    }
    ros::NodeHandle robot_profile_nh(robot_config_ns);
    FtSensorMountProfile mount_profile;
    if (!space_assembly_sensor::loadFtSensorMountProfile(robot_profile_nh, &mount_profile, &detail)) {
        ROS_FATAL_STREAM("ft_sensor_calibrator: failed to load robot profile from `"
                         << robot_config_ns << "`: " << detail);
        return 1;
    }
    tcp_frame::TcpFrameConfig tcp_config = mount_profile.robot.tcp;

    ros::NodeHandle selected_config_nh = private_nh;
    std::string legacy_config_ns;
    private_nh.param<std::string>("legacy_config_ns", legacy_config_ns, "");
    if (!legacy_config_ns.empty()) {
        if (!space_assembly_common::validateAbsoluteRobotConfigNamespace(
                legacy_config_ns, &detail)) {
            ROS_FATAL_STREAM("ft_sensor_calibrator: invalid legacy_config_ns: "
                             << detail);
            return 1;
        }
        selected_config_nh = ros::NodeHandle(legacy_config_ns);
        XmlRpc::XmlRpcValue legacy_root;
        if (!selected_config_nh.getParam("", legacy_root) ||
            legacy_root.getType() != XmlRpc::XmlRpcValue::TypeStruct) {
            ROS_FATAL("ft_sensor_calibrator: explicit legacy config is missing");
            return 1;
        }
        ROS_WARN_STREAM("ft_sensor_calibrator: using explicit legacy config `"
                        << legacy_config_ns << "`");
    }

    ros::NodeHandle operation_nh(selected_config_nh, "operation");
    ros::NodeHandle sampling_nh(selected_config_nh, "sampling");
    ros::NodeHandle outputs_nh(selected_config_nh, "outputs");

    operation_nh.param<std::string>("mode", mode, "collect_static_sample");
    outputs_nh.param<std::string>("calibration_path", output_path, "/tmp/space_assembly_ft_sensor_calibration.yaml");
    outputs_nh.param<std::string>("samples_csv_path", samples_csv_path, "/tmp/space_assembly_ft_sensor_samples.csv");
    sampling_nh.param("pose_count", pose_count, pose_count);
    sampling_nh.param("sample_count", sample_count, sample_count);
    sampling_nh.param("sample_rate", sample_rate, sample_rate);
    sampling_nh.param("settle_time", settle_time, settle_time);
    sampling_nh.param("wait_timeout", wait_timeout, wait_timeout);

    std::string override_config_ns;
    private_nh.param<std::string>(
        "override_config_ns", override_config_ns,
        interface_namespace + "/overrides/ft_sensor_calibrator");
    if (!space_assembly_common::validateAbsoluteRobotConfigNamespace(
            override_config_ns, &detail)) {
        ROS_FATAL_STREAM("ft_sensor_calibrator: invalid override_config_ns: "
                         << detail);
        return 1;
    }
    ros::NodeHandle override_nh(override_config_ns);
    ros::NodeHandle override_operation_nh(override_nh, "operation");
    override_operation_nh.param<std::string>("mode", mode, mode);
    override_nh.param<std::string>("sensor_id_override", sensor_id_override,
                                   sensor_id_override);

    FtSensorCalibrationConfig config;
    config.sensor_id = sensor_id_override.empty() ? mount_profile.sensor_id : sensor_id_override;
    config.rotation_tcp_sensor = mount_profile.rotation_tcp_sensor;
    config.position_tcp_sensor = mount_profile.position_tcp_sensor;
    config.gravity_base = mount_profile.gravity_base;

    LatestMessages latest_messages(mount_profile.sensor_frame_id);
    ros::Subscriber wrench_subscriber =
        public_node_handle.subscribe(interface_names.raw_wrench, 20,
                                     &LatestMessages::wrenchCallback,
                                     &latest_messages);
    ros::Subscriber state_subscriber =
        nh.subscribe("franka_states", 20, &LatestMessages::stateCallback,
                     &latest_messages);

    ROS_INFO_STREAM("ft_sensor_calibrator: raw wrench topic = "
                    << wrench_subscriber.getTopic());
    ROS_INFO_STREAM("ft_sensor_calibrator: Franka state topic = "
                    << state_subscriber.getTopic());

    if (mode == "collect_static_sample") {
        // 方案 B 使用：Desk 摆好姿态、FCI 恢复后，只采当前静态姿态的一行样本。
        FtSensorStaticSample sample;
        Eigen::Vector3d force_sensor;
        Eigen::Vector3d torque_sensor;
        if (!latest_messages.collectMeanSample(sample_count, sample_rate, wait_timeout, tcp_config, &sample,
                                               &force_sensor, &torque_sensor)) {
            ROS_FATAL("ft_sensor_calibrator: 当前静态姿态采样失败，请检查 raw wrench 和 Franka state topic。");
            return 1;
        }
        space_assembly_sensor::appendFtSensorSampleCsv(samples_csv_path, sample);
        ROS_INFO_STREAM("ft_sensor_calibrator: sample appended to " << samples_csv_path);
        ROS_INFO_STREAM("sample force_S = " << force_sensor.transpose()
                                            << ", torque_S = " << torque_sensor.transpose());
        return 0;
    }

    if (mode == "solve_static_calibration") {
        // 方案 B 使用：从多次单姿态采样生成的 CSV 中离线求解标定参数。
        std::vector<FtSensorStaticSample> samples;
        if (!space_assembly_sensor::readFtSensorSamplesCsv(samples_csv_path, &samples)) {
            ROS_FATAL_STREAM("ft_sensor_calibrator: 无法读取有效样本: " << samples_csv_path);
            return 1;
        }

        if (config.sensor_id.empty()) {
            ROS_FATAL("ft_sensor_calibrator: solve mode requires a physical sensor_id in the robot profile "
                      "or ~sensor_id_override");
            return 1;
        }
        const FtSensorCalibrationResult result = space_assembly_sensor::solveFtSensorStaticCalibration(samples, config);
        if (!space_assembly_sensor::writeFtSensorCalibrationResultYaml(output_path, result, &detail)) {
            ROS_FATAL_STREAM("ft_sensor_calibrator: failed to write calibration fragment: " << detail);
            return 1;
        }

        ROS_INFO_STREAM("ft_sensor_calibrator: loaded " << samples.size() << " samples from " << samples_csv_path);
        ROS_INFO_STREAM("ft_sensor_calibrator: calibration written to " << output_path);
        ROS_INFO_STREAM("ft_sensor_calibrator: mass = " << result.mass << " kg, center_of_mass_tcp = "
                                                        << result.center_of_mass_tcp.transpose());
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
        if (!latest_messages.collectMeanSample(sample_count, sample_rate, wait_timeout, tcp_config, &sample,
                                               &force_sensor, &torque_sensor)) {
            ROS_FATAL("ft_sensor_calibrator: 单姿态采样失败，请检查 raw wrench 和 Franka state topic。");
            return 1;
        }
        space_assembly_sensor::writeFtSensorSinglePoseResultYaml(output_path, force_sensor, torque_sensor);
        ROS_INFO_STREAM("ft_sensor_calibrator: 单姿态 raw 均值已写入 " << output_path);
        return 0;
    }

    if (mode != "multi_pose_static") {
        ROS_FATAL_STREAM("ft_sensor_calibrator: unknown mode = " << mode);
        return 1;
    }
    if (config.sensor_id.empty()) {
        ROS_FATAL("ft_sensor_calibrator: multi_pose_static requires a physical sensor_id in the robot profile "
                  "or ~sensor_id_override");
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
        if (!latest_messages.collectMeanSample(sample_count, sample_rate, wait_timeout, tcp_config, &sample,
                                               &force_sensor, &torque_sensor)) {
            ROS_FATAL_STREAM("ft_sensor_calibrator: 第 " << (pose_index + 1) << " 个姿态采样不足。");
            return 1;
        }
        samples.push_back(sample);
        ROS_INFO_STREAM("pose " << (pose_index + 1) << ": force_S = " << force_sensor.transpose()
                                << ", torque_S = " << torque_sensor.transpose());
    }

    const FtSensorCalibrationResult result = space_assembly_sensor::solveFtSensorStaticCalibration(samples, config);
    space_assembly_sensor::writeFtSensorSamplesCsv(samples_csv_path, samples);
    if (!space_assembly_sensor::writeFtSensorCalibrationResultYaml(output_path, result, &detail)) {
        ROS_FATAL_STREAM("ft_sensor_calibrator: failed to write calibration fragment: " << detail);
        return 1;
    }

    ROS_INFO_STREAM("ft_sensor_calibrator: samples written to " << samples_csv_path);
    ROS_INFO_STREAM("ft_sensor_calibrator: calibration written to " << output_path);
    ROS_INFO_STREAM("ft_sensor_calibrator: mass = " << result.mass << " kg, center_of_mass_tcp = "
                                                    << result.center_of_mass_tcp.transpose());
    ROS_INFO_STREAM("ft_sensor_calibrator: force_rmse = " << result.force_rmse
                                                          << ", torque_rmse = " << result.torque_rmse);
    if (!result.valid) {
        ROS_WARN_STREAM("ft_sensor_calibrator: " << result.detail);
        return 2;
    }
    return 0;
}
