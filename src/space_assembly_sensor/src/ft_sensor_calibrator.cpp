#include <algorithm>
#include <chrono>
#include <cstdint>
#include <exception>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Geometry>
#include <franka_msgs/FrankaState.h>
#include <ros/ros.h>
#include <space_assembly_common/ros_utils.h>
#include <space_assembly_common/geometry.h>
#include <space_assembly_msgs/FtWrenchStamped.h>

#include "space_assembly_sensor/ft_calibration.h"
#include "space_assembly_sensor/ft_sensor.h"

namespace {

namespace transformations = space_assembly_common::transformations;
namespace tcp_frame = space_assembly_common::tcp_frame;

using space_assembly_sensor::FtSensorCalibrationConfig;
using space_assembly_sensor::FtSensorCalibrationResult;
using space_assembly_sensor::FtSensorMountProfile;
using space_assembly_sensor::FtPairStatus;
using space_assembly_sensor::FtSamplePair;
using space_assembly_sensor::FtSamplePairer;
using space_assembly_sensor::FtCalibrationMaintenanceConfig;
using space_assembly_sensor::FtSensorStaticSample;

constexpr const char *kRobotConfigNamespace =
    "/space_assembly/config/robot";
constexpr const char *kMaintenanceConfigNamespace =
    "/space_assembly/config/maintenance";

// 主动轮询原始六维力与机器人状态；只有新鲜且时间匹配的样本才进入标定窗口。
class LatestMessages {
public:
    explicit LatestMessages(std::string sensor_frame_id)
        : sensor_frame_id_(std::move(sensor_frame_id)) {}

    void wrenchCallback(
        const space_assembly_msgs::FtWrenchStampedConstPtr &message) {
        if (message->header.frame_id != sensor_frame_id_) {
            ROS_ERROR_STREAM_THROTTLE(
                1.0, "ft_sensor_calibrator: 原始六维力 frame `"
                         << message->header.frame_id
                         << "` 与固定传感器 frame `"
                         << sensor_frame_id_ << "`");
            return;
        }
        static_cast<void>(pairer_.addRaw(
            *message, std::chrono::steady_clock::now()));
    }

    void stateCallback(const franka_msgs::FrankaStateConstPtr &message) {
        static_cast<void>(pairer_.addState(
            *message, std::chrono::steady_clock::now()));
    }

    // 输出采用完整静止窗口的均值；样本不足或静止性不合格时保持失败关闭。
    bool collectMeanSample(int sample_count, double sample_rate, double wait_timeout,
                           const tcp_frame::TcpFrameConfig &tcp_config, FtSensorStaticSample *sample,
                           Eigen::Vector3d *mean_force_sensor, Eigen::Vector3d *mean_torque_sensor) {
        // 丢弃操作者移动机械臂期间排队的消息；本姿态复位后收到的配对样本才计数。
        ros::spinOnce();
        pairer_.reset();
        ros::WallRate rate(std::max(1.0, sample_rate));
        const auto timeout = std::chrono::duration_cast<
            std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(std::max(0.0, wait_timeout)));
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        int collected = 0;
        std::vector<space_assembly_sensor::FtSensorStaticWindowObservation>
            observations;
        observations.reserve(static_cast<std::size_t>(
            std::max(0, sample_count)));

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
                const Eigen::Matrix4d transform_base_ee =
                    transformations::transformFromFrankaArray(
                        pair.state.O_T_EE);
                space_assembly_sensor::FtSensorStaticWindowObservation
                    observation;
                observation.force_sensor = raw_wrench.head<3>();
                observation.torque_sensor = raw_wrench.tail<3>();
                observation.transform_base_tcp =
                    tcp_frame::transformBaseTcp(
                        transform_base_ee, tcp_config.transform_ee_tcp);
                observations.push_back(std::move(observation));
                ++collected;
            }
            rate.sleep();
        }

        space_assembly_sensor::FtSensorStaticWindowQuality quality;
        std::string detail;
        if (!space_assembly_sensor::summarizeFtSensorStaticWindow(
                observations, static_cast<std::size_t>(sample_count), sample,
                &quality, &detail)) {
            ROS_ERROR_STREAM("ft_sensor_calibrator: 静止窗口被拒绝: "
                             << detail);
            return false;
        }
        *mean_force_sensor = sample->force_sensor;
        *mean_torque_sensor = sample->torque_sensor;
        ROS_INFO_STREAM("ft_sensor_calibrator: 静止窗口 force_std = "
                        << quality.force_stddev_max
                        << "，torque_std = " << quality.torque_stddev_max
                        << "，translation_span = "
                        << quality.translation_span_m
                        << " m，orientation_span = "
                        << quality.orientation_span_rad << " rad");
        return true;
    }

private:
    const std::string sensor_frame_id_;
    FtSamplePairer pairer_;
};

} // namespace

int main(int argc, char **argv) {
    ros::init(argc, argv, "ft_sensor_calibrator");
    ros::NodeHandle nh;
    ros::NodeHandle private_nh("~");

    std::string interface_namespace;
    std::string mode;
    private_nh.param<std::string>("interface_namespace", interface_namespace,
                                  "/space_assembly");
    space_assembly_common::InterfaceNames interface_names;
    std::string detail;
    if (!space_assembly_common::makeInterfaceNames(
            interface_namespace, &interface_names, &detail)) {
        ROS_FATAL_STREAM("ft_sensor_calibrator: `interface_namespace` 无效: "
                         << detail);
        return 1;
    }
    ros::NodeHandle public_node_handle(interface_namespace);
    // 标定几何固定来自 robot.yaml，采样与输出参数固定来自 maintenance.yaml。
    ros::NodeHandle robot_profile_nh(kRobotConfigNamespace);
    FtSensorMountProfile mount_profile;
    if (!space_assembly_sensor::loadFtSensorMountProfile(robot_profile_nh, &mount_profile, &detail)) {
        ROS_FATAL_STREAM("ft_sensor_calibrator: 无法从固定参数根读取 robot.yaml `"
                         << kRobotConfigNamespace << "`: " << detail);
        return 1;
    }
    if (mount_profile.sensor_id.empty()) {
        ROS_FATAL("ft_sensor_calibrator: robot.yaml 缺少真实 sensor_id，"
                  "拒绝采集或求解无物理身份的标定数据");
        return 1;
    }
    tcp_frame::TcpFrameConfig tcp_config = mount_profile.robot.tcp;

    if (!private_nh.getParam("operation", mode) || mode.empty()) {
        ROS_FATAL("ft_sensor_calibrator: 缺少必需启动参数 `operation`");
        return 1;
    }
    if (mode != "collect_static_sample" &&
        mode != "solve_static_calibration" && mode != "single_pose_bias") {
        ROS_FATAL_STREAM("ft_sensor_calibrator: 不支持的 operation = "
                         << mode);
        return 1;
    }
    ros::NodeHandle maintenance_nh(kMaintenanceConfigNamespace);
    FtCalibrationMaintenanceConfig maintenance_config;
    if (!space_assembly_sensor::loadFtCalibrationMaintenanceConfig(
            maintenance_nh, &maintenance_config, &detail)) {
        ROS_FATAL_STREAM(
            "ft_sensor_calibrator: maintenance.yaml 标定参数无效: "
            << detail);
        return 1;
    }

    FtSensorCalibrationConfig config;
    config.sensor_id = mount_profile.sensor_id;
    config.rotation_tcp_sensor = mount_profile.rotation_tcp_sensor;
    config.position_tcp_sensor = mount_profile.position_tcp_sensor;
    config.gravity_base = mount_profile.gravity_base;
    const auto dataset_identity =
        space_assembly_sensor::makeFtSensorCalibrationDatasetIdentity(
            mount_profile);

    LatestMessages latest_messages(mount_profile.sensor_frame_id);
    ros::Subscriber wrench_subscriber =
        public_node_handle.subscribe(interface_names.raw_wrench, 20,
                                     &LatestMessages::wrenchCallback,
                                     &latest_messages);
    ros::Subscriber state_subscriber =
        nh.subscribe("franka_states", 20, &LatestMessages::stateCallback,
                     &latest_messages);

    ROS_INFO_STREAM("ft_sensor_calibrator: 原始六维力 topic = "
                    << wrench_subscriber.getTopic());
    ROS_INFO_STREAM("ft_sensor_calibrator: Franka 状态 topic = "
                    << state_subscriber.getTopic());

    if (mode == "collect_static_sample") {
        // 方案 B 使用：Desk 摆好姿态、FCI 恢复后，只采当前静态姿态的一行样本。
        ROS_INFO_STREAM("ft_sensor_calibrator: 等待静止 "
                        << maintenance_config.settle_time_s << " s");
        ros::WallDuration(maintenance_config.settle_time_s).sleep();
        FtSensorStaticSample sample;
        Eigen::Vector3d force_sensor;
        Eigen::Vector3d torque_sensor;
        if (!latest_messages.collectMeanSample(
                maintenance_config.sample_count,
                maintenance_config.sample_rate_hz,
                maintenance_config.wait_timeout_s, tcp_config, &sample,
                                               &force_sensor, &torque_sensor)) {
            ROS_FATAL("ft_sensor_calibrator: 当前静态姿态采样失败，请检查原始六维力和 Franka 状态 topic。");
            return 1;
        }
        if (!space_assembly_sensor::appendFtSensorSampleCsv(
                maintenance_config.samples_csv, dataset_identity, sample,
                &detail)) {
            ROS_FATAL_STREAM("ft_sensor_calibrator: 保存静态样本失败: "
                             << detail);
            return 1;
        }
        ROS_INFO_STREAM("ft_sensor_calibrator: 样本已追加到 "
                        << maintenance_config.samples_csv);
        ROS_INFO_STREAM("ft_sensor_calibrator: 样本 force_S = "
                        << force_sensor.transpose()
                        << "，torque_S = " << torque_sensor.transpose());
        return 0;
    }

    if (mode == "solve_static_calibration") {
        // 方案 B 使用：从多次单姿态采样生成的 CSV 中离线求解标定参数。
        std::vector<FtSensorStaticSample> samples;
        if (!space_assembly_sensor::readFtSensorSamplesCsv(
                maintenance_config.samples_csv, dataset_identity, &samples,
                &detail)) {
            ROS_FATAL_STREAM("ft_sensor_calibrator: 无法读取有效样本: "
                             << detail);
            return 1;
        }

        const FtSensorCalibrationResult result = space_assembly_sensor::solveFtSensorStaticCalibration(samples, config);
        if (!space_assembly_sensor::writeFtSensorCalibrationResultYaml(
                maintenance_config.calibration_path, result, &detail)) {
            ROS_FATAL_STREAM("ft_sensor_calibrator: 写入标定片段失败: "
                             << detail);
            return 1;
        }

        ROS_INFO_STREAM("ft_sensor_calibrator: 从 "
                        << maintenance_config.samples_csv << " 读取 "
                        << samples.size() << " 个样本");
        ROS_INFO_STREAM("ft_sensor_calibrator: 标定结果已写入 "
                        << maintenance_config.calibration_path);
        ROS_INFO_STREAM("ft_sensor_calibrator: 质量 = " << result.mass
                        << " kg，center_of_mass_tcp = "
                        << result.center_of_mass_tcp.transpose());
        ROS_INFO_STREAM("ft_sensor_calibrator: force_rmse = "
                        << result.force_rmse
                        << "，torque_rmse = " << result.torque_rmse);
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
        ROS_INFO_STREAM("ft_sensor_calibrator: 等待静止 "
                        << maintenance_config.settle_time_s << " s");
        ros::WallDuration(maintenance_config.settle_time_s).sleep();
        if (!latest_messages.collectMeanSample(
                maintenance_config.sample_count,
                maintenance_config.sample_rate_hz,
                maintenance_config.wait_timeout_s, tcp_config, &sample,
                                               &force_sensor, &torque_sensor)) {
            ROS_FATAL("ft_sensor_calibrator: 单姿态采样失败，请检查原始六维力和 Franka 状态 topic。");
            return 1;
        }
        if (!space_assembly_sensor::writeFtSensorSinglePoseResultYaml(
                maintenance_config.calibration_path, force_sensor,
                torque_sensor, &detail)) {
            ROS_FATAL_STREAM("ft_sensor_calibrator: 写入单姿态结果失败: "
                             << detail);
            return 1;
        }
        ROS_INFO_STREAM("ft_sensor_calibrator: 单姿态原始值均值已写入 "
                        << maintenance_config.calibration_path);
        return 0;
    }

    ROS_FATAL("ft_sensor_calibrator: operation 校验出现内部错误");
    return 1;
}
