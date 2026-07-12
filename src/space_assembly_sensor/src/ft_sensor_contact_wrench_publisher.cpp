#include <chrono>
#include <string>
#include <utility>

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
#include "space_assembly_sensor/ft_wrench_filter.h"

namespace {

namespace transformations = space_assembly_common::transformations;
namespace tcp_frame = space_assembly_common::tcp_frame;

using space_assembly_sensor::FtSensorCalibrationConfig;
using space_assembly_sensor::FtSensorCalibrationResult;
using space_assembly_sensor::FtSensorProfile;
using space_assembly_sensor::FtSensorWrenchTcp;
using space_assembly_sensor::FtIngressStatus;
using space_assembly_sensor::FtPairStatus;
using space_assembly_sensor::FtSamplePair;
using space_assembly_sensor::FtSamplePairer;
using space_assembly_sensor::FtWrenchFilter;

constexpr double kDefaultFilterCutoffHz = 3.5514399210736487;

bool ingressAccepted(FtIngressStatus status) {
    return status == FtIngressStatus::kAccepted ||
           status == FtIngressStatus::kReplacedPendingRaw ||
           status == FtIngressStatus::kSourceRestart;
}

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
     * @param filter_cutoff_hz 一阶低通滤波器的物理截止频率，单位 Hz。
     * @param output_frame_id 输出 FT wrench 使用的 frame_id。
     */
    FtSensorCompensator(FtSensorCalibrationConfig config, FtSensorCalibrationResult calibration,
                        tcp_frame::TcpFrameConfig tcp_config, double filter_cutoff_hz, std::string output_frame_id,
                        std::string sensor_frame_id)
        : config_(std::move(config)), calibration_(std::move(calibration)), tcp_config_(std::move(tcp_config)),
          output_frame_id_(std::move(output_frame_id)), sensor_frame_id_(std::move(sensor_frame_id)),
          filter_(filter_cutoff_hz) {}

    bool valid() const noexcept { return pairer_.valid() && filter_.valid(); }

    /**
     * @brief 缓存最新 raw wrench。
     * @param message 传感器原始六维力消息。
     */
    void wrenchCallback(
        const space_assembly_msgs::FtWrenchStampedConstPtr &message) {
        const auto steady_now = std::chrono::steady_clock::now();
        if (message->header.frame_id != sensor_frame_id_) {
            ROS_ERROR_STREAM_THROTTLE(1.0, "ft_sensor_contact_wrench_publisher: raw wrench frame `"
                                               << message->header.frame_id << "` does not match canonical sensor frame `"
                                               << sensor_frame_id_ << "`");
            tryPublish(steady_now);
            return;
        }
        reportIngress("raw", pairer_.addRaw(*message, steady_now));
        tryPublish(steady_now);
    }

    /**
     * @brief 缓存最新 Franka state。
     * @param message Franka 状态消息，用于获得当前 O_T_EE 并转换到 attachment。
     */
    void stateCallback(const franka_msgs::FrankaStateConstPtr &message) {
        const auto steady_now = std::chrono::steady_clock::now();
        reportIngress("state", pairer_.addState(*message, steady_now));
        tryPublish(steady_now);
    }

    /**
     * @brief 设置补偿后接触力发布器。
     * @param publisher 已由 ROS NodeHandle 创建的 FT wrench publisher。
     */
    void setPublisher(const ros::Publisher &publisher) { publisher_ = publisher; }

private:
    void reportIngress(const char *source, FtIngressStatus status) const {
        if (!ingressAccepted(status)) {
            ROS_WARN_STREAM_THROTTLE(
                1.0, "ft_sensor_contact_wrench_publisher: rejected " << source
                << " sample, ingress status = " << static_cast<int>(status));
        }
    }

    void resetFilterHistory() {
        filter_.reset();
        has_filter_history_ = false;
        last_published_raw_stamp_ = ros::Time();
    }

    void tryPublish(std::chrono::steady_clock::time_point steady_now) {
        FtSamplePair pair;
        const FtPairStatus pair_status =
            pairer_.takeNext(ros::Time::now(), steady_now, &pair);
        if (pair_status != FtPairStatus::kReady) {
            if (pair_status != FtPairStatus::kNoPendingRaw &&
                pair_status != FtPairStatus::kWaitingForState) {
                ROS_WARN_STREAM_THROTTLE(
                    1.0, "ft_sensor_contact_wrench_publisher: sample pair rejected, status = "
                    << static_cast<int>(pair_status));
            }
            return;
        }

        const Eigen::Matrix4d transform_base_ee = transformations::transformFromFrankaArray(pair.state.O_T_EE);
        const Eigen::Matrix3d rotation_base_tcp =
            tcp_frame::transformBaseTcp(transform_base_ee, tcp_config_.transform_ee_tcp).block<3, 3>(0, 0);

        // 使用当前 TCP 姿态计算工具重力项，再从 raw wrench 中扣除。
        const auto raw_wrench =
            transformations::vectorFromWrench(pair.raw.wrench);
        const Eigen::Vector3d raw_force_sensor = raw_wrench.head<3>();
        const Eigen::Vector3d raw_torque_sensor = raw_wrench.tail<3>();
        FtSensorWrenchTcp contact;
        if (!space_assembly_sensor::compensateFtSensorWrenchChecked(
                config_, calibration_, rotation_base_tcp, raw_force_sensor,
                raw_torque_sensor, &contact)) {
            ROS_ERROR_THROTTLE(
                1.0, "ft_sensor_contact_wrench_publisher: checked FT compensation rejected a sample");
            resetFilterHistory();
            return;
        }

        FtSensorWrenchTcp filtered_contact;
        bool filter_ok = false;
        if (pair.reset_filter || !has_filter_history_) {
            filter_.reset();
            filter_ok = filter_.seed(contact, &filtered_contact);
        } else {
            const double source_dt =
                (pair.raw.header.stamp - last_published_raw_stamp_).toSec();
            filter_ok = filter_.update(contact, source_dt, &filtered_contact);
        }
        if (!filter_ok) {
            ROS_ERROR_THROTTLE(
                1.0, "ft_sensor_contact_wrench_publisher: physical FT filter rejected a sample");
            resetFilterHistory();
            return;
        }

        space_assembly_msgs::FtWrenchStamped output;
        output.header = pair.raw.header;
        output.header.frame_id = output_frame_id_;
        output.source_frame_number = pair.raw.source_frame_number;
        output.wrench.force.x = filtered_contact.force.x();
        output.wrench.force.y = filtered_contact.force.y();
        output.wrench.force.z = filtered_contact.force.z();
        output.wrench.torque.x = filtered_contact.torque.x();
        output.wrench.torque.y = filtered_contact.torque.y();
        output.wrench.torque.z = filtered_contact.torque.z();
        publisher_.publish(output);
        has_filter_history_ = true;
        last_published_raw_stamp_ = pair.raw.header.stamp;
    }

    FtSensorCalibrationConfig config_;
    FtSensorCalibrationResult calibration_;
    tcp_frame::TcpFrameConfig tcp_config_;
    std::string output_frame_id_;
    std::string sensor_frame_id_;
    ros::Publisher publisher_;
    FtSamplePairer pairer_;
    FtWrenchFilter filter_;
    bool has_filter_history_ = false;
    ros::Time last_published_raw_stamp_;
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
    double filter_cutoff_hz = kDefaultFilterCutoffHz;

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

    ros::NodeHandle selected_config_nh = private_nh;
    std::string legacy_config_ns;
    private_nh.param<std::string>("legacy_config_ns", legacy_config_ns, "");
    if (!legacy_config_ns.empty()) {
        if (!space_assembly_common::validateAbsoluteRobotConfigNamespace(
                legacy_config_ns, &detail)) {
            ROS_FATAL_STREAM(
                "ft_sensor_contact_wrench_publisher: invalid legacy_config_ns: "
                << detail);
            return 1;
        }
        selected_config_nh = ros::NodeHandle(legacy_config_ns);
        XmlRpc::XmlRpcValue legacy_root;
        if (!selected_config_nh.getParam("", legacy_root) ||
            legacy_root.getType() != XmlRpc::XmlRpcValue::TypeStruct) {
            ROS_FATAL("ft_sensor_contact_wrench_publisher: explicit legacy "
                      "config is missing");
            return 1;
        }
        ROS_WARN_STREAM(
            "ft_sensor_contact_wrench_publisher: using explicit legacy config `"
            << legacy_config_ns << "`");
    }

    ros::NodeHandle publisher_nh(selected_config_nh, "publisher");

    if (publisher_nh.hasParam("filter_alpha") ||
        publisher_nh.hasParam("publish_rate")) {
        ROS_FATAL("ft_sensor_contact_wrench_publisher: legacy publisher/filter_alpha or "
                  "publisher/publish_rate is not accepted; migrate to "
                  "publisher/filter_cutoff_hz");
        return 1;
    }
    publisher_nh.param("filter_cutoff_hz", filter_cutoff_hz,
                       filter_cutoff_hz);

    FtSensorCalibrationConfig config;
    config.sensor_id = sensor_profile.sensor_id;
    config.rotation_tcp_sensor = sensor_profile.rotation_tcp_sensor;
    config.position_tcp_sensor = sensor_profile.position_tcp_sensor;
    config.gravity_base = sensor_profile.gravity_base;
    const FtSensorCalibrationResult calibration = sensor_profile.calibration;

    FtSensorCompensator compensator(config, calibration, tcp_config, filter_cutoff_hz, output_frame_id,
                                    sensor_profile.sensor_frame_id);
    if (!compensator.valid()) {
        ROS_FATAL_STREAM("ft_sensor_contact_wrench_publisher: invalid finite positive "
                         "publisher/filter_cutoff_hz = " << filter_cutoff_hz);
        return 1;
    }
    ros::Subscriber wrench_subscriber =
        public_node_handle.subscribe(interface_names.raw_wrench, 20,
                                     &FtSensorCompensator::wrenchCallback,
                                     &compensator);
    ros::Subscriber state_subscriber =
        nh.subscribe("franka_states", 20, &FtSensorCompensator::stateCallback,
                     &compensator);
    ros::Publisher publisher =
        public_node_handle.advertise<space_assembly_msgs::FtWrenchStamped>(
            interface_names.contact_wrench, 10);
    compensator.setPublisher(publisher);

    ROS_INFO_STREAM("ft_sensor_contact_wrench_publisher: raw wrench topic = "
                    << wrench_subscriber.getTopic());
    ROS_INFO_STREAM("ft_sensor_contact_wrench_publisher: Franka state topic = "
                    << state_subscriber.getTopic());
    ROS_INFO_STREAM("ft_sensor_contact_wrench_publisher: output topic = "
                    << publisher.getTopic());
    ROS_INFO_STREAM("ft_sensor_contact_wrench_publisher: contact wrench filter_cutoff_hz = "
                    << filter_cutoff_hz);
    ros::spin();
    return 0;
}
