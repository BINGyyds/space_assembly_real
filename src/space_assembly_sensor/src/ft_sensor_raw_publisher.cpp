#include <array>
#include <cstdint>
#include <string>

#include <ros/ros.h>
#include <space_assembly_common/interface_names.h>
#include <space_assembly_msgs/FtWrenchStamped.h>

#include <space_assembly_sensor/kwcapture.h>
#include <space_assembly_sensor/ft_sensor_profile.h>

namespace {

constexpr int kSerialLinkMode = 0;
constexpr int kDecodeMode28Bytes = 0;
constexpr int kBaudRate = 460800;
constexpr double g = 9.80665;

/**
 * @brief 将厂商 SDK 输出的 kgf / kgf*m 数据转换成 ROS 标准 SI wrench。
 * @param raw SDK 输出的六维数据，顺序为 Fx、Fy、Fz、Mx、My、Mz。
 * @param frame_id 发布消息使用的传感器坐标系名称。
 * @param stamp ROS 时间戳。
 * @return 单位为 N / N*m、带独立硬件帧号的 FT wrench。
 */
space_assembly_msgs::FtWrenchStamped
makeWrenchMessage(const std::array<float, 6> &raw,
                  const std::string &frame_id, const ros::Time &stamp,
                  std::uint64_t frame_number)
{
    space_assembly_msgs::FtWrenchStamped message;
    message.header.stamp = stamp;
    message.header.frame_id = frame_id;
    message.source_frame_number = frame_number;

    message.wrench.force.x = static_cast<double>(raw[0]) * g;
    message.wrench.force.y = static_cast<double>(raw[1]) * g;
    message.wrench.force.z = static_cast<double>(raw[2]) * g;
    message.wrench.torque.x = static_cast<double>(raw[3]) * g;
    message.wrench.torque.y = static_cast<double>(raw[4]) * g;
    message.wrench.torque.z = static_cast<double>(raw[5]) * g;
    return message;
}

}  // 匿名命名空间

int main(int argc, char **argv)
{
    ros::init(argc, argv, "ft_sensor_raw_publisher");
    ros::NodeHandle private_nh("~");

    int device_index = 0;
    std::string serial_port;
    std::string interface_namespace;
    std::string robot_config_ns;
    std::string frame_id;

    private_nh.param("device_index", device_index, 0);
    private_nh.param<std::string>("serial_port", serial_port, "/dev/ttyUSB0");
    private_nh.param<std::string>("interface_namespace", interface_namespace,
                                  "/space_assembly");
    space_assembly_common::InterfaceNames interface_names;
    std::string detail;
    if (!space_assembly_common::makeInterfaceNames(
            interface_namespace, &interface_names, &detail)) {
        ROS_FATAL_STREAM("ft_sensor_raw_publisher: invalid `interface_namespace`: "
                         << detail);
        return 1;
    }
    ros::NodeHandle public_node_handle(interface_namespace);
    if (!private_nh.getParam("robot_config_ns", robot_config_ns)) {
        ROS_FATAL("ft_sensor_raw_publisher: required private parameter `robot_config_ns` is missing");
        return 1;
    }
    if (!space_assembly_common::validateAbsoluteRobotConfigNamespace(robot_config_ns, &detail)) {
        ROS_FATAL_STREAM("ft_sensor_raw_publisher: invalid `robot_config_ns`: " << detail);
        return 1;
    }
    ros::NodeHandle robot_profile_nh(robot_config_ns);
    space_assembly_sensor::FtSensorMountProfile mount_profile;
    if (!space_assembly_sensor::loadFtSensorMountProfile(robot_profile_nh, &mount_profile, &detail)) {
        ROS_FATAL_STREAM("ft_sensor_raw_publisher: failed to load sensor mount from `"
                         << robot_config_ns << "`: " << detail);
        return 1;
    }
    frame_id = mount_profile.sensor_frame_id;

    SensorConfig config;
    config.linkMode = kSerialLinkMode;
    config.decodeMode = kDecodeMode28Bytes;
    config.serialPortName = serial_port.c_str();
    config.baudRate = kBaudRate;

    if (kwSetConfig(device_index, &config) != 0) {
        ROS_FATAL_STREAM("ft_sensor_raw_publisher: failed to set SDK config, serial_port = " << serial_port);
        return 1;
    }

    if (kwStartCapture(device_index) != 0) {
        ROS_FATAL("ft_sensor_raw_publisher: failed to start SDK capture.");
        kwResetConfig(device_index);
        return 1;
    }

    ROS_INFO_STREAM("ft_sensor_raw_publisher: SDK version = " << kwGetSdkVersion());
    ROS_INFO_STREAM("ft_sensor_raw_publisher: serial_port = " << serial_port);
    ROS_INFO("ft_sensor_raw_publisher: SDK raw unit is treated as kgf / kgf*m, publishing N / N*m.");

    ros::Publisher raw_wrench_publisher =
        public_node_handle.advertise<space_assembly_msgs::FtWrenchStamped>(
            interface_names.raw_wrench, 10);
    ROS_INFO_STREAM("ft_sensor_raw_publisher: raw wrench topic = "
                    << raw_wrench_publisher.getTopic());

    std::array<float, 6> raw{};
    uint64_t frame_number = 0;
    size_t total_bytes = 0;
    ros::Rate idle_rate(1000.0);

    while (ros::ok()) {
        const int result = kwGetForceDataF(device_index, raw.data(), &frame_number, &total_bytes);
        if (result == 0) {
            raw_wrench_publisher.publish(
                makeWrenchMessage(raw, frame_id, ros::Time::now(), frame_number));
            ros::spinOnce();
            continue;
        }

        ros::spinOnce();
        idle_rate.sleep();
    }

    kwStopCapture(device_index);
    kwResetConfig(device_index);
    ROS_INFO("ft_sensor_raw_publisher: capture stopped.");
    return 0;
}
