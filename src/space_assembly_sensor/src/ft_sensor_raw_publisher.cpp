#include <array>
#include <cstdint>
#include <string>

#include <ros/ros.h>
#include <space_assembly_common/ros_utils.h>
#include <space_assembly_msgs/FtWrenchStamped.h>

#include <space_assembly_sensor/ft_sensor.h>
#include <space_assembly_sensor/kwcapture.h>

namespace {

constexpr int kSerialLinkMode = 0;
constexpr int kDecodeMode28Bytes = 0;
constexpr int kBaudRate = 460800;
constexpr double g = 9.80665;
constexpr const char *kDefaultRobotConfigRoot = "/space_assembly/config/robot";

// SDK 顺序为 Fx、Fy、Fz、Mx、My、Mz；发布前统一换算为 N 和 N*m。
space_assembly_msgs::FtWrenchStamped
makeWrenchMessage(const std::array<float, 6> &raw, const std::string &frame_id,
                  const ros::Time &stamp, std::uint64_t frame_number) {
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

} // namespace

int main(int argc, char **argv) {
  ros::init(argc, argv, "ft_sensor_raw_publisher");
  ros::NodeHandle private_nh("~");

  int device_index = 0;
  std::string serial_port;
  std::string interface_namespace;
  std::string robot_config_root;
  std::string frame_id;

  private_nh.param("device_index", device_index, 0);
  private_nh.param<std::string>("serial_port", serial_port, "/dev/ttyUSB0");
  private_nh.param<std::string>("interface_namespace", interface_namespace,
                                "/space_assembly");
  private_nh.param<std::string>("robot_config_root", robot_config_root,
                                kDefaultRobotConfigRoot);
  space_assembly_common::InterfaceNames interface_names;
  std::string detail;
  if (!space_assembly_common::makeInterfaceNames(interface_namespace,
                                                 &interface_names, &detail)) {
    ROS_FATAL_STREAM(
        "ft_sensor_raw_publisher: invalid `interface_namespace`: " << detail);
    return 1;
  }
  ros::NodeHandle public_node_handle(interface_namespace);
  // 启动时读取一次本进程的机器人/传感器安装配置快照。
  ros::NodeHandle robot_profile_nh(robot_config_root);
  space_assembly_sensor::FtSensorMountProfile mount_profile;
  if (!space_assembly_sensor::loadFtSensorMountProfile(
          robot_profile_nh, &mount_profile, &detail)) {
    ROS_FATAL_STREAM("ft_sensor_raw_publisher: failed to read sensor mount "
                     "from config root `"
                     << robot_config_root << "`: " << detail);
    return 1;
  }
  frame_id = mount_profile.sensor_frame_id;

  SensorConfig config;
  config.linkMode = kSerialLinkMode;
  config.decodeMode = kDecodeMode28Bytes;
  config.serialPortName = serial_port.c_str();
  config.baudRate = kBaudRate;

  if (kwSetConfig(device_index, &config) != 0) {
    ROS_FATAL_STREAM(
        "ft_sensor_raw_publisher: SDK configuration failed, serial_port = "
        << serial_port);
    return 1;
  }

  if (kwStartCapture(device_index) != 0) {
    ROS_FATAL("ft_sensor_raw_publisher: SDK capture start failed");
    kwResetConfig(device_index);
    return 1;
  }

  ROS_INFO_STREAM(
      "ft_sensor_raw_publisher: SDK version = " << kwGetSdkVersion());
  ROS_INFO_STREAM("ft_sensor_raw_publisher: serial_port = " << serial_port);
  ROS_INFO_STREAM(
      "ft_sensor_raw_publisher: robot config root = " << robot_config_root);
  ROS_INFO("ft_sensor_raw_publisher: interpreting SDK raw units as kgf / kgf*m "
           "and publishing N / N*m");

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
    const int result =
        kwGetForceDataF(device_index, raw.data(), &frame_number, &total_bytes);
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
  ROS_INFO("ft_sensor_raw_publisher: capture stopped");
  return 0;
}
