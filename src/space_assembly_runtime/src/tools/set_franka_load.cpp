#include <algorithm>
#include <array>
#include <cstdint>
#include <string>
#include <utility>

#include <franka_msgs/SetFullCollisionBehavior.h>
#include <franka_msgs/SetLoad.h>
#include <ros/ros.h>
#include <space_assembly_common/robot_config.h>
#include <space_assembly_common/ros_utils.h>
#include <space_assembly_msgs/HardwareSafetyStatus.h>
#include <space_assembly_runtime/startup_config.h>
#include <xmlrpcpp/XmlRpcValue.h>

namespace {

constexpr const char *kRobotConfigRoot = "/space_assembly/config/robot";
constexpr const char *kSafetyConfigRoot = "/space_assembly/config/safety";
constexpr const char *kInterfaceRoot = "/space_assembly";
constexpr const char *kSetLoadService = "/franka_control/set_load";

bool waitForService(const std::string &service_name, double wait_timeout) {
  ROS_INFO_STREAM("set_franka_load: waiting for service `" << service_name << "`");
  if (ros::service::waitForService(service_name,
                                   ros::Duration(wait_timeout))) {
    return true;
  }
  ROS_FATAL_STREAM("set_franka_load: service `" << service_name
                                               << "` was unavailable before timeout");
  return false;
}

template <typename Source, typename Destination>
void copyArray(const Source &source, Destination *destination) {
  std::copy(source.begin(), source.end(), destination->begin());
}

bool applyFrankaLoad(
    ros::NodeHandle &node_handle,
    const space_assembly_runtime::FrankaLoadConfig &config,
    double wait_timeout) {
  if (!waitForService(kSetLoadService, wait_timeout)) {
    return false;
  }

  const auto payload =
      space_assembly_runtime::makeFrankaLoadServicePayload(config);
  franka_msgs::SetLoad service;
  service.request.mass = payload.mass;
  copyArray(payload.center_of_mass, &service.request.F_x_center_load);
  copyArray(payload.inertia_column_major, &service.request.load_inertia);

  ros::ServiceClient client =
      node_handle.serviceClient<franka_msgs::SetLoad>(kSetLoadService);
  if (!client.call(service)) {
    ROS_FATAL_STREAM("set_franka_load: transport failure calling `" << kSetLoadService
                                                << "`");
    return false;
  }
  if (!service.response.success) {
    ROS_FATAL_STREAM("set_franka_load: Franka rejected load parameters: "
                     << service.response.error);
    return false;
  }
  ROS_INFO_STREAM("set_franka_load: applied end-effector load, mass=" << config.mass
                                                            << " kg");
  return true;
}

bool applyCollisionProfile(
    ros::NodeHandle &node_handle,
    const space_assembly_runtime::CollisionProfile &profile) {
  if (!waitForService(profile.service.name, profile.service.wait_timeout)) {
    return false;
  }

  franka_msgs::SetFullCollisionBehavior service;
  copyArray(profile.lower_torque_acceleration,
            &service.request.lower_torque_thresholds_acceleration);
  copyArray(profile.upper_torque_acceleration,
            &service.request.upper_torque_thresholds_acceleration);
  copyArray(profile.lower_torque_nominal,
            &service.request.lower_torque_thresholds_nominal);
  copyArray(profile.upper_torque_nominal,
            &service.request.upper_torque_thresholds_nominal);
  copyArray(profile.lower_force_acceleration,
            &service.request.lower_force_thresholds_acceleration);
  copyArray(profile.upper_force_acceleration,
            &service.request.upper_force_thresholds_acceleration);
  copyArray(profile.lower_force_nominal,
            &service.request.lower_force_thresholds_nominal);
  copyArray(profile.upper_force_nominal,
            &service.request.upper_force_thresholds_nominal);

  ros::ServiceClient client =
      node_handle.serviceClient<franka_msgs::SetFullCollisionBehavior>(
          profile.service.name);
  if (!client.call(service)) {
    ROS_FATAL_STREAM("set_franka_load: transport failure calling `" << profile.service.name
                                                << "`");
    return false;
  }
  if (!service.response.success) {
    ROS_FATAL_STREAM("set_franka_load: Franka rejected collision thresholds: "
                     << service.response.error);
    return false;
  }
  ROS_INFO_STREAM("set_franka_load: applied safety profile `"
                  << profile.profile_id << "` v" << profile.profile_version);
  return true;
}

class HardwareSafetyStatusProvider {
 public:
  HardwareSafetyStatusProvider(std::string robot_profile_id,
                               std::string safety_profile_id,
                               std::int32_t safety_profile_version)
      : robot_profile_id_(std::move(robot_profile_id)),
        safety_profile_id_(std::move(safety_profile_id)),
        safety_profile_version_(safety_profile_version) {}

  bool handle(space_assembly_msgs::HardwareSafetyStatus::Request &,
              space_assembly_msgs::HardwareSafetyStatus::Response &response) {
    response.ready = true;
    response.robot_profile_id = robot_profile_id_;
    response.safety_profile_id = safety_profile_id_;
    response.safety_profile_version = safety_profile_version_;
    response.detail = "Franka load and full collision thresholds applied";
    return true;
  }

 private:
  const std::string robot_profile_id_;
  const std::string safety_profile_id_;
  const std::int32_t safety_profile_version_;
};

bool readConfigRoot(const char *config_root, XmlRpc::XmlRpcValue *value) {
  ros::NodeHandle config_node(config_root);
  if (config_node.getParam("", *value)) {
    return true;
  }
  ROS_FATAL_STREAM("set_franka_load: fixed configuration root `" << config_root
                                                    << "` is missing");
  return false;
}

}  // namespace

int main(int argc, char **argv) {
  ros::init(argc, argv, "set_franka_load");
  ros::NodeHandle node_handle;

  std::string detail;
  space_assembly_common::InterfaceNames interface_names;
  if (!space_assembly_common::makeInterfaceNames(
          kInterfaceRoot, &interface_names, &detail)) {
    ROS_FATAL_STREAM("set_franka_load: invalid fixed interface root: " << detail);
    return 1;
  }

  XmlRpc::XmlRpcValue robot_root;
  XmlRpc::XmlRpcValue safety_root;
  if (!readConfigRoot(kRobotConfigRoot, &robot_root) ||
      !readConfigRoot(kSafetyConfigRoot, &safety_root)) {
    return 1;
  }

  space_assembly_common::RobotKinematicsProfile robot_profile;
  space_assembly_runtime::FrankaLoadConfig load_config;
  space_assembly_runtime::CollisionProfile collision_profile;
  if (!space_assembly_common::parseRobotKinematicsProfile(
          robot_root, &robot_profile, &detail) ||
      !space_assembly_runtime::parseFrankaLoadConfig(
          robot_root, &load_config, &detail)) {
    ROS_FATAL_STREAM("set_franka_load: robot.yaml validation failed: " << detail);
    return 1;
  }
  if (!space_assembly_runtime::parseCollisionProfile(
          safety_root, &collision_profile, &detail)) {
    ROS_FATAL_STREAM("set_franka_load: safety.yaml validation failed: " << detail);
    return 1;
  }

  // 两项硬件写入任意一步失败都不发布 ready 服务，控制器因此无法初始化。
  if (!applyFrankaLoad(node_handle, load_config,
                       collision_profile.service.wait_timeout) ||
      !applyCollisionProfile(node_handle, collision_profile)) {
    return 1;
  }

  HardwareSafetyStatusProvider provider(
      robot_profile.profile_name, collision_profile.profile_id,
      static_cast<std::int32_t>(collision_profile.profile_version));
  ros::ServiceServer status_server = node_handle.advertiseService(
      interface_names.hardware_safety_status,
      &HardwareSafetyStatusProvider::handle, &provider);
  if (!status_server) {
    ROS_FATAL_STREAM("set_franka_load: failed to advertise hardware safety service `"
                     << interface_names.hardware_safety_status << "`");
    return 1;
  }
  ROS_INFO_STREAM("set_franka_load: hardware safety status ready, robot="
                  << robot_profile.profile_name << ", safety="
                  << collision_profile.profile_id << " v"
                  << collision_profile.profile_version);
  ros::spin();
  return 0;
}
