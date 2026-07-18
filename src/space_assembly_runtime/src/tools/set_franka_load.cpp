#include <algorithm>
#include <array>
#include <string>
#include <utility>

#include <franka_msgs/SetLoad.h>
#include <ros/ros.h>
#include <space_assembly_common/robot_config.h>
#include <space_assembly_common/ros_utils.h>
#include <space_assembly_msgs/HardwareSafetyStatus.h>
#include <space_assembly_runtime/startup_config.h>
#include <xmlrpcpp/XmlRpcValue.h>

namespace {

constexpr const char *kRobotConfigRoot = "/space_assembly/config/robot";
constexpr const char *kInterfaceRoot = "/space_assembly";
constexpr const char *kSetLoadService = "/franka_control/set_load";
constexpr double kSetLoadWaitTimeoutSeconds = 5.0;

bool waitForService(const std::string &service_name, double wait_timeout) {
  ROS_INFO_STREAM("set_franka_load: waiting for service `"
                  << service_name << "`");
  if (ros::service::waitForService(service_name,
                                   ros::Duration(wait_timeout))) {
    return true;
  }
  ROS_FATAL_STREAM("set_franka_load: service `"
                   << service_name << "` was unavailable before timeout");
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
    ROS_FATAL_STREAM("set_franka_load: transport failure calling `"
                     << kSetLoadService << "`");
    return false;
  }
  if (!service.response.success) {
    ROS_FATAL_STREAM("set_franka_load: Franka rejected load parameters: "
                     << service.response.error);
    return false;
  }
  ROS_INFO_STREAM("set_franka_load: applied end-effector load, mass="
                  << config.mass << " kg");
  return true;
}

class HardwareSafetyStatusProvider {
 public:
  explicit HardwareSafetyStatusProvider(std::string robot_profile_id)
      : robot_profile_id_(std::move(robot_profile_id)) {}

  bool handle(space_assembly_msgs::HardwareSafetyStatus::Request &,
              space_assembly_msgs::HardwareSafetyStatus::Response &response) {
    response.ready = true;
    response.robot_profile_id = robot_profile_id_;
    response.safety_profile_id.clear();
    response.safety_profile_version = 0;
    response.detail = "Franka load applied; native collision behavior retained";
    return true;
  }

 private:
  const std::string robot_profile_id_;
};

bool readConfigRoot(const char *config_root, XmlRpc::XmlRpcValue *value) {
  ros::NodeHandle config_node(config_root);
  if (config_node.getParam("", *value)) {
    return true;
  }
  ROS_FATAL_STREAM("set_franka_load: fixed configuration root `"
                   << config_root << "` is missing");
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
    ROS_FATAL_STREAM("set_franka_load: invalid fixed interface root: "
                     << detail);
    return 1;
  }

  XmlRpc::XmlRpcValue robot_root;
  if (!readConfigRoot(kRobotConfigRoot, &robot_root)) {
    return 1;
  }

  space_assembly_common::RobotKinematicsProfile robot_profile;
  space_assembly_runtime::FrankaLoadConfig load_config;
  if (!space_assembly_common::parseRobotKinematicsProfile(
          robot_root, &robot_profile, &detail) ||
      !space_assembly_runtime::parseFrankaLoadConfig(
          robot_root, &load_config, &detail)) {
    ROS_FATAL_STREAM("set_franka_load: robot.yaml validation failed: "
                     << detail);
    return 1;
  }

  // 负载写入失败时不发布 ready，防止控制器在错误动力学模型下接管。
  if (!applyFrankaLoad(node_handle, load_config,
                       kSetLoadWaitTimeoutSeconds)) {
    return 1;
  }

  HardwareSafetyStatusProvider provider(robot_profile.profile_name);
  ros::ServiceServer status_server = node_handle.advertiseService(
      interface_names.hardware_safety_status,
      &HardwareSafetyStatusProvider::handle, &provider);
  if (!status_server) {
    ROS_FATAL_STREAM(
        "set_franka_load: failed to advertise hardware safety service `"
        << interface_names.hardware_safety_status << "`");
    return 1;
  }
  ROS_INFO_STREAM("set_franka_load: hardware ready, robot="
                  << robot_profile.profile_name
                  << "; Franka native collision behavior unchanged");
  ros::spin();
  return 0;
}
