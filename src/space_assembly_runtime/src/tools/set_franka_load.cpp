#include <string>

#include <controller_manager_msgs/LoadController.h>
#include <controller_manager_msgs/SwitchController.h>
#include <franka_msgs/SetFullCollisionBehavior.h>
#include <franka_msgs/SetLoad.h>
#include <ros/ros.h>
#include <space_assembly_common/robot_profile.h>
#include <space_assembly_runtime/franka_bringup_config.h>

namespace {

/**
 * @brief 等待指定 ROS service 可用。
 * @param service_name service 名称。
 * @param wait_timeout 等待超时时间，单位为秒。
 * @return service 可用返回 true。
 */
bool waitForService(const std::string &service_name, double wait_timeout) {
  ROS_INFO_STREAM("set_franka_load: waiting for service `" << service_name
                                                           << "`");
  if (!ros::service::waitForService(service_name,
                                    ros::Duration(wait_timeout))) {
    ROS_FATAL_STREAM("set_franka_load: service `" << service_name
                                                  << "` is not available");
    return false;
  }
  return true;
}

template <typename ArrayType> void fillArray(ArrayType *values, double value) {
  for (auto &item : *values) {
    item = value;
  }
}

bool configureCollisionBehavior(ros::NodeHandle &private_nh) {
  ros::NodeHandle collision_nh(private_nh, "collision_behavior");

  bool configure = false;
  std::string service_name = "/franka_control/set_full_collision_behavior";
  double wait_timeout = 5.0;
  double torque_threshold = 50.0;
  double force_threshold = 50.0;

  collision_nh.param("configure", configure, configure);
  if (!configure) {
    return true;
  }

  collision_nh.param<std::string>("service", service_name, service_name);
  collision_nh.param("wait_timeout", wait_timeout, wait_timeout);
  collision_nh.param("torque_threshold", torque_threshold, torque_threshold);
  collision_nh.param("force_threshold", force_threshold, force_threshold);

  if (service_name.empty()) {
    ROS_FATAL("set_franka_load: collision_behavior/service is empty");
    return false;
  }
  if (torque_threshold <= 0.0 || force_threshold <= 0.0) {
    ROS_FATAL_STREAM(
        "set_franka_load: collision thresholds must be positive, torque="
        << torque_threshold << ", force=" << force_threshold);
    return false;
  }
  if (torque_threshold >= 70.0 || force_threshold >= 70.0) {
    ROS_WARN_STREAM(
        "set_franka_load: high collision thresholds requested, torque="
        << torque_threshold << ", force=" << force_threshold
        << "; this weakens Franka contact protection");
  }

  if (!waitForService(service_name, wait_timeout)) {
    return false;
  }

  franka_msgs::SetFullCollisionBehavior request;
  fillArray(&request.request.lower_torque_thresholds_acceleration,
            torque_threshold);
  fillArray(&request.request.upper_torque_thresholds_acceleration,
            torque_threshold);
  fillArray(&request.request.lower_torque_thresholds_nominal, torque_threshold);
  fillArray(&request.request.upper_torque_thresholds_nominal, torque_threshold);
  fillArray(&request.request.lower_force_thresholds_acceleration,
            force_threshold);
  fillArray(&request.request.upper_force_thresholds_acceleration,
            force_threshold);
  fillArray(&request.request.lower_force_thresholds_nominal, force_threshold);
  fillArray(&request.request.upper_force_thresholds_nominal, force_threshold);

  ros::ServiceClient client =
      private_nh.serviceClient<franka_msgs::SetFullCollisionBehavior>(
          service_name);
  ROS_INFO_STREAM("set_franka_load: setting collision thresholds, torque="
                  << torque_threshold << " Nm, force=" << force_threshold
                  << " N");
  if (!client.call(request)) {
    ROS_FATAL_STREAM("set_franka_load: failed to call `" << service_name
                                                         << "`");
    return false;
  }
  if (!request.response.success) {
    ROS_FATAL_STREAM(
        "set_franka_load: collision behavior service returned failure: "
        << request.response.error);
    return false;
  }

  ROS_INFO("set_franka_load: Franka collision behavior updated");
  return true;
}

} // namespace

/**
 * @brief 设置 Franka Control 中的末端负载模型。
 *
 * 节点读取质量、质心和惯量参数，调用 /franka_control/set_load 服务。
 * 如果 start_controller=true，则设置成功后通过 controller_manager
 * 加载并启动控制器。 该节点只在非实时启动路径中运行一次，完成后退出。
 *
 * @param argc 命令行参数数量。
 * @param argv 命令行参数数组。
 * @return 成功返回 0，参数错误或服务调用失败返回非零。
 */
int main(int argc, char **argv) {
  ros::init(argc, argv, "set_franka_load");
  ros::NodeHandle private_nh("~");

  std::string service_name;
  std::string robot_config_ns;
  std::string controller_name;
  std::string controller_manager_ns;
  double wait_timeout = 5.0;
  double controller_switch_timeout = 5.0;
  bool start_controller = true;

  ros::NodeHandle service_nh(private_nh, "service");
  ros::NodeHandle controller_nh(private_nh, "controller");

  if (!private_nh.getParam("robot_config_ns", robot_config_ns)) {
    ROS_FATAL("set_franka_load: required private parameter `robot_config_ns` is missing");
    return 1;
  }
  std::string detail;
  if (!space_assembly_common::validateAbsoluteRobotConfigNamespace(
          robot_config_ns, &detail)) {
    ROS_FATAL_STREAM("set_franka_load: invalid `robot_config_ns`: " << detail);
    return 1;
  }
  ros::NodeHandle robot_nh(robot_config_ns);
  space_assembly_runtime::FrankaLoadConfig load_config;
  if (!space_assembly_runtime::loadFrankaLoadConfig(robot_nh, &load_config,
                                                     &detail)) {
    ROS_FATAL_STREAM("set_franka_load: failed to load Franka model from `"
                     << robot_config_ns << "`: " << detail);
    return 1;
  }

  service_nh.param<std::string>("name", service_name,
                                "/franka_control/set_load");
  controller_nh.param<std::string>("name", controller_name,
                                   "space_assembly_controller");
  controller_nh.param<std::string>("manager_ns", controller_manager_ns,
                                   "/controller_manager");
  service_nh.param("wait_timeout", wait_timeout, wait_timeout);
  controller_nh.param("switch_timeout", controller_switch_timeout,
                      controller_switch_timeout);
  controller_nh.param("start", start_controller, start_controller);

  if (service_name.empty()) {
    ROS_FATAL("set_franka_load: `service_name` is empty");
    return 1;
  }
  if (start_controller && controller_name.empty()) {
    ROS_FATAL("set_franka_load: `controller_name` is empty");
    return 1;
  }
  if (start_controller && controller_manager_ns.empty()) {
    ROS_FATAL("set_franka_load: `controller_manager_ns` is empty");
    return 1;
  }
  if (!waitForService(service_name, wait_timeout)) {
    return 1;
  }

  const space_assembly_runtime::FrankaLoadServicePayload load_payload =
      space_assembly_runtime::makeFrankaLoadServicePayload(load_config);
  franka_msgs::SetLoad request;
  request.request.mass = load_payload.mass;
  for (std::size_t index = 0; index < load_payload.center_of_mass.size();
       ++index) {
    request.request.F_x_center_load[index] =
        load_payload.center_of_mass[index];
  }
  for (std::size_t index = 0; index < load_payload.inertia_column_major.size();
       ++index) {
    request.request.load_inertia[index] =
        load_payload.inertia_column_major[index];
  }

  ros::ServiceClient client =
      private_nh.serviceClient<franka_msgs::SetLoad>(service_name);
  ROS_INFO_STREAM("set_franka_load: mass = "
                  << load_config.mass << " kg, center_of_mass = ["
                  << load_config.center_of_mass_ee[0] << ", "
                  << load_config.center_of_mass_ee[1] << ", "
                  << load_config.center_of_mass_ee[2]
                  << "] m");

  if (!client.call(request)) {
    ROS_FATAL_STREAM("set_franka_load: failed to call `" << service_name
                                                         << "`");
    return 1;
  }
  if (!request.response.success) {
    ROS_FATAL_STREAM("set_franka_load: service returned failure: "
                     << request.response.error);
    return 1;
  }

  ROS_INFO("set_franka_load: Franka load model updated");

  if (!configureCollisionBehavior(private_nh)) {
    return 1;
  }

  if (!start_controller) {
    return 0;
  }

  const std::string load_controller_service =
      controller_manager_ns + "/load_controller";
  const std::string switch_controller_service =
      controller_manager_ns + "/switch_controller";
  if (!waitForService(load_controller_service, wait_timeout) ||
      !waitForService(switch_controller_service, wait_timeout)) {
    return 1;
  }

  ros::ServiceClient load_controller_client =
      private_nh.serviceClient<controller_manager_msgs::LoadController>(
          load_controller_service);
  controller_manager_msgs::LoadController load_controller;
  load_controller.request.name = controller_name;
  ROS_INFO_STREAM("set_franka_load: loading controller `" << controller_name
                                                          << "`");
  if (!load_controller_client.call(load_controller) ||
      !load_controller.response.ok) {
    ROS_FATAL_STREAM("set_franka_load: failed to load controller `"
                     << controller_name << "`");
    return 1;
  }

  ros::ServiceClient switch_controller_client =
      private_nh.serviceClient<controller_manager_msgs::SwitchController>(
          switch_controller_service);
  controller_manager_msgs::SwitchController switch_controller;
  switch_controller.request.start_controllers.push_back(controller_name);
  switch_controller.request.strictness =
      controller_manager_msgs::SwitchController::Request::STRICT;
  switch_controller.request.start_asap = false;
  switch_controller.request.timeout = controller_switch_timeout;
  ROS_INFO_STREAM("set_franka_load: starting controller `" << controller_name
                                                           << "`");
  if (!switch_controller_client.call(switch_controller) ||
      !switch_controller.response.ok) {
    ROS_FATAL_STREAM("set_franka_load: failed to start controller `"
                     << controller_name << "`");
    return 1;
  }

  ROS_INFO_STREAM("set_franka_load: controller `" << controller_name
                                                  << "` is running");
  return 0;
}
