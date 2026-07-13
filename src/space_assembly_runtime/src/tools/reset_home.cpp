#include <cmath>
#include <exception>
#include <stdexcept>
#include <string>

#include <franka/exception.h>
#include <franka/robot.h>
#include <ros/ros.h>
#include <space_assembly_common/robot_config.h>
#include <space_assembly_common/ros_utils.h>

#include "space_assembly_runtime/policies.h"

constexpr const char *kRobotConfigRoot = "/space_assembly/config/robot";
constexpr const char *kResetHomeConfigRoot =
    "/space_assembly/config/maintenance";

namespace calibration = space_assembly_runtime::calibration;

// Home 复位与关节姿态标定共用同一套限位、速度和逐周期命令检查。
int main(int argc, char **argv) {
  ros::init(argc, argv, "reset_home");
  ros::NodeHandle private_nh("~");

  std::string robot_ip;
  double speed_factor = 0.0;
  calibration::JointPoseTarget home_joint_position{};

  if (!private_nh.getParam("robot_ip", robot_ip) || robot_ip.empty()) {
    ROS_FATAL("reset_home: 缺少必需启动参数 `robot_ip`");
    return 1;
  }
  std::string detail;
  ros::NodeHandle robot_profile_nh(kRobotConfigRoot);
  space_assembly_common::RobotKinematicsProfile robot_profile;
  if (!space_assembly_common::loadRobotKinematicsProfile(
          robot_profile_nh, &robot_profile, &detail)) {
    ROS_FATAL_STREAM("reset_home: 无法读取固定 robot.yaml: " << detail);
    return 1;
  }
  for (std::size_t index = 0;
       index < calibration::kJointPoseJointCount; ++index) {
    home_joint_position[index] =
        robot_profile.home_joint_position[static_cast<Eigen::Index>(index)];
  }
  if (!calibration::pandaJointTargetIsSafe(home_joint_position)) {
    ROS_FATAL("reset_home: robot.yaml 的 home_joint_position 超出 Panda "
              "固定关节限位或侵入 1 mrad 安全余量，拒绝连接 FCI");
    return 1;
  }

  ros::NodeHandle maintenance_nh(kResetHomeConfigRoot);
  XmlRpc::XmlRpcValue maintenance_config;
  if (!space_assembly_common::loadFixedMaintenanceConfig(
          maintenance_nh, &maintenance_config, &detail)) {
    ROS_FATAL_STREAM("reset_home: maintenance.yaml 根配置无效: " << detail);
    return 1;
  }
  const XmlRpc::XmlRpcValue &reset_config =
      maintenance_config["reset_home"];
  if (reset_config.getType() != XmlRpc::XmlRpcValue::TypeStruct) {
    ROS_FATAL("reset_home: maintenance.reset_home 必须是结构体");
    return 1;
  }
  for (auto iterator = reset_config.begin(); iterator != reset_config.end();
       ++iterator) {
    if (iterator->first != "speed_factor") {
      ROS_FATAL_STREAM("reset_home: maintenance.reset_home."
                       << iterator->first << " 是未知参数");
      return 1;
    }
  }
  if (!reset_config.hasMember("speed_factor") ||
      (reset_config["speed_factor"].getType() !=
           XmlRpc::XmlRpcValue::TypeInt &&
       reset_config["speed_factor"].getType() !=
           XmlRpc::XmlRpcValue::TypeDouble)) {
    ROS_FATAL("reset_home: maintenance.reset_home.speed_factor "
              "必须是必需数值参数");
    return 1;
  }
  speed_factor =
      reset_config["speed_factor"].getType() ==
              XmlRpc::XmlRpcValue::TypeInt
          ? static_cast<int>(reset_config["speed_factor"])
          : static_cast<double>(reset_config["speed_factor"]);
  if (!std::isfinite(speed_factor) ||
      speed_factor < calibration::kMinimumJointPoseSpeedFactor ||
      speed_factor > calibration::kMaximumJointPoseSpeedFactor) {
    ROS_FATAL_STREAM("reset_home: speed_factor 必须位于固定安全范围 ["
                     << calibration::kMinimumJointPoseSpeedFactor << ", "
                     << calibration::kMaximumJointPoseSpeedFactor << "]，当前为 "
                     << speed_factor);
    return 1;
  }
  try {
    ROS_INFO_STREAM("reset_home: 正在连接 Franka，地址 = " << robot_ip);
    franka::Robot robot(robot_ip);

    bool initialized = false;
    double elapsed_time = 0.0;
    calibration::JointMotionPlan motion_plan;

    robot.control([&](const franka::RobotState &robot_state,
                      franka::Duration period) -> franka::JointPositions {
      if (!initialized) {
        // 位置控制回调使用 q_d 作为起点，避免首周期位置命令跳变。
        const calibration::JointMotionStatus plan_status =
            calibration::makeJointMotionPlan(
                robot_state.q_d, home_joint_position, speed_factor,
                &motion_plan);
        if (plan_status != calibration::JointMotionStatus::kValid) {
          throw std::runtime_error(
              std::string("reset_home: 无法建立安全复位轨迹: ") +
              calibration::jointMotionStatusName(plan_status));
        }
        initialized = true;

        ROS_INFO_STREAM("reset_home: 开始回到 Home，最大关节位移 = "
                        << motion_plan.max_delta_rad
                        << " rad，轨迹时长 = "
                        << motion_plan.motion_duration_s << " s");
      }

      calibration::JointMotionStep motion_step;
      const calibration::JointMotionStatus step_status =
          calibration::advanceJointMotion(
              motion_plan, elapsed_time, period.toSec(), &motion_step);
      if (step_status != calibration::JointMotionStatus::kValid) {
        throw std::runtime_error(
            std::string("reset_home: 复位轨迹周期检查失败: ") +
            calibration::jointMotionStatusName(step_status));
      }
      elapsed_time = motion_step.elapsed_time_s;

      if (motion_step.phase >= 1.0) {
        ROS_INFO("reset_home: 已到达 Home 关节位置");
        return franka::MotionFinished(
            franka::JointPositions(motion_step.command));
      }
      return franka::JointPositions(motion_step.command);
    });
  } catch (const franka::Exception &exception) {
    ROS_FATAL_STREAM("reset_home: libfranka 异常: " << exception.what());
    return 1;
  } catch (const std::exception &exception) {
    ROS_FATAL_STREAM("reset_home: 运行异常: " << exception.what());
    return 1;
  }

  return 0;
}
