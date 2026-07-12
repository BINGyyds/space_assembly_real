#include <algorithm>
#include <array>
#include <cmath>
#include <exception>
#include <string>

#include <franka/exception.h>
#include <franka/robot.h>
#include <ros/ros.h>
#include <space_assembly_common/robot_profile.h>
#include <xmlrpcpp/XmlRpcValue.h>

constexpr std::size_t kJointCount = 7;
constexpr double kNominalMaxJointVelocity = 0.5;
constexpr double kMinimumMotionDuration = 5.0;

/**
 * @brief 实验结束后的 Franka Home reset 入口。
 *
 * 节点读取当前关节角和配置中的 Home 关节角，在关节空间生成五次多项式轨迹，
 * 再通过 libfranka joint-position callback 低速跟踪到 Home。
 *
 * @param argc 命令行参数数量。
 * @param argv 命令行参数数组。
 * @return 执行成功返回 0，参数或 libfranka 执行失败返回非零。
 */
int main(int argc, char **argv) {
  ros::init(argc, argv, "reset_home");
  ros::NodeHandle private_nh("~");

  std::string robot_ip;
  std::string robot_config_ns;
  double speed_factor = 0.10;
  std::array<double, kJointCount> home_joint_position{};

  private_nh.param<std::string>("robot_ip", robot_ip, "");
  if (!private_nh.getParam("robot_config_ns", robot_config_ns)) {
    ROS_FATAL("reset_home: required parameter `robot_config_ns` is missing");
    return 1;
  }
  std::string detail;
  if (!space_assembly_common::validateAbsoluteRobotConfigNamespace(
          robot_config_ns, &detail)) {
    ROS_FATAL_STREAM("reset_home: invalid `robot_config_ns`: " << detail);
    return 1;
  }
  ros::NodeHandle robot_profile_nh(robot_config_ns);
  space_assembly_common::RobotKinematicsProfile robot_profile;
  if (!space_assembly_common::loadRobotKinematicsProfile(
          robot_profile_nh, &robot_profile, &detail)) {
    ROS_FATAL_STREAM("reset_home: failed to load robot profile from `"
                     << robot_config_ns << "`: " << detail);
    return 1;
  }
  for (std::size_t index = 0; index < kJointCount; ++index) {
    home_joint_position[index] =
        robot_profile.home_joint_position[static_cast<Eigen::Index>(index)];
  }

  ros::NodeHandle selected_config_nh = private_nh;
  std::string legacy_config_ns;
  private_nh.param<std::string>("legacy_config_ns", legacy_config_ns, "");
  if (!legacy_config_ns.empty()) {
    if (!space_assembly_common::validateAbsoluteRobotConfigNamespace(
            legacy_config_ns, &detail)) {
      ROS_FATAL_STREAM("reset_home: invalid legacy_config_ns: " << detail);
      return 1;
    }
    selected_config_nh = ros::NodeHandle(legacy_config_ns);
    XmlRpc::XmlRpcValue legacy_root;
    if (!selected_config_nh.getParam("", legacy_root) ||
        legacy_root.getType() != XmlRpc::XmlRpcValue::TypeStruct) {
      ROS_FATAL("reset_home: explicit legacy configuration is missing");
      return 1;
    }
    ROS_WARN_STREAM("reset_home: using explicit legacy configuration `"
                    << legacy_config_ns << "`");
  }
  ros::NodeHandle motion_nh(selected_config_nh, "motion");
  motion_nh.param("speed_factor", speed_factor, speed_factor);

  if (robot_ip.empty()) {
    ROS_FATAL("reset_home: `robot_ip` is empty");
    return 1;
  }
  if (speed_factor <= 0.0 || speed_factor > 1.0) {
    ROS_FATAL_STREAM("reset_home: `speed_factor` must be in (0, 1], got "
                     << speed_factor);
    return 1;
  }
  try {
    ROS_INFO_STREAM("reset_home: connecting to Franka at " << robot_ip);
    franka::Robot robot(robot_ip);

    bool initialized = false;
    double elapsed_time = 0.0;
    double motion_duration = kMinimumMotionDuration;
    std::array<double, kJointCount> start_joint_position{};

    robot.control([&](const franka::RobotState &robot_state,
                      franka::Duration period) -> franka::JointPositions {
      if (!initialized) {
        // 位置控制回调使用 q_d 作为起点，避免首周期位置命令跳变。
        start_joint_position = robot_state.q_d;

        double max_delta = 0.0;
        for (std::size_t i = 0; i < kJointCount; ++i) {
          max_delta = std::max(max_delta, std::abs(home_joint_position[i] -
                                                   start_joint_position[i]));
        }

        const double max_velocity =
            std::max(1.0e-3, kNominalMaxJointVelocity * speed_factor);
        motion_duration =
            std::max(kMinimumMotionDuration, max_delta / max_velocity);
        initialized = true;

        ROS_INFO_STREAM("reset_home: moving to home, max joint delta = "
                        << max_delta << " rad, duration = " << motion_duration
                        << " s");
      }

      elapsed_time += period.toSec();
      const double phase = std::clamp(elapsed_time / motion_duration, 0.0, 1.0);
      const double ratio = 10.0 * std::pow(phase, 3) -
                           15.0 * std::pow(phase, 4) + 6.0 * std::pow(phase, 5);

      std::array<double, kJointCount> command{};
      for (std::size_t i = 0; i < kJointCount; ++i) {
        command[i] = start_joint_position[i] +
                     ratio * (home_joint_position[i] - start_joint_position[i]);
      }

      if (phase >= 1.0) {
        ROS_INFO("reset_home: reached home joint position");
        return franka::MotionFinished(
            franka::JointPositions(home_joint_position));
      }
      return franka::JointPositions(command);
    });
  } catch (const franka::Exception &exception) {
    ROS_FATAL_STREAM("reset_home: libfranka exception: " << exception.what());
    return 1;
  } catch (const std::exception &exception) {
    ROS_FATAL_STREAM("reset_home: exception: " << exception.what());
    return 1;
  }

  return 0;
}
