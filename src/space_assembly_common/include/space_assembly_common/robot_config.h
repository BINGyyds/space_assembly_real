#pragma once

#include "space_assembly_common/geometry.h"

// 机器人运动学配置。
#include <array>
#include <string>

#include <Eigen/Core>
#include <xmlrpcpp/XmlRpcValue.h>

namespace ros {
class NodeHandle;
}

namespace space_assembly_common {

using JointVector7d = Eigen::Matrix<double, 7, 1>;

/** 进程启动时选定、随后保持不变的机器人运动学配置。 */
struct RobotKinematicsProfile {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  int schema_version = 0;
  std::string profile_name;
  std::string arm_id;
  std::string base_frame_id;
  std::string ee_frame_id;
  // robot_description 中与 libfranka O_T_EE 物理重合的链末端 link。
  std::string kinematic_tip_frame_id;
  std::array<std::string, 7> joint_names{};
  JointVector7d home_joint_position = JointVector7d::Zero();
  tcp_frame::TcpFrameConfig tcp;
};

/** 在构造 NodeHandle 前校验机器人配置根必须为合法绝对命名空间。 */
bool validateAbsoluteRobotConfigNamespace(const std::string &value,
                                          std::string *detail);

/** 事务式解析未嵌套的机器人配置；失败时不修改输出。 */
bool parseRobotKinematicsProfile(const XmlRpc::XmlRpcValue &value,
                                 RobotKinematicsProfile *profile,
                                 std::string *detail);

/** 从固定命名空间一次性加载并校验机器人运动学配置。 */
bool loadRobotKinematicsProfile(const ros::NodeHandle &absolute_config_nh,
                                RobotKinematicsProfile *profile,
                                std::string *detail);

} // namespace space_assembly_common
