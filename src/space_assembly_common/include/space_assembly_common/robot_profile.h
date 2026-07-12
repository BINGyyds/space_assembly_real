#pragma once

#include <array>
#include <string>

#include <Eigen/Core>
#include <xmlrpcpp/XmlRpcValue.h>

#include "space_assembly_common/tcp_frame.h"

namespace ros {
class NodeHandle;
}

namespace space_assembly_common {

using JointVector7d = Eigen::Matrix<double, 7, 1>;

/**
 * @brief Immutable robot-bound kinematics selected at process startup.
 */
struct RobotKinematicsProfile {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  int schema_version = 0;
  std::string profile_name;
  std::string arm_id;
  std::string base_frame_id;
  std::string ee_frame_id;
  std::array<std::string, 7> joint_names{};
  JointVector7d home_joint_position = JointVector7d::Zero();
  tcp_frame::TcpFrameConfig tcp;
};

/**
 * @brief Validate the raw robot_config_ns before constructing a NodeHandle.
 */
bool validateAbsoluteRobotConfigNamespace(const std::string &value,
                                          std::string *detail);

/**
 * @brief Parse the direct, unrooted robot-profile map transactionally.
 */
bool parseRobotKinematicsProfile(const XmlRpc::XmlRpcValue &value,
                                 RobotKinematicsProfile *profile,
                                 std::string *detail);

/**
 * @brief Load and validate one immutable robot-profile namespace root.
 */
bool loadRobotKinematicsProfile(const ros::NodeHandle &absolute_profile_nh,
                                RobotKinematicsProfile *profile,
                                std::string *detail);

}  // namespace space_assembly_common
