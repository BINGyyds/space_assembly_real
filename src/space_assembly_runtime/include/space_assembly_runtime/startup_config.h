#pragma once

// 硬件启动配置：从固定 robot/safety 配置根解析负载与碰撞参数。

#include <array>
#include <string>

#include <xmlrpcpp/XmlRpcValue.h>

namespace space_assembly_runtime {

struct CollisionServiceConfig {
  std::string name;
  double wait_timeout = 0.0;
};

struct CollisionProfile {
  std::string profile_id;
  int profile_version = 0;
  bool approved = false;
  CollisionServiceConfig service;

  std::array<double, 7> lower_torque_acceleration{};
  std::array<double, 7> upper_torque_acceleration{};
  std::array<double, 7> lower_torque_nominal{};
  std::array<double, 7> upper_torque_nominal{};
  std::array<double, 6> lower_force_acceleration{};
  std::array<double, 6> upper_force_acceleration{};
  std::array<double, 6> lower_force_nominal{};
  std::array<double, 6> upper_force_nominal{};
};

// 解析 safety.yaml 根节点；安全身份取自根节点，碰撞数组取自 collision 子树。
// 解析失败时输出保持不变，并通过 detail 返回首个拒绝原因。
bool parseCollisionProfile(const XmlRpc::XmlRpcValue &safety_root,
                           CollisionProfile *profile, std::string *detail);

}  // namespace space_assembly_runtime
#include <array>
#include <string>

#include <Eigen/Core>
#include <xmlrpcpp/XmlRpcValue.h>

namespace space_assembly_runtime {

struct FrankaLoadConfig {
  double mass = 0.0;
  Eigen::Vector3d center_of_mass_ee = Eigen::Vector3d::Zero();
  Eigen::Matrix3d inertia_com_ee = Eigen::Matrix3d::Zero();
};

struct FrankaLoadServicePayload {
  double mass = 0.0;
  std::array<double, 3> center_of_mass{};
  std::array<double, 9> inertia_column_major{};
};

FrankaLoadServicePayload
makeFrankaLoadServicePayload(const FrankaLoadConfig &config);

bool parseFrankaLoadConfig(const XmlRpc::XmlRpcValue &robot_profile,
                           FrankaLoadConfig *config, std::string *detail);

}  // namespace space_assembly_runtime
