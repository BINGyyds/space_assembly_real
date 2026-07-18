#pragma once

// 硬件启动配置：从固定 robot 配置根解析 Franka 负载。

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
