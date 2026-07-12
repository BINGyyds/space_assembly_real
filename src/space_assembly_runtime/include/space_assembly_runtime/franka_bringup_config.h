#pragma once

#include <array>
#include <string>

#include <Eigen/Core>
#include <xmlrpcpp/XmlRpcValue.h>

namespace ros {
class NodeHandle;
}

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

bool loadFrankaLoadConfig(const ros::NodeHandle &robot_nh,
                          FrankaLoadConfig *config, std::string *detail);

}  // namespace space_assembly_runtime
