#pragma once

#include <string>

#include <Eigen/Core>
#include <xmlrpcpp/XmlRpcValue.h>

#include <space_assembly_common/robot_profile.h>

#include "space_assembly_sensor/ft_sensor_calibration.h"

namespace ros {
class NodeHandle;
}

namespace space_assembly_sensor {

struct FtSensorMountProfile {
  space_assembly_common::RobotKinematicsProfile robot;
  std::string sensor_frame_id;
  std::string sensor_id;
  Eigen::Matrix3d rotation_tcp_sensor = Eigen::Matrix3d::Identity();
  Eigen::Vector3d position_tcp_sensor = Eigen::Vector3d::Zero();
  Eigen::Vector3d gravity_base = Eigen::Vector3d(0.0, 0.0, -9.80665);
};

struct FtSensorProfile {
  space_assembly_common::RobotKinematicsProfile robot;
  std::string sensor_frame_id;
  std::string sensor_id;
  Eigen::Matrix3d rotation_tcp_sensor = Eigen::Matrix3d::Identity();
  Eigen::Vector3d position_tcp_sensor = Eigen::Vector3d::Zero();
  Eigen::Vector3d gravity_base = Eigen::Vector3d(0.0, 0.0, -9.80665);
  FtSensorCalibrationResult calibration;
};

struct FtSensorCompensationLimits {
  int min_sample_count = 4;
  double max_condition_number = 100.0;
  double max_force_rmse = 0.5;
  double max_torque_rmse = 0.02;
};

bool parseFtSensorMountProfile(const XmlRpc::XmlRpcValue &robot_profile,
                               FtSensorMountProfile *profile,
                               std::string *detail);
bool loadFtSensorMountProfile(const ros::NodeHandle &robot_nh,
                              FtSensorMountProfile *profile,
                              std::string *detail);

bool parseFtSensorProfile(const XmlRpc::XmlRpcValue &robot_profile,
                          FtSensorProfile *profile, std::string *detail);
bool loadFtSensorProfile(const ros::NodeHandle &robot_nh,
                         FtSensorProfile *profile, std::string *detail);

FtSensorCompensationLimits defaultFtSensorCompensationLimits();
bool validateFtSensorCompensationReadiness(
    const FtSensorProfile &profile, const FtSensorCompensationLimits &limits,
    std::string *detail);

}  // namespace space_assembly_sensor
