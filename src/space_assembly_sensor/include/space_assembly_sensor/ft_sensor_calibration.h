#pragma once

#include <string>
#include <vector>

#include <Eigen/Dense>

namespace space_assembly_sensor {

struct FtSensorStaticSample
{
    Eigen::Matrix3d rotation_base_ee = Eigen::Matrix3d::Identity();
    Eigen::Vector3d force_sensor = Eigen::Vector3d::Zero();
    Eigen::Vector3d torque_sensor = Eigen::Vector3d::Zero();
};

struct FtSensorCalibrationConfig
{
    Eigen::Matrix3d rotation_ee_sensor = Eigen::Matrix3d::Identity();
    Eigen::Vector3d position_ee_sensor = Eigen::Vector3d::Zero();
    Eigen::Vector3d gravity_base = Eigen::Vector3d(0.0, 0.0, -9.80665);
};

struct FtSensorCalibrationResult
{
    bool valid = false;
    std::string detail;
    double mass = 0.0;
    Eigen::Vector3d center_of_mass_ee = Eigen::Vector3d::Zero();
    Eigen::Vector3d force_bias_ee = Eigen::Vector3d::Zero();
    Eigen::Vector3d torque_bias_ee = Eigen::Vector3d::Zero();
    double force_rmse = 0.0;
    double torque_rmse = 0.0;
};

struct FtSensorWrenchEe
{
    Eigen::Vector3d force = Eigen::Vector3d::Zero();
    Eigen::Vector3d torque = Eigen::Vector3d::Zero();
};

Eigen::Matrix3d skew(const Eigen::Vector3d& value);

FtSensorWrenchEe transformFtSensorWrenchToEe(const FtSensorCalibrationConfig& config,
                                             const Eigen::Vector3d& force_sensor,
                                             const Eigen::Vector3d& torque_sensor);

FtSensorCalibrationResult solveFtSensorStaticCalibration(const std::vector<FtSensorStaticSample>& samples,
                                                         const FtSensorCalibrationConfig& config);

FtSensorWrenchEe compensateFtSensorWrench(const FtSensorCalibrationConfig& config,
                                          const FtSensorCalibrationResult& calibration,
                                          const Eigen::Matrix3d& rotation_base_ee,
                                          const Eigen::Vector3d& force_sensor,
                                          const Eigen::Vector3d& torque_sensor);

}  // namespace space_assembly_sensor
