#pragma once

#include <string>
#include <vector>

#include <Eigen/Dense>

namespace space_assembly_sensor {

/**
 * @brief 单个静态标定位姿的平均数据。
 *
 * rotation_base_ee 来自 Franka O_T_EE，raw force/torque 来自传感器坐标系 {S}。
 */
struct FtSensorStaticSample
{
    Eigen::Matrix3d rotation_base_ee = Eigen::Matrix3d::Identity();
    Eigen::Vector3d force_sensor = Eigen::Vector3d::Zero();
    Eigen::Vector3d torque_sensor = Eigen::Vector3d::Zero();
};

/**
 * @brief 标定时固定的几何参数。
 *
 * R_E_S 表示将传感器坐标系 {S} 中的向量转到末端控制坐标系 {E}；
 * p_E_S 表示传感器测量原点相对 {E} 原点的位置，表达在 {E} 中。
 */
struct FtSensorCalibrationConfig
{
    Eigen::Matrix3d rotation_ee_sensor = Eigen::Matrix3d::Identity();
    Eigen::Vector3d position_ee_sensor = Eigen::Vector3d::Zero();
    Eigen::Vector3d gravity_base = Eigen::Vector3d(0.0, 0.0, -9.80665);
};

/**
 * @brief 多姿态静态标定结果。
 *
 * 质量、质心和等效 wrench 零偏均表达在末端控制坐标系 {E}。
 */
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

/**
 * @brief 表达在末端控制坐标系 {E} 的六维力。
 */
struct FtSensorWrenchEe
{
    Eigen::Vector3d force = Eigen::Vector3d::Zero();
    Eigen::Vector3d torque = Eigen::Vector3d::Zero();
};

/**
 * @brief 计算三维向量的反对称矩阵。
 * @param value 输入三维向量。
 * @return 反对称矩阵，满足 skew(a) * b = a x b。
 */
Eigen::Matrix3d skew(const Eigen::Vector3d& value);

/**
 * @brief 将传感器原始 wrench 从 {S} 转换到 {E}。
 * @param config 固定的传感器安装几何参数。
 * @param force_sensor 传感器坐标系 {S} 下的原始力。
 * @param torque_sensor 传感器坐标系 {S} 下的原始力矩。
 * @return 末端控制坐标系 {E} 下的 wrench。
 */
FtSensorWrenchEe transformFtSensorWrenchToEe(const FtSensorCalibrationConfig& config,
                                             const Eigen::Vector3d& force_sensor,
                                             const Eigen::Vector3d& torque_sensor);

/**
 * @brief 基于多姿态静态样本求解 FT sensor 标定参数。
 * @param samples 多个静态姿态下的平均 raw wrench 与末端姿态。
 * @param config 固定的传感器安装几何参数。
 * @return 负载质量、质心、等效 wrench 零偏和拟合残差。
 */
FtSensorCalibrationResult solveFtSensorStaticCalibration(const std::vector<FtSensorStaticSample>& samples,
                                                         const FtSensorCalibrationConfig& config);

/**
 * @brief 运行时计算补偿后的接触 wrench。
 * @param config 固定的传感器安装几何参数。
 * @param calibration 多姿态静态标定结果。
 * @param rotation_base_ee 当前末端坐标系 {E} 相对基坐标系的旋转矩阵。
 * @param force_sensor 传感器坐标系 {S} 下的原始力。
 * @param torque_sensor 传感器坐标系 {S} 下的原始力矩。
 * @return 扣除零偏和工具重力后的接触 wrench，表达在 {E} 中。
 */
FtSensorWrenchEe compensateFtSensorWrench(const FtSensorCalibrationConfig& config,
                                          const FtSensorCalibrationResult& calibration,
                                          const Eigen::Matrix3d& rotation_base_ee,
                                          const Eigen::Vector3d& force_sensor,
                                          const Eigen::Vector3d& torque_sensor);

}  // namespace space_assembly_sensor
