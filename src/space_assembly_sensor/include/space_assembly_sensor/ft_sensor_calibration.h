#pragma once

#include <string>
#include <vector>

#include <Eigen/Dense>

#include <space_assembly_common/tcp_frame.h>

namespace space_assembly_sensor {

/**
 * @brief 单个静态标定位姿的平均数据。
 *
 * rotation_base_tcp 来自 Franka O_T_EE 和固定 T_EE_TCP，raw force/torque 来自传感器坐标系 {S}。
 */
struct FtSensorStaticSample
{
    Eigen::Matrix3d rotation_base_tcp = Eigen::Matrix3d::Identity();
    Eigen::Vector3d force_sensor = Eigen::Vector3d::Zero();
    Eigen::Vector3d torque_sensor = Eigen::Vector3d::Zero();
};

/**
 * @brief 标定时固定的几何参数。
 *
 * R_T_S 表示将传感器坐标系 {S} 中的向量转到 TCP 坐标系 {T}=attachment；
 * p_T_S 表示传感器测量原点相对 {T} 原点的位置，表达在 {T} 中。
 */
struct FtSensorCalibrationConfig
{
    Eigen::Matrix3d rotation_tcp_sensor = Eigen::Matrix3d::Identity();
    Eigen::Vector3d position_tcp_sensor = Eigen::Vector3d::Zero();
    Eigen::Vector3d gravity_base = Eigen::Vector3d(0.0, 0.0, -9.80665);
};

/**
 * @brief 多姿态静态标定结果。
 *
 * 质量、质心和等效 wrench 零偏均表达在 TCP 坐标系 {T}=attachment。
 */
struct FtSensorCalibrationResult
{
    bool valid = false;
    std::string detail;
    double mass = 0.0;
    Eigen::Vector3d center_of_mass_tcp = Eigen::Vector3d::Zero();
    Eigen::Vector3d force_bias_tcp = Eigen::Vector3d::Zero();
    Eigen::Vector3d torque_bias_tcp = Eigen::Vector3d::Zero();
    double force_rmse = 0.0;
    double torque_rmse = 0.0;
};

/**
 * @brief 表达在 TCP 坐标系 {T}=attachment 的六维力。
 */
struct FtSensorWrenchTcp
{
    Eigen::Vector3d force = Eigen::Vector3d::Zero();
    Eigen::Vector3d torque = Eigen::Vector3d::Zero();
};

/**
 * @brief 将传感器原始 wrench 从 {S} 转换到 {T}=attachment。
 * @param config 固定的传感器安装几何参数。
 * @param force_sensor 传感器坐标系 {S} 下的原始力。
 * @param torque_sensor 传感器坐标系 {S} 下的原始力矩。
 * @return TCP 坐标系 {T} 下的 wrench。
 */
FtSensorWrenchTcp transformFtSensorWrenchToTcp(const FtSensorCalibrationConfig& config,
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
 * @brief 将多姿态静态样本写入 CSV。
 * @param csv_path 输出 CSV 路径。
 * @param samples 多姿态静态样本。
 */
void writeFtSensorSamplesCsv(const std::string& csv_path,
                             const std::vector<FtSensorStaticSample>& samples);

/**
 * @brief 将一个静态样本追加到 CSV。
 * @param csv_path 输出 CSV 路径。
 * @param sample 当前静态样本。
 */
void appendFtSensorSampleCsv(const std::string& csv_path,
                             const FtSensorStaticSample& sample);

/**
 * @brief 从 CSV 读取多姿态静态样本。
 * @param csv_path 样本 CSV 路径。
 * @param samples 输出静态样本。
 * @return 读取成功且至少存在一个样本时返回 true。
 */
bool readFtSensorSamplesCsv(const std::string& csv_path,
                            std::vector<FtSensorStaticSample>* samples);

/**
 * @brief 写出单姿态 raw wrench 均值，仅用于通电检查。
 * @param output_path 输出 YAML 路径。
 * @param force_sensor 传感器坐标系下的平均力。
 * @param torque_sensor 传感器坐标系下的平均力矩。
 */
void writeFtSensorSinglePoseResultYaml(const std::string& output_path,
                                       const Eigen::Vector3d& force_sensor,
                                       const Eigen::Vector3d& torque_sensor);

/**
 * @brief 写出可供 contact wrench publisher 使用的标定结果 YAML。
 * @param output_path 输出 YAML 路径。
 * @param tcp_config Franka O_T_EE 到 TCP 的固定外参。
 * @param config 固定的传感器安装几何参数。
 * @param result 多姿态静态标定结果。
 * @param raw_wrench_topic 原始 wrench topic。
 * @param state_topic Franka state topic；libfranka 自动标定时写入说明性名称。
 * @param output_topic 补偿后 contact wrench topic。
 * @param output_frame_id 输出 wrench frame。
 */
void writeFtSensorCalibrationResultYaml(
    const std::string& output_path,
    const space_assembly_common::tcp_frame::TcpFrameConfig& tcp_config,
    const FtSensorCalibrationConfig& config,
    const FtSensorCalibrationResult& result,
    const std::string& raw_wrench_topic,
    const std::string& state_topic,
    const std::string& output_topic,
    const std::string& output_frame_id);

/**
 * @brief 运行时计算补偿后的接触 wrench。
 * @param config 固定的传感器安装几何参数。
 * @param calibration 多姿态静态标定结果。
 * @param rotation_base_tcp 当前 TCP 坐标系 {T} 相对基坐标系的旋转矩阵。
 * @param force_sensor 传感器坐标系 {S} 下的原始力。
 * @param torque_sensor 传感器坐标系 {S} 下的原始力矩。
 * @return 扣除零偏和工具重力后的接触 wrench，表达在 {T} 中。
 */
FtSensorWrenchTcp compensateFtSensorWrench(const FtSensorCalibrationConfig& config,
                                           const FtSensorCalibrationResult& calibration,
                                           const Eigen::Matrix3d& rotation_base_tcp,
                                           const Eigen::Vector3d& force_sensor,
                                           const Eigen::Vector3d& torque_sensor);

}  // 命名空间 space_assembly_sensor
