#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include <Eigen/Dense>

namespace space_assembly_sensor {

/**
 * @brief 两个独立标定姿态的单位重力方向至少相隔 5 度。
 *
 * 该阈值是标定质量门的不可配置安全常量。单位重力方向构成无向邻近图：
 * 严格小于 5 度的方向之间连边，恰好 5 度不连边；sample_count 采用该图的
 * single-link 连通分量数，因此与样本行顺序无关。
 */
inline constexpr double kFtSensorMinimumGravityDirectionSeparationRadians =
    5.0 * 3.141592653589793238462643383279502884 / 180.0;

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

/** 单个采样窗口中的同步 wrench 与 TCP 位姿观测。 */
struct FtSensorStaticWindowObservation
{
    Eigen::Vector3d force_sensor = Eigen::Vector3d::Zero();
    Eigen::Vector3d torque_sensor = Eigen::Vector3d::Zero();
    Eigen::Matrix4d transform_base_tcp = Eigen::Matrix4d::Identity();
};

/** 供日志和标定审核使用的静止窗口质量指标。 */
struct FtSensorStaticWindowQuality
{
    double force_stddev_max = 0.0;
    double torque_stddev_max = 0.0;
    double force_peak_to_peak_max = 0.0;
    double torque_peak_to_peak_max = 0.0;
    double translation_span_m = 0.0;
    double orientation_span_rad = 0.0;
};

// 不向日常 YAML 暴露这些阈值，避免实验配置放宽静止性要求。
inline constexpr double kFtStaticMaxForceStddevN = 0.25;
inline constexpr double kFtStaticMaxTorqueStddevNm = 0.02;
inline constexpr double kFtStaticMaxForcePeakToPeakN = 1.0;
inline constexpr double kFtStaticMaxTorquePeakToPeakNm = 0.08;
inline constexpr double kFtStaticMaxTranslationSpanM = 0.0005;
inline constexpr double kFtStaticMaxOrientationSpanRad =
    0.5 * 3.141592653589793238462643383279502884 / 180.0;
inline constexpr double kFtStaticMaxJointVelocityRadPerS = 0.01;

/**
 * 检查完整采样窗口的数量、有限性、wrench 噪声及 TCP 静止性，并用全部观测
 * 计算平均 wrench 和 SO(3) 平均姿态。失败时不修改输出。
 */
bool summarizeFtSensorStaticWindow(
    const std::vector<FtSensorStaticWindowObservation>& observations,
    std::size_t expected_count,
    FtSensorStaticSample* sample,
    FtSensorStaticWindowQuality* quality,
    std::string* detail);

/**
 * @brief 标定时固定的几何参数。
 *
 * R_T_S 表示将传感器坐标系 {S} 中的向量转到 TCP 坐标系 {T}=attachment；
 * p_T_S 表示传感器测量原点相对 {T} 原点的位置，表达在 {T} 中。
 */
struct FtSensorCalibrationConfig
{
    std::string sensor_id;
    Eigen::Matrix3d rotation_tcp_sensor = Eigen::Matrix3d::Identity();
    Eigen::Vector3d position_tcp_sensor = Eigen::Vector3d::Zero();
    Eigen::Vector3d gravity_base = Eigen::Vector3d(0.0, 0.0, -9.80665);
};

/** 标定样本文件的不可变物理身份和几何来源。 */
struct FtSensorCalibrationDatasetIdentity
{
    std::string sensor_id;
    std::string robot_profile_name;
    std::string sensor_frame_id;
    std::string tcp_frame_id;
    Eigen::Matrix3d rotation_tcp_sensor = Eigen::Matrix3d::Identity();
    Eigen::Vector3d position_tcp_sensor = Eigen::Vector3d::Zero();
    Eigen::Vector3d gravity_base = Eigen::Vector3d(0.0, 0.0, -9.80665);
    Eigen::Matrix4d transform_ee_tcp = Eigen::Matrix4d::Identity();
};

/**
 * @brief 多姿态静态标定结果。
 *
 * 质量、质心和等效 wrench 零偏均表达在 TCP 坐标系 {T}=attachment。
 */
struct FtSensorCalibrationResult
{
    std::string sensor_id;
    int calibration_version = 0;
    bool valid = false;
    bool approved = false;
    std::string source;
    std::string detail;
    double mass = 0.0;
    Eigen::Vector3d center_of_mass_tcp = Eigen::Vector3d::Zero();
    Eigen::Vector3d force_bias_tcp = Eigen::Vector3d::Zero();
    Eigen::Vector3d torque_bias_tcp = Eigen::Vector3d::Zero();
    double force_rmse = 0.0;
    double torque_rmse = 0.0;
    double condition_number = 0.0;
    // 单位重力方向 <5 度邻近图的 single-link 连通分量数；并非 SVD 样本行数。
    std::size_t sample_count = 0;
};

/**
 * @brief 表达在 TCP 坐标系 {T}=attachment 的六维力。
 */
struct FtSensorWrenchTcp
{
    Eigen::Vector3d force = Eigen::Vector3d::Zero();
    Eigen::Vector3d torque = Eigen::Vector3d::Zero();
};

// 将传感器原始 wrench 从 {S} 转换到 {T}=attachment。
FtSensorWrenchTcp transformFtSensorWrenchToTcp(const FtSensorCalibrationConfig& config,
                                               const Eigen::Vector3d& force_sensor,
                                               const Eigen::Vector3d& torque_sensor);

// 基于多姿态静态样本求解负载质量、质心、等效 wrench 零偏和拟合残差。
FtSensorCalibrationResult solveFtSensorStaticCalibration(const std::vector<FtSensorStaticSample>& samples,
                                                         const FtSensorCalibrationConfig& config);

/** 将带物理身份和几何指纹的样本集原子写入 CSV。 */
bool writeFtSensorSamplesCsv(
    const std::string& csv_path,
    const FtSensorCalibrationDatasetIdentity& identity,
    const std::vector<FtSensorStaticSample>& samples,
    std::string* detail);

/** 核对已有数据集身份后，通过原子重写追加一个样本。 */
bool appendFtSensorSampleCsv(
    const std::string& csv_path,
    const FtSensorCalibrationDatasetIdentity& identity,
    const FtSensorStaticSample& sample,
    std::string* detail);

/** 仅在数据集身份和几何指纹完全匹配时事务式读取样本。 */
bool readFtSensorSamplesCsv(
    const std::string& csv_path,
    const FtSensorCalibrationDatasetIdentity& expected_identity,
    std::vector<FtSensorStaticSample>* samples,
    std::string* detail);

/** 原子写出单姿态 raw wrench 均值，仅用于通电检查。 */
bool writeFtSensorSinglePoseResultYaml(
    const std::string& output_path,
    const Eigen::Vector3d& force_sensor,
    const Eigen::Vector3d& torque_sensor,
    std::string* detail);

// 原子写出可直接粘贴到 ft_compensation_calibration 下的 YAML map。
bool writeFtSensorCalibrationResultYaml(
    const std::string& output_path,
    const FtSensorCalibrationResult& result,
    std::string* detail);

// 扣除零偏和工具重力，返回表达在 {T} 中的接触 wrench。
FtSensorWrenchTcp compensateFtSensorWrench(const FtSensorCalibrationConfig& config,
                                           const FtSensorCalibrationResult& calibration,
                                           const Eigen::Matrix3d& rotation_base_tcp,
                                           const Eigen::Vector3d& force_sensor,
                                           const Eigen::Vector3d& torque_sensor);

/**
 * @brief 带完整检查的事务式六维力补偿。
 *
 * 仅当输入、计算结果均有限，且两个旋转矩阵都属于 SO(3) 时写入 output；
 * 任一检查失败都会返回 false，并保持 output 不变。
 */
bool compensateFtSensorWrenchChecked(
    const FtSensorCalibrationConfig& config,
    const FtSensorCalibrationResult& calibration,
    const Eigen::Matrix3d& rotation_base_tcp,
    const Eigen::Vector3d& force_sensor,
    const Eigen::Vector3d& torque_sensor,
    FtSensorWrenchTcp* output);

}  // 命名空间 space_assembly_sensor
