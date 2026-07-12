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
 * @brief 写出可粘贴到 ft_compensation_calibration 下的直接 YAML map。
 * @param output_path 输出 YAML 路径。
 * @param result 多姿态静态标定结果。
 * @param detail 成功时清空，失败时写入说明。
 * @return 成功完整写出返回 true。
 */
bool writeFtSensorCalibrationResultYaml(
    const std::string& output_path,
    const FtSensorCalibrationResult& result,
    std::string* detail);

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

/**
 * @brief Checked transactional form of runtime FT compensation.
 * @param config Fixed sensor mounting geometry.
 * @param calibration Static multi-pose calibration result.
 * @param rotation_base_tcp Current proper rotation from TCP to base.
 * @param force_sensor Raw force expressed in the sensor frame.
 * @param torque_sensor Raw torque expressed in the sensor frame.
 * @param output Written only when every input and the computed wrench are
 *        finite and the two rotations are proper SO(3) matrices.
 * @return True on success; false leaves output unchanged.
 */
bool compensateFtSensorWrenchChecked(
    const FtSensorCalibrationConfig& config,
    const FtSensorCalibrationResult& calibration,
    const Eigen::Matrix3d& rotation_base_tcp,
    const Eigen::Vector3d& force_sensor,
    const Eigen::Vector3d& torque_sensor,
    FtSensorWrenchTcp* output);

}  // 命名空间 space_assembly_sensor
