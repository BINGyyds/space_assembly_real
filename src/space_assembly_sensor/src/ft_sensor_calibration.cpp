#include "space_assembly_sensor/ft_sensor_calibration.h"

#include <cmath>
#include <sstream>

#include <space_assembly_common/lie_group.h>

namespace space_assembly_sensor {

namespace lie = space_assembly_common::lie_group;

/**
 * @brief 将传感器原始 wrench 从 {S} 转换到 TCP 坐标系 {T}=attachment。
 * @param config 固定的传感器安装几何参数。
 * @param force_sensor 传感器坐标系 {S} 下的原始力。
 * @param torque_sensor 传感器坐标系 {S} 下的原始力矩。
 * @return TCP 坐标系 {T} 下的 wrench。
 */
FtSensorWrenchTcp transformFtSensorWrenchToTcp(const FtSensorCalibrationConfig& config,
                                               const Eigen::Vector3d& force_sensor,
                                               const Eigen::Vector3d& torque_sensor)
{
    FtSensorWrenchTcp wrench;
    wrench.force = config.rotation_tcp_sensor * force_sensor;

    // 力矩需要同时做方向旋转和力作用点平移：
    // tau_T = R_T_S * tau_S + p_T_S x f_T。
    wrench.torque = config.rotation_tcp_sensor * torque_sensor + config.position_tcp_sensor.cross(wrench.force);
    return wrench;
}

/**
 * @brief 使用多姿态静态样本辨识负载质量、质心和 wrench 零偏。
 * @param samples 多个静态姿态下的 raw wrench 均值和末端姿态。
 * @param config 固定的传感器安装几何参数。
 * @return 多姿态静态标定结果及拟合残差。
 */
FtSensorCalibrationResult solveFtSensorStaticCalibration(const std::vector<FtSensorStaticSample>& samples,
                                                         const FtSensorCalibrationConfig& config)
{
    FtSensorCalibrationResult result;
    const int sample_count = static_cast<int>(samples.size());
    if (sample_count < 3) {
        result.detail = "需要至少 3 个静态姿态样本，建议使用 10-15 个姿态";
        return result;
    }

    Eigen::MatrixXd force_a(3 * sample_count, 4);
    Eigen::VectorXd force_b(3 * sample_count);
    for (int i = 0; i < sample_count; ++i) {
        const Eigen::Vector3d gravity_tcp = samples[i].rotation_base_tcp.transpose() * config.gravity_base;

        // 力平衡：f_raw_T = mass * g_T + force_bias_T。
        // 未知量为 [mass, force_bias_x, force_bias_y, force_bias_z]。
        force_a.block<3, 1>(3 * i, 0) = gravity_tcp;
        force_a.block<3, 3>(3 * i, 1) = Eigen::Matrix3d::Identity();
        force_b.segment<3>(3 * i) = config.rotation_tcp_sensor * samples[i].force_sensor;
    }

    const Eigen::VectorXd force_solution = force_a.completeOrthogonalDecomposition().solve(force_b);
    result.mass = force_solution(0);
    result.force_bias_tcp = force_solution.segment<3>(1);

    const Eigen::VectorXd force_residual = force_a * force_solution - force_b;
    result.force_rmse = std::sqrt(force_residual.squaredNorm() / static_cast<double>(sample_count));

    Eigen::MatrixXd torque_a(3 * sample_count, 6);
    Eigen::VectorXd torque_b(3 * sample_count);
    for (int i = 0; i < sample_count; ++i) {
        const Eigen::Vector3d gravity_tcp = samples[i].rotation_base_tcp.transpose() * config.gravity_base;
        const Eigen::Vector3d gravity_force_tcp = result.mass * gravity_tcp;
        const FtSensorWrenchTcp raw_wrench_tcp =
            transformFtSensorWrenchToTcp(config, samples[i].force_sensor, samples[i].torque_sensor);

        // 力矩平衡：tau_raw_T = r_com_T x (mass * g_T) + torque_bias_T。
        // 已由力方程得到 mass，未知量为 [r_com_T, torque_bias_T]。
        torque_a.block<3, 3>(3 * i, 0) = -lie::skew(gravity_force_tcp);
        torque_a.block<3, 3>(3 * i, 3) = Eigen::Matrix3d::Identity();
        torque_b.segment<3>(3 * i) = raw_wrench_tcp.torque;
    }

    const Eigen::VectorXd torque_solution = torque_a.completeOrthogonalDecomposition().solve(torque_b);
    result.center_of_mass_tcp = torque_solution.segment<3>(0);
    result.torque_bias_tcp = torque_solution.segment<3>(3);

    const Eigen::VectorXd torque_residual = torque_a * torque_solution - torque_b;
    result.torque_rmse = std::sqrt(torque_residual.squaredNorm() / static_cast<double>(sample_count));

    std::ostringstream detail;
    if (result.mass <= 0.0) {
        detail << "标定得到非正质量，优先检查 raw wrench 符号和传感器坐标系定义";
        result.valid = false;
    } else {
        detail << "static_calibration_ok";
        result.valid = true;
    }
    result.detail = detail.str();
    return result;
}

/**
 * @brief 运行时从 raw wrench 中扣除零偏和工具重力。
 * @param config 固定的传感器安装几何参数。
 * @param calibration 多姿态静态标定结果。
 * @param rotation_base_tcp 当前 TCP 坐标系 {T} 相对基坐标系的旋转矩阵。
 * @param force_sensor 传感器坐标系 {S} 下的原始力。
 * @param torque_sensor 传感器坐标系 {S} 下的原始力矩。
 * @return 表达在 TCP 坐标系 {T} 中的净接触 wrench。
 */
FtSensorWrenchTcp compensateFtSensorWrench(const FtSensorCalibrationConfig& config,
                                           const FtSensorCalibrationResult& calibration,
                                           const Eigen::Matrix3d& rotation_base_tcp,
                                           const Eigen::Vector3d& force_sensor,
                                           const Eigen::Vector3d& torque_sensor)
{
    const FtSensorWrenchTcp raw_wrench_tcp = transformFtSensorWrenchToTcp(config, force_sensor, torque_sensor);
    const Eigen::Vector3d gravity_tcp = rotation_base_tcp.transpose() * config.gravity_base;
    const Eigen::Vector3d gravity_force_tcp = calibration.mass * gravity_tcp;
    const Eigen::Vector3d gravity_torque_tcp = calibration.center_of_mass_tcp.cross(gravity_force_tcp);

    // contact wrench 是真正希望后续力控 benchmark 使用的外部接触力估计。
    FtSensorWrenchTcp contact_wrench;
    contact_wrench.force = raw_wrench_tcp.force - calibration.force_bias_tcp - gravity_force_tcp;
    contact_wrench.torque = raw_wrench_tcp.torque - calibration.torque_bias_tcp - gravity_torque_tcp;
    return contact_wrench;
}

}  // 命名空间 space_assembly_sensor
