#include "space_assembly_sensor/ft_sensor_calibration.h"

#include <cmath>
#include <sstream>

namespace space_assembly_sensor {

Eigen::Matrix3d skew(const Eigen::Vector3d& value)
{
    Eigen::Matrix3d matrix;
    matrix << 0.0, -value.z(), value.y(),
        value.z(), 0.0, -value.x(),
        -value.y(), value.x(), 0.0;
    return matrix;
}

FtSensorWrenchEe transformFtSensorWrenchToEe(const FtSensorCalibrationConfig& config,
                                             const Eigen::Vector3d& force_sensor,
                                             const Eigen::Vector3d& torque_sensor)
{
    FtSensorWrenchEe wrench;
    wrench.force = config.rotation_ee_sensor * force_sensor;
    wrench.torque = config.rotation_ee_sensor * torque_sensor + config.position_ee_sensor.cross(wrench.force);
    return wrench;
}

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
        const Eigen::Vector3d gravity_ee = samples[i].rotation_base_ee.transpose() * config.gravity_base;
        force_a.block<3, 1>(3 * i, 0) = gravity_ee;
        force_a.block<3, 3>(3 * i, 1) = Eigen::Matrix3d::Identity();
        force_b.segment<3>(3 * i) = config.rotation_ee_sensor * samples[i].force_sensor;
    }

    const Eigen::VectorXd force_solution = force_a.completeOrthogonalDecomposition().solve(force_b);
    result.mass = force_solution(0);
    result.force_bias_ee = force_solution.segment<3>(1);

    const Eigen::VectorXd force_residual = force_a * force_solution - force_b;
    result.force_rmse = std::sqrt(force_residual.squaredNorm() / static_cast<double>(sample_count));

    Eigen::MatrixXd torque_a(3 * sample_count, 6);
    Eigen::VectorXd torque_b(3 * sample_count);
    for (int i = 0; i < sample_count; ++i) {
        const Eigen::Vector3d gravity_ee = samples[i].rotation_base_ee.transpose() * config.gravity_base;
        const Eigen::Vector3d gravity_force_ee = result.mass * gravity_ee;
        const FtSensorWrenchEe raw_wrench_ee =
            transformFtSensorWrenchToEe(config, samples[i].force_sensor, samples[i].torque_sensor);

        torque_a.block<3, 3>(3 * i, 0) = -skew(gravity_force_ee);
        torque_a.block<3, 3>(3 * i, 3) = Eigen::Matrix3d::Identity();
        torque_b.segment<3>(3 * i) = raw_wrench_ee.torque;
    }

    const Eigen::VectorXd torque_solution = torque_a.completeOrthogonalDecomposition().solve(torque_b);
    result.center_of_mass_ee = torque_solution.segment<3>(0);
    result.torque_bias_ee = torque_solution.segment<3>(3);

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

FtSensorWrenchEe compensateFtSensorWrench(const FtSensorCalibrationConfig& config,
                                          const FtSensorCalibrationResult& calibration,
                                          const Eigen::Matrix3d& rotation_base_ee,
                                          const Eigen::Vector3d& force_sensor,
                                          const Eigen::Vector3d& torque_sensor)
{
    const FtSensorWrenchEe raw_wrench_ee = transformFtSensorWrenchToEe(config, force_sensor, torque_sensor);
    const Eigen::Vector3d gravity_ee = rotation_base_ee.transpose() * config.gravity_base;
    const Eigen::Vector3d gravity_force_ee = calibration.mass * gravity_ee;
    const Eigen::Vector3d gravity_torque_ee = calibration.center_of_mass_ee.cross(gravity_force_ee);

    FtSensorWrenchEe contact_wrench;
    contact_wrench.force = raw_wrench_ee.force - calibration.force_bias_ee - gravity_force_ee;
    contact_wrench.torque = raw_wrench_ee.torque - calibration.torque_bias_ee - gravity_torque_ee;
    return contact_wrench;
}

}  // namespace space_assembly_sensor
