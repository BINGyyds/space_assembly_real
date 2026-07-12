#include "space_assembly_sensor/ft_sensor_calibration.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <exception>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>

#include <ros/console.h>
#include <space_assembly_common/lie_group.h>
#include <space_assembly_common/math_utils.h>

namespace space_assembly_sensor {

namespace lie = space_assembly_common::lie_group;
namespace math_utils = space_assembly_common::math_utils;

namespace {

std::string formatVector(const std::vector<double> &values) {
  std::ostringstream stream;
  stream << std::setprecision(17);
  stream << "[";
  for (std::size_t i = 0; i < values.size(); ++i) {
    if (i > 0) {
      stream << ", ";
    }
    stream << values[i];
  }
  stream << "]";
  return stream.str();
}

bool validRotation(const Eigen::Matrix3d &rotation) {
  constexpr double kTolerance = 1.0e-6;
  return rotation.allFinite() &&
         (rotation.transpose() * rotation - Eigen::Matrix3d::Identity()).norm() <
             kTolerance &&
         std::abs(rotation.determinant() - 1.0) < kTolerance;
}

bool failResult(FtSensorCalibrationResult *result,
                const std::string &detail) {
  result->valid = false;
  result->detail = detail;
  return false;
}

bool fullRank(const Eigen::VectorXd &singular_values, Eigen::Index rows,
              double *condition_number) {
  if (singular_values.size() == 0 || !singular_values.allFinite() ||
      !(singular_values[0] > 0.0)) {
    return false;
  }
  const double threshold = std::numeric_limits<double>::epsilon() *
                           static_cast<double>(std::max<Eigen::Index>(
                               rows, singular_values.size())) *
                           singular_values[0];
  const double smallest = singular_values[singular_values.size() - 1];
  if (!(smallest > threshold)) {
    return false;
  }
  *condition_number = singular_values[0] / smallest;
  return std::isfinite(*condition_number);
}

bool gravityDirectionsShareProximityEdge(const Eigen::Vector3d &left,
                                         const Eigen::Vector3d &right) {
  constexpr double kInclusiveBoundaryTolerance =
      32.0 * std::numeric_limits<double>::epsilon();
  const double dot = std::clamp(left.dot(right), -1.0, 1.0);
  const double separation = std::atan2(left.cross(right).norm(), dot);
  return separation + kInclusiveBoundaryTolerance <
         kFtSensorMinimumGravityDirectionSeparationRadians;
}

std::size_t countGravityDirectionComponents(
    const std::vector<Eigen::Vector3d> &gravity_directions) {
  std::vector<bool> visited(gravity_directions.size(), false);
  std::size_t component_count = 0;
  for (std::size_t start = 0; start < gravity_directions.size(); ++start) {
    if (visited[start]) {
      continue;
    }
    ++component_count;
    visited[start] = true;
    std::vector<std::size_t> pending = {start};
    for (std::size_t cursor = 0; cursor < pending.size(); ++cursor) {
      const std::size_t current = pending[cursor];
      for (std::size_t candidate = 0; candidate < gravity_directions.size();
           ++candidate) {
        if (!visited[candidate] &&
            gravityDirectionsShareProximityEdge(gravity_directions[current],
                                                gravity_directions[candidate])) {
          visited[candidate] = true;
          pending.push_back(candidate);
        }
      }
    }
  }
  return component_count;
}

std::string yamlScalar(const std::string &value) {
  const bool plain = !value.empty() &&
                     std::all_of(value.begin(), value.end(), [](char character) {
                       const unsigned char byte =
                           static_cast<unsigned char>(character);
                       return std::isalnum(byte) || character == '_' ||
                              character == '-' || character == '.';
                     });
  if (plain) {
    return value;
  }
  std::string quoted = "\"";
  for (char character : value) {
    if (character == '\\' || character == '\"') {
      quoted.push_back('\\');
    }
    quoted.push_back(character);
  }
  quoted.push_back('\"');
  return quoted;
}

bool parseCsvNumbers(const std::string &line, std::vector<double> *values) {
  values->clear();
  std::stringstream line_stream(line);
  std::string field;
  while (std::getline(line_stream, field, ',')) {
    try {
      values->push_back(std::stod(field));
    } catch (const std::exception &) {
      return false;
    }
  }
  return true;
}

void writeSamplesCsvHeader(std::ostream &stream) {
  stream << "index,force_x,force_y,force_z,torque_x,torque_y,torque_z";
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      stream << ",R_base_tcp_" << row << col;
    }
  }
  stream << "\n";
}

void writeSampleCsvRow(std::ostream &stream, std::size_t index,
                       const FtSensorStaticSample &sample) {
  stream << index << "," << sample.force_sensor.x() << ","
         << sample.force_sensor.y() << "," << sample.force_sensor.z() << ","
         << sample.torque_sensor.x() << "," << sample.torque_sensor.y() << ","
         << sample.torque_sensor.z();
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      stream << "," << sample.rotation_base_tcp(row, col);
    }
  }
  stream << "\n";
}

std::size_t countExistingSamples(const std::string &csv_path) {
  std::ifstream file(csv_path);
  if (!file.good()) {
    return 0;
  }

  std::size_t count = 0;
  std::string line;
  bool header_skipped = false;
  while (std::getline(file, line)) {
    if (line.empty()) {
      continue;
    }
    if (!header_skipped) {
      header_skipped = true;
      continue;
    }
    ++count;
  }
  return count;
}

bool csvHasContent(const std::string &csv_path) {
  std::ifstream file(csv_path);
  return file.good() && file.peek() != std::ifstream::traits_type::eof();
}

} // namespace

/**
 * @brief 将传感器原始 wrench 从 {S} 转换到 TCP 坐标系 {T}=attachment。
 * @param config 固定的传感器安装几何参数。
 * @param force_sensor 传感器坐标系 {S} 下的原始力。
 * @param torque_sensor 传感器坐标系 {S} 下的原始力矩。
 * @return TCP 坐标系 {T} 下的 wrench。
 */
FtSensorWrenchTcp
transformFtSensorWrenchToTcp(const FtSensorCalibrationConfig &config,
                             const Eigen::Vector3d &force_sensor,
                             const Eigen::Vector3d &torque_sensor) {
  FtSensorWrenchTcp wrench;
  wrench.force = config.rotation_tcp_sensor * force_sensor;

  // 力矩需要同时做方向旋转和力作用点平移：
  // tau_T = R_T_S * tau_S + p_T_S x f_T。
  wrench.torque = config.rotation_tcp_sensor * torque_sensor +
                  config.position_tcp_sensor.cross(wrench.force);
  return wrench;
}

/**
 * @brief 使用多姿态静态样本辨识负载质量、质心和 wrench 零偏。
 * @param samples 多个静态姿态下的 raw wrench 均值和末端姿态。
 * @param config 固定的传感器安装几何参数。
 * @return 多姿态静态标定结果及拟合残差。
 */
FtSensorCalibrationResult
solveFtSensorStaticCalibration(const std::vector<FtSensorStaticSample> &samples,
                               const FtSensorCalibrationConfig &config) {
  FtSensorCalibrationResult result;
  result.sensor_id = config.sensor_id;
  result.calibration_version = 1;
  result.approved = false;
  result.source = "static_multi_pose";
  const int sample_count = static_cast<int>(samples.size());
  if (config.sensor_id.empty()) {
    failResult(&result,
               "缺少物理 sensor_id；请在 robot profile 或一次性标定 override 中提供");
    return result;
  }
  if (sample_count < 3) {
    failResult(&result,
               "需要至少 3 个静态姿态样本，真机建议使用 4-6 个不同朝向");
    return result;
  }

  if (!validRotation(config.rotation_tcp_sensor) ||
      !config.position_tcp_sensor.allFinite() ||
      !config.gravity_base.allFinite()) {
    failResult(&result, "FT sensor 安装外参或重力向量无效");
    return result;
  }
  const double gravity_norm = config.gravity_base.norm();
  if (!std::isfinite(gravity_norm) || !(gravity_norm > 0.0)) {
    failResult(&result, "重力向量范数必须为有限正数");
    return result;
  }

  std::vector<Eigen::Vector3d> gravity_directions;
  std::vector<FtSensorWrenchTcp> raw_wrenches_tcp;
  gravity_directions.reserve(samples.size());
  raw_wrenches_tcp.reserve(samples.size());
  for (const FtSensorStaticSample &sample : samples) {
    if (!validRotation(sample.rotation_base_tcp) ||
        !sample.force_sensor.allFinite() || !sample.torque_sensor.allFinite()) {
      failResult(&result, "静态标定样本包含无效旋转或非有限 wrench");
      return result;
    }
    Eigen::Vector3d gravity_direction =
        sample.rotation_base_tcp.transpose() * config.gravity_base /
        gravity_norm;
    gravity_direction.normalize();
    gravity_directions.push_back(gravity_direction);
    raw_wrenches_tcp.push_back(transformFtSensorWrenchToTcp(
        config, sample.force_sensor, sample.torque_sensor));
  }
  result.sample_count = countGravityDirectionComponents(gravity_directions);

  Eigen::MatrixXd force_a(3 * sample_count, 4);
  Eigen::VectorXd force_b(3 * sample_count);
  for (int i = 0; i < sample_count; ++i) {
    // q 为单位重力方向；未知量 weight=m|g| 与 bias 均为力单位。
    force_a.block<3, 1>(3 * i, 0) =
        gravity_directions[static_cast<std::size_t>(i)];
    force_a.block<3, 3>(3 * i, 1) = Eigen::Matrix3d::Identity();
    force_b.segment<3>(3 * i) =
        raw_wrenches_tcp[static_cast<std::size_t>(i)].force;
  }

  Eigen::JacobiSVD<Eigen::MatrixXd> force_svd(
      force_a, Eigen::ComputeThinU | Eigen::ComputeThinV);
  double force_condition = 0.0;
  if (!fullRank(force_svd.singularValues(), force_a.rows(),
                &force_condition)) {
    failResult(&result, "静态姿态集合的 force 设计矩阵秩不足");
    return result;
  }
  const Eigen::VectorXd force_solution = force_svd.solve(force_b);
  if (!force_solution.allFinite() || !(force_solution(0) > 0.0)) {
    failResult(&result,
               "标定得到非正或非有限 weight，优先检查 wrench 符号和 frame");
    return result;
  }
  const double weight = force_solution(0);
  result.mass = weight / gravity_norm;
  result.force_bias_tcp = force_solution.segment<3>(1);

  const Eigen::VectorXd force_residual = force_a * force_solution - force_b;
  result.force_rmse = std::sqrt(force_residual.squaredNorm() /
                                static_cast<double>(3 * sample_count));

  Eigen::MatrixXd torque_a(3 * sample_count, 6);
  Eigen::VectorXd torque_b(3 * sample_count);
  for (int i = 0; i < sample_count; ++i) {
    // tau = -skew(q)*(weight*r_com) + torque_bias。
    torque_a.block<3, 3>(3 * i, 0) =
        -lie::skew(gravity_directions[static_cast<std::size_t>(i)]);
    torque_a.block<3, 3>(3 * i, 3) = Eigen::Matrix3d::Identity();
    torque_b.segment<3>(3 * i) =
        raw_wrenches_tcp[static_cast<std::size_t>(i)].torque;
  }

  Eigen::JacobiSVD<Eigen::MatrixXd> torque_svd(
      torque_a, Eigen::ComputeThinU | Eigen::ComputeThinV);
  double torque_condition = 0.0;
  if (!fullRank(torque_svd.singularValues(), torque_a.rows(),
                &torque_condition)) {
    failResult(&result, "静态姿态集合的 torque 设计矩阵秩不足");
    return result;
  }
  const Eigen::VectorXd torque_solution = torque_svd.solve(torque_b);
  if (!torque_solution.allFinite()) {
    failResult(&result, "torque 标定解包含非有限值");
    return result;
  }
  result.center_of_mass_tcp = torque_solution.segment<3>(0) / weight;
  result.torque_bias_tcp = torque_solution.segment<3>(3);

  const Eigen::VectorXd torque_residual = torque_a * torque_solution - torque_b;
  result.torque_rmse = std::sqrt(torque_residual.squaredNorm() /
                                 static_cast<double>(3 * sample_count));
  result.condition_number = std::max(force_condition, torque_condition);

  if (!std::isfinite(result.mass) || !result.center_of_mass_tcp.allFinite() ||
      !result.force_bias_tcp.allFinite() ||
      !result.torque_bias_tcp.allFinite() ||
      !std::isfinite(result.force_rmse) ||
      !std::isfinite(result.torque_rmse) ||
      !std::isfinite(result.condition_number)) {
    failResult(&result, "静态标定结果包含非有限值");
    return result;
  }
  result.valid = true;
  result.detail = "static_calibration_ok";
  return result;
}

void writeFtSensorSamplesCsv(const std::string &csv_path,
                             const std::vector<FtSensorStaticSample> &samples) {
  std::ofstream file(csv_path);
  writeSamplesCsvHeader(file);
  for (std::size_t i = 0; i < samples.size(); ++i) {
    writeSampleCsvRow(file, i, samples[i]);
  }
}

void appendFtSensorSampleCsv(const std::string &csv_path,
                             const FtSensorStaticSample &sample) {
  const std::size_t existing_count = countExistingSamples(csv_path);
  const bool create_header = !csvHasContent(csv_path);
  std::ofstream file(csv_path, std::ios::app);
  if (create_header) {
    writeSamplesCsvHeader(file);
  }
  writeSampleCsvRow(file, existing_count, sample);
}

bool readFtSensorSamplesCsv(const std::string &csv_path,
                            std::vector<FtSensorStaticSample> *samples) {
  samples->clear();
  std::ifstream file(csv_path);
  if (!file.good()) {
    ROS_ERROR_STREAM("无法打开样本文件: " << csv_path);
    return false;
  }

  std::string line;
  bool header_skipped = false;
  while (std::getline(file, line)) {
    if (line.empty()) {
      continue;
    }
    if (!header_skipped) {
      header_skipped = true;
      continue;
    }

    std::vector<double> values;
    if (!parseCsvNumbers(line, &values) || values.size() != 16) {
      ROS_ERROR_STREAM("样本 CSV 行格式错误: " << line);
      return false;
    }

    FtSensorStaticSample sample;
    sample.force_sensor = Eigen::Vector3d(values[1], values[2], values[3]);
    sample.torque_sensor = Eigen::Vector3d(values[4], values[5], values[6]);
    int value_index = 7;
    for (int row = 0; row < 3; ++row) {
      for (int col = 0; col < 3; ++col) {
        sample.rotation_base_tcp(row, col) = values[value_index++];
      }
    }
    samples->push_back(sample);
  }

  return !samples->empty();
}

void writeFtSensorSinglePoseResultYaml(const std::string &output_path,
                                       const Eigen::Vector3d &force_sensor,
                                       const Eigen::Vector3d &torque_sensor) {
  std::ofstream file(output_path);
  file << "# 单姿态 raw wrench 均值只用于通电检查，"
          "不能作为多姿态接触力补偿标定结果。\n";
  file << "single_pose_raw_force_sensor: "
       << formatVector(math_utils::vectorToStd(force_sensor)) << "\n";
  file << "single_pose_raw_torque_sensor: "
       << formatVector(math_utils::vectorToStd(torque_sensor)) << "\n";
}

bool writeFtSensorCalibrationResultYaml(
    const std::string &output_path, const FtSensorCalibrationResult &result,
    std::string *detail) {
  if (result.sensor_id.empty() || result.calibration_version != 1 ||
      result.sample_count == 0 ||
      result.sample_count >
          static_cast<std::size_t>(std::numeric_limits<int>::max()) ||
      !std::isfinite(result.mass) ||
      !result.center_of_mass_tcp.allFinite() ||
      !result.force_bias_tcp.allFinite() ||
      !result.torque_bias_tcp.allFinite() ||
      !std::isfinite(result.force_rmse) ||
      !std::isfinite(result.torque_rmse) ||
      !std::isfinite(result.condition_number) || result.force_rmse < 0.0 ||
      result.torque_rmse < 0.0 || result.condition_number < 0.0) {
    if (detail != nullptr) {
      *detail = "calibration fragment requires complete parser-compatible "
                "finite solver metadata";
    }
    return false;
  }
  std::ofstream file(output_path);
  if (!file.good()) {
    if (detail != nullptr) {
      *detail = "cannot open calibration fragment output: " + output_path;
    }
    return false;
  }
  file << std::setprecision(17);
  file << "sensor_id: " << yamlScalar(result.sensor_id) << "\n";
  file << "calibration_version: " << result.calibration_version << "\n";
  file << "approved: false\n";
  file << "valid: " << (result.valid ? "true" : "false") << "\n";
  if (!result.source.empty()) {
    file << "source: " << yamlScalar(result.source) << "\n";
  }
  file << "mass: " << result.mass << "\n";
  file << "center_of_mass_tcp: "
       << formatVector(math_utils::vectorToStd(result.center_of_mass_tcp))
       << "\n";
  file << "force_bias_tcp: "
       << formatVector(math_utils::vectorToStd(result.force_bias_tcp)) << "\n";
  file << "torque_bias_tcp: "
       << formatVector(math_utils::vectorToStd(result.torque_bias_tcp)) << "\n";
  file << "force_rmse: " << result.force_rmse << "\n";
  file << "torque_rmse: " << result.torque_rmse << "\n";
  file << "condition_number: " << result.condition_number << "\n";
  file << "sample_count: " << result.sample_count << "\n";
  file.flush();
  if (!file.good()) {
    if (detail != nullptr) {
      *detail = "failed while writing calibration fragment: " + output_path;
    }
    return false;
  }
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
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
FtSensorWrenchTcp
compensateFtSensorWrench(const FtSensorCalibrationConfig &config,
                         const FtSensorCalibrationResult &calibration,
                         const Eigen::Matrix3d &rotation_base_tcp,
                         const Eigen::Vector3d &force_sensor,
                         const Eigen::Vector3d &torque_sensor) {
  const FtSensorWrenchTcp raw_wrench_tcp =
      transformFtSensorWrenchToTcp(config, force_sensor, torque_sensor);
  const Eigen::Vector3d gravity_tcp =
      rotation_base_tcp.transpose() * config.gravity_base;
  const Eigen::Vector3d gravity_force_tcp = calibration.mass * gravity_tcp;
  const Eigen::Vector3d gravity_torque_tcp =
      calibration.center_of_mass_tcp.cross(gravity_force_tcp);

  // contact wrench 是真正希望后续力控 benchmark 使用的外部接触力估计。
  FtSensorWrenchTcp contact_wrench;
  contact_wrench.force =
      raw_wrench_tcp.force - calibration.force_bias_tcp - gravity_force_tcp;
  contact_wrench.torque =
      raw_wrench_tcp.torque - calibration.torque_bias_tcp - gravity_torque_tcp;
  return contact_wrench;
}

bool compensateFtSensorWrenchChecked(
    const FtSensorCalibrationConfig &config,
    const FtSensorCalibrationResult &calibration,
    const Eigen::Matrix3d &rotation_base_tcp,
    const Eigen::Vector3d &force_sensor,
    const Eigen::Vector3d &torque_sensor,
    FtSensorWrenchTcp *output) {
  const double gravity_norm = config.gravity_base.norm();
  if (output == nullptr || !validRotation(config.rotation_tcp_sensor) ||
      !config.position_tcp_sensor.allFinite() ||
      !config.gravity_base.allFinite() ||
      !std::isfinite(gravity_norm) || !(gravity_norm > 0.0) ||
      !validRotation(rotation_base_tcp) || !force_sensor.allFinite() ||
      !torque_sensor.allFinite() || !std::isfinite(calibration.mass) ||
      !(calibration.mass > 0.0) ||
      !calibration.center_of_mass_tcp.allFinite() ||
      !calibration.force_bias_tcp.allFinite() ||
      !calibration.torque_bias_tcp.allFinite()) {
    return false;
  }

  const FtSensorWrenchTcp candidate = compensateFtSensorWrench(
      config, calibration, rotation_base_tcp, force_sensor, torque_sensor);
  if (!candidate.force.allFinite() || !candidate.torque.allFinite()) {
    return false;
  }
  *output = candidate;
  return true;
}

} // namespace space_assembly_sensor
