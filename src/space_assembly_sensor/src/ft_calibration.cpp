#include "space_assembly_sensor/ft_calibration.h"

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <exception>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <utility>

#include <space_assembly_common/geometry.h>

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
           (rotation.transpose() * rotation - Eigen::Matrix3d::Identity())
                   .norm() < kTolerance &&
           std::abs(rotation.determinant() - 1.0) < kTolerance;
}

bool failResult(FtSensorCalibrationResult *result, const std::string &detail) {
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
            for (std::size_t candidate = 0;
                 candidate < gravity_directions.size(); ++candidate) {
                if (!visited[candidate] && gravityDirectionsShareProximityEdge(
                                               gravity_directions[current],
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
    const bool plain =
        !value.empty() &&
        std::all_of(value.begin(), value.end(), [](char character) {
            const unsigned char byte = static_cast<unsigned char>(character);
            return std::isalnum(byte) || character == '_' || character == '-' ||
                   character == '.';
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

bool failIo(std::string *detail, const std::string &message) {
    if (detail != nullptr) {
        *detail = message;
    }
    return false;
}

bool metadataValueIsSafe(const std::string &value) {
    return !value.empty() && value.find('\n') == std::string::npos &&
           value.find('\r') == std::string::npos;
}

std::string
geometryFingerprint(const FtSensorCalibrationDatasetIdentity &identity) {
    std::ostringstream material;
    material << std::setprecision(17);
    const auto append_matrix = [&](const auto &matrix) {
        for (Eigen::Index row = 0; row < matrix.rows(); ++row) {
            for (Eigen::Index column = 0; column < matrix.cols(); ++column) {
                material << matrix(row, column) << ';';
            }
        }
    };
    append_matrix(identity.rotation_tcp_sensor);
    append_matrix(identity.position_tcp_sensor);
    append_matrix(identity.gravity_base);
    append_matrix(identity.transform_ee_tcp);

    std::uint64_t hash = UINT64_C(14695981039346656037);
    for (const unsigned char byte : material.str()) {
        hash ^= static_cast<std::uint64_t>(byte);
        hash *= UINT64_C(1099511628211);
    }
    std::ostringstream output;
    output << std::hex << std::setfill('0') << std::setw(16) << hash;
    return output.str();
}

bool validateDatasetIdentity(const FtSensorCalibrationDatasetIdentity &identity,
                             std::string *detail) {
    if (!metadataValueIsSafe(identity.sensor_id) ||
        !metadataValueIsSafe(identity.robot_profile_name) ||
        !metadataValueIsSafe(identity.sensor_frame_id) ||
        !metadataValueIsSafe(identity.tcp_frame_id)) {
        return failIo(detail,
                      "calibration identity fields must be non-empty and "
                      "contain no newlines");
    }
    const Eigen::Vector4d expected_bottom_row(0.0, 0.0, 0.0, 1.0);
    if (!validRotation(identity.rotation_tcp_sensor) ||
        !identity.position_tcp_sensor.allFinite() ||
        !identity.gravity_base.allFinite() ||
        !(identity.gravity_base.norm() > 0.0) ||
        !identity.transform_ee_tcp.allFinite() ||
        !validRotation(identity.transform_ee_tcp.block<3, 3>(0, 0)) ||
        !identity.transform_ee_tcp.row(3).transpose().isApprox(
            expected_bottom_row, 1.0e-12)) {
        return failIo(detail,
                      "calibration dataset geometry identity is invalid");
    }
    return true;
}

std::vector<std::string>
datasetMetadata(const FtSensorCalibrationDatasetIdentity &identity) {
    return {
        "# space_assembly_ft_samples_v1",
        "# sensor_id=" + identity.sensor_id,
        "# robot_profile_name=" + identity.robot_profile_name,
        "# sensor_frame_id=" + identity.sensor_frame_id,
        "# tcp_frame_id=" + identity.tcp_frame_id,
        "# geometry_fingerprint=" + geometryFingerprint(identity),
    };
}

template <typename Writer>
bool writeAtomically(const std::string &output_path, Writer writer,
                     std::string *detail) {
    if (output_path.empty()) {
        return failIo(detail, "output path must not be empty");
    }
    const std::string temporary_path = output_path + ".tmp";
    std::ofstream file(temporary_path, std::ios::out | std::ios::trunc);
    if (!file.is_open()) {
        return failIo(detail,
                      "failed to create temporary file: " + temporary_path);
    }
    writer(file);
    file.flush();
    if (!file.good()) {
        file.close();
        std::remove(temporary_path.c_str());
        return failIo(detail,
                      "failed to write temporary file: " + temporary_path);
    }
    file.close();
    if (file.fail()) {
        std::remove(temporary_path.c_str());
        return failIo(detail,
                      "failed to close temporary file: " + temporary_path);
    }
    if (std::rename(temporary_path.c_str(), output_path.c_str()) != 0) {
        const std::string reason = std::strerror(errno);
        std::remove(temporary_path.c_str());
        return failIo(detail,
                      "failed to atomically replace output file: " + reason);
    }
    if (detail != nullptr) {
        detail->clear();
    }
    return true;
}

bool validateStaticSample(const FtSensorStaticSample &sample,
                          std::string *detail) {
    if (!validRotation(sample.rotation_base_tcp) ||
        !sample.force_sensor.allFinite() || !sample.torque_sensor.allFinite()) {
        return failIo(detail, "static calibration sample has invalid rotation "
                              "or non-finite wrench");
    }
    return true;
}

std::string sampleCsvHeader() {
    std::ostringstream stream;
    stream << "index,force_x,force_y,force_z,torque_x,torque_y,torque_z";
    for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 3; ++col) {
            stream << ",R_base_tcp_" << row << col;
        }
    }
    return stream.str();
}

bool parseCsvNumbers(const std::string &line, std::vector<double> *values) {
    values->clear();
    std::stringstream line_stream(line);
    std::string field;
    while (std::getline(line_stream, field, ',')) {
        try {
            std::size_t parsed = 0;
            const double value = std::stod(field, &parsed);
            if (parsed != field.size() || !std::isfinite(value)) {
                return false;
            }
            values->push_back(value);
        } catch (const std::exception &) {
            return false;
        }
    }
    return true;
}

void writeSamplesCsvHeader(std::ostream &stream) {
    stream << sampleCsvHeader() << "\n";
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

} // namespace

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

bool summarizeFtSensorStaticWindow(
    const std::vector<FtSensorStaticWindowObservation> &observations,
    std::size_t expected_count, FtSensorStaticSample *sample,
    FtSensorStaticWindowQuality *quality, std::string *detail) {
    if (sample == nullptr || quality == nullptr) {
        return failIo(detail,
                      "stationary window output pointers must not be null");
    }
    if (expected_count == 0U || observations.size() != expected_count) {
        return failIo(
            detail,
            "stationary window did not collect the expected fresh samples");
    }

    const Eigen::Vector4d expected_bottom_row(0.0, 0.0, 0.0, 1.0);
    const Eigen::Matrix3d reference_rotation =
        observations.front().transform_base_tcp.block<3, 3>(0, 0);
    const Eigen::Vector3d reference_position =
        observations.front().transform_base_tcp.block<3, 1>(0, 3);
    Eigen::Vector3d force_sum = Eigen::Vector3d::Zero();
    Eigen::Vector3d torque_sum = Eigen::Vector3d::Zero();
    Eigen::Vector3d force_square_sum = Eigen::Vector3d::Zero();
    Eigen::Vector3d torque_square_sum = Eigen::Vector3d::Zero();
    Eigen::Vector3d force_min =
        Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity());
    Eigen::Vector3d force_max =
        Eigen::Vector3d::Constant(-std::numeric_limits<double>::infinity());
    Eigen::Vector3d torque_min = force_min;
    Eigen::Vector3d torque_max = force_max;
    Eigen::Vector3d rotation_tangent_sum = Eigen::Vector3d::Zero();
    FtSensorStaticWindowQuality candidate_quality;

    for (const auto &observation : observations) {
        const Eigen::Matrix3d rotation =
            observation.transform_base_tcp.block<3, 3>(0, 0);
        if (!observation.force_sensor.allFinite() ||
            !observation.torque_sensor.allFinite() ||
            !observation.transform_base_tcp.allFinite() ||
            !validRotation(rotation) ||
            !observation.transform_base_tcp.row(3).transpose().isApprox(
                expected_bottom_row, 1.0e-12)) {
            return failIo(
                detail,
                "stationary window has invalid pose or non-finite wrench");
        }

        force_sum += observation.force_sensor;
        torque_sum += observation.torque_sensor;
        force_square_sum +=
            observation.force_sensor.cwiseProduct(observation.force_sensor);
        torque_square_sum +=
            observation.torque_sensor.cwiseProduct(observation.torque_sensor);
        force_min = force_min.cwiseMin(observation.force_sensor);
        force_max = force_max.cwiseMax(observation.force_sensor);
        torque_min = torque_min.cwiseMin(observation.torque_sensor);
        torque_max = torque_max.cwiseMax(observation.torque_sensor);

        const Eigen::Vector3d position =
            observation.transform_base_tcp.block<3, 1>(0, 3);
        candidate_quality.translation_span_m =
            std::max(candidate_quality.translation_span_m,
                     (position - reference_position).norm());
        const Eigen::Vector3d rotation_tangent =
            lie::logRotation(reference_rotation.transpose() * rotation);
        if (!rotation_tangent.allFinite()) {
            return failIo(detail,
                          "stationary window rotation logarithm failed");
        }
        rotation_tangent_sum += rotation_tangent;
        candidate_quality.orientation_span_rad = std::max(
            candidate_quality.orientation_span_rad, rotation_tangent.norm());
    }

    const double count = static_cast<double>(observations.size());
    const Eigen::Vector3d mean_force = force_sum / count;
    const Eigen::Vector3d mean_torque = torque_sum / count;
    const Eigen::Vector3d force_variance =
        (force_square_sum / count - mean_force.cwiseProduct(mean_force))
            .cwiseMax(0.0);
    const Eigen::Vector3d torque_variance =
        (torque_square_sum / count - mean_torque.cwiseProduct(mean_torque))
            .cwiseMax(0.0);
    candidate_quality.force_stddev_max = force_variance.cwiseSqrt().maxCoeff();
    candidate_quality.torque_stddev_max =
        torque_variance.cwiseSqrt().maxCoeff();
    candidate_quality.force_peak_to_peak_max =
        (force_max - force_min).maxCoeff();
    candidate_quality.torque_peak_to_peak_max =
        (torque_max - torque_min).maxCoeff();

    if (candidate_quality.force_stddev_max > kFtStaticMaxForceStddevN ||
        candidate_quality.torque_stddev_max > kFtStaticMaxTorqueStddevNm ||
        candidate_quality.force_peak_to_peak_max >
            kFtStaticMaxForcePeakToPeakN ||
        candidate_quality.torque_peak_to_peak_max >
            kFtStaticMaxTorquePeakToPeakNm ||
        candidate_quality.translation_span_m > kFtStaticMaxTranslationSpanM ||
        candidate_quality.orientation_span_rad >
            kFtStaticMaxOrientationSpanRad) {
        std::ostringstream message;
        message << "stationary window quality gate failed: force_std="
                << candidate_quality.force_stddev_max
                << ", torque_std=" << candidate_quality.torque_stddev_max
                << ", force_p2p=" << candidate_quality.force_peak_to_peak_max
                << ", torque_p2p=" << candidate_quality.torque_peak_to_peak_max
                << ", translation_span=" << candidate_quality.translation_span_m
                << ", orientation_span="
                << candidate_quality.orientation_span_rad;
        return failIo(detail, message.str());
    }

    FtSensorStaticSample candidate_sample;
    candidate_sample.force_sensor = mean_force;
    candidate_sample.torque_sensor = mean_torque;
    candidate_sample.rotation_base_tcp =
        reference_rotation * lie::expRotation(rotation_tangent_sum / count);
    if (!validRotation(candidate_sample.rotation_base_tcp)) {
        return failIo(detail, "stationary window mean orientation is invalid");
    }

    *sample = std::move(candidate_sample);
    *quality = candidate_quality;
    if (detail != nullptr) {
        detail->clear();
    }
    return true;
}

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
        failResult(
            &result,
            "physical sensor_id is missing; configure it in fixed robot.yaml");
        return result;
    }
    if (sample_count < 3) {
        failResult(&result, "at least 3 static poses are required; use 4-6 "
                            "orientations on hardware");
        return result;
    }

    if (!validRotation(config.rotation_tcp_sensor) ||
        !config.position_tcp_sensor.allFinite() ||
        !config.gravity_base.allFinite()) {
        failResult(&result,
                   "FT sensor extrinsics or gravity vector are invalid");
        return result;
    }
    const double gravity_norm = config.gravity_base.norm();
    if (!std::isfinite(gravity_norm) || !(gravity_norm > 0.0)) {
        failResult(&result, "gravity norm must be finite and positive");
        return result;
    }

    std::vector<Eigen::Vector3d> gravity_directions;
    std::vector<FtSensorWrenchTcp> raw_wrenches_tcp;
    gravity_directions.reserve(samples.size());
    raw_wrenches_tcp.reserve(samples.size());
    for (const FtSensorStaticSample &sample : samples) {
        if (!validRotation(sample.rotation_base_tcp) ||
            !sample.force_sensor.allFinite() ||
            !sample.torque_sensor.allFinite()) {
            failResult(&result,
                       "static calibration sample has invalid rotation or "
                       "non-finite wrench");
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
        failResult(&result, "force design matrix is rank deficient");
        return result;
    }
    const Eigen::VectorXd force_solution = force_svd.solve(force_b);
    if (!force_solution.allFinite() || !(force_solution(0) > 0.0)) {
        failResult(&result,
                   "estimated weight is non-positive or non-finite; check "
                   "wrench sign and frame");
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
        failResult(&result, "torque design matrix is rank deficient");
        return result;
    }
    const Eigen::VectorXd torque_solution = torque_svd.solve(torque_b);
    if (!torque_solution.allFinite()) {
        failResult(&result,
                   "torque calibration solution contains non-finite values");
        return result;
    }
    result.center_of_mass_tcp = torque_solution.segment<3>(0) / weight;
    result.torque_bias_tcp = torque_solution.segment<3>(3);

    const Eigen::VectorXd torque_residual =
        torque_a * torque_solution - torque_b;
    result.torque_rmse = std::sqrt(torque_residual.squaredNorm() /
                                   static_cast<double>(3 * sample_count));
    result.condition_number = std::max(force_condition, torque_condition);

    if (!std::isfinite(result.mass) || !result.center_of_mass_tcp.allFinite() ||
        !result.force_bias_tcp.allFinite() ||
        !result.torque_bias_tcp.allFinite() ||
        !std::isfinite(result.force_rmse) ||
        !std::isfinite(result.torque_rmse) ||
        !std::isfinite(result.condition_number)) {
        failResult(&result,
                   "static calibration result contains non-finite values");
        return result;
    }
    result.valid = true;
    result.detail = "static_calibration_ok";
    return result;
}

bool writeFtSensorSamplesCsv(const std::string &csv_path,
                             const FtSensorCalibrationDatasetIdentity &identity,
                             const std::vector<FtSensorStaticSample> &samples,
                             std::string *detail) {
    if (!validateDatasetIdentity(identity, detail)) {
        return false;
    }
    if (samples.empty()) {
        return failIo(detail, "calibration sample set must not be empty");
    }
    for (const auto &sample : samples) {
        if (!validateStaticSample(sample, detail)) {
            return false;
        }
    }
    return writeAtomically(
        csv_path,
        [&](std::ostream &stream) {
            stream << std::setprecision(17);
            for (const auto &line : datasetMetadata(identity)) {
                stream << line << "\n";
            }
            writeSamplesCsvHeader(stream);
            for (std::size_t index = 0; index < samples.size(); ++index) {
                writeSampleCsvRow(stream, index, samples[index]);
            }
        },
        detail);
}

bool appendFtSensorSampleCsv(const std::string &csv_path,
                             const FtSensorCalibrationDatasetIdentity &identity,
                             const FtSensorStaticSample &sample,
                             std::string *detail) {
    if (!validateDatasetIdentity(identity, detail) ||
        !validateStaticSample(sample, detail)) {
        return false;
    }

    std::ifstream probe(csv_path);
    if (!probe.good()) {
        return writeFtSensorSamplesCsv(csv_path, identity, {sample}, detail);
    }
    probe.close();

    std::vector<FtSensorStaticSample> samples;
    if (!readFtSensorSamplesCsv(csv_path, identity, &samples, detail)) {
        return false;
    }
    samples.push_back(sample);
    return writeFtSensorSamplesCsv(csv_path, identity, samples, detail);
}

bool readFtSensorSamplesCsv(
    const std::string &csv_path,
    const FtSensorCalibrationDatasetIdentity &expected_identity,
    std::vector<FtSensorStaticSample> *samples, std::string *detail) {
    if (samples == nullptr) {
        return failIo(detail,
                      "calibration sample output pointer must not be null");
    }
    if (!validateDatasetIdentity(expected_identity, detail)) {
        return false;
    }
    std::ifstream file(csv_path);
    if (!file.is_open()) {
        return failIo(detail, "failed to open sample file: " + csv_path);
    }

    std::string line;
    for (const auto &expected : datasetMetadata(expected_identity)) {
        if (!std::getline(file, line) || line != expected) {
            return failIo(
                detail,
                "sample identity or geometry does not match robot.yaml");
        }
    }
    if (!std::getline(file, line) || line != sampleCsvHeader()) {
        return failIo(detail, "sample CSV header does not match v1 schema");
    }

    std::vector<FtSensorStaticSample> candidate;
    while (std::getline(file, line)) {
        if (line.empty()) {
            continue;
        }

        std::vector<double> values;
        if (!parseCsvNumbers(line, &values) || values.size() != 16) {
            return failIo(detail, "invalid sample CSV row: " + line);
        }
        const double expected_index = static_cast<double>(candidate.size());
        if (values[0] != expected_index) {
            return failIo(
                detail,
                "sample CSV index must increase contiguously from zero");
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
        if (!validateStaticSample(sample, detail)) {
            return false;
        }
        candidate.push_back(sample);
    }

    if (!file.eof()) {
        return failIo(detail, "I/O error while reading sample file");
    }
    if (candidate.empty()) {
        return failIo(detail, "sample file contains no data rows");
    }
    *samples = std::move(candidate);
    if (detail != nullptr) {
        detail->clear();
    }
    return true;
}

bool writeFtSensorSinglePoseResultYaml(const std::string &output_path,
                                       const Eigen::Vector3d &force_sensor,
                                       const Eigen::Vector3d &torque_sensor,
                                       std::string *detail) {
    if (!force_sensor.allFinite() || !torque_sensor.allFinite()) {
        return failIo(detail, "single-pose wrench must be finite");
    }
    return writeAtomically(
        output_path,
        [&](std::ostream &stream) {
            stream
                << "# Single-pose raw wrench mean is for power-on checks only; "
                   "it is not a multi-pose contact wrench calibration.\n";
            stream << "single_pose_raw_force_sensor: "
                   << formatVector(math_utils::vectorToStd(force_sensor))
                   << "\n";
            stream << "single_pose_raw_torque_sensor: "
                   << formatVector(math_utils::vectorToStd(torque_sensor))
                   << "\n";
        },
        detail);
}

bool writeFtSensorCalibrationResultYaml(const std::string &output_path,
                                        const FtSensorCalibrationResult &result,
                                        std::string *detail) {
    if (result.sensor_id.empty() || result.calibration_version != 1 ||
        result.sample_count == 0 ||
        result.sample_count >
            static_cast<std::size_t>(std::numeric_limits<int>::max()) ||
        !std::isfinite(result.mass) || !result.center_of_mass_tcp.allFinite() ||
        !result.force_bias_tcp.allFinite() ||
        !result.torque_bias_tcp.allFinite() ||
        !std::isfinite(result.force_rmse) ||
        !std::isfinite(result.torque_rmse) ||
        !std::isfinite(result.condition_number) || result.force_rmse < 0.0 ||
        result.torque_rmse < 0.0 || result.condition_number < 0.0) {
        if (detail != nullptr) {
            *detail = "calibration output requires complete finite metadata "
                      "compatible with robot.yaml";
        }
        return false;
    }
    return writeAtomically(
        output_path,
        [&](std::ostream &stream) {
            stream << std::setprecision(17);
            stream << "sensor_id: " << yamlScalar(result.sensor_id) << "\n";
            stream << "calibration_version: " << result.calibration_version
                   << "\n";
            stream << "approved: false\n";
            stream << "valid: " << (result.valid ? "true" : "false") << "\n";
            if (!result.source.empty()) {
                stream << "source: " << yamlScalar(result.source) << "\n";
            }
            stream << "mass: " << result.mass << "\n";
            stream << "center_of_mass_tcp: "
                   << formatVector(
                          math_utils::vectorToStd(result.center_of_mass_tcp))
                   << "\n";
            stream << "force_bias_tcp: "
                   << formatVector(
                          math_utils::vectorToStd(result.force_bias_tcp))
                   << "\n";
            stream << "torque_bias_tcp: "
                   << formatVector(
                          math_utils::vectorToStd(result.torque_bias_tcp))
                   << "\n";
            stream << "force_rmse: " << result.force_rmse << "\n";
            stream << "torque_rmse: " << result.torque_rmse << "\n";
            stream << "condition_number: " << result.condition_number << "\n";
            stream << "sample_count: " << result.sample_count << "\n";
        },
        detail);
}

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

    // 接触力估计仅供监测、接触判定与实验记录使用，不直接进入控制力矩通道。
    FtSensorWrenchTcp contact_wrench;
    contact_wrench.force =
        raw_wrench_tcp.force - calibration.force_bias_tcp - gravity_force_tcp;
    contact_wrench.torque = raw_wrench_tcp.torque -
                            calibration.torque_bias_tcp - gravity_torque_tcp;
    return contact_wrench;
}

bool compensateFtSensorWrenchChecked(
    const FtSensorCalibrationConfig &config,
    const FtSensorCalibrationResult &calibration,
    const Eigen::Matrix3d &rotation_base_tcp,
    const Eigen::Vector3d &force_sensor, const Eigen::Vector3d &torque_sensor,
    FtSensorWrenchTcp *output) {
    const double gravity_norm = config.gravity_base.norm();
    if (output == nullptr || !validRotation(config.rotation_tcp_sensor) ||
        !config.position_tcp_sensor.allFinite() ||
        !config.gravity_base.allFinite() || !std::isfinite(gravity_norm) ||
        !(gravity_norm > 0.0) || !validRotation(rotation_base_tcp) ||
        !force_sensor.allFinite() || !torque_sensor.allFinite() ||
        !std::isfinite(calibration.mass) || !(calibration.mass > 0.0) ||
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
