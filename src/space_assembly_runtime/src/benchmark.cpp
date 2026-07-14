#include "space_assembly_runtime/benchmark.h"

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <limits>
#include <stdexcept>
#include <utility>

namespace space_assembly_runtime {
namespace benchmark {
namespace {

using XmlValue = XmlRpc::XmlRpcValue;

constexpr double kPi = 3.14159265358979323846;

bool fail(std::string *detail, const std::string &message) {
  if (detail != nullptr) {
    *detail = message;
  }
  return false;
}

bool hasOnlyKeys(const XmlValue &value,
                 std::initializer_list<const char *> allowed,
                 const std::string &path, std::string *detail) {
  if (value.getType() != XmlValue::TypeStruct) {
    return fail(detail, path + ": expected struct");
  }
  for (auto iterator = value.begin(); iterator != value.end(); ++iterator) {
    const bool known =
        std::any_of(allowed.begin(), allowed.end(),
                    [&](const char *key) { return iterator->first == key; });
    if (!known) {
      return fail(detail, path + "." + iterator->first + ": unknown key");
    }
  }
  return true;
}

bool requireMembers(const XmlValue &value,
                    std::initializer_list<const char *> required,
                    const std::string &path, std::string *detail) {
  for (const char *key : required) {
    if (!value.hasMember(key)) {
      return fail(detail, path + "." + key + ": missing required key");
    }
  }
  return true;
}

bool parseNumber(const XmlValue &value, const std::string &path, double *output,
                 std::string *detail) {
  double candidate = 0.0;
  if (value.getType() == XmlValue::TypeInt) {
    candidate = static_cast<int>(value);
  } else if (value.getType() == XmlValue::TypeDouble) {
    candidate = static_cast<double>(value);
  } else {
    return fail(detail, path + ": expected number");
  }
  if (!std::isfinite(candidate)) {
    return fail(detail, path + ": value must be finite");
  }
  *output = candidate;
  return true;
}

bool parsePositive(const XmlValue &value, const std::string &path,
                   double *output, std::string *detail) {
  if (!parseNumber(value, path, output, detail)) {
    return false;
  }
  if (*output <= 0.0) {
    return fail(detail, path + ": value must be positive");
  }
  return true;
}

bool parseVector3(const XmlValue &value, const std::string &path,
                  Eigen::Vector3d *output, std::string *detail) {
  if (value.getType() != XmlValue::TypeArray || value.size() != 3) {
    return fail(detail, path + ": expected numeric array length 3");
  }
  Eigen::Vector3d candidate;
  for (int index = 0; index < 3; ++index) {
    if (!parseNumber(value[index], path + "[" + std::to_string(index) + "]",
                     &candidate[index], detail)) {
      return false;
    }
  }
  *output = candidate;
  return true;
}

bool parseQuaternion(const XmlValue &value, const std::string &path,
                     Eigen::Quaterniond *output, std::string *detail) {
  if (value.getType() != XmlValue::TypeArray || value.size() != 4) {
    return fail(detail, path + ": expected numeric array length 4");
  }
  Eigen::Vector4d xyzw;
  for (int index = 0; index < 4; ++index) {
    if (!parseNumber(value[index], path + "[" + std::to_string(index) + "]",
                     &xyzw[index], detail)) {
      return false;
    }
  }
  const double norm = xyzw.norm();
  if (!std::isfinite(norm) || norm <= 1.0e-12) {
    return fail(detail, path + ": quaternion norm must be positive");
  }
  *output = Eigen::Quaterniond(xyzw[3], xyzw[0], xyzw[1], xyzw[2]);
  output->normalize();
  return true;
}

bool parseString(const XmlValue &value, const std::string &path,
                 std::string *output, std::string *detail) {
  if (value.getType() != XmlValue::TypeString) {
    return fail(detail, path + ": expected non-empty string");
  }
  const std::string candidate = static_cast<std::string>(value);
  if (candidate.empty()) {
    return fail(detail, path + ": value must be non-empty");
  }
  *output = candidate;
  return true;
}

bool parseBoolean(const XmlValue &value, const std::string &path, bool *output,
                  std::string *detail) {
  if (value.getType() != XmlValue::TypeBoolean) {
    return fail(detail, path + ": expected bool");
  }
  *output = static_cast<bool>(value);
  return true;
}

Eigen::Matrix3d rotationFromRpyDegrees(const Eigen::Vector3d &rpy_deg) {
  const Eigen::Vector3d rpy = rpy_deg * (kPi / 180.0);
  return (Eigen::AngleAxisd(rpy.z(), Eigen::Vector3d::UnitZ()) *
          Eigen::AngleAxisd(rpy.y(), Eigen::Vector3d::UnitY()) *
          Eigen::AngleAxisd(rpy.x(), Eigen::Vector3d::UnitX()))
      .toRotationMatrix();
}

bool validCriteria(const BenchmarkCriteria &criteria) {
  return std::isfinite(criteria.axial_tolerance) &&
         criteria.axial_tolerance > 0.0 &&
         std::isfinite(criteria.stable_duration) &&
         criteria.stable_duration > 0.0 &&
         std::isfinite(criteria.success_force_limit) &&
         criteria.success_force_limit > 0.0 &&
         std::isfinite(criteria.abort_force_limit) &&
         criteria.abort_force_limit > criteria.success_force_limit &&
         std::isfinite(criteria.post_trajectory_timeout) &&
         criteria.post_trajectory_timeout > 0.0;
}

} // namespace

bool parseBenchmarkConfiguration(const XmlRpc::XmlRpcValue &value,
                                 BenchmarkConfiguration *configuration,
                                 std::string *detail) {
  if (configuration == nullptr) {
    return fail(detail, "benchmark output pointer is null");
  }
  if (!hasOnlyKeys(value,
                   {"true_target", "virtual_camera", "nominal_accuracy",
                    "home_check", "trajectory", "success", "runtime",
                    "bias_profiles"},
                   "benchmark", detail) ||
      !requireMembers(value,
                      {"true_target", "virtual_camera", "nominal_accuracy",
                       "home_check", "trajectory", "success", "runtime",
                       "bias_profiles"},
                      "benchmark", detail)) {
    return false;
  }

  BenchmarkConfiguration candidate;
  const XmlValue &true_target = value["true_target"];
  if (!hasOnlyKeys(true_target,
                   {"frame_id", "approved", "position", "orientation_xyzw"},
                   "benchmark.true_target", detail) ||
      !requireMembers(true_target,
                      {"frame_id", "approved", "position", "orientation_xyzw"},
                      "benchmark.true_target", detail)) {
    return false;
  }
  Eigen::Vector3d true_position;
  Eigen::Quaterniond true_orientation;
  if (!parseString(true_target["frame_id"], "benchmark.true_target.frame_id",
                   &candidate.true_target_frame_id, detail) ||
      !parseBoolean(true_target["approved"], "benchmark.true_target.approved",
                    &candidate.true_target_approved, detail) ||
      !parseVector3(true_target["position"], "benchmark.true_target.position",
                    &true_position, detail) ||
      !parseQuaternion(true_target["orientation_xyzw"],
                       "benchmark.true_target.orientation_xyzw",
                       &true_orientation, detail)) {
    return false;
  }
  candidate.transform_base_true_target.setIdentity();
  candidate.transform_base_true_target.block<3, 3>(0, 0) =
      true_orientation.toRotationMatrix();
  candidate.transform_base_true_target.block<3, 1>(0, 3) = true_position;

  const XmlValue &camera = value["virtual_camera"];
  if (!hasOnlyKeys(camera, {"parent_frame_id", "position", "rpy_deg"},
                   "benchmark.virtual_camera", detail) ||
      !requireMembers(camera, {"parent_frame_id", "position", "rpy_deg"},
                      "benchmark.virtual_camera", detail)) {
    return false;
  }
  Eigen::Vector3d camera_position;
  Eigen::Vector3d camera_rpy_deg;
  if (!parseString(camera["parent_frame_id"],
                   "benchmark.virtual_camera.parent_frame_id",
                   &candidate.camera_parent_frame_id, detail) ||
      !parseVector3(camera["position"], "benchmark.virtual_camera.position",
                    &camera_position, detail) ||
      !parseVector3(camera["rpy_deg"], "benchmark.virtual_camera.rpy_deg",
                    &camera_rpy_deg, detail)) {
    return false;
  }
  candidate.transform_tcp_camera.setIdentity();
  candidate.transform_tcp_camera.block<3, 3>(0, 0) =
      rotationFromRpyDegrees(camera_rpy_deg);
  candidate.transform_tcp_camera.block<3, 1>(0, 3) = camera_position;

  const XmlValue &accuracy = value["nominal_accuracy"];
  if (!hasOnlyKeys(accuracy, {"translation_camera_m", "rpy_camera_deg"},
                   "benchmark.nominal_accuracy", detail) ||
      !requireMembers(accuracy, {"translation_camera_m", "rpy_camera_deg"},
                      "benchmark.nominal_accuracy", detail) ||
      !parseVector3(accuracy["translation_camera_m"],
                    "benchmark.nominal_accuracy.translation_camera_m",
                    &candidate.nominal_translation_accuracy, detail) ||
      !parseVector3(accuracy["rpy_camera_deg"],
                    "benchmark.nominal_accuracy.rpy_camera_deg",
                    &candidate.nominal_rpy_accuracy_deg, detail)) {
    return false;
  }

  const XmlValue &home_check = value["home_check"];
  if (!hasOnlyKeys(home_check, {"joint_tolerance"}, "benchmark.home_check",
                   detail) ||
      !requireMembers(home_check, {"joint_tolerance"}, "benchmark.home_check",
                      detail) ||
      !parsePositive(home_check["joint_tolerance"],
                     "benchmark.home_check.joint_tolerance",
                     &candidate.home_joint_tolerance, detail)) {
    return false;
  }

  const XmlValue &trajectory = value["trajectory"];
  if (!hasOnlyKeys(
          trajectory,
          {"approach_distance", "approach_duration", "insertion_duration"},
          "benchmark.trajectory", detail) ||
      !requireMembers(
          trajectory,
          {"approach_distance", "approach_duration", "insertion_duration"},
          "benchmark.trajectory", detail) ||
      !parsePositive(trajectory["approach_distance"],
                     "benchmark.trajectory.approach_distance",
                     &candidate.approach_distance, detail) ||
      !parsePositive(trajectory["approach_duration"],
                     "benchmark.trajectory.approach_duration",
                     &candidate.approach_duration, detail) ||
      !parsePositive(trajectory["insertion_duration"],
                     "benchmark.trajectory.insertion_duration",
                     &candidate.insertion_duration, detail)) {
    return false;
  }

  const XmlValue &success = value["success"];
  if (!hasOnlyKeys(success,
                   {"axial_tolerance", "stable_duration", "success_force_limit",
                    "abort_force_limit", "post_trajectory_timeout"},
                   "benchmark.success", detail) ||
      !requireMembers(success,
                      {"axial_tolerance", "stable_duration",
                       "success_force_limit", "abort_force_limit",
                       "post_trajectory_timeout"},
                      "benchmark.success", detail) ||
      !parsePositive(success["axial_tolerance"],
                     "benchmark.success.axial_tolerance",
                     &candidate.criteria.axial_tolerance, detail) ||
      !parsePositive(success["stable_duration"],
                     "benchmark.success.stable_duration",
                     &candidate.criteria.stable_duration, detail) ||
      !parsePositive(success["success_force_limit"],
                     "benchmark.success.success_force_limit",
                     &candidate.criteria.success_force_limit, detail) ||
      !parsePositive(success["abort_force_limit"],
                     "benchmark.success.abort_force_limit",
                     &candidate.criteria.abort_force_limit, detail) ||
      !parsePositive(success["post_trajectory_timeout"],
                     "benchmark.success.post_trajectory_timeout",
                     &candidate.criteria.post_trajectory_timeout, detail)) {
    return false;
  }
  if (candidate.criteria.success_force_limit >=
      candidate.criteria.abort_force_limit) {
    return fail(detail,
                "benchmark.success: success_force_limit must be smaller than "
                "abort_force_limit");
  }

  const XmlValue &runtime = value["runtime"];
  if (!hasOnlyKeys(runtime,
                   {"wait_timeout", "state_timeout", "wrench_timeout",
                    "controller_status_timeout", "planner_status_timeout",
                    "status_publish_rate", "terminal_publish_duration"},
                   "benchmark.runtime", detail) ||
      !requireMembers(runtime,
                      {"wait_timeout", "state_timeout", "wrench_timeout",
                       "controller_status_timeout", "planner_status_timeout",
                       "status_publish_rate", "terminal_publish_duration"},
                      "benchmark.runtime", detail) ||
      !parsePositive(runtime["wait_timeout"], "benchmark.runtime.wait_timeout",
                     &candidate.wait_timeout, detail) ||
      !parsePositive(runtime["state_timeout"],
                     "benchmark.runtime.state_timeout",
                     &candidate.state_timeout, detail) ||
      !parsePositive(runtime["wrench_timeout"],
                     "benchmark.runtime.wrench_timeout",
                     &candidate.wrench_timeout, detail) ||
      !parsePositive(runtime["controller_status_timeout"],
                     "benchmark.runtime.controller_status_timeout",
                     &candidate.controller_status_timeout, detail) ||
      !parsePositive(runtime["planner_status_timeout"],
                     "benchmark.runtime.planner_status_timeout",
                     &candidate.planner_status_timeout, detail) ||
      !parsePositive(runtime["status_publish_rate"],
                     "benchmark.runtime.status_publish_rate",
                     &candidate.status_publish_rate, detail) ||
      !parsePositive(runtime["terminal_publish_duration"],
                     "benchmark.runtime.terminal_publish_duration",
                     &candidate.terminal_publish_duration, detail)) {
    return false;
  }

  const XmlValue &bias_profiles = value["bias_profiles"];
  if (bias_profiles.getType() != XmlValue::TypeStruct ||
      bias_profiles.size() == 0) {
    return fail(detail, "benchmark.bias_profiles: expected non-empty struct");
  }
  for (auto iterator = bias_profiles.begin(); iterator != bias_profiles.end();
       ++iterator) {
    const std::string id = iterator->first;
    if (id.empty()) {
      return fail(detail, "benchmark.bias_profiles: bias id must be non-empty");
    }
    const XmlValue &entry = iterator->second;
    const std::string path = "benchmark.bias_profiles." + id;
    if (!hasOnlyKeys(entry, {"translation_camera", "rpy_camera_deg"}, path,
                     detail) ||
        !requireMembers(entry, {"translation_camera", "rpy_camera_deg"}, path,
                        detail)) {
      return false;
    }
    BenchmarkBias bias;
    bias.id = id;
    if (!parseVector3(entry["translation_camera"], path + ".translation_camera",
                      &bias.translation_camera, detail) ||
        !parseVector3(entry["rpy_camera_deg"], path + ".rpy_camera_deg",
                      &bias.rpy_camera_deg, detail)) {
      return false;
    }
    if (!candidate.biases.emplace(id, std::move(bias)).second) {
      return fail(detail, path + ": duplicate bias id");
    }
  }

  *configuration = std::move(candidate);
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

bool validateBenchmarkExecutionConfiguration(
    const BenchmarkConfiguration &configuration,
    const space_assembly_common::RobotKinematicsProfile &robot_profile,
    std::string *detail) {
  if (!configuration.true_target_approved) {
    return fail(detail, "benchmark.true_target.approved must be true");
  }
  if (configuration.true_target_frame_id != robot_profile.base_frame_id) {
    return fail(detail,
                "benchmark true target frame must equal robot base frame");
  }
  if (configuration.camera_parent_frame_id != robot_profile.tcp.frame_id) {
    return fail(detail,
                "benchmark virtual camera parent must equal robot TCP frame");
  }
  if (!configuration.transform_base_true_target.allFinite() ||
      !configuration.transform_tcp_camera.allFinite() ||
      !validCriteria(configuration.criteria)) {
    return fail(detail, "benchmark execution configuration is not finite");
  }
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

const BenchmarkBias *findBias(const BenchmarkConfiguration &configuration,
                              const std::string &bias_id) noexcept {
  const auto iterator = configuration.biases.find(bias_id);
  return iterator == configuration.biases.end() ? nullptr : &iterator->second;
}

BenchmarkTargets
computeBenchmarkTargets(const Eigen::Matrix4d &transform_base_camera,
                        const Eigen::Matrix4d &transform_base_true_target,
                        const BenchmarkBias &bias, double approach_distance) {
  const Eigen::Vector3d rpy = bias.rpy_camera_deg * (kPi / 180.0);
  const Eigen::Matrix3d rotation_delta =
      Eigen::AngleAxisd(rpy.z(), Eigen::Vector3d::UnitZ()).toRotationMatrix() *
      Eigen::AngleAxisd(rpy.y(), Eigen::Vector3d::UnitY()).toRotationMatrix() *
      Eigen::AngleAxisd(rpy.x(), Eigen::Vector3d::UnitX()).toRotationMatrix();
  Eigen::Matrix4d transform_camera_bias = Eigen::Matrix4d::Identity();
  transform_camera_bias.block<3, 3>(0, 0) = rotation_delta;
  transform_camera_bias.block<3, 1>(0, 3) = bias.translation_camera;

  BenchmarkTargets output;
  output.transform_camera_true_target =
      transform_base_camera.inverse() * transform_base_true_target;
  output.transform_base_estimated_target = transform_base_camera *
                                           transform_camera_bias *
                                           output.transform_camera_true_target;
  Eigen::Matrix4d transform_estimated_target_approach =
      Eigen::Matrix4d::Identity();
  transform_estimated_target_approach(2, 3) = approach_distance;
  output.transform_base_approach = output.transform_base_estimated_target *
                                   transform_estimated_target_approach;
  output.home_camera_target_distance =
      output.transform_camera_true_target.block<3, 1>(0, 3).norm();
  return output;
}

double computeAxialError(const Eigen::Matrix4d &transform_base_true_target,
                         const Eigen::Matrix4d &transform_base_actual_tcp) {
  return std::abs(
      (transform_base_true_target.inverse() * transform_base_actual_tcp)(2, 3));
}

bool homeJointPositionMatches(const Eigen::Matrix<double, 7, 1> &actual,
                              const Eigen::Matrix<double, 7, 1> &home,
                              double tolerance) {
  return actual.allFinite() && home.allFinite() && std::isfinite(tolerance) &&
         tolerance >= 0.0 && (actual - home).cwiseAbs().maxCoeff() <= tolerance;
}

StableTcpPoseAccumulator::StableTcpPoseAccumulator(std::size_t sample_count,
                                                   double max_joint_speed)
    : sample_count_(sample_count), max_joint_speed_(max_joint_speed) {
  if (sample_count_ == 0 || !std::isfinite(max_joint_speed_) ||
      max_joint_speed_ < 0.0) {
    throw std::invalid_argument(
        "StableTcpPoseAccumulator requires positive count and finite speed");
  }
}

bool StableTcpPoseAccumulator::add(const Eigen::Matrix<double, 7, 1> &dq,
                                   const Eigen::Matrix4d &transform_base_tcp) {
  if (!dq.allFinite() || !transform_base_tcp.allFinite() ||
      dq.cwiseAbs().maxCoeff() > max_joint_speed_) {
    reset();
    return false;
  }
  Eigen::Quaterniond quaternion(transform_base_tcp.block<3, 3>(0, 0));
  if (!std::isfinite(quaternion.norm()) || quaternion.norm() <= 1.0e-12) {
    reset();
    return false;
  }
  quaternion.normalize();
  Eigen::Vector4d coefficients = quaternion.coeffs();
  if (accepted_count_ == 0) {
    quaternion_reference_ = coefficients;
  } else if (coefficients.dot(quaternion_reference_) < 0.0) {
    coefficients *= -1.0;
  }
  position_sum_ += transform_base_tcp.block<3, 1>(0, 3);
  quaternion_sum_ += coefficients;
  ++accepted_count_;
  return true;
}

bool StableTcpPoseAccumulator::ready() const noexcept {
  return accepted_count_ >= sample_count_;
}

Eigen::Matrix4d StableTcpPoseAccumulator::meanTransform() const {
  if (!ready() || quaternion_sum_.norm() <= 1.0e-12) {
    throw std::logic_error("stable TCP pose samples are not ready");
  }
  Eigen::Quaterniond quaternion;
  quaternion.coeffs() = quaternion_sum_.normalized();
  Eigen::Matrix4d output = Eigen::Matrix4d::Identity();
  output.block<3, 3>(0, 0) = quaternion.toRotationMatrix();
  output.block<3, 1>(0, 3) =
      position_sum_ / static_cast<double>(accepted_count_);
  return output;
}

void StableTcpPoseAccumulator::reset() noexcept {
  accepted_count_ = 0;
  position_sum_.setZero();
  quaternion_sum_.setZero();
  quaternion_reference_.setZero();
}

BenchmarkTrialEvaluator::BenchmarkTrialEvaluator(BenchmarkCriteria criteria)
    : criteria_(std::move(criteria)),
      criteria_valid_(validCriteria(criteria_)) {
  reset();
}

void BenchmarkTrialEvaluator::reset() noexcept {
  decision_ = TrialDecision{};
  execution_started_ = false;
  trajectory_end_steady_time_ = 0.0;
  stable_start_time_ = 0.0;
  stable_started_ = false;
}

bool BenchmarkTrialEvaluator::startExecution(
    double trajectory_end_steady_time) noexcept {
  if (!criteria_valid_ || !std::isfinite(trajectory_end_steady_time) ||
      decision_.terminal) {
    return false;
  }
  execution_started_ = true;
  trajectory_end_steady_time_ = trajectory_end_steady_time;
  stable_started_ = false;
  decision_ = TrialDecision{};
  decision_.state = TrialState::kExecuting;
  return true;
}

TrialDecision
BenchmarkTrialEvaluator::update(const TrialObservation &observation) noexcept {
  if (decision_.terminal) {
    return decision_;
  }
  if (!execution_started_) {
    return terminate(TrialState::kFailed, false, "execution_not_started");
  }
  if (!std::isfinite(observation.steady_time) ||
      !std::isfinite(observation.axial_error) ||
      !std::isfinite(observation.force_norm) || observation.axial_error < 0.0 ||
      observation.force_norm < 0.0) {
    return terminate(TrialState::kFailed, false, "invalid_observation");
  }
  if (!observation.state_valid) {
    return terminate(TrialState::kFailed, false, "state_unavailable");
  }
  if (!observation.wrench_valid) {
    return terminate(TrialState::kFailed, false, "wrench_unavailable");
  }
  if (!observation.controller_valid) {
    return terminate(TrialState::kFailed, false, "controller_unavailable");
  }
  if (!observation.planner_valid) {
    return terminate(TrialState::kFailed, false, "planner_unavailable");
  }
  if (observation.controller_fault) {
    return terminate(TrialState::kFailed, false, "controller_fault");
  }
  if (observation.planner_error) {
    return terminate(TrialState::kFailed, false, "planner_error");
  }
  if (observation.force_norm > criteria_.abort_force_limit) {
    return terminate(TrialState::kAborted, false, "force_limit_exceeded");
  }

  if (observation.steady_time < trajectory_end_steady_time_) {
    decision_.state = TrialState::kExecuting;
    decision_.stable_elapsed_time = 0.0;
    stable_started_ = false;
    return decision_;
  }

  const bool stable = observation.axial_error <= criteria_.axial_tolerance &&
                      observation.force_norm <= criteria_.success_force_limit;
  if (stable) {
    if (!stable_started_) {
      stable_started_ = true;
      stable_start_time_ = observation.steady_time;
    }
    decision_.state = TrialState::kStabilizing;
    decision_.stable_elapsed_time =
        std::max(0.0, observation.steady_time - stable_start_time_);
    if (decision_.stable_elapsed_time >= criteria_.stable_duration) {
      return terminate(TrialState::kSuccess, true, "none");
    }
  } else {
    stable_started_ = false;
    decision_.stable_elapsed_time = 0.0;
    decision_.state = TrialState::kExecuting;
  }

  if (observation.steady_time >
      trajectory_end_steady_time_ + criteria_.post_trajectory_timeout) {
    return terminate(TrialState::kFailed, false, "stability_timeout");
  }
  return decision_;
}

TrialDecision
BenchmarkTrialEvaluator::abort(const std::string &failure_reason) {
  if (decision_.terminal) {
    return decision_;
  }
  return terminate(TrialState::kAborted, false,
                   failure_reason.empty() ? "aborted" : failure_reason);
}

TrialDecision
BenchmarkTrialEvaluator::terminate(TrialState state, bool success,
                                   const std::string &failure_reason) noexcept {
  decision_.state = state;
  decision_.terminal = true;
  decision_.success = success;
  decision_.request_cancel = true;
  decision_.failure_reason = failure_reason;
  return decision_;
}

} // namespace benchmark
} // namespace space_assembly_runtime
