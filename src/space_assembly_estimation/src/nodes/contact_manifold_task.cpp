#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <future>
#include <iomanip>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <franka_msgs/FrankaState.h>
#include <ros/ros.h>
#include <space_assembly_common/geometry.h>
#include <space_assembly_common/robot_config.h>
#include <space_assembly_common/ros_utils.h>
#include <space_assembly_msgs/ContactManifoldReference.h>
#include <space_assembly_msgs/ContactState.h>
#include <space_assembly_msgs/FtWrenchStamped.h>
#include <space_assembly_msgs/TrajectoryCommand.h>
#include <std_msgs/String.h>

#include <space_assembly_runtime/contact_manifold.h>
#include <space_assembly_runtime/trajectory.h>

#include "space_assembly_estimation/contact_manifold.h"
#include "space_assembly_estimation/registration.h"
#include "space_assembly_estimation/wrench_reference.h"

namespace {

namespace lie = space_assembly_common::lie_group;
namespace tcp_frame = space_assembly_common::tcp_frame;
namespace transformations = space_assembly_common::transformations;
namespace runtime_manifold = space_assembly_runtime::contact_manifold;
namespace estimation = space_assembly_estimation;

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegreesToRadians = kPi / 180.0;
constexpr double kMaxWrenchUpdateInterval = 0.1;
constexpr double kMaxFreshStateAge = 0.1;

enum class ExperimentVariant {
  kCompliance,
  kSymmetricCmr,
  kNrCmr,
  kWgraOnly,
  kNrCmrWgc
};
enum class PostRegistrationPolicy { kDirectInsert, kWrenchGuided };
enum class RegistrationBackend { kSymmetricCmr, kLocalNormal };

ExperimentVariant parseExperimentVariant(const std::string &name) {
  if (name == "benchmark") {
    return ExperimentVariant::kCompliance;
  }
  if (name == "symmetric_cmr") {
    throw std::runtime_error("Symmetric CMR is an offline replay baseline; use nr_cmr observations");
  }
  if (name == "nr_cmr") {
    return ExperimentVariant::kNrCmr;
  }
  if (name == "wgra_only") {
    return ExperimentVariant::kWgraOnly;
  }
  if (name == "nr_cmr_wgc") {
    return ExperimentVariant::kNrCmrWgc;
  }
  throw std::runtime_error(
      "experiment_variant must be benchmark, nr_cmr, wgra_only, or "
      "nr_cmr_wgc");
}

std::string experimentVariantName(ExperimentVariant variant) {
  switch (variant) {
  case ExperimentVariant::kCompliance:
    return "benchmark";
  case ExperimentVariant::kSymmetricCmr:
    return "symmetric_cmr";
  case ExperimentVariant::kNrCmr:
    return "nr_cmr";
  case ExperimentVariant::kWgraOnly:
    return "wgra_only";
  case ExperimentVariant::kNrCmrWgc:
    return "nr_cmr_wgc";
  }
  throw std::runtime_error("unknown contact manifold experiment variant");
}

RegistrationBackend registrationBackendFor(ExperimentVariant variant) {
  if (variant == ExperimentVariant::kSymmetricCmr) {
    return RegistrationBackend::kSymmetricCmr;
  }
  return RegistrationBackend::kLocalNormal;
}

constexpr PostRegistrationPolicy
postRegistrationPolicyFor(ExperimentVariant variant) {
  return (variant == ExperimentVariant::kWgraOnly ||
          variant == ExperimentVariant::kNrCmrWgc)
             ? PostRegistrationPolicy::kWrenchGuided
             : PostRegistrationPolicy::kDirectInsert;
}

constexpr bool appliesRegistrationCorrection(ExperimentVariant variant) {
  return variant != ExperimentVariant::kWgraOnly &&
         variant != ExperimentVariant::kCompliance;
}

constexpr bool bypassesExplorationAndRegistration(ExperimentVariant variant) {
  return variant == ExperimentVariant::kWgraOnly ||
         variant == ExperimentVariant::kCompliance;
}

static_assert(
    appliesRegistrationCorrection(ExperimentVariant::kNrCmrWgc),
    "the complete method must apply the RN-CMR correction before WGRA");
static_assert(!appliesRegistrationCorrection(ExperimentVariant::kWgraOnly),
              "the WGRA-only ablation must not apply pose registration");
static_assert(postRegistrationPolicyFor(ExperimentVariant::kNrCmrWgc) ==
                  PostRegistrationPolicy::kWrenchGuided,
              "the complete method must retain wrench guidance");
static_assert(postRegistrationPolicyFor(ExperimentVariant::kWgraOnly) ==
                  PostRegistrationPolicy::kWrenchGuided,
              "the WGRA-only ablation must retain wrench guidance");
static_assert(bypassesExplorationAndRegistration(ExperimentVariant::kCompliance) &&
                  !appliesRegistrationCorrection(ExperimentVariant::kCompliance) &&
                  postRegistrationPolicyFor(ExperimentVariant::kCompliance) == PostRegistrationPolicy::kDirectInsert,
              "Compliance must directly capture with only the shared axial policy");

std::string postRegistrationPolicyName(PostRegistrationPolicy policy) {
  return policy == PostRegistrationPolicy::kWrenchGuided ? "wrench_guided"
                                                         : "direct_insert";
}

bool usesWrenchGuidance(PostRegistrationPolicy policy) {
  return policy == PostRegistrationPolicy::kWrenchGuided;
}

std::string registrationBackendName(RegistrationBackend backend) {
  switch (backend) {
  case RegistrationBackend::kSymmetricCmr:
    return "symmetric_cmr_single_start";
  case RegistrationBackend::kLocalNormal:
    return "local_normal";
  }
  throw std::runtime_error("unknown registration backend");
}

std::string registrationBackendLabel(ExperimentVariant variant,
                                     RegistrationBackend backend) {
  return bypassesExplorationAndRegistration(variant)
             ? "none"
             : registrationBackendName(backend);
}

bool isLocalNormalBackend(RegistrationBackend backend) {
  return backend == RegistrationBackend::kLocalNormal;
}

struct TaskConfig {
  ExperimentVariant experiment_variant = ExperimentVariant::kNrCmrWgc;
  PostRegistrationPolicy post_registration_policy =
      PostRegistrationPolicy::kWrenchGuided;
  RegistrationBackend registration_backend = RegistrationBackend::kLocalNormal;
  std::string manifold_path;
  std::string approach_profile = "contact_manifold_preapproach";
  std::string exploration_profile = "online_contact_probe";
  std::string contact_probe_profile = "online_contact_capture";
  double contact_probe_timeout = 20.0;
  bool exploration_starts_from_current_pose = false;
  double observation_duration = 20.0;
  double post_observation_wait_duration = 7.0;
  double trajectory_start_delay = 0.1;
  bool initial_approach_adaptive = false;
  double initial_approach_duration = 30.0;
  double initial_approach_min_duration = 5.0;
  double initial_approach_max_duration = 35.0;
  double initial_approach_max_translation_speed = 0.03;
  double initial_approach_max_rotation_speed = 0.30;
  double approach_position_tolerance = 0.002;
  double approach_rotation_tolerance = 0.5 * kDegreesToRadians;
  double approach_settle_duration = 0.25;
  double approach_timeout_margin = 10.0;
  double preapproach_z = 0.10;
  double transfer_min_duration = 2.0;
  double transfer_max_duration = 20.0;
  double transfer_max_translation_speed = 0.03;
  double transfer_max_rotation_speed = 0.30;
  double approach_duration = 5.0;
  double contact_establish_duration = 2.0;
  double exploration_duration = 20.0;
  double min_observation_force_norm = 1.0;
  double max_observation_force_norm = 3.0;
  std::size_t minimum_registration_observations = 100U;
  double dedup_translation = 0.0001;
  double dedup_rotation = 0.02 * kDegreesToRadians;
  double minimum_translation_coverage = 0.005;
  double minimum_rotation_coverage = 2.0 * kDegreesToRadians;
  std::size_t symmetric_registration_iterations = 100U;
  estimation::LocalNormalRegistrationOptions local_normal_registration;
  estimation::CorrectionOptions correction;
  double insertion_z = -0.03;
  estimation::WrenchReferenceConfig wrench_reference;
  double target_force_z_attachment = -2.0;
  double final_contact_capture_force_z = 0.8;
  double final_contact_capture_debounce = 0.05;
  double final_contact_abort_force_norm = 5.0;
  double direct_insertion_duration = 5.0;
};

TaskConfig loadTaskConfig(const ros::NodeHandle &private_node,
                          const ros::NodeHandle &experiment_root) {
  const ros::NodeHandle node(experiment_root, "online_contact_manifold");
  const ros::NodeHandle common_node(node, "common");
  const ros::NodeHandle final_contact_node(node, "final_contact");
  const ros::NodeHandle wrench_guided_node(node, "wrench_guided");
  const ros::NodeHandle registration_backends_node(node,
                                                   "registration_backends");
  const ros::NodeHandle symmetric_registration_node(registration_backends_node,
                                                    "symmetric_cmr");
  const ros::NodeHandle local_normal_node(registration_backends_node,
                                          "local_normal");
  TaskConfig config;
  std::string experiment_variant_name;
  if (!private_node.getParam("experiment_variant", experiment_variant_name)) {
    throw std::runtime_error("private parameter experiment_variant is missing");
  }
  config.experiment_variant = parseExperimentVariant(experiment_variant_name);
  config.registration_backend =
      registrationBackendFor(config.experiment_variant);
  config.post_registration_policy =
      postRegistrationPolicyFor(config.experiment_variant);
  if (!private_node.getParam("manifold_path", config.manifold_path) &&
      !common_node.getParam("manifold_path", config.manifold_path)) {
    throw std::runtime_error(
        "online_contact_manifold/common/manifold_path is missing");
  }

  common_node.param<std::string>("approach_profile", config.approach_profile,
                                 config.approach_profile);
  common_node.param<std::string>("exploration_profile",
                                 config.exploration_profile,
                                 config.exploration_profile);
  common_node.param<std::string>("contact_probe_profile",
                                 config.contact_probe_profile,
                                 config.contact_probe_profile);
  common_node.param("contact_probe_timeout", config.contact_probe_timeout,
                    config.contact_probe_timeout);
  common_node.param("approach_position_tolerance",
                    config.approach_position_tolerance,
                    config.approach_position_tolerance);
  double approach_rotation_tolerance_degrees =
      config.approach_rotation_tolerance / kDegreesToRadians;
  common_node.param("approach_rotation_tolerance_deg",
                    approach_rotation_tolerance_degrees,
                    approach_rotation_tolerance_degrees);
  common_node.param("approach_settle_duration",
                    config.approach_settle_duration,
                    config.approach_settle_duration);
  common_node.param("approach_timeout_margin", config.approach_timeout_margin,
                    config.approach_timeout_margin);
  common_node.param("observation_duration", config.observation_duration,
                    config.observation_duration);
  common_node.param("post_observation_wait_duration",
                    config.post_observation_wait_duration,
                    config.post_observation_wait_duration);
  common_node.param("insertion_duration", config.direct_insertion_duration,
                    config.direct_insertion_duration);
  config.wrench_reference.motion_duration = config.direct_insertion_duration;
  common_node.param("capture_execution_duration",
                    config.wrench_reference.capture_duration,
                    config.wrench_reference.capture_duration);
  const ros::NodeHandle planner_node(experiment_root, "trajectory/planner");
  planner_node.param("trajectory_start_delay", config.trajectory_start_delay,
                     config.trajectory_start_delay);
  const ros::NodeHandle spiral_node(experiment_root,
                                    "trajectory/profiles/" +
                                        config.exploration_profile + "/spiral");
  spiral_node.param("start_from_current_pose",
                    config.exploration_starts_from_current_pose,
                    config.exploration_starts_from_current_pose);
  spiral_node.param("preapproach_z", config.preapproach_z,
                    config.preapproach_z);
  spiral_node.param("transfer_min_duration", config.transfer_min_duration,
                    config.transfer_min_duration);
  spiral_node.param("transfer_max_duration", config.transfer_max_duration,
                    config.transfer_max_duration);
  spiral_node.param("transfer_max_translation_speed",
                    config.transfer_max_translation_speed,
                    config.transfer_max_translation_speed);
  spiral_node.param("transfer_max_rotation_speed",
                    config.transfer_max_rotation_speed,
                    config.transfer_max_rotation_speed);
  spiral_node.param("approach_duration", config.approach_duration,
                    config.approach_duration);
  spiral_node.param("contact_establish_duration",
                    config.contact_establish_duration,
                    config.contact_establish_duration);
  spiral_node.param("exploration_duration", config.exploration_duration,
                    config.exploration_duration);
  const ros::NodeHandle approach_profile_node(
      experiment_root, "trajectory/profiles/" + config.approach_profile);
  std::string approach_mode;
  std::string preapproach_frame;
  bool preapproach_only = false;
  double initial_preapproach_distance = 0.0;
  const bool has_fixed_approach_duration = approach_profile_node.getParam(
      "approach_duration", config.initial_approach_duration);
  const bool has_approach_min_duration = approach_profile_node.getParam(
      "approach_min_duration", config.initial_approach_min_duration);
  const bool has_approach_max_duration = approach_profile_node.getParam(
      "approach_max_duration", config.initial_approach_max_duration);
  const bool has_approach_max_translation_speed =
      approach_profile_node.getParam(
          "approach_max_translation_speed",
          config.initial_approach_max_translation_speed);
  const bool has_approach_max_rotation_speed = approach_profile_node.getParam(
      "approach_max_rotation_speed",
      config.initial_approach_max_rotation_speed);
  const bool has_any_adaptive_approach_parameter =
      has_approach_min_duration || has_approach_max_duration ||
      has_approach_max_translation_speed || has_approach_max_rotation_speed;
  const bool has_adaptive_approach_timing =
      has_approach_min_duration && has_approach_max_duration &&
      has_approach_max_translation_speed && has_approach_max_rotation_speed;
  if (!approach_profile_node.getParam("mode", approach_mode) ||
      !approach_profile_node.getParam("preapproach_only", preapproach_only) ||
      !approach_profile_node.getParam("preapproach_frame",
                                     preapproach_frame) ||
      !approach_profile_node.getParam("preapproach_distance",
                                     initial_preapproach_distance) ||
      (has_any_adaptive_approach_parameter && !has_adaptive_approach_timing) ||
      (has_fixed_approach_duration == has_adaptive_approach_timing) ||
      approach_mode != "benchmark" || !preapproach_only ||
      preapproach_frame != "female_z" ||
      std::abs(initial_preapproach_distance - config.preapproach_z) > 1.0e-9) {
    throw std::runtime_error(
        "online approach profile must be a female_z benchmark "
        "preapproach_only profile matching online_contact_probe.preapproach_z "
        "and containing exactly one complete approach timing mode");
  }
  config.initial_approach_adaptive = has_adaptive_approach_timing;
  const ros::NodeHandle offline_node(experiment_root,
                                     "offline_contact_manifold");
  offline_node.param("min_sample_force_norm", config.min_observation_force_norm,
                     config.min_observation_force_norm);
  offline_node.param("max_sample_force_norm", config.max_observation_force_norm,
                     config.max_observation_force_norm);
  int minimum_registration_observations =
      static_cast<int>(config.minimum_registration_observations);
  local_normal_node.param("minimum_registration_observations",
                          minimum_registration_observations,
                          minimum_registration_observations);
  local_normal_node.param("dedup_translation", config.dedup_translation,
                          config.dedup_translation);
  double dedup_rotation_degrees = config.dedup_rotation / kDegreesToRadians;
  local_normal_node.param("dedup_rotation_deg", dedup_rotation_degrees,
                          dedup_rotation_degrees);
  int symmetric_registration_iterations =
      static_cast<int>(config.symmetric_registration_iterations);
  symmetric_registration_node.param("iterations",
                                    symmetric_registration_iterations,
                                    symmetric_registration_iterations);
  int knn_neighbors =
      static_cast<int>(config.local_normal_registration.knn_neighbors);
  int local_normal_iterations =
      static_cast<int>(config.local_normal_registration.iterations);
  int min_quality_observations = static_cast<int>(
      config.local_normal_registration.min_quality_observations);
  int max_lm_trials =
      static_cast<int>(config.local_normal_registration.max_lm_trials);
  local_normal_node.param("knn_neighbors", knn_neighbors, knn_neighbors);
  local_normal_node.param("trim_fraction",
                          config.local_normal_registration.trim_fraction,
                          config.local_normal_registration.trim_fraction);
  local_normal_node.param("huber_delta",
                          config.local_normal_registration.huber_delta,
                          config.local_normal_registration.huber_delta);
  local_normal_node.param("damping", config.local_normal_registration.damping,
                          config.local_normal_registration.damping);
  local_normal_node.param("iterations", local_normal_iterations,
                          local_normal_iterations);
  local_normal_node.param("translation_fd_step_m",
                          config.local_normal_registration.translation_fd_step,
                          config.local_normal_registration.translation_fd_step);
  local_normal_node.param("rotation_fd_step_rad",
                          config.local_normal_registration.rotation_fd_step,
                          config.local_normal_registration.rotation_fd_step);
  local_normal_node.param(
      "max_translation_step_m",
      config.local_normal_registration.max_translation_step,
      config.local_normal_registration.max_translation_step);
  double max_rotation_step_degrees =
      config.local_normal_registration.max_rotation_step / kDegreesToRadians;
  local_normal_node.param("max_rotation_step_deg", max_rotation_step_degrees,
                          max_rotation_step_degrees);
  local_normal_node.param(
      "translation_parameter_scale_m",
      config.local_normal_registration.translation_parameter_scale,
      config.local_normal_registration.translation_parameter_scale);
  double rotation_parameter_scale_degrees =
      config.local_normal_registration.rotation_parameter_scale /
      kDegreesToRadians;
  local_normal_node.param("rotation_parameter_scale_deg",
                          rotation_parameter_scale_degrees,
                          rotation_parameter_scale_degrees);
  local_normal_node.param(
      "max_eigenvalue_ratio",
      config.local_normal_registration.max_eigenvalue_ratio,
      config.local_normal_registration.max_eigenvalue_ratio);
  local_normal_node.param("max_knn_distance",
                          config.local_normal_registration.max_knn_distance,
                          config.local_normal_registration.max_knn_distance);
  local_normal_node.param("min_quality_observations", min_quality_observations,
                          min_quality_observations);
  local_normal_node.param("max_lm_trials", max_lm_trials, max_lm_trials);
  local_normal_node.param(
      "damping_increase_factor",
      config.local_normal_registration.damping_increase_factor,
      config.local_normal_registration.damping_increase_factor);
  local_normal_node.param(
      "damping_decrease_factor",
      config.local_normal_registration.damping_decrease_factor,
      config.local_normal_registration.damping_decrease_factor);
  local_normal_node.param("svd_relative_cutoff",
                          config.local_normal_registration.svd_relative_cutoff,
                          config.local_normal_registration.svd_relative_cutoff);
  local_normal_node.param(
      "relative_loss_tolerance",
      config.local_normal_registration.relative_loss_tolerance,
      config.local_normal_registration.relative_loss_tolerance);
  local_normal_node.param(
      "translation_tolerance_m",
      config.local_normal_registration.translation_tolerance,
      config.local_normal_registration.translation_tolerance);
  double rotation_tolerance_degrees =
      config.local_normal_registration.rotation_tolerance / kDegreesToRadians;
  local_normal_node.param("rotation_tolerance_deg", rotation_tolerance_degrees,
                          rotation_tolerance_degrees);
  common_node.param("minimum_translation_coverage",
                    config.minimum_translation_coverage,
                    config.minimum_translation_coverage);
  double minimum_rotation_coverage_degrees =
      config.minimum_rotation_coverage / kDegreesToRadians;
  common_node.param("minimum_rotation_coverage_deg",
                    minimum_rotation_coverage_degrees,
                    minimum_rotation_coverage_degrees);
  common_node.param("correction_alpha", config.correction.alpha,
                    config.correction.alpha);
  common_node.param("max_translation_correction",
                    config.correction.max_translation,
                    config.correction.max_translation);
  double max_rotation_degrees =
      config.correction.max_rotation / kDegreesToRadians;
  common_node.param("max_rotation_correction_deg", max_rotation_degrees,
                    max_rotation_degrees);
  common_node.param("insertion_z", config.insertion_z, config.insertion_z);
  final_contact_node.param("target_force_z_attachment",
                           config.target_force_z_attachment,
                           config.target_force_z_attachment);
  final_contact_node.param("capture_force_z",
                           config.final_contact_capture_force_z,
                           config.final_contact_capture_force_z);
  final_contact_node.param("capture_debounce_duration",
                           config.final_contact_capture_debounce,
                           config.final_contact_capture_debounce);
  final_contact_node.param(
      "target_ramp_duration",
      config.wrench_reference.axial_force_activation_duration,
      config.wrench_reference.axial_force_activation_duration);
  final_contact_node.param("force_hold_duration",
                           config.wrench_reference.axial_force_hold_duration,
                           config.wrench_reference.axial_force_hold_duration);
  final_contact_node.param("axial_force_velocity_gain",
                           config.wrench_reference.axial_force_velocity_gain,
                           config.wrench_reference.axial_force_velocity_gain);
  final_contact_node.param("force_deadzone",
                           config.wrench_reference.axial_force_deadzone,
                           config.wrench_reference.axial_force_deadzone);
  final_contact_node.param("force_error_limit",
                           config.wrench_reference.axial_force_limit,
                           config.wrench_reference.axial_force_limit);
  final_contact_node.param("max_axial_speed",
                           config.wrench_reference.max_axial_speed,
                           config.wrench_reference.max_axial_speed);
  final_contact_node.param("max_axial_offset",
                           config.wrench_reference.max_axial_offset,
                           config.wrench_reference.max_axial_offset);
  final_contact_node.param("abort_force_norm",
                           config.final_contact_abort_force_norm,
                           config.final_contact_abort_force_norm);
  if (usesWrenchGuidance(config.post_registration_policy)) {
    std::vector<double> force_velocity_gain{
        config.wrench_reference.force_velocity_gain.x(),
        config.wrench_reference.force_velocity_gain.y()};
    std::vector<double> moment_velocity_gain{
        config.wrench_reference.moment_velocity_gain.x(),
        config.wrench_reference.moment_velocity_gain.y(),
        config.wrench_reference.moment_velocity_gain.z()};
    std::vector<double> wrench_deadzone(
        config.wrench_reference.wrench_deadzone.data(),
        config.wrench_reference.wrench_deadzone.data() + lie::kTaskDof);
    std::vector<double> wrench_limit(
        config.wrench_reference.wrench_limit.data(),
        config.wrench_reference.wrench_limit.data() + lie::kTaskDof);
    std::vector<double> max_lateral_speed{
        config.wrench_reference.max_lateral_speed.x(),
        config.wrench_reference.max_lateral_speed.y()};
    std::vector<double> max_angular_speed{
        config.wrench_reference.max_angular_speed.x(),
        config.wrench_reference.max_angular_speed.y(),
        config.wrench_reference.max_angular_speed.z()};
    std::vector<double> max_lateral_offset{
        config.wrench_reference.max_lateral_offset.x(),
        config.wrench_reference.max_lateral_offset.y()};
    std::vector<double> max_angular_offset_degrees{
        config.wrench_reference.max_angular_offset.x() / kDegreesToRadians,
        config.wrench_reference.max_angular_offset.y() / kDegreesToRadians,
        config.wrench_reference.max_angular_offset.z() / kDegreesToRadians};
    if (!space_assembly_common::ros_params::readVectorParam(
            wrench_guided_node, "force_velocity_gain", force_velocity_gain,
            &force_velocity_gain) ||
        !space_assembly_common::ros_params::readVectorParam(
            wrench_guided_node, "moment_velocity_gain", moment_velocity_gain,
            &moment_velocity_gain) ||
        !space_assembly_common::ros_params::readVectorParam(
            wrench_guided_node, "wrench_deadzone", wrench_deadzone,
            &wrench_deadzone) ||
        !space_assembly_common::ros_params::readVectorParam(
            wrench_guided_node, "wrench_limit", wrench_limit, &wrench_limit) ||
        !space_assembly_common::ros_params::readVectorParam(
            wrench_guided_node, "max_lateral_speed", max_lateral_speed,
            &max_lateral_speed) ||
        !space_assembly_common::ros_params::readVectorParam(
            wrench_guided_node, "max_angular_speed", max_angular_speed,
            &max_angular_speed) ||
        !space_assembly_common::ros_params::readVectorParam(
            wrench_guided_node, "max_lateral_offset", max_lateral_offset,
            &max_lateral_offset) ||
        !space_assembly_common::ros_params::readVectorParam(
            wrench_guided_node, "max_angular_offset_deg",
            max_angular_offset_degrees, &max_angular_offset_degrees)) {
      throw std::runtime_error(
          "online wrench reference vector size is invalid");
    }
    config.wrench_reference.force_velocity_gain =
        Eigen::Map<const Eigen::Vector2d>(force_velocity_gain.data());
    config.wrench_reference.moment_velocity_gain =
        Eigen::Map<const Eigen::Vector3d>(moment_velocity_gain.data());
    config.wrench_reference.wrench_deadzone =
        Eigen::Map<const lie::Vector6d>(wrench_deadzone.data());
    config.wrench_reference.wrench_limit =
        Eigen::Map<const lie::Vector6d>(wrench_limit.data());
    config.wrench_reference.max_lateral_speed =
        Eigen::Map<const Eigen::Vector2d>(max_lateral_speed.data());
    config.wrench_reference.max_angular_speed =
        Eigen::Map<const Eigen::Vector3d>(max_angular_speed.data());
    config.wrench_reference.max_lateral_offset =
        Eigen::Map<const Eigen::Vector2d>(max_lateral_offset.data());
    config.wrench_reference.max_angular_offset =
        kDegreesToRadians *
        Eigen::Map<const Eigen::Vector3d>(max_angular_offset_degrees.data());
    wrench_guided_node.param("force_sign", config.wrench_reference.force_sign,
                             config.wrench_reference.force_sign);
    wrench_guided_node.param("moment_sign", config.wrench_reference.moment_sign,
                             config.wrench_reference.moment_sign);
  }

  if (symmetric_registration_iterations <= 0 ||
      minimum_registration_observations <= 0 || knn_neighbors <= 0 ||
      local_normal_iterations <= 0 || min_quality_observations <= 0 ||
      max_lm_trials <= 0) {
    throw std::runtime_error("online contact manifold counts must be positive");
  }
  config.symmetric_registration_iterations =
      static_cast<std::size_t>(symmetric_registration_iterations);
  config.minimum_registration_observations =
      static_cast<std::size_t>(minimum_registration_observations);
  config.local_normal_registration.knn_neighbors =
      static_cast<std::size_t>(knn_neighbors);
  config.local_normal_registration.iterations =
      static_cast<std::size_t>(local_normal_iterations);
  config.local_normal_registration.min_quality_observations =
      static_cast<std::size_t>(min_quality_observations);
  config.local_normal_registration.max_lm_trials =
      static_cast<std::size_t>(max_lm_trials);
  config.dedup_rotation = dedup_rotation_degrees * kDegreesToRadians;
  config.local_normal_registration.max_rotation_step =
      max_rotation_step_degrees * kDegreesToRadians;
  config.local_normal_registration.rotation_parameter_scale =
      rotation_parameter_scale_degrees * kDegreesToRadians;
  config.local_normal_registration.rotation_tolerance =
      rotation_tolerance_degrees * kDegreesToRadians;
  config.minimum_rotation_coverage =
      minimum_rotation_coverage_degrees * kDegreesToRadians;
  config.correction.max_rotation = max_rotation_degrees * kDegreesToRadians;
  config.approach_rotation_tolerance =
      approach_rotation_tolerance_degrees * kDegreesToRadians;

  if (config.manifold_path.empty() || config.approach_profile.empty() ||
      config.exploration_profile.empty() ||
      config.contact_probe_profile.empty() ||
      !std::isfinite(config.contact_probe_timeout) ||
      config.contact_probe_timeout <= 0.0 ||
      config.trajectory_start_delay < 0.0 || config.preapproach_z <= 0.0 ||
      (!config.initial_approach_adaptive &&
       (!std::isfinite(config.initial_approach_duration) ||
        config.initial_approach_duration <= 0.0)) ||
      (config.initial_approach_adaptive &&
       (!std::isfinite(config.initial_approach_min_duration) ||
        config.initial_approach_min_duration <= 0.0 ||
        !std::isfinite(config.initial_approach_max_duration) ||
        config.initial_approach_max_duration <
            config.initial_approach_min_duration ||
        !std::isfinite(config.initial_approach_max_translation_speed) ||
        config.initial_approach_max_translation_speed <= 0.0 ||
        !std::isfinite(config.initial_approach_max_rotation_speed) ||
        config.initial_approach_max_rotation_speed <= 0.0)) ||
      !std::isfinite(config.approach_position_tolerance) ||
      config.approach_position_tolerance <= 0.0 ||
      !std::isfinite(config.approach_rotation_tolerance) ||
      config.approach_rotation_tolerance <= 0.0 ||
      !std::isfinite(config.approach_settle_duration) ||
      config.approach_settle_duration < 0.0 ||
      !std::isfinite(config.approach_timeout_margin) ||
      config.approach_timeout_margin <= 0.0 ||
      config.transfer_min_duration <= 0.0 ||
      config.transfer_max_duration < config.transfer_min_duration ||
      config.transfer_max_translation_speed <= 0.0 ||
      config.transfer_max_rotation_speed <= 0.0 ||
      config.approach_duration <= 0.0 ||
      config.contact_establish_duration <= 0.0 ||
      config.exploration_duration <= 0.0 ||
      config.observation_duration <= 0.0 ||
      config.observation_duration > config.exploration_duration ||
      config.post_observation_wait_duration < 0.0 ||
      config.min_observation_force_norm <= 0.0 ||
      config.max_observation_force_norm < config.min_observation_force_norm ||
      config.dedup_translation <= 0.0 || config.dedup_rotation <= 0.0 ||
      config.minimum_translation_coverage <= 0.0 ||
      config.minimum_rotation_coverage <= 0.0 ||
      !std::isfinite(config.target_force_z_attachment) ||
      config.target_force_z_attachment == 0.0 ||
      !std::isfinite(config.final_contact_capture_force_z) ||
      config.final_contact_capture_force_z <= 0.0 ||
      config.final_contact_capture_force_z >=
          std::abs(config.target_force_z_attachment) ||
      !std::isfinite(config.final_contact_capture_debounce) ||
      config.final_contact_capture_debounce <= 0.0 ||
      !std::isfinite(config.final_contact_abort_force_norm) ||
      config.final_contact_abort_force_norm <= 0.0 ||
      std::abs(config.target_force_z_attachment) >=
          config.final_contact_abort_force_norm ||
      !std::isfinite(config.wrench_reference.axial_force_activation_duration) ||
      config.wrench_reference.axial_force_activation_duration <= 0.0 ||
      !std::isfinite(config.wrench_reference.axial_force_hold_duration) ||
      config.wrench_reference.axial_force_hold_duration < 0.0 ||
      !std::isfinite(config.wrench_reference.axial_force_velocity_gain) ||
      config.wrench_reference.axial_force_velocity_gain <= 0.0 ||
      !std::isfinite(config.wrench_reference.axial_force_deadzone) ||
      config.wrench_reference.axial_force_deadzone < 0.0 ||
      !std::isfinite(config.wrench_reference.axial_force_limit) ||
      config.wrench_reference.axial_force_limit <= 0.0 ||
      !std::isfinite(config.wrench_reference.max_axial_speed) ||
      config.wrench_reference.max_axial_speed <= 0.0 ||
      !std::isfinite(config.wrench_reference.max_axial_offset) ||
      config.wrench_reference.max_axial_offset <= 0.0 ||
      config.wrench_reference.motion_duration <= 0.0 ||
      !std::isfinite(config.wrench_reference.capture_duration) ||
      std::abs(config.wrench_reference.capture_duration - 10.0) > 1e-9 ||
      config.direct_insertion_duration <= 0.0 ||
      config.correction.alpha <= 0.0 || config.correction.alpha > 1.0 ||
      config.correction.max_translation < 0.0 ||
      config.correction.max_rotation < 0.0) {
    throw std::runtime_error("online contact manifold task config is invalid");
  }
  return config;
}

struct ObservationSetMetrics {
  std::size_t raw_count = 0U;
  std::size_t unique_count = 0U;
  double translation_coverage = 0.0;
  double rotation_coverage = 0.0;
};

struct OnlineContactPoint {
  ros::Time source_stamp;
  std::uint64_t source_frame_number = 0U;
  ros::Time robot_pose_source_stamp;
  Eigen::Matrix4d transform_base_male = Eigen::Matrix4d::Identity();
};

struct TimedCorrectionResult {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  estimation::CorrectionResult correction;
  double compute_time = 0.0;
};

ObservationSetMetrics
observationSetMetrics(const estimation::TransformVector &observations) {
  ObservationSetMetrics metrics;
  metrics.raw_count = observations.size();
  const estimation::TransformVector unique =
      estimation::deduplicateObservations(observations);
  metrics.unique_count = unique.size();
  if (unique.empty()) {
    return metrics;
  }

  const Eigen::Matrix4d transform_first_base = unique.front().inverse();
  for (const Eigen::Matrix4d &observation : unique) {
    const lie::Vector6d delta =
        lie::logTransform(transform_first_base * observation);
    metrics.translation_coverage =
        std::max(metrics.translation_coverage, delta.head<3>().norm());
    metrics.rotation_coverage =
        std::max(metrics.rotation_coverage, delta.tail<3>().norm());
  }
  return metrics;
}

Eigen::Matrix4d
malePose(double x, double y, double z,
         const Eigen::Vector3d &rotation_vector = Eigen::Vector3d::Zero()) {
  Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
  transform.block<3, 3>(0, 0) = lie::expRotation(rotation_vector);
  transform.block<3, 1>(0, 3) = Eigen::Vector3d(x, y, z);
  return transform;
}

} // namespace

class ContactManifoldTaskNode {
public:
  ContactManifoldTaskNode(ros::NodeHandle node_handle,
                          ros::NodeHandle private_node_handle)
      : node_handle_(std::move(node_handle)),
        private_node_handle_(std::move(private_node_handle)) {
    loadParameters();
    if (!bypassesExplorationAndRegistration(config_.experiment_variant)) {
      manifold_ = std::make_unique<estimation::ContactManifold>(
          estimation::ContactManifold::loadCsv(config_.manifold_path));
    }
    wrench_reference_generator_ =
        std::make_unique<estimation::WrenchReferenceGenerator>(
            config_.wrench_reference);

    ros::NodeHandle public_node(interface_namespace_);
    state_subscriber_ = node_handle_.subscribe(
        "franka_states", 1, &ContactManifoldTaskNode::stateCallback, this);
    contact_subscriber_ =
        public_node.subscribe(interface_names_.contact_state, 10,
                              &ContactManifoldTaskNode::contactCallback, this);
    wrench_subscriber_ =
        public_node.subscribe(interface_names_.contact_wrench, 1,
                              &ContactManifoldTaskNode::wrenchCallback, this,
                              ros::TransportHints().reliable().tcpNoDelay());
    command_publisher_ =
        public_node.advertise<space_assembly_msgs::TrajectoryCommand>(
            interface_names_.planner_command, 1, false);
    phase_publisher_ =
        public_node.advertise<std_msgs::String>("estimation/state", 1, true);
    reference_publisher_ =
        public_node.advertise<space_assembly_msgs::ContactManifoldReference>(
            interface_names_.contact_manifold_reference, 1, true);
    recording_directory_subscriber_ = public_node.subscribe(
        "data/trajectory_tracking_output_directory", 1,
        &ContactManifoldTaskNode::recordingDirectoryCallback, this);
    task_timer_ = node_handle_.createWallTimer(
        ros::WallDuration(0.05), &ContactManifoldTaskNode::taskTimerCallback,
        this);

    setPhase(Phase::kWaiting);
    publishInactiveReference();
    if (manifold_) {
      ROS_INFO_STREAM("contact_manifold_task: loaded "
                      << manifold_->size() << " unique poses from "
                      << manifold_->sourceSampleCount() << " samples in "
                      << config_.manifold_path);
    } else {
      ROS_INFO_STREAM(
          "contact_manifold_task: WGRA-only bypasses manifold loading, "
          "exploration, and registration");
    }
  }

  ~ContactManifoldTaskNode() {
    // 正常退出时显式撤销WGC在线参考，避免下一轮实验继承通道屏蔽状态。
    publishInactiveReference(registration_completed_);
    ros::WallDuration(0.05).sleep();
    writeOnlineContactDatasets("shutdown");
  }

private:
  enum class Phase {
    kWaiting,
    kApproach,
    kContactProbe,
    kExplore,
    kRegister,
    kDirectInsert,
    kGuide,
    kHold,
    kFailed
  };

  void loadParameters() {
    private_node_handle_.param<std::string>(
        "interface_namespace", interface_namespace_, "/space_assembly");
    std::string detail;
    if (!space_assembly_common::makeInterfaceNames(
            interface_namespace_, &interface_names_, &detail)) {
      throw std::runtime_error("contact_manifold_task: " + detail);
    }

    std::string robot_config_root = "/space_assembly/config/robot";
    std::string experiment_config_root = "/space_assembly/config/experiment";
    private_node_handle_.param("robot_config_root", robot_config_root,
                               robot_config_root);
    private_node_handle_.param("experiment_config_root", experiment_config_root,
                               experiment_config_root);
    ros::NodeHandle robot_node(robot_config_root);
    ros::NodeHandle experiment_node(experiment_config_root);
    if (!space_assembly_common::loadRobotKinematicsProfile(
            robot_node, &robot_profile_, &detail)) {
      throw std::runtime_error("contact_manifold_task: " + detail);
    }
    if (!runtime_manifold::loadDockingInterfaceConfig(
            robot_node, robot_profile_.tcp.frame_id, &docking_interface_,
            &detail) ||
        !docking_interface_.complete()) {
      throw std::runtime_error("contact_manifold_task: " + detail);
    }

    Eigen::Matrix4d transform_base_aligned_attachment =
        Eigen::Matrix4d::Identity();
    if (!runtime_manifold::loadAlignedAttachmentPose(
            experiment_node, robot_profile_.base_frame_id,
            robot_profile_.tcp.frame_id, &transform_base_aligned_attachment,
            &detail)) {
      throw std::runtime_error("contact_manifold_task: " + detail);
    }
    transform_base_taught_female_ = runtime_manifold::deriveBaseFemaleTransform(
        transform_base_aligned_attachment,
        docking_interface_.transform_attachment_male);
    config_ = loadTaskConfig(private_node_handle_, experiment_node);
    lie::Vector6d target_wrench_attachment = lie::Vector6d::Zero();
    target_wrench_attachment.z() = config_.target_force_z_attachment;
    const lie::Vector6d target_wrench_male =
        transformations::wrenchInTargetFrame(
            docking_interface_.transform_attachment_male.inverse(),
            target_wrench_attachment);
    config_.wrench_reference.target_axial_force = target_wrench_male.z();
    std::string requested_bias_set;
    std::string requested_bias_id;
    private_node_handle_.param<std::string>("bias_set", requested_bias_set,
                                            "");
    private_node_handle_.param<std::string>("bias_id", requested_bias_id, "");
    Eigen::Matrix4d transform_target_bias = Eigen::Matrix4d::Identity();
    if (!runtime_manifold::loadBenchmarkTargetBiasTransform(
            experiment_node, robot_profile_.base_frame_id,
            transform_base_aligned_attachment, transform_base_taught_female_,
            requested_bias_set, requested_bias_id, &bias_set_, &bias_id_,
            &transform_target_bias, &detail)) {
      throw std::runtime_error("contact_manifold_task: " + detail);
    }
    transform_base_female_ =
        transform_base_taught_female_ * transform_target_bias;
    initial_bias_translation_target_ =
        transform_target_bias.block<3, 1>(0, 3);
    initial_bias_rotation_vector_target_ =
        lie::logRotation(transform_target_bias.block<3, 3>(0, 0));
    const lie::Vector6d initial_female_error = lie::logTransform(
        transform_base_taught_female_.inverse() * transform_base_female_);
    ROS_INFO_STREAM(
        "contact_manifold_task: experiment_variant="
        << experimentVariantName(config_.experiment_variant)
        << ", post_registration_policy="
        << postRegistrationPolicyName(config_.post_registration_policy)
        << ", registration_backend="
        << registrationBackendLabel(config_.experiment_variant,
                                    config_.registration_backend)
        << ", benchmark bias=" << bias_set_ << "/" << bias_id_
        << ", initial_female_error=" << initial_female_error.transpose()
        << ", final_contact_fz_attachment=" << config_.target_force_z_attachment
        << " N");
  }

  void stateCallback(const franka_msgs::FrankaStateConstPtr &message) {
    const Eigen::Matrix4d transform_base_ee =
        transformations::transformFromFrankaArray(message->O_T_EE);
    latest_transform_base_attachment_ = tcp_frame::transformBaseTcp(
        transform_base_ee, robot_profile_.tcp.transform_ee_tcp);
    latest_state_wall_time_ = ros::WallTime::now();
    has_state_ = true;
  }

  void recordingDirectoryCallback(const std_msgs::StringConstPtr &message) {
    if (!message || message->data.empty()) {
      return;
    }
    if (!recording_output_directory_.empty() &&
        recording_output_directory_ != message->data) {
      ROS_WARN_STREAM("contact_manifold_task: recording directory changed from "
                      << recording_output_directory_ << " to "
                      << message->data);
    }
    recording_output_directory_ = message->data;
    if (phase_ == Phase::kHold || phase_ == Phase::kFailed) {
      writeOnlineContactDatasets("recording_directory_available");
    }
  }

  void taskTimerCallback(const ros::WallTimerEvent &) {
    if (phase_ == Phase::kWaiting) {
      if (!has_state_ || command_publisher_.getNumSubscribers() == 0U) {
        return;
      }
      startApproach();
      return;
    }
    if (phase_ == Phase::kApproach) {
      updateApproach();
      return;
    }
    if (phase_ == Phase::kContactProbe) {
      if (ros::WallTime::now() >= contact_probe_deadline_) {
        ROS_ERROR_STREAM(
            "contact_manifold_task: WGRA-only contact probe timed out after "
            << config_.contact_probe_timeout
            << " s without a valid contact; refusing to start WGRA");
        setPhase(Phase::kFailed);
        publishInactiveReference();
      }
      return;
    }
    if (phase_ == Phase::kRegister) {
      finishRegistration();
      return;
    }
    if (phase_ == Phase::kDirectInsert || phase_ == Phase::kGuide) {
      updateWrenchGuidance(ros::WallTime::now(), last_guidance_source_frame_);
      return;
    }
    if (phase_ != Phase::kExplore || registration_started_) {
      return;
    }
    const double elapsed =
        (ros::WallTime::now() - exploration_start_time_).toSec();
    if (elapsed < 0.0) {
      return;
    }
    if (elapsed < config_.observation_duration) {
      return;
    }
    registration_started_ = true;
    startRegistration();
  }

  void startApproach() {
    expected_preapproach_transform_ = attachmentTarget(
        transform_base_female_, malePose(0.0, 0.0, config_.preapproach_z));
    active_initial_approach_duration_ =
        config_.initial_approach_adaptive
            ? space_assembly_runtime::adaptiveQuinticDuration(
                  latest_transform_base_attachment_,
                  expected_preapproach_transform_,
                  config_.initial_approach_min_duration,
                  config_.initial_approach_max_duration,
                  config_.initial_approach_max_translation_speed,
                  config_.initial_approach_max_rotation_speed)
            : config_.initial_approach_duration;
    const ros::WallTime now = ros::WallTime::now();
    approach_transition_earliest_time_ =
        now + ros::WallDuration(config_.trajectory_start_delay +
                                active_initial_approach_duration_);
    approach_deadline_ = approach_transition_earliest_time_ +
                         ros::WallDuration(config_.approach_timeout_margin);
    approach_pose_reached_since_ = ros::WallTime();
    space_assembly_msgs::TrajectoryCommand command;
    command.header.stamp = ros::Time::now();
    command.header.frame_id = robot_profile_.base_frame_id;
    command.command_id = "contact_manifold_approach";
    command.mode = space_assembly_msgs::TrajectoryCommand::MODE_PROFILE;
    command.profile_name = config_.approach_profile;
    command.bias_set = bias_set_;
    command.bias_id = bias_id_;
    command.hold_last_point = true;
    command_publisher_.publish(command);
    setPhase(Phase::kApproach);
    publishInactiveReference();
    ROS_INFO_STREAM(
        "contact_manifold_task: moving only to estimated-female "
        "preapproach with `"
        << config_.approach_profile << "` for "
        << active_initial_approach_duration_ << " s ("
        << (config_.initial_approach_adaptive ? "adaptive" : "fixed")
        << "); online probe will own the single descent and contact");
  }

  void updateApproach() {
    const ros::WallTime now = ros::WallTime::now();
    if (now < approach_transition_earliest_time_) {
      return;
    }
    if (!has_state_ || latest_state_wall_time_.isZero() ||
        (now - latest_state_wall_time_).toSec() > kMaxFreshStateAge) {
      if (now >= approach_deadline_) {
        ROS_ERROR("contact_manifold_task: preapproach timed out with stale "
                  "robot state; refusing to start the contact descent");
        setPhase(Phase::kFailed);
        publishInactiveReference();
      } else {
        ROS_WARN_STREAM_THROTTLE(
            1.0, "contact_manifold_task: waiting for fresh robot state before "
                 "starting the contact descent");
      }
      return;
    }

    const double translation_error =
        (latest_transform_base_attachment_.block<3, 1>(0, 3) -
         expected_preapproach_transform_.block<3, 1>(0, 3))
            .norm();
    const double rotation_error =
        lie::logRotation(
            expected_preapproach_transform_.block<3, 3>(0, 0).transpose() *
            latest_transform_base_attachment_.block<3, 3>(0, 0))
            .norm();
    const bool pose_reached =
        translation_error <= config_.approach_position_tolerance &&
        rotation_error <= config_.approach_rotation_tolerance;
    if (!pose_reached) {
      approach_pose_reached_since_ = ros::WallTime();
      if (now >= approach_deadline_) {
        ROS_ERROR_STREAM(
            "contact_manifold_task: preapproach pose not reached before "
            "timeout, translation_error="
            << 1000.0 * translation_error << " mm, rotation_error="
            << rotation_error / kDegreesToRadians
            << " deg; refusing to start the contact descent");
        setPhase(Phase::kFailed);
        publishInactiveReference();
      } else {
        ROS_INFO_STREAM_THROTTLE(
            1.0, "contact_manifold_task: waiting for preapproach pose, "
                 "translation_error="
                     << 1000.0 * translation_error
                     << " mm, rotation_error="
                     << rotation_error / kDegreesToRadians << " deg");
      }
      return;
    }

    if (approach_pose_reached_since_.isZero()) {
      approach_pose_reached_since_ = now;
      return;
    }
    if ((now - approach_pose_reached_since_).toSec() <
        config_.approach_settle_duration) {
      return;
    }
    if (bypassesExplorationAndRegistration(config_.experiment_variant)) {
      ROS_INFO_STREAM(
          "contact_manifold_task: preapproach pose settled, "
          "translation_error="
          << 1000.0 * translation_error << " mm, rotation_error="
          << rotation_error / kDegreesToRadians
          << " deg; starting contact-only descent before WGRA");
      startContactProbe();
    } else {
      ROS_INFO_STREAM(
          "contact_manifold_task: preapproach pose settled, "
          "translation_error="
          << 1000.0 * translation_error << " mm, rotation_error="
          << rotation_error / kDegreesToRadians
          << " deg; starting the single descent and exploration");
      startExploration();
    }
  }

  void
  contactCallback(const space_assembly_msgs::ContactStateConstPtr &message) {
    if (!message->valid || !has_state_) {
      return;
    }
    const ros::WallTime now = ros::WallTime::now();
    if (phase_ == Phase::kApproach) {
      ROS_WARN_STREAM_THROTTLE(
          1.0, "contact_manifold_task: contact detected during the "
               "preapproach-only stage; stage transition remains gated by "
               "the planned preapproach pose");
      return;
    }
    if (phase_ == Phase::kExplore && now >= exploration_start_time_ &&
        (now - exploration_start_time_).toSec() <
            config_.observation_duration &&
        !message->in_contact) {
      ROS_WARN_STREAM_THROTTLE(
          1.0, "contact_manifold_task: contact interrupted during observation; "
               "pausing sample collection and retaining "
                   << observations_.size() << " valid observations");
      return;
    }
    if (!message->in_contact) {
      return;
    }
    if (phase_ == Phase::kContactProbe) {
      appendOnlineContactPoint(*message, false);
      ROS_INFO_STREAM(
          "contact_manifold_task: Direct-capture system established contact; starting "
          "capture directly without exploration or registration");
      startFinalContactReference(usesWrenchGuidance(config_.post_registration_policy)
                                     ? Phase::kGuide : Phase::kDirectInsert);
      return;
    }
    if (phase_ == Phase::kRegister || phase_ == Phase::kDirectInsert ||
        phase_ == Phase::kGuide || phase_ == Phase::kHold) {
      appendOnlineContactPoint(*message, false);
      return;
    }
    if (phase_ != Phase::kExplore ||
        (has_last_contact_source_frame_ &&
         message->source_frame_number == last_contact_source_frame_)) {
      return;
    }
    if (now < exploration_start_time_ ||
        (now - exploration_start_time_).toSec() >=
            config_.observation_duration ||
        message->force_norm < config_.min_observation_force_norm ||
        message->force_norm > config_.max_observation_force_norm) {
      return;
    }
    last_contact_source_frame_ = message->source_frame_number;
    has_last_contact_source_frame_ = true;

    const Eigen::Matrix4d observation =
        transformations::transformFromPose(message->paired_tcp_pose.pose) *
        docking_interface_.transform_attachment_male;
    observations_.push_back(observation);
    appendOnlineContactPoint(*message, true);
    ROS_INFO_STREAM_THROTTLE(
        1.0, "contact_manifold_task: raw observations="
                 << observations_.size() << ", backend="
                 << registrationBackendName(config_.registration_backend));
  }

  void resetRunData() {
    observations_.clear();
    processed_observations_.clear();
    selected_observations_.clear();
    online_spiral_contact_points_.clear();
    online_combined_contact_points_.clear();
    seen_online_contact_identities_.clear();
    seen_online_robot_pose_identities_.clear();
    unique_observation_count_ = 0U;
    registration_compute_time_ = 0.0;
    registration_result_ = estimation::CorrectionResult{};
    has_last_contact_source_frame_ = false;
    registration_started_ = false;
    registration_result_ready_ = false;
    registration_completed_ = false;
    registration_correction_applied_ = false;
    executed_registration_delta_.setZero();
  }

  void startContactProbe() {
    resetRunData();

    space_assembly_msgs::TrajectoryCommand command;
    command.header.stamp = ros::Time::now();
    command.header.frame_id = robot_profile_.base_frame_id;
    command.command_id = "contact_manifold_contact_probe";
    command.mode = space_assembly_msgs::TrajectoryCommand::MODE_PROFILE;
    command.profile_name = config_.contact_probe_profile;
    command.bias_set = bias_set_;
    command.bias_id = bias_id_;
    command.spiral_episode_count = 1U;
    command.hold_last_point = true;
    command_publisher_.publish(command);

    contact_probe_deadline_ =
        ros::WallTime::now() + ros::WallDuration(config_.contact_probe_timeout);
    setPhase(Phase::kContactProbe);
    publishInactiveReference();
    ROS_INFO_STREAM(
        "contact_manifold_task: WGRA-only uses `"
        << config_.contact_probe_profile
        << "` to establish contact, then starts WGRA immediately; timeout="
        << config_.contact_probe_timeout << " s");
  }

  void startExploration() {
    resetRunData();

    space_assembly_msgs::TrajectoryCommand command;
    command.header.stamp = ros::Time::now();
    command.header.frame_id = robot_profile_.base_frame_id;
    command.command_id = "contact_manifold_explore";
    command.mode = space_assembly_msgs::TrajectoryCommand::MODE_PROFILE;
    command.profile_name = config_.exploration_profile;
    command.bias_set = bias_set_;
    command.bias_id = bias_id_;
    command.spiral_episode_count = 1U;
    command.hold_last_point = true;
    command_publisher_.publish(command);

    double observation_start_delay =
        config_.trajectory_start_delay + config_.contact_establish_duration;
    if (!config_.exploration_starts_from_current_pose) {
      const Eigen::Matrix4d preapproach = attachmentTarget(
          transform_base_female_, malePose(0.0, 0.0, config_.preapproach_z));
      const double transfer_duration =
          space_assembly_runtime::adaptiveQuinticDuration(
              latest_transform_base_attachment_, preapproach,
              config_.transfer_min_duration, config_.transfer_max_duration,
              config_.transfer_max_translation_speed,
              config_.transfer_max_rotation_speed);
      observation_start_delay += transfer_duration + config_.approach_duration;
    }
    exploration_start_time_ =
        ros::WallTime::now() + ros::WallDuration(observation_start_delay);
    setPhase(Phase::kExplore);
    publishInactiveReference();
    ROS_INFO_STREAM(
        "contact_manifold_task: experiment_variant="
        << experimentVariantName(config_.experiment_variant)
        << ", backend=" << registrationBackendName(config_.registration_backend)
        << " uses `" << config_.exploration_profile << "` for "
        << config_.observation_duration << " s, probe_origin="
        << (config_.exploration_starts_from_current_pose
                ? "first_contact_pose"
                : "estimated_female")
        << ", observation window starts in " << observation_start_delay
        << " s");
  }

  bool observationSetReady(const ObservationSetMetrics &metrics) const {
    return metrics.unique_count >= config_.minimum_registration_observations &&
           metrics.translation_coverage >=
               config_.minimum_translation_coverage &&
           metrics.rotation_coverage >= config_.minimum_rotation_coverage;
  }

  void startRegistration() {
    // 恢复窗口从冻结观测的绝对时刻开始，不能随后端预处理耗时漂移。
    registration_action_earliest_time_ =
        exploration_start_time_ +
        ros::WallDuration(config_.observation_duration +
                          config_.post_observation_wait_duration);
    // 两种配准方法使用完全相同的力门控、位姿变化去重和全部有效点；
    // 对比只改变配准目标，不再保留旧基线的60点覆盖采样差异。
    processed_observations_ = estimation::filterObservationsByPoseChange(
        observations_, config_.dedup_translation, config_.dedup_rotation);
    registration_metrics_ = observationSetMetrics(processed_observations_);
    unique_observation_count_ = registration_metrics_.unique_count;
    selected_observations_ = processed_observations_;
    const std::size_t required_count =
        config_.minimum_registration_observations;
    const bool selection_count_ready =
        selected_observations_.size() >= required_count;
    if (!selection_count_ready || !observationSetReady(registration_metrics_)) {
      ROS_ERROR_STREAM(
          "contact_manifold_task: "
          << experimentVariantName(config_.experiment_variant)
          << " probe produced " << observations_.size() << " raw / "
          << unique_observation_count_ << " processed observations; backend="
          << registrationBackendName(config_.registration_backend) << ", "
          << required_count << " are required, translation coverage="
          << 1000.0 * registration_metrics_.translation_coverage << "/"
          << 1000.0 * config_.minimum_translation_coverage
          << " mm, rotation coverage="
          << registration_metrics_.rotation_coverage / kDegreesToRadians << "/"
          << config_.minimum_rotation_coverage / kDegreesToRadians << " deg");
      setPhase(Phase::kFailed);
      publishInactiveReference(true);
      return;
    }

    setPhase(Phase::kRegister);
    publishInactiveReference();

    const estimation::TransformVector selected_observations =
        selected_observations_;
    const Eigen::Matrix4d initial_transform_base_female =
        transform_base_female_;
    const estimation::ContactManifold *const manifold = manifold_.get();
    const RegistrationBackend backend = config_.registration_backend;
    const estimation::LocalNormalRegistrationOptions local_normal_options =
        config_.local_normal_registration;
    estimation::LocalNormalRegistrationOptions symmetric_options =
        local_normal_options;
    symmetric_options.iterations = config_.symmetric_registration_iterations;
    const estimation::CorrectionOptions correction_options = config_.correction;
    try {
      registration_future_ = std::async(
          std::launch::async,
          [selected_observations, initial_transform_base_female, manifold,
           backend, symmetric_options, local_normal_options,
           correction_options]() -> TimedCorrectionResult {
            const auto start = std::chrono::steady_clock::now();
            TimedCorrectionResult timed_result;
            timed_result.correction =
                isLocalNormalBackend(backend)
                    ? estimation::correctFemalePoseLocalNormal(
                          selected_observations, initial_transform_base_female,
                          *manifold, local_normal_options, correction_options)
                    : estimation::correctFemalePoseSymmetricCmr(
                          selected_observations, initial_transform_base_female,
                          *manifold, symmetric_options, correction_options);
            timed_result.compute_time =
                std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                              start)
                    .count();
            return timed_result;
          });
    } catch (const std::exception &error) {
      ROS_ERROR_STREAM(
          "contact_manifold_task: failed to start registration worker: "
          << error.what());
      setPhase(Phase::kFailed);
      publishInactiveReference(true);
      return;
    }
    ROS_INFO_STREAM("contact_manifold_task: frozen "
                    << selected_observations_.size()
                    << " observations; registration runs "
                       "in the background during the "
                    << config_.post_observation_wait_duration
                    << " s shared recovery window");
  }

  void finishRegistration() {
    if (!registration_result_ready_) {
      if (!registration_future_.valid()) {
        ROS_ERROR("contact_manifold_task: registration future is invalid");
        setPhase(Phase::kFailed);
        publishInactiveReference(true);
        return;
      }
      if (registration_future_.wait_for(std::chrono::seconds(0)) !=
          std::future_status::ready) {
        if (ros::WallTime::now() >= registration_action_earliest_time_) {
          ROS_WARN_STREAM_THROTTLE(
              1.0, "contact_manifold_task: registration exceeded the shared "
                   "recovery window; holding until the result is ready");
        }
        return;
      }
      try {
        TimedCorrectionResult timed_result = registration_future_.get();
        registration_result_ = std::move(timed_result.correction);
        registration_compute_time_ = timed_result.compute_time;
        registration_result_ready_ = true;
      } catch (const std::exception &error) {
        ROS_ERROR_STREAM("contact_manifold_task: registration failed safely: "
                         << error.what());
        setPhase(Phase::kFailed);
        publishInactiveReference(true);
        return;
      }

      if (!registration_result_.registration.sufficient_quality) {
        if (appliesRegistrationCorrection(config_.experiment_variant)) {
          ROS_ERROR_STREAM(
              "contact_manifold_task: normal-residual registration rejected "
              "because only "
              << registration_result_.registration.inlier_observation_count
              << "/" << selected_observations_.size()
              << " observations passed quality and robust gates; no "
                 "correction was applied");
          setPhase(Phase::kFailed);
          publishInactiveReference(true);
          return;
        }
        ROS_WARN_STREAM(
            "contact_manifold_task: diagnostic RN-CMR result has insufficient "
            "quality; WGRA-only continues without applying the estimate");
      }
    }

    if (ros::WallTime::now() < registration_action_earliest_time_) {
      return;
    }
    if (!has_state_ || latest_state_wall_time_.isZero() ||
        (ros::WallTime::now() - latest_state_wall_time_).toSec() >
            kMaxFreshStateAge) {
      ROS_WARN_STREAM_THROTTLE(
          1.0, "contact_manifold_task: registration is ready but the latest "
               "robot state is stale; holding before the follow-up action");
      return;
    }

    const estimation::CorrectionResult &result = registration_result_;
    registration_correction_applied_ =
        appliesRegistrationCorrection(config_.experiment_variant);
    executed_registration_delta_.setZero();
    if (registration_correction_applied_) {
      transform_base_female_ = result.corrected_transform_base_female;
      executed_registration_delta_ = result.applied_delta;
    }
    registration_completed_ = true;

    ROS_INFO_STREAM(
        "contact_manifold_task: registration experiment_variant="
        << experimentVariantName(config_.experiment_variant) << ", raw="
        << observations_.size() << ", backend=" << result.registration.backend
        << ", processed=" << unique_observation_count_ << ", selected="
        << selected_observations_.size() << ", translation_coverage="
        << 1000.0 * registration_metrics_.translation_coverage << " mm"
        << ", rotation_coverage="
        << registration_metrics_.rotation_coverage / kDegreesToRadians << " deg"
        << ", iterations=" << result.registration.iterations
        << ", mean_distance=" << result.registration.mean_projection_distance
        << ", loss=" << result.registration.robust_loss_initial << "->"
        << result.registration.robust_loss_final
        << ", quality/inlier=" << result.registration.quality_observation_count
        << "/" << result.registration.inlier_observation_count
        << ", rank/condition=" << result.registration.scaled_jacobian_rank
        << "/" << result.registration.scaled_jacobian_condition
        << ", compute_time=" << registration_compute_time_ << " s"
        << ", raw_delta=" << result.raw_delta.transpose()
        << ", candidate_delta=" << result.applied_delta.transpose()
        << ", correction_applied="
        << (registration_correction_applied_ ? "true" : "false")
        << ", executed_delta=" << executed_registration_delta_.transpose());

    startFinalContactReference(
        usesWrenchGuidance(config_.post_registration_policy)
            ? Phase::kGuide
            : Phase::kDirectInsert);
  }

  void startFinalContactReference(Phase phase) {
    if (phase != Phase::kDirectInsert && phase != Phase::kGuide) {
      throw std::runtime_error("invalid final contact phase");
    }
    const Eigen::Matrix4d transform_base_reference_male =
        latest_transform_base_attachment_ *
        docking_interface_.transform_attachment_male;
    wrench_reference_generator_->reset(transform_base_female_,
                                       transform_base_reference_male,
                                       malePose(0.0, 0.0, config_.insertion_z));
    last_reference_sample_ = wrench_reference_generator_->update(
        0.0, 0.0, lie::Vector6d::Zero(), false, false, 0.0);
    ++reference_generation_;
    if (reference_generation_ == 0U) {
      ++reference_generation_;
    }
    has_last_guidance_source_frame_ = false;
    has_last_guidance_time_ = false;
    has_latest_guidance_wrench_ = false;
    final_axial_contact_established_ = false;
    final_axial_contact_candidate_start_ = ros::WallTime{};
    final_axial_contact_established_time_ = ros::WallTime{};
    guidance_start_time_ = ros::WallTime::now();
    setPhase(phase);
    publishReference(0U);
    ROS_INFO_STREAM(
        "contact_manifold_task: "
        << experimentVariantName(config_.experiment_variant)
        << " starts shared final contact control, target Fz(attachment)="
        << config_.target_force_z_attachment
        << " N, capture=" << config_.final_contact_capture_force_z << " N for "
        << config_.final_contact_capture_debounce << " s, policy="
        << postRegistrationPolicyName(config_.post_registration_policy));
  }

  void
  wrenchCallback(const space_assembly_msgs::FtWrenchStampedConstPtr &message) {
    if ((phase_ != Phase::kDirectInsert && phase_ != Phase::kGuide) ||
        message == nullptr ||
        message->header.frame_id != robot_profile_.tcp.frame_id ||
        message->paired_tcp_pose.header.frame_id !=
            robot_profile_.base_frame_id ||
        (has_last_guidance_source_frame_ &&
         message->source_frame_number == last_guidance_source_frame_)) {
      return;
    }
    last_guidance_source_frame_ = message->source_frame_number;
    has_last_guidance_source_frame_ = true;

    const ros::WallTime now = ros::WallTime::now();
    const Eigen::Matrix4d transform_base_actual_attachment =
        transformations::transformFromPose(message->paired_tcp_pose.pose);
    const Eigen::Matrix4d transform_base_actual_male =
        transform_base_actual_attachment *
        docking_interface_.transform_attachment_male;
    const Eigen::Matrix4d transform_actual_male_attachment =
        docking_interface_.transform_attachment_male.inverse();
    const Eigen::Matrix4d transform_reference_male_actual_male =
        last_reference_sample_.transform_base_reference_male.inverse() *
        transform_base_actual_male;
    const lie::Vector6d wrench_attachment =
        transformations::vectorFromWrench(message->wrench);
    const double force_norm = wrench_attachment.head<3>().norm();
    if (!std::isfinite(force_norm) ||
        force_norm >= config_.final_contact_abort_force_norm) {
      ROS_ERROR_STREAM("contact_manifold_task: final contact force norm "
                       << force_norm << " N reached abort threshold "
                       << config_.final_contact_abort_force_norm
                       << " N; stopping online reference");
      setPhase(Phase::kFailed);
      publishInactiveReference(true);
      return;
    }
    if (!final_axial_contact_established_) {
      const double target_direction =
          std::copysign(1.0, config_.target_force_z_attachment);
      const double directed_axial_force =
          target_direction * wrench_attachment.z();
      if (directed_axial_force >= config_.final_contact_capture_force_z) {
        if (final_axial_contact_candidate_start_.isZero()) {
          final_axial_contact_candidate_start_ = now;
        } else if ((now - final_axial_contact_candidate_start_).toSec() >=
                   config_.final_contact_capture_debounce) {
          final_axial_contact_established_ = true;
          final_axial_contact_established_time_ = now;
          ROS_INFO_STREAM(
              "contact_manifold_task: final axial contact captured at Fz="
              << wrench_attachment.z()
              << " N; freezing nominal z and ramping target force");
        }
      } else {
        final_axial_contact_candidate_start_ = ros::WallTime{};
      }
    }
    const lie::Vector6d wrench_actual_male =
        transformations::wrenchInTargetFrame(transform_actual_male_attachment,
                                             wrench_attachment);
    lie::Vector6d wrench_reference_male = transformations::wrenchInTargetFrame(
        transform_reference_male_actual_male, wrench_actual_male);
    if (phase_ == Phase::kDirectInsert) {
      wrench_reference_male.x() = 0.0;
      wrench_reference_male.y() = 0.0;
      wrench_reference_male.tail<3>().setZero();
    }

    latest_guidance_wrench_reference_male_ = wrench_reference_male;
    latest_guidance_wrench_time_ = now;
    has_latest_guidance_wrench_ = true;
    updateWrenchGuidance(now, message->source_frame_number);
  }

  void updateWrenchGuidance(const ros::WallTime &now,
                            std::uint64_t source_frame_number) {
    if ((phase_ != Phase::kDirectInsert && phase_ != Phase::kGuide) ||
        guidance_start_time_.isZero()) {
      return;
    }
    const double raw_dt =
        has_last_guidance_time_
            ? std::max(0.0, (now - last_guidance_time_).toSec())
            : 0.0;
    const double wrench_integration_dt =
        std::min(raw_dt, kMaxWrenchUpdateInterval);
    const bool wrench_fresh = has_latest_guidance_wrench_ &&
                              !latest_guidance_wrench_time_.isZero() &&
                              (now - latest_guidance_wrench_time_).toSec() <=
                                  kMaxWrenchUpdateInterval;
    const lie::Vector6d wrench_reference_male =
        wrench_fresh ? latest_guidance_wrench_reference_male_
                     : lie::Vector6d::Zero();
    const double motion_elapsed =
        std::max(0.0, (now - guidance_start_time_).toSec());
    const double axial_contact_elapsed =
        final_axial_contact_established_ &&
                !final_axial_contact_established_time_.isZero()
            ? std::max(0.0,
                       (now - final_axial_contact_established_time_).toSec())
            : 0.0;
    last_guidance_time_ = now;
    has_last_guidance_time_ = true;
    last_reference_sample_ = wrench_reference_generator_->update(
        wrench_integration_dt, motion_elapsed, wrench_reference_male,
        wrench_fresh, final_axial_contact_established_, axial_contact_elapsed);
    if (last_reference_sample_.motion_finished) {
      if (!final_axial_contact_established_ ||
          axial_contact_elapsed < config_.wrench_reference.axial_force_activation_duration +
                                      config_.wrench_reference.axial_force_hold_duration) {
        ROS_ERROR_STREAM(
            "contact_manifold_task: axial capture/ramp/hold incomplete at fixed deadline "
            << config_.wrench_reference.capture_duration
            << " s; stopping final contact action");
        setPhase(Phase::kFailed);
        publishInactiveReference(true);
        return;
      }
      const Phase finished_phase = phase_;
      last_reference_sample_.reference_male_body_twist.setZero();
      setPhase(Phase::kHold);
      ROS_INFO_STREAM(
          "contact_manifold_task: shared final contact control finished; "
          "holding online reference after "
          << phaseName(finished_phase));
    }
    publishReference(source_frame_number);
  }

  void
  appendOnlineContactPoint(const space_assembly_msgs::ContactState &message,
                           bool spiral_observation) {
    if (!message.valid || !message.in_contact ||
        message.header.stamp.isZero() ||
        message.paired_tcp_pose.header.stamp.isZero() ||
        message.paired_tcp_pose.header.frame_id !=
            robot_profile_.base_frame_id ||
        message.force_norm < config_.min_observation_force_norm ||
        message.force_norm > config_.max_observation_force_norm) {
      return;
    }

    const auto contact_identity =
        std::make_tuple(message.header.stamp.sec, message.header.stamp.nsec,
                        message.source_frame_number);
    if (!seen_online_contact_identities_.insert(contact_identity).second) {
      return;
    }
    const auto robot_pose_identity =
        std::make_pair(message.paired_tcp_pose.header.stamp.sec,
                       message.paired_tcp_pose.header.stamp.nsec);
    if (!seen_online_robot_pose_identities_.insert(robot_pose_identity)
             .second) {
      return;
    }

    OnlineContactPoint point;
    point.source_stamp = message.header.stamp;
    point.source_frame_number = message.source_frame_number;
    point.robot_pose_source_stamp = message.paired_tcp_pose.header.stamp;
    point.transform_base_male =
        transformations::transformFromPose(message.paired_tcp_pose.pose) *
        docking_interface_.transform_attachment_male;
    if (!point.transform_base_male.allFinite()) {
      return;
    }
    if (spiral_observation) {
      online_spiral_contact_points_.push_back(point);
    }
    online_combined_contact_points_.push_back(std::move(point));
  }

  bool
  writeOnlineContactCsv(const std::string &path,
                        const std::vector<OnlineContactPoint> &points) const {
    const std::string temporary_path = path + ".tmp";
    std::ofstream stream(temporary_path, std::ios::out | std::ios::trunc);
    if (!stream) {
      ROS_ERROR_STREAM("contact_manifold_task: failed to open "
                       << temporary_path);
      return false;
    }
    stream << "index,xi_x,xi_y,xi_z,xi_rx,xi_ry,xi_rz\n";
    stream << std::fixed << std::setprecision(9);
    const Eigen::Matrix4d transform_female_base =
        transform_base_taught_female_.inverse();
    for (std::size_t index = 0U; index < points.size(); ++index) {
      const lie::Vector6d coordinates = lie::logTransform(
          transform_female_base * points[index].transform_base_male);
      stream << index;
      for (Eigen::Index axis = 0; axis < coordinates.size(); ++axis) {
        stream << ',' << coordinates[axis];
      }
      stream << '\n';
    }
    stream.close();
    if (!stream || std::rename(temporary_path.c_str(), path.c_str()) != 0) {
      ROS_ERROR_STREAM("contact_manifold_task: failed to finalize " << path);
      std::remove(temporary_path.c_str());
      return false;
    }
    std::ofstream sources(path + ".sources.csv");
    sources << "index,source_sec,source_nsec,source_frame_number,pose_sec,pose_nsec\n";
    for (std::size_t i = 0; i < points.size(); ++i) {
      const auto &p = points[i];
      sources << i << ',' << p.source_stamp.sec << ',' << p.source_stamp.nsec << ','
              << p.source_frame_number << ',' << p.robot_pose_source_stamp.sec << ','
              << p.robot_pose_source_stamp.nsec << '\n';
    }
    sources.close();
    return static_cast<bool>(sources);
  }

  bool writeRegistrationObservationCsv(
      const std::string &path,
      const estimation::TransformVector &observations) const {
    const std::string temporary_path = path + ".tmp";
    std::ofstream stream(temporary_path, std::ios::out | std::ios::trunc);
    if (!stream) {
      ROS_ERROR_STREAM("contact_manifold_task: failed to open "
                       << temporary_path);
      return false;
    }
    stream << "index,xi_x,xi_y,xi_z,xi_rx,xi_ry,xi_rz\n";
    stream << std::fixed << std::setprecision(9);
    const Eigen::Matrix4d transform_female_base =
        transform_base_taught_female_.inverse();
    for (std::size_t index = 0U; index < observations.size(); ++index) {
      const lie::Vector6d coordinates =
          lie::logTransform(transform_female_base * observations[index]);
      stream << index;
      for (Eigen::Index axis = 0; axis < coordinates.size(); ++axis) {
        stream << ',' << coordinates[axis];
      }
      stream << '\n';
    }
    stream.close();
    if (!stream || std::rename(temporary_path.c_str(), path.c_str()) != 0) {
      ROS_ERROR_STREAM("contact_manifold_task: failed to finalize " << path);
      std::remove(temporary_path.c_str());
      return false;
    }
    return true;
  }

  static const char *phaseName(Phase phase) {
    switch (phase) {
    case Phase::kWaiting:
      return "waiting";
    case Phase::kApproach:
      return "approach";
    case Phase::kContactProbe:
      return "contact_probe";
    case Phase::kExplore:
      return "explore";
    case Phase::kRegister:
      return "register";
    case Phase::kDirectInsert:
      return "direct_insert";
    case Phase::kGuide:
      return "wrench_guide";
    case Phase::kHold:
      return "hold";
    case Phase::kFailed:
      return "failed";
    }
    return "unknown";
  }

  bool writeOnlineContactMetadata(const std::string &reason) const {
    const std::string path =
        recording_output_directory_ + "/online_contact_points_metadata.yaml";
    const std::string temporary_path = path + ".tmp";
    std::ofstream stream(temporary_path, std::ios::out | std::ios::trunc);
    if (!stream) {
      ROS_ERROR_STREAM("contact_manifold_task: failed to open "
                       << temporary_path);
      return false;
    }
    stream << std::setprecision(17);
    stream << "schema_version: 2\n";
    stream << "coordinate: lambda_fm\n";
    stream << "csv_columns: legacy_xi_alias_lambda_fm\n";
    stream << "coordinate_convention: taught_alignment_is_identity\n";
    stream << "sample_rule: valid_frame_matched_in_contact_force_gated_"
              "unique_source_and_robot_pose\n";
    stream << "followup_phases: ";
    if (bypassesExplorationAndRegistration(config_.experiment_variant)) {
      stream << (usesWrenchGuidance(config_.post_registration_policy)
                     ? "[contact_probe, wrench_guide, hold]\n"
                     : "[contact_probe, direct_insert, hold]\n");
    } else if (usesWrenchGuidance(config_.post_registration_policy)) {
      stream << "[register, wrench_guide, hold]\n";
    } else {
      stream << "[register, direct_insert, hold]\n";
    }
    stream << "spiral_data: online_spiral_contact_data.csv\n";
    stream << "spiral_plus_followup_data: "
              "online_spiral_plus_followup_contact_data.csv\n";
    stream << "registration_used_data: registration_used_observations.csv\n";
    stream << "spiral_contact_points: " << online_spiral_contact_points_.size()
           << '\n';
    stream << "registration_raw_observations: " << observations_.size() << '\n';
    stream << "registration_processed_observations: "
           << processed_observations_.size() << '\n';
    stream << "registration_selected_observations: "
           << selected_observations_.size() << '\n';
    stream << "spiral_plus_followup_contact_points: "
           << online_combined_contact_points_.size() << '\n';
    stream << "followup_contact_points: "
           << online_combined_contact_points_.size() -
                  online_spiral_contact_points_.size()
           << '\n';
    stream << "force_norm_min: " << config_.min_observation_force_norm << '\n';
    stream << "force_norm_max: " << config_.max_observation_force_norm << '\n';
    stream << "experiment_variant: "
           << experimentVariantName(config_.experiment_variant) << '\n';
    stream << "post_registration_policy: "
           << postRegistrationPolicyName(config_.post_registration_policy)
           << '\n';
    stream << "registration_backend: "
           << registrationBackendLabel(config_.experiment_variant,
                                       config_.registration_backend)
           << '\n';
    stream << "registration_correction_policy: "
           << (bypassesExplorationAndRegistration(config_.experiment_variant)
                   ? "not_run"
                   : "apply_estimate")
           << '\n';
    stream << "exploration_performed: "
           << (bypassesExplorationAndRegistration(config_.experiment_variant)
                   ? "false"
                   : "true")
           << '\n';
    stream << "registration_performed: "
           << (bypassesExplorationAndRegistration(config_.experiment_variant)
                   ? "false"
                   : "true")
           << '\n';
    stream << "registration_correction_applied: "
           << (registration_correction_applied_ ? "true" : "false") << '\n';
    stream << "registration_quality_sufficient: "
           << (registration_result_ready_ &&
                       registration_result_.registration.sufficient_quality
                   ? "true"
                   : "false")
           << '\n';
    stream << "registration_candidate_applied_delta: [";
    for (std::size_t axis = 0U; axis < lie::kTaskDof; ++axis) {
      if (axis > 0) {
        stream << ", ";
      }
      stream << registration_result_.applied_delta[
          static_cast<Eigen::Index>(axis)];
    }
    stream << "]\n";
    stream << "registration_executed_delta: [";
    for (std::size_t axis = 0U; axis < lie::kTaskDof; ++axis) {
      if (axis > 0) {
        stream << ", ";
      }
      stream << executed_registration_delta_[static_cast<Eigen::Index>(axis)];
    }
    stream << "]\n";
    stream << "bias_set: " << bias_set_ << '\n';
    stream << "bias_id: " << bias_id_ << '\n';
    stream << "bias_translation_target_m: ["
           << initial_bias_translation_target_.x() << ", "
           << initial_bias_translation_target_.y() << ", "
           << initial_bias_translation_target_.z() << "]\n";
    stream << "bias_rotation_vector_target_rad: ["
           << initial_bias_rotation_vector_target_.x() << ", "
           << initial_bias_rotation_vector_target_.y() << ", "
           << initial_bias_rotation_vector_target_.z() << "]\n";
    stream << "manifold_path: " << config_.manifold_path << '\n';
    stream << "manifold_source_samples: "
           << (manifold_ ? manifold_->sourceSampleCount() : 0U) << '\n';
    stream << "manifold_unique_poses: " << (manifold_ ? manifold_->size() : 0U)
           << '\n';
    stream << "exploration_profile: " << config_.exploration_profile << '\n';
    stream << "contact_probe_profile: " << config_.contact_probe_profile
           << '\n';
    stream << "exploration_start_from_current_pose: "
           << (config_.exploration_starts_from_current_pose ? "true" : "false")
           << '\n';
    stream << "exploration_probe_origin: "
           << (config_.exploration_starts_from_current_pose
                   ? "first_contact_pose"
                   : "estimated_female")
           << '\n';
    stream << "observation_duration: "
           << (bypassesExplorationAndRegistration(config_.experiment_variant)
                   ? 0.0
                   : config_.observation_duration)
           << '\n';
    stream << "post_observation_wait_duration: "
           << (bypassesExplorationAndRegistration(config_.experiment_variant)
                   ? 0.0
                   : config_.post_observation_wait_duration)
           << '\n';
    stream << "capture_protocol: fixed_10s_execute_2s_hold_v1\n";
    stream << "capture_execution_duration: " << config_.wrench_reference.capture_duration << '\n';
    stream << "capture_hold_duration: 2\n";
    stream << "capture_evaluation_window: [10, 12]\n";
    stream << "followup_motion_duration: " << config_.direct_insertion_duration
           << '\n';
    stream << "final_contact_target_force_z_attachment: "
           << config_.target_force_z_attachment << '\n';
    stream << "final_contact_capture_force_z: "
           << config_.final_contact_capture_force_z << '\n';
    stream << "final_contact_capture_debounce_duration: "
           << config_.final_contact_capture_debounce << '\n';
    stream << "final_contact_target_ramp_duration: "
           << config_.wrench_reference.axial_force_activation_duration << '\n';
    stream << "final_contact_force_hold_duration: "
           << config_.wrench_reference.axial_force_hold_duration << '\n';
    stream << "final_contact_axial_force_velocity_gain: "
           << config_.wrench_reference.axial_force_velocity_gain << '\n';
    stream << "final_contact_force_deadzone: "
           << config_.wrench_reference.axial_force_deadzone << '\n';
    stream << "final_contact_max_axial_speed: "
           << config_.wrench_reference.max_axial_speed << '\n';
    stream << "final_contact_max_axial_offset: "
           << config_.wrench_reference.max_axial_offset << '\n';
    stream << "final_contact_abort_force_norm: "
           << config_.final_contact_abort_force_norm << '\n';
    stream << "final_contact_established: "
           << (final_axial_contact_established_ ? "true" : "false") << '\n';
    stream << "task_phase: " << phaseName(phase_) << '\n';
    stream << "write_reason: " << reason << '\n';
    stream.close();
    if (!stream || std::rename(temporary_path.c_str(), path.c_str()) != 0) {
      ROS_ERROR_STREAM("contact_manifold_task: failed to finalize " << path);
      std::remove(temporary_path.c_str());
      return false;
    }
    return true;
  }

  void writeOnlineContactDatasets(const std::string &reason) const {
    if (recording_output_directory_.empty()) {
      if (!online_combined_contact_points_.empty()) {
        ROS_WARN("contact_manifold_task: online contact points are buffered, "
                 "but no trajectory recording directory is available");
      }
      return;
    }
    const std::string spiral_path =
        recording_output_directory_ + "/online_spiral_contact_data.csv";
    const std::string combined_path = recording_output_directory_ +
                                      "/online_spiral_plus_followup_contact_"
                                      "data.csv";
    const std::string registration_used_path =
        recording_output_directory_ + "/registration_used_observations.csv";
    const bool spiral_written =
        writeOnlineContactCsv(spiral_path, online_spiral_contact_points_);
    const bool combined_written =
        writeOnlineContactCsv(combined_path, online_combined_contact_points_);
    const bool registration_used_written = writeRegistrationObservationCsv(
        registration_used_path, selected_observations_);
    const bool metadata_written = writeOnlineContactMetadata(reason);
    if (spiral_written && combined_written && registration_used_written &&
        metadata_written) {
      ROS_INFO_STREAM("contact_manifold_task: wrote "
                      << online_spiral_contact_points_.size() << " spiral and "
                      << online_combined_contact_points_.size()
                      << " spiral-plus-followup contact points plus the exact "
                         "registration input to "
                      << recording_output_directory_);
    }
  }

  Eigen::Matrix4d
  attachmentTarget(const Eigen::Matrix4d &transform_base_female,
                   const Eigen::Matrix4d &transform_female_male) const {
    return transform_base_female * transform_female_male *
           docking_interface_.transform_attachment_male.inverse();
  }

  void fillRegistrationDiagnostics(
      space_assembly_msgs::ContactManifoldReference *message) const {
    message->registration_backend =
        registration_result_ready_
            ? registration_result_.registration.backend
            : registrationBackendLabel(config_.experiment_variant,
                                       config_.registration_backend);
    message->raw_observation_count =
        static_cast<std::uint32_t>(observations_.size());
    message->unique_observation_count =
        static_cast<std::uint32_t>(unique_observation_count_);
    message->selected_observation_count =
        static_cast<std::uint32_t>(selected_observations_.size());
    message->mean_projection_distance =
        registration_result_.registration.mean_projection_distance;
    message->quality_observation_count = static_cast<std::uint32_t>(
        registration_result_.registration.quality_observation_count);
    message->inlier_observation_count = static_cast<std::uint32_t>(
        registration_result_.registration.inlier_observation_count);
    message->robust_loss_initial =
        registration_result_.registration.robust_loss_initial;
    message->robust_loss_final =
        registration_result_.registration.robust_loss_final;
    message->median_eigenvalue_ratio =
        registration_result_.registration.median_eigenvalue_ratio;
    message->median_knn_distance =
        registration_result_.registration.median_knn_distance;
    message->scaled_jacobian_rank = static_cast<std::uint32_t>(
        registration_result_.registration.scaled_jacobian_rank);
    message->scaled_jacobian_condition =
        registration_result_.registration.scaled_jacobian_condition;
    message->registration_compute_time = registration_compute_time_;
    for (std::size_t axis = 0U; axis < lie::kTaskDof; ++axis) {
      message->raw_delta[axis] =
          registration_result_.raw_delta[static_cast<Eigen::Index>(axis)];
      message->applied_delta[axis] =
          registration_completed_
              ? executed_registration_delta_[static_cast<Eigen::Index>(axis)]
              : registration_result_.applied_delta[static_cast<Eigen::Index>(
                    axis)];
    }
  }

  void publishInactiveReference(bool include_registration = false) {
    space_assembly_msgs::ContactManifoldReference message;
    message.header.stamp = ros::Time::now();
    message.header.frame_id = robot_profile_.base_frame_id;
    message.method = experimentVariantName(config_.experiment_variant);
    message.experiment_variant = message.method;
    message.registration_completed = registration_completed_;
    message.task_phase = phaseName(phase_);
    message.registration_backend = registrationBackendLabel(
        config_.experiment_variant, config_.registration_backend);
    message.generation = reference_generation_;
    message.active = false;
    if (include_registration) {
      fillRegistrationDiagnostics(&message);
    }
    reference_publisher_.publish(message);
  }

  void publishReference(std::uint64_t source_frame_number) {
    const Eigen::Matrix4d transform_base_reference_attachment =
        last_reference_sample_.transform_base_reference_male *
        docking_interface_.transform_attachment_male.inverse();
    const lie::Vector6d reference_attachment_body_twist =
        lie::adjoint(docking_interface_.transform_attachment_male) *
        last_reference_sample_.reference_male_body_twist;

    space_assembly_msgs::ContactManifoldReference message;
    message.header.stamp = ros::Time::now();
    message.header.frame_id = robot_profile_.base_frame_id;
    message.method = experimentVariantName(config_.experiment_variant);
    message.experiment_variant = message.method;
    message.registration_completed = registration_completed_;
    message.task_phase = phaseName(phase_);
    message.registration_backend = registrationBackendLabel(
        config_.experiment_variant, config_.registration_backend);
    message.generation = reference_generation_;
    message.active = true;
    message.reference_pose =
        transformations::poseFromTransform(transform_base_reference_attachment);
    message.reference_body_twist.linear.x = reference_attachment_body_twist.x();
    message.reference_body_twist.linear.y = reference_attachment_body_twist.y();
    message.reference_body_twist.linear.z = reference_attachment_body_twist.z();
    message.reference_body_twist.angular.x = reference_attachment_body_twist[3];
    message.reference_body_twist.angular.y = reference_attachment_body_twist[4];
    message.reference_body_twist.angular.z = reference_attachment_body_twist[5];
    const lie::Vector6d &residual =
        last_reference_sample_.residual_wrench_reference_male;
    message.residual_wrench_reference_male.force.x = residual.x();
    message.residual_wrench_reference_male.force.y = residual.y();
    message.residual_wrench_reference_male.force.z = residual.z();
    message.residual_wrench_reference_male.torque.x = residual[3];
    message.residual_wrench_reference_male.torque.y = residual[4];
    message.residual_wrench_reference_male.torque.z = residual[5];
    message.source_frame_number = source_frame_number;
    fillRegistrationDiagnostics(&message);
    reference_publisher_.publish(message);
  }

  void setPhase(Phase phase) {
    phase_ = phase;
    std_msgs::String message;
    message.data = phaseName(phase_);
    phase_publisher_.publish(message);
    ROS_INFO_STREAM("contact_manifold_task: phase=" << message.data);
    if (phase_ == Phase::kHold || phase_ == Phase::kFailed) {
      writeOnlineContactDatasets(message.data);
    }
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  std::string interface_namespace_;
  std::string bias_set_;
  std::string bias_id_;
  Eigen::Vector3d initial_bias_translation_target_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d initial_bias_rotation_vector_target_ =
      Eigen::Vector3d::Zero();
  space_assembly_common::InterfaceNames interface_names_;
  space_assembly_common::RobotKinematicsProfile robot_profile_;
  runtime_manifold::DockingInterfaceConfig docking_interface_;
  TaskConfig config_;
  std::unique_ptr<estimation::ContactManifold> manifold_;
  std::unique_ptr<estimation::WrenchReferenceGenerator>
      wrench_reference_generator_;
  Eigen::Matrix4d transform_base_taught_female_ = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d transform_base_female_ = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d latest_transform_base_attachment_ =
      Eigen::Matrix4d::Identity();
  Eigen::Matrix4d expected_preapproach_transform_ =
      Eigen::Matrix4d::Identity();
  estimation::TransformVector observations_;
  estimation::TransformVector processed_observations_;
  estimation::TransformVector selected_observations_;
  std::vector<OnlineContactPoint> online_spiral_contact_points_;
  std::vector<OnlineContactPoint> online_combined_contact_points_;
  std::set<std::tuple<std::uint32_t, std::uint32_t, std::uint64_t>>
      seen_online_contact_identities_;
  std::set<std::pair<std::uint32_t, std::uint32_t>>
      seen_online_robot_pose_identities_;
  estimation::CorrectionResult registration_result_;
  ObservationSetMetrics registration_metrics_;
  std::future<TimedCorrectionResult> registration_future_;
  estimation::WrenchReferenceSample last_reference_sample_;
  lie::Vector6d latest_guidance_wrench_reference_male_ = lie::Vector6d::Zero();
  std::size_t unique_observation_count_ = 0U;
  double registration_compute_time_ = 0.0;
  std::uint64_t last_contact_source_frame_ = 0U;
  std::uint64_t last_guidance_source_frame_ = 0U;
  std::uint32_t reference_generation_ = 0U;
  bool has_last_contact_source_frame_ = false;
  bool has_last_guidance_source_frame_ = false;
  bool has_last_guidance_time_ = false;
  bool has_latest_guidance_wrench_ = false;
  bool final_axial_contact_established_ = false;
  bool registration_started_ = false;
  bool registration_result_ready_ = false;
  bool registration_completed_ = false;
  bool registration_correction_applied_ = false;
  lie::Vector6d executed_registration_delta_ = lie::Vector6d::Zero();
  bool has_state_ = false;
  Phase phase_ = Phase::kWaiting;
  ros::WallTime exploration_start_time_;
  ros::WallTime contact_probe_deadline_;
  ros::WallTime approach_transition_earliest_time_;
  ros::WallTime approach_deadline_;
  ros::WallTime approach_pose_reached_since_;
  ros::WallTime registration_action_earliest_time_;
  ros::WallTime last_guidance_time_;
  ros::WallTime latest_guidance_wrench_time_;
  ros::WallTime guidance_start_time_;
  ros::WallTime final_axial_contact_candidate_start_;
  ros::WallTime final_axial_contact_established_time_;
  ros::WallTime latest_state_wall_time_;
  double active_initial_approach_duration_{0.0};
  ros::Subscriber state_subscriber_;
  ros::Subscriber contact_subscriber_;
  ros::Subscriber wrench_subscriber_;
  ros::Subscriber recording_directory_subscriber_;
  ros::Publisher command_publisher_;
  ros::Publisher phase_publisher_;
  ros::Publisher reference_publisher_;
  ros::WallTimer task_timer_;
  std::string recording_output_directory_;
};

int main(int argc, char **argv) {
  ros::init(argc, argv, "contact_manifold_task");
  try {
    ContactManifoldTaskNode node(ros::NodeHandle{}, ros::NodeHandle{"~"});
    ros::spin();
  } catch (const std::exception &error) {
    ROS_FATAL_STREAM("contact_manifold_task: " << error.what());
    return 1;
  }
  return 0;
}
