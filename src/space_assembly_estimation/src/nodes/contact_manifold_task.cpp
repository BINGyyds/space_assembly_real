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
#include <thread>
#include <utility>
#include <vector>

#include <boost/property_tree/json_parser.hpp>
#include <boost/property_tree/ptree.hpp>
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
#include <std_msgs/Empty.h>
#include <space_assembly_estimation/capture_protocol.h>

#include <space_assembly_runtime/contact_manifold.h>
#include <space_assembly_runtime/trajectory.h>

#include "space_assembly_estimation/contact_manifold.h"
#include "space_assembly_estimation/registration.h"
#include <space_assembly_estimation/RegisterContactField.h>
#include <space_assembly_estimation/EvaluateCaptureAnchor.h>
#include <space_assembly_estimation/capture_anchor_binding.h>
#include <space_assembly_estimation/precomputed_capture.h>
#include <space_assembly_estimation/capture_anchor_transport.h>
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
  kPcfCompliance,
  kRacOnly,
  kCmrRac,
  kPcfRac
};
enum class PostRegistrationPolicy { kDirectInsert, kWrenchGuided };
enum class RegistrationBackend { kSymmetricCmr, kLocalNormal, kContactFieldK60 };

ExperimentVariant parseExperimentVariant(const std::string &name) {
  if (name == "compliance") {
    return ExperimentVariant::kCompliance;
  }
  if (name == "symmetric_cmr") {
    throw std::runtime_error("Symmetric CMR is an offline replay baseline; use pcf_compliance observations");
  }
  if (name == "pcf_compliance") {
    return ExperimentVariant::kPcfCompliance;
  }
  if (name == "rac_only") {
    return ExperimentVariant::kRacOnly;
  }
  if (name == "cmr_rac") return ExperimentVariant::kCmrRac;
  if (name == "pcf_rac") {
    return ExperimentVariant::kPcfRac;
  }
  throw std::runtime_error(
      "experiment_variant must be compliance, pcf_compliance, rac_only, cmr_rac, or "
      "pcf_rac");
}

std::string experimentVariantName(ExperimentVariant variant) {
  switch (variant) {
  case ExperimentVariant::kCompliance:
    return "compliance";
  case ExperimentVariant::kSymmetricCmr:
    return "symmetric_cmr";
  case ExperimentVariant::kPcfCompliance:
    return "pcf_compliance";
  case ExperimentVariant::kRacOnly:
    return "rac_only";
  case ExperimentVariant::kPcfRac:
    return "pcf_rac";
  case ExperimentVariant::kCmrRac:
    return "cmr_rac";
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
  return (variant == ExperimentVariant::kRacOnly || variant == ExperimentVariant::kCmrRac ||
          variant == ExperimentVariant::kPcfRac)
             ? PostRegistrationPolicy::kWrenchGuided
             : PostRegistrationPolicy::kDirectInsert;
}

constexpr bool appliesRegistrationCorrection(ExperimentVariant variant) {
  return variant != ExperimentVariant::kRacOnly &&
         variant != ExperimentVariant::kCompliance;
}

constexpr bool bypassesExplorationAndRegistration(ExperimentVariant variant) {
  return variant == ExperimentVariant::kCompliance;
}

static_assert(
    appliesRegistrationCorrection(ExperimentVariant::kPcfRac),
    "the complete method must apply PCF correction before RAC");
static_assert(!appliesRegistrationCorrection(ExperimentVariant::kRacOnly),
              "the RAC-only ablation must not apply pose registration");
static_assert(postRegistrationPolicyFor(ExperimentVariant::kPcfRac) ==
                  PostRegistrationPolicy::kWrenchGuided,
              "the complete method must retain wrench guidance");
static_assert(postRegistrationPolicyFor(ExperimentVariant::kRacOnly) ==
                  PostRegistrationPolicy::kWrenchGuided,
              "the RAC-only ablation must retain wrench guidance");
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
  case RegistrationBackend::kContactFieldK60:
    return "contact_field_k60";
  }
  throw std::runtime_error("unknown registration backend");
}

std::string registrationBackendLabel(ExperimentVariant variant,
                                     RegistrationBackend backend) {
  return variant == ExperimentVariant::kRacOnly ? "none_prior_information_k60" :
      (variant == ExperimentVariant::kCmrRac ? "symmetric_cmr_nearest_group6_single60" :
       bypassesExplorationAndRegistration(variant) ? "none" : registrationBackendName(backend));
}

bool isLocalNormalBackend(RegistrationBackend backend) {
  return backend == RegistrationBackend::kLocalNormal;
}

struct TaskConfig {
  ExperimentVariant experiment_variant = ExperimentVariant::kPcfRac;
  PostRegistrationPolicy post_registration_policy =
      PostRegistrationPolicy::kWrenchGuided;
  RegistrationBackend registration_backend = RegistrationBackend::kContactFieldK60;
  bool contact_field_k60 = true;
  std::string shared_probe_mode, shared_probe_path, shared_block_id;
  std::string precomputed_capture_path, precomputed_capture_block;
  std::string capture_controller = "registration_anchor";
  std::string contact_field_model_id;
  std::string contact_field_run_id;
  std::string contact_field_service = "/space_assembly/registration/contact_field_k60";
  double contact_field_timeout_s = 30.0;
  std::string manifold_path;
  std::string approach_profile = "contact_manifold_preapproach";
  std::string exploration_profile = "online_contact_probe";
  std::string contact_probe_profile = "online_contact_capture";
  bool exploration_starts_from_current_pose = false;
  double observation_duration = 20.0;
  double final_descent_duration = 5.0;
  double recovery_retract_duration = 3.0;
  double recovery_recenter_duration = 3.0;
  double recovery_settle_duration = 1.0;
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
  double preapproach_z = 0.03;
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
  private_node.param<std::string>("shared_probe_mode", config.shared_probe_mode, "");
  private_node.param<std::string>("shared_probe_path", config.shared_probe_path, "");
  private_node.param<std::string>("shared_block_id", config.shared_block_id, "");
  private_node.param<std::string>("precomputed_capture_path", config.precomputed_capture_path, "");
  private_node.param<std::string>("precomputed_capture_block", config.precomputed_capture_block, "");
  const bool precomputed = !config.precomputed_capture_path.empty();
  if (precomputed != !config.precomputed_capture_block.empty() ||
      (precomputed && (config.precomputed_capture_path.front() != '/' ||
       !config.shared_probe_mode.empty() ||
       (config.experiment_variant != ExperimentVariant::kPcfRac && config.experiment_variant != ExperimentVariant::kCmrRac))))
    throw std::runtime_error("invalid fixed capture path/block/role");
  if (!config.shared_probe_mode.empty()) {
    if (config.shared_block_id.empty() ||
        config.shared_probe_path.empty() || config.shared_probe_path.front() != '/' ||
        (config.shared_probe_mode != "collect" && config.shared_probe_mode != "reuse" && config.shared_probe_mode != "direct") ||
        (config.shared_probe_mode == "collect" && config.experiment_variant != ExperimentVariant::kPcfCompliance) ||
        ((config.shared_probe_mode == "direct") != (config.experiment_variant == ExperimentVariant::kCompliance)))
      throw std::runtime_error("invalid shared target-matrix stage/role/bundle identity");
  }
  if (config.experiment_variant == ExperimentVariant::kCmrRac && config.shared_probe_mode != "reuse" && !precomputed)
    throw std::runtime_error("CMR+RAC requires a frozen shared matrix probe");
  config.registration_backend =
      registrationBackendFor(config.experiment_variant);
  config.post_registration_policy =
      postRegistrationPolicyFor(config.experiment_variant);
  // Algorithm identity is determined by the experiment role, never independent switches.
  const bool expected_field = !precomputed && config.experiment_variant != ExperimentVariant::kCompliance;
  const std::string expected_controller = usesWrenchGuidance(config.post_registration_policy)
      ? "registration_anchor" : "none";
  private_node.param("contact_field_k60", config.contact_field_k60, expected_field);
  private_node.param<std::string>("capture_controller", config.capture_controller, expected_controller);
  if (config.contact_field_k60 != expected_field || config.capture_controller != expected_controller) {
    throw std::runtime_error("algorithm switches do not match the declared experiment role");
  }
  if (config.contact_field_k60) {
    if (bypassesExplorationAndRegistration(config.experiment_variant)) {
      throw std::runtime_error("contact_field_k60 is not used by Compliance");
    }
    private_node.param<std::string>("contact_field_model_id", config.contact_field_model_id, "");
    private_node.param<std::string>("contact_field_run_id", config.contact_field_run_id, "");
    private_node.param<std::string>("contact_field_service", config.contact_field_service, config.contact_field_service);
    private_node.param("contact_field_timeout_s", config.contact_field_timeout_s, config.contact_field_timeout_s);
    if (config.contact_field_model_id != "hardware_20260909_wrench_single60_frozen" ||
        config.contact_field_run_id.empty() || config.contact_field_run_id.size() > 80U ||
        config.contact_field_service.empty() || config.contact_field_service.front() != '/' ||
        !std::isfinite(config.contact_field_timeout_s) || config.contact_field_timeout_s <= 0.0 ||
        config.contact_field_timeout_s > 60.0) {
      throw std::runtime_error("explicit frozen contact field model/run and bounded timeout required");
    }
    config.registration_backend = RegistrationBackend::kContactFieldK60;
  }
  if (precomputed) {
    config.contact_field_model_id = capture_research::kPrecomputedModel;
    private_node.param<std::string>("contact_field_run_id", config.contact_field_run_id, "");
  }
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
  std::string capture_protocol;
  common_node.getParam("capture_protocol", capture_protocol);
  if (capture_protocol != "preapproach_fixed_18s_execute_2s_hold_v6")
    throw std::runtime_error("reload experiment.yaml: fixed preapproach 18+2 capture protocol required");
  const ros::NodeHandle final_probe_node(experiment_root,
      "trajectory/profiles/" + config.contact_probe_profile + "/spiral");
  final_probe_node.param("approach_duration", config.final_descent_duration, 5.0);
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
  spiral_node.param("retract_duration", config.recovery_retract_duration, 3.0);
  spiral_node.param("recenter_duration", config.recovery_recenter_duration, 3.0);
  spiral_node.param("settle_duration", config.recovery_settle_duration, 1.0);
  bool task_managed_recovery = false;
  spiral_node.param("task_managed_recovery", task_managed_recovery, false);
  if (!task_managed_recovery) throw std::runtime_error("online probe requires task_managed_recovery");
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
  int registration_knn_override = 0;
  private_node.param("registration_knn_neighbors", registration_knn_override, 0);
  if (registration_knn_override != 0 && registration_knn_override != 60) {
    throw std::runtime_error("registration_knn_neighbors must be 0 (configured default) or 60 (matched research comparison)");
  }
  if (registration_knn_override != 0) {
    if (bypassesExplorationAndRegistration(config.experiment_variant)) {
      throw std::runtime_error("registration K override does not apply to direct capture roles");
    }
    knn_neighbors = registration_knn_override;
  }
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
  if ((!config.shared_probe_mode.empty() || precomputed) && config.correction.alpha != 1.0) {
    throw std::runtime_error("shared matrix requires the unchanged alpha=1 execution policy");
  }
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
    wrench_guided_node.param("capture_shape_time_s",
                             config.wrench_reference.capture_shape_time_s,
                             config.wrench_reference.capture_shape_time_s);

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
  config.approach_rotation_tolerance =
      approach_rotation_tolerance_degrees * kDegreesToRadians;

  if (config.manifold_path.empty() || config.approach_profile.empty() ||
      config.exploration_profile.empty() ||
      config.contact_probe_profile.empty() ||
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
      !std::isfinite(config.recovery_retract_duration) || config.recovery_retract_duration <= 0.0 ||
      !std::isfinite(config.recovery_recenter_duration) || config.recovery_recenter_duration <= 0.0 ||
      !std::isfinite(config.recovery_settle_duration) || config.recovery_settle_duration < 0.0 ||
      !std::isfinite(config.final_descent_duration) || config.final_descent_duration <= config.trajectory_start_delay ||
      std::abs(config.final_descent_duration - 5.0) > 1e-9 ||
      std::abs(config.observation_duration - config.exploration_duration) > 1e-6 ||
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
      std::abs(config.wrench_reference.capture_duration - 18.0) > 1e-9 ||
      config.direct_insertion_duration <= 0.0 ||
      !std::isfinite(config.correction.alpha) ||
      config.correction.alpha <= 0.0 || config.correction.alpha > 1.0) {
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
  double request_round_trip_seconds = 0.0;
  double worker_processing_seconds = 0.0;
  std::string diagnostics_json;
  bool has_capture_anchor = false;
  capture_research::AnchorPayload capture_anchor;
  capture_research::AnchorBinding anchor_binding;
};

// The service transport is row-major and never carries a taught target or wrench.
constexpr const char *kContactFieldModelId = "hardware_20260909_wrench_single60_frozen";

template <typename Values>
Eigen::Matrix4d fieldMatrixFromRowMajor(const Values &values) {
  if (values.size() != 16U) {
    throw std::runtime_error("contact field transform requires 16 row-major values");
  }
  Eigen::Matrix4d transform;
  for (std::size_t row = 0U; row < 4U; ++row) {
    for (std::size_t column = 0U; column < 4U; ++column) {
      transform(row, column) = values[4U * row + column];
    }
  }
  const Eigen::Matrix3d rotation = transform.block<3, 3>(0, 0);
  if (!transform.allFinite() ||
      (transform.row(3) - Eigen::RowVector4d(0, 0, 0, 1)).cwiseAbs().maxCoeff() > 1e-8 ||
      (rotation.transpose() * rotation - Eigen::Matrix3d::Identity()).cwiseAbs().maxCoeff() > 1e-8 ||
      std::abs(rotation.determinant() - 1.0) > 1e-8) {
    throw std::runtime_error("contact field result is not finite SE(3)");
  }
  return transform;
}

void fieldSetPoseArrays(const estimation::TransformVector &observations,
                       const Eigen::Matrix4d &prior,
                       estimation::RegisterContactField::Request *request) {
  if (observations.size() < 100U || observations.size() > 10000U) {
    throw std::runtime_error("contact field requires 100--10000 selected observations");
  }
  request->observation_count = static_cast<std::uint32_t>(observations.size());
  request->observations_row_major.clear();
  request->observations_row_major.reserve(16U * observations.size());
  for (const auto &observation : observations) {
    for (std::size_t row = 0U; row < 4U; ++row) {
      for (std::size_t column = 0U; column < 4U; ++column) {
        request->observations_row_major.push_back(observation(row, column));
      }
    }
  }
  for (std::size_t row = 0U; row < 4U; ++row) {
    for (std::size_t column = 0U; column < 4U; ++column) {
      request->prior_row_major[4U * row + column] = prior(row, column);
    }
  }
}

estimation::RegistrationResult fieldValidateResponse(
    const estimation::RegisterContactField::Request &request,
    const estimation::RegisterContactField::Response &response) {
  const bool cmr = request.operation == "register_cmr";
  const bool solves = request.operation != "cache_prior";
  if ((request.operation != "register_pose" && request.operation != "cache_prior" && !cmr) ||
      response.request_id != request.request_id || response.run_id != request.run_id ||
      response.model_id != request.model_id || response.operation != request.operation ||
      response.base_frame_id != request.base_frame_id) {
    throw std::runtime_error("contact field response identity/frame mismatch");
  }
  if (!response.success) {
    throw std::runtime_error("contact field rejected request: " + response.error);
  }
  if (response.observations != request.observation_count ||
      (solves && (response.iterations == 0U || response.iterations > (cmr ? 100U : 20U))) ||
      (request.operation == "cache_prior" && (response.iterations != 0U || response.solver_seconds != 0.0 || response.final_rank != 0U)) ||
      response.solver_version != (cmr ? "symmetric_cmr_nearest_group6_single60_v1" : estimation::kPcfSolverVersion) ||
      response.registration_dof != (solves ? 6U : 0U) ||
      response.initial_guesses != (solves ? 1U : 0U) ||
      response.final_rank > response.registration_dof ||
      !std::isfinite(response.solver_seconds) || response.solver_seconds < 0.0 ||
      !std::isfinite(response.processing_seconds) || response.processing_seconds < 0.0 ||
      !std::isfinite(response.final_loss) || response.final_loss < 0.0 ||
      (response.condition_is_finite &&
       (!std::isfinite(response.final_condition) || response.final_condition < 0.0))) {
    throw std::runtime_error("contact field response has invalid diagnostics");
  }
  estimation::RegistrationResult result;
  result.transform_base_female = fieldMatrixFromRowMajor(response.estimate_row_major);
  if (request.operation == "cache_prior" &&
      (result.transform_base_female - fieldMatrixFromRowMajor(request.prior_row_major)).cwiseAbs().maxCoeff() > 1e-12) {
    throw std::runtime_error("RAC-only worker must return the unchanged visual prior");
  }
  result.backend = cmr ? "symmetric_cmr_nearest_group6_single60" :
      (request.operation == "cache_prior" ? "none_prior_information_k60" : "contact_field_k60");
  result.iterations = response.iterations;
  result.solver_version = response.solver_version;
  result.registration_dof = response.registration_dof;
  result.initial_guesses = response.initial_guesses;
  result.robust_loss_final = response.final_loss;
  result.scaled_jacobian_rank = response.final_rank;
  result.scaled_jacobian_condition = response.condition_is_finite
      ? response.final_condition : std::numeric_limits<double>::infinity();
  result.mean_projection_distance = std::numeric_limits<double>::quiet_NaN();
  // This backend has no PCA gate/inlier count. Keep those diagnostics unset;
  // sufficient_quality means input gate + finite solver output, not pose accuracy.
  result.sufficient_quality = true;
  return result;
}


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
    if (!config_.shared_probe_mode.empty() && bias_set_ != "target_matrix")
      throw std::runtime_error("shared exploration is only defined for target_matrix");
    if (config_.shared_probe_mode == "reuse") loadSharedObservations();
    if (!config_.precomputed_capture_path.empty()) {
      if (bias_set_ != "target_matrix") throw std::runtime_error("fixed capture requires target_matrix");
      capture_research::V5 mobility;
      mobility << config_.wrench_reference.force_velocity_gain, config_.wrench_reference.moment_velocity_gain;
      precomputed_capture_ = capture_research::loadPrecomputedCapture(
          config_.precomputed_capture_path, config_.precomputed_capture_block,
          experimentVariantName(config_.experiment_variant), bias_id_, robot_profile_.base_frame_id,
          transform_base_female_, malePose(0., 0., config_.insertion_z), mobility);
    }
    if (config_.precomputed_capture_path.empty() && !bypassesExplorationAndRegistration(config_.experiment_variant)) {
      manifold_ = std::make_unique<estimation::ContactManifold>(
          estimation::ContactManifold::loadCsv(config_.manifold_path));
    }
    if (config_.contact_field_k60) {
      if (!manifold_ || manifold_->sourceSampleCount() != 19843U || manifold_->size() != 19843U) {
        throw std::runtime_error("contact field backend requires the frozen 0909 offline manifold");
      }
      // Connect at call time: a persistent client created before worker startup
      // remains invalid even after waitForExistence succeeds.
      contact_field_client_ = node_handle_.serviceClient<estimation::RegisterContactField>(
          config_.contact_field_service, false);
      // Worker advertises only after frozen-model validation/preload. No trajectory
      // publishers/timer exist yet, so unavailable service fails before approach.
      if (!contact_field_client_.waitForExistence(ros::Duration(config_.contact_field_timeout_s))) {
        throw std::runtime_error("contact_field_k60 service not ready before experiment start");
      }
      if (config_.capture_controller == "registration_anchor") {
        capture_anchor_client_ = node_handle_.serviceClient<estimation::EvaluateCaptureAnchor>(
            config_.contact_field_service + "/anchor", false);
        if (!capture_anchor_client_.waitForExistence(ros::Duration(config_.contact_field_timeout_s))) {
          throw std::runtime_error("capture anchor service not ready before experiment start");
        }
      }
      ROS_INFO_STREAM("contact_manifold_task: field=contact_field_k60; system="
                      << experimentVariantName(config_.experiment_variant));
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
    cancel_publisher_ = public_node.advertise<std_msgs::Empty>(
        interface_names_.controller_cancel, 1, false);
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
          "contact_manifold_task: direct capture bypasses manifold loading, "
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
    kResetRetract,
    kPrepared,
    kContactProbe,
    kExplore,
    kRegister,
    kPreCaptureAlign,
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
    private_node_handle_.param("camera_bias_scale", camera_bias_scale_, 1.0);
    Eigen::Matrix4d transform_target_bias = Eigen::Matrix4d::Identity();
    if (!runtime_manifold::loadBenchmarkTargetBiasTransform(
            experiment_node, robot_profile_.base_frame_id,
            transform_base_aligned_attachment, transform_base_taught_female_,
            requested_bias_set, requested_bias_id, &bias_set_, &bias_id_,
            &transform_target_bias, &detail, camera_bias_scale_)) {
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
    if (phase_ == Phase::kHold || phase_ == Phase::kFailed || phase_ == Phase::kPrepared) {
      writeOnlineContactDatasets("recording_directory_available");
    }
  }

  void taskTimerCallback(const ros::WallTimerEvent &) {
    if (phase_ == Phase::kPrepared) { publishInactiveReference(); return; }
    if (phase_ == Phase::kResetRetract) {
      if (preCapturePoseReady()) startApproach();
      return;
    }
    if (phase_ == Phase::kHold) {
      // Preserve the same reference through the evaluation window. The inner
      // position controller otherwise expires the last message after 0.5 s.
      // No generator update, force integration, or new target is permitted here.
      last_reference_sample_.reference_male_body_twist.setZero();
      publishReference(last_guidance_source_frame_);
      return;
    }
    if (phase_ == Phase::kWaiting) {
      if (!has_state_ || command_publisher_.getNumSubscribers() == 0U) {
        return;
      }
      if (!config_.shared_probe_mode.empty() || !config_.precomputed_capture_path.empty()) {
        if ((ros::WallTime::now() - latest_state_wall_time_).toSec() > kMaxFreshStateAge) return;
        // Unload vertically at the current lateral pose/attitude before recentering.
        capture_approach_frame_ = transform_base_female_;
        Eigen::Matrix4d local = capture_approach_frame_.inverse() *
            latest_transform_base_attachment_ * docking_interface_.transform_attachment_male;
        local(2,3) = std::max(local(2,3), config_.preapproach_z);
        commandPreCapturePose(capture_approach_frame_ * local,
            config_.recovery_retract_duration, "shared_matrix_reset_retract");
        setPhase(Phase::kResetRetract);
        publishInactiveReference();
      } else startApproach();
      return;
    }
    if (phase_ == Phase::kApproach) {
      updateApproach();
      return;
    }
    if (phase_ == Phase::kContactProbe) {
      if (precontact_wrench_time_.isZero() ||
          (ros::WallTime::now() - precontact_wrench_time_).toSec() > kMaxFreshStateAge) {
        ROS_ERROR("contact_manifold_task: final descent lost fresh paired wrench");
        setPhase(Phase::kFailed);
        publishInactiveReference(true);
        return;
      }
      // Contact may start adjustment early, but missing contact never delays
      // activation beyond the five-second nominal motion deadline.
      if ((ros::WallTime::now() - final_descent_start_time_).toSec() >=
          config_.final_descent_duration && latest_precontact_message_) {
        startFinalContactReference(*latest_precontact_message_, false);
        return;
      }
      if (ros::WallTime::now() >= contact_probe_deadline_) {
        ROS_ERROR_STREAM(
            "contact_manifold_task: fixed capture window ended after "
            << config_.wrench_reference.capture_duration
            << " s from preapproach without valid contact; stopping the trial");
        setPhase(Phase::kFailed);
        publishInactiveReference();
      }
      return;
    }
    if (phase_ == Phase::kPreCaptureAlign) {
      if (preCapturePoseReady()) {
        if (config_.shared_probe_mode == "collect") {
          setPhase(Phase::kPrepared);
          publishInactiveReference();
        } else startContactProbe();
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
    capture_approach_frame_ = transform_base_female_;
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
    command.camera_bias_scale = camera_bias_scale_;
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
    if (!config_.precomputed_capture_path.empty()) {
      activatePrecomputedCapture();
    } else if (bypassesExplorationAndRegistration(config_.experiment_variant)) {
      ROS_INFO_STREAM(
          "contact_manifold_task: preapproach pose settled, "
          "translation_error="
          << 1000.0 * translation_error << " mm, rotation_error="
          << rotation_error / kDegreesToRadians
          << " deg; starting contact-only descent before Compliance capture");
      resetRunData();
      recovery_base_male_ = estimation::commonPreCapturePose(
          capture_approach_frame_, config_.preapproach_z);
      recovery_transition_earliest_time_ = now;
      recovery_deadline_ = now + ros::WallDuration(config_.approach_timeout_margin);
      recovery_pose_reached_since_ = ros::WallTime{};
      setPhase(Phase::kPreCaptureAlign);
      publishInactiveReference();
    } else if (config_.shared_probe_mode == "reuse") {
      resetRunData();
      observations_ = shared_observations_;
      startRegistration();  // consumes frozen solver outputs, never explores or solves again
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

  bool validPairedContactPose(const space_assembly_msgs::ContactState &message) const {
    const auto &pose = message.paired_tcp_pose.pose;
    const Eigen::Vector3d position(pose.position.x, pose.position.y, pose.position.z);
    const Eigen::Vector4d quaternion(pose.orientation.w, pose.orientation.x,
                                      pose.orientation.y, pose.orientation.z);
    return message.valid && !message.header.stamp.isZero() &&
        !message.paired_tcp_pose.header.stamp.isZero() &&
        message.paired_tcp_pose.header.frame_id == robot_profile_.base_frame_id &&
        std::isfinite(message.force_norm) && position.allFinite() && quaternion.allFinite() &&
        std::abs(quaternion.norm() - 1.0) <= 1e-8;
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
    if (phase_ == Phase::kExplore && !has_first_contact_pose_ &&
        message->paired_tcp_pose.header.stamp >= exploration_command_stamp_ &&
        validPairedContactPose(*message)) {
      first_contact_base_male_ =
          transformations::transformFromPose(message->paired_tcp_pose.pose) *
          docking_interface_.transform_attachment_male;
      has_first_contact_pose_ = true;
    }
    if (phase_ == Phase::kContactProbe || phase_ == Phase::kPreCaptureAlign ||
        phase_ == Phase::kRegister || phase_ == Phase::kDirectInsert ||
        phase_ == Phase::kGuide || phase_ == Phase::kHold) {
      // ContactState records observations only. The global clock starts at
      // preapproach; fresh axial wrench may activate adjustment before 5 s.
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
    // Shared input boundary for both RN and contact_field_k60. Previously the
    // archive rejected bad frames only after observations_ had accepted them.
    if (!validPairedContactPose(*message)) {
      ROS_WARN_STREAM_THROTTLE(1.0, "contact_manifold_task: reject invalid paired pose/frame before solver input");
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

  void activatePrecomputedCapture() {
    resetRunData();
    const auto &fixed = precomputed_capture_;
    auto &reg = registration_result_.registration;
    reg.transform_base_female = fixed.anchor.applied_target;
    reg.backend = registrationBackendLabel(config_.experiment_variant, config_.registration_backend);
    reg.solver_version = fixed.solver_version;
    reg.iterations = fixed.iterations;
    reg.registration_dof = 6;
    reg.initial_guesses = 1;
    reg.quality_observation_count = fixed.observations;
    registration_prior_base_target_ = fixed.prior;
    registration_result_.estimated_transform_base_female = fixed.anchor.applied_target;
    registration_result_.corrected_transform_base_female = fixed.anchor.applied_target;
    registration_result_.raw_delta = lie::logTransform(fixed.prior.inverse() * fixed.anchor.applied_target);
    registration_result_.applied_delta = registration_result_.raw_delta;
    executed_registration_delta_ = registration_result_.applied_delta;
    transform_base_female_ = fixed.anchor.applied_target;
    capture_anchor_payload_ = fixed.anchor;
    capture_anchor_binding_ = fixed.binding;
    has_capture_anchor_ = true;
    registration_result_ready_ = registration_completed_ = registration_correction_applied_ = true;
    contact_field_request_id_ = fixed.anchor.anchor_id;
    contact_field_status_ = "precomputed";
    contact_field_diagnostics_json_ = "{\"source\":\"precomputed\",\"registration_recomputed\":false}";
    // Already at the common prior start. Wait for fresh unloaded state before descent.
    recovery_base_male_ = estimation::commonPreCapturePose(capture_approach_frame_, config_.preapproach_z);
    recovery_transition_earliest_time_ = ros::WallTime::now();
    recovery_deadline_ = recovery_transition_earliest_time_ + ros::WallDuration(config_.approach_timeout_margin);
    recovery_pose_reached_since_ = ros::WallTime{};
    setPhase(Phase::kPreCaptureAlign);
    publishInactiveReference(true);
  }

  void resetRunData() {
    has_first_contact_pose_ = false;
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

  bool preCapturePoseReady() {
    const ros::WallTime now = ros::WallTime::now();
    if (now < recovery_transition_earliest_time_) return false;
    const Eigen::Matrix4d actual = latest_transform_base_attachment_ *
        docking_interface_.transform_attachment_male;
    const bool ready = has_state_ &&
        (now - latest_state_wall_time_).toSec() <= kMaxFreshStateAge &&
        !precontact_wrench_time_.isZero() &&
        (now - precontact_wrench_time_).toSec() <= kMaxFreshStateAge &&
        precontact_force_norm_ < config_.final_contact_capture_force_z &&
        (actual.block<3, 1>(0, 3) - recovery_base_male_.block<3, 1>(0, 3)).norm() <= 0.0005 &&
        lie::logRotation(recovery_base_male_.block<3, 3>(0, 0).transpose() *
                         actual.block<3, 3>(0, 0)).norm() <= 0.5 * kDegreesToRadians;
    if (!ready) recovery_pose_reached_since_ = ros::WallTime{};
    else if (recovery_pose_reached_since_.isZero()) recovery_pose_reached_since_ = now;
    if (ready && (now - recovery_pose_reached_since_).toSec() >= config_.recovery_settle_duration)
      return true;
    if (now >= recovery_deadline_) {
      ROS_ERROR("contact_manifold_task: pre-capture pose/unloaded-wrench gate timed out");
      setPhase(Phase::kFailed);
      publishInactiveReference(true);
    }
    return false;
  }

  void commandPreCapturePose(const Eigen::Matrix4d &pose, double minimum_duration,
                             const std::string &command_id) {
    const Eigen::Matrix4d attachment = pose * docking_interface_.transform_attachment_male.inverse();
    const double duration = space_assembly_runtime::adaptiveQuinticDuration(
        latest_transform_base_attachment_, attachment, minimum_duration,
        config_.transfer_max_duration, config_.transfer_max_translation_speed,
        config_.transfer_max_rotation_speed);
    space_assembly_msgs::TrajectoryCommand command;
    command.header.stamp = ros::Time::now();
    command.header.frame_id = robot_profile_.base_frame_id;
    command.command_id = command_id;
    command.mode = space_assembly_msgs::TrajectoryCommand::MODE_MULTI_CARTESIAN;
    command.target_type = space_assembly_msgs::TrajectoryCommand::TARGET_TYPE_ABSOLUTE;
    command.hold_last_point = true;
    space_assembly_msgs::CartesianWaypoint waypoint;
    waypoint.pose = transformations::poseFromTransform(attachment);
    waypoint.duration_from_previous = ros::Duration(duration);
    command.waypoints.push_back(waypoint);
    recovery_base_male_ = pose;
    recovery_transition_earliest_time_ = ros::WallTime::now() +
        ros::WallDuration(config_.trajectory_start_delay + duration);
    recovery_deadline_ = recovery_transition_earliest_time_ +
        ros::WallDuration(config_.recovery_settle_duration + config_.approach_timeout_margin);
    recovery_pose_reached_since_ = ros::WallTime{};
    command_publisher_.publish(command);
  }

  void startContactProbe() {
    // All roles start at the same prior pose, then move toward their adopted
    // target. This command starts the shared 18 s execution + 2 s hold clock.
    space_assembly_msgs::TrajectoryCommand command;
    command.header.stamp = ros::Time::now();
    command.header.frame_id = robot_profile_.base_frame_id;
    command.command_id = "contact_manifold_final_descent";
    command.mode = space_assembly_msgs::TrajectoryCommand::MODE_MULTI_CARTESIAN;
    command.target_type = space_assembly_msgs::TrajectoryCommand::TARGET_TYPE_ABSOLUTE;
    command.hold_last_point = true;
    const Eigen::Matrix4d male_attachment = docking_interface_.transform_attachment_male.inverse();
    space_assembly_msgs::CartesianWaypoint waypoint;
    waypoint.pose = transformations::poseFromTransform(
        transform_base_female_ * malePose(0.0, 0.0, config_.insertion_z) * male_attachment);
    // Include planner startup delay in the nominal five-second budget.
    waypoint.duration_from_previous = ros::Duration(
        config_.final_descent_duration - config_.trajectory_start_delay);
    command.waypoints.push_back(waypoint);
    final_descent_gate_.begin(command.header.stamp.toSec() + config_.trajectory_start_delay,
        config_.final_contact_capture_force_z, config_.final_contact_capture_debounce);
    final_descent_start_time_ = ros::WallTime::now();
    contact_probe_deadline_ = final_descent_start_time_ + ros::WallDuration(config_.wrench_reference.capture_duration);
    command_publisher_.publish(command);
    setPhase(Phase::kContactProbe);
    publishInactiveReference(true);
    ROS_INFO_STREAM("contact_manifold_task: final descent; adjustment starts by 5 s or earlier after Fz threshold "
                    << config_.final_contact_capture_force_z << " N persists for "
                    << config_.final_contact_capture_debounce << " s; common execution deadline="
                    << config_.wrench_reference.capture_duration << " s from preapproach");
  }

  void startExploration() {
    resetRunData();

    space_assembly_msgs::TrajectoryCommand command;
    command.header.stamp = ros::Time::now();
    command.header.frame_id = robot_profile_.base_frame_id;
    exploration_command_stamp_ = command.header.stamp;
    command.command_id = "contact_manifold_explore";
    command.mode = space_assembly_msgs::TrajectoryCommand::MODE_PROFILE;
    command.profile_name = config_.exploration_profile;
    command.bias_set = bias_set_;
    command.bias_id = bias_id_;
    command.camera_bias_scale = camera_bias_scale_;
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

  void loadSharedObservations() {
    boost::property_tree::ptree tree;
    boost::property_tree::read_json(config_.shared_probe_path, tree);
    const auto &content = tree.get_child("content");
    if (content.get<std::string>("identity.schema") != "shared_target_matrix_probe_v1" ||
        content.get<std::string>("identity.block_id") != config_.shared_block_id ||
        content.get<std::string>("identity.bias_id") != bias_id_ ||
        content.get<std::string>("identity.base_frame") != robot_profile_.base_frame_id)
      throw std::runtime_error("shared probe block/bias/frame mismatch");
    const auto read_matrix = [](const boost::property_tree::ptree &values) {
      if (values.size() != 16U) throw std::runtime_error("shared probe matrix must have 16 values");
      boost::array<double,16> array{};
      std::size_t index = 0;
      for (const auto &value : values) array[index++] = value.second.get_value<double>();
      return fieldMatrixFromRowMajor(array);
    };
    const Eigen::Matrix4d prior = read_matrix(content.get_child("prior_row_major"));
    if ((prior - transform_base_female_).cwiseAbs().maxCoeff() > 1e-12)
      throw std::runtime_error("shared probe visual prior differs from this trial");
    for (const auto &entry : content.get_child("observations_row_major"))
      shared_observations_.push_back(read_matrix(entry.second));
    if (shared_observations_.size() < config_.minimum_registration_observations || shared_observations_.size() > 10000U)
      throw std::runtime_error("invalid shared observation count");
  }

  void startRegistration() {
    const bool reuse = config_.shared_probe_mode == "reuse";
    if ((!reuse && !has_first_contact_pose_) || !has_state_ ||
        (ros::WallTime::now() - latest_state_wall_time_).toSec() > kMaxFreshStateAge) {
      ROS_ERROR("contact_manifold_task: missing first-contact pose or fresh state; recovery/capture cancelled");
      setPhase(Phase::kFailed);
      publishInactiveReference(true);
      return;
    }
    // Lift without changing lateral pose or attitude while the estimate is
    // computed. Only after unloading do we align above the adopted target.
    if (reuse) {
      recovery_base_male_ = estimation::commonPreCapturePose(capture_approach_frame_, config_.preapproach_z);
      recovery_transition_earliest_time_ = ros::WallTime::now();
      recovery_deadline_ = recovery_transition_earliest_time_ + ros::WallDuration(config_.approach_timeout_margin);
      recovery_pose_reached_since_ = ros::WallTime{};
    } else {
      Eigen::Matrix4d lift_local = capture_approach_frame_.inverse() *
          latest_transform_base_attachment_ * docking_interface_.transform_attachment_male;
      lift_local(2, 3) = std::max(config_.preapproach_z, lift_local(2, 3) + 0.005);
      commandPreCapturePose(capture_approach_frame_ * lift_local,
                            config_.recovery_retract_duration, "contact_manifold_retract");
    }
    // 两种配准方法使用完全相同的力门控、位姿变化去重和全部有效点；
    // 对比只改变配准目标，不再保留旧基线的60点覆盖采样差异。
    processed_observations_ = reuse ? shared_observations_ : estimation::filterObservationsByPoseChange(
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
    registration_prior_base_target_ = initial_transform_base_female;
    try {
      if (config_.contact_field_k60) {
        estimation::RegisterContactField service;
        auto &request = service.request;
        request.run_id = config_.contact_field_run_id;
        request.request_id = request.run_id + "/" + std::to_string(ros::WallTime::now().toNSec());
        contact_field_request_id_ = request.request_id;
        contact_field_status_ = "pending";
        contact_field_error_.clear();
        request.model_id = kContactFieldModelId;
        request.operation = appliesRegistrationCorrection(config_.experiment_variant)
            ? "register_pose" : "cache_prior";
        if (config_.experiment_variant == ExperimentVariant::kCmrRac) request.operation = "register_cmr";
        request.coordinate_convention = "base_T_male__base_T_target";
        request.target_definition = "taught_female_with_aligned_male_identity";
        request.units = "m_rad";
        request.base_frame_id = robot_profile_.base_frame_id;
        fieldSetPoseArrays(selected_observations, initial_transform_base_female, &request);
        contact_field_deadline_ = ros::WallTime::now() + ros::WallDuration(config_.contact_field_timeout_s);
        ros::ServiceClient client = contact_field_client_;
        ros::ServiceClient anchor_client = capture_anchor_client_;
        const bool request_anchor = config_.capture_controller == "registration_anchor";
        const Eigen::Matrix4d anchor_goal = malePose(0.0, 0.0, config_.insertion_z);
        capture_research::V5 anchor_mobility;
        anchor_mobility << config_.wrench_reference.force_velocity_gain,
            config_.wrench_reference.moment_velocity_gain;
        // A packaged_task future does not block its destructor after timeout.
        // The detached transport owns only copies, never `this` or robot state.
        // A late reply cannot publish or apply a target; the main state machine
        // has already discarded this future and entered Failed.
        std::packaged_task<TimedCorrectionResult()> task(
            [client, service, initial_transform_base_female, correction_options, anchor_client,
             request_anchor, anchor_goal, anchor_mobility]() mutable {
              const auto start = std::chrono::steady_clock::now();
              if (!client.call(service)) {
                throw std::runtime_error("contact field ROS service transport failed");
              }
              const auto registration = fieldValidateResponse(service.request, service.response);
              TimedCorrectionResult timed;
              if (service.request.operation == "cache_prior") {
                timed.correction.registration = registration;
                timed.correction.estimated_transform_base_female = initial_transform_base_female;
                timed.correction.corrected_transform_base_female = initial_transform_base_female;
                timed.correction.raw_delta.setZero();
                timed.correction.applied_delta.setZero();
              } else {
                timed.correction = estimation::applyRegistrationCorrection(
                    initial_transform_base_female, registration, correction_options);
              }
              if (request_anchor) {
                estimation::EvaluateCaptureAnchor anchor_service;
                auto &ar = anchor_service.request;
                ar.request_id = service.request.request_id + "/anchor";
                ar.registration_request_id = service.request.request_id;
                ar.observation_token = service.response.observation_token;
                ar.run_id = service.request.run_id;
                ar.model_id = service.request.model_id;
                ar.coordinate_convention = service.request.coordinate_convention;
                ar.target_definition = service.request.target_definition;
                ar.units = service.request.units;
                ar.base_frame_id = service.request.base_frame_id;
                for (std::size_t i = 0; i < 16U; ++i) {
                  ar.applied_target_row_major[i] =
                      timed.correction.corrected_transform_base_female(i / 4U, i % 4U);
                }
                if (!anchor_client.call(anchor_service)) {
                  throw std::runtime_error("capture anchor ROS service transport failed");
                }
                timed.capture_anchor = capture_research::validateAnchorResponse(
                    ar, anchor_service.response, service.request.observation_count);
                timed.anchor_binding = capture_research::bindCaptureAnchor(
                    timed.capture_anchor.information_target6, anchor_goal, anchor_mobility);
                timed.has_capture_anchor = true;
              }
              timed.compute_time = service.response.solver_seconds;
              timed.worker_processing_seconds = service.response.processing_seconds;
              timed.request_round_trip_seconds = std::chrono::duration<double>(
                  std::chrono::steady_clock::now() - start).count();
              timed.diagnostics_json = service.response.diagnostics_json;
              return timed;
            });
        registration_future_ = task.get_future();
        std::thread(std::move(task)).detach();
      } else {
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
      }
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
                    << " observations; registration runs in the background during retraction");
  }

  void finishRegistration() {
    const bool retracted_and_unloaded = preCapturePoseReady();
    if (phase_ == Phase::kFailed) return;
    if (config_.contact_field_k60 && !registration_result_ready_ &&
        ros::WallTime::now() >= contact_field_deadline_) {
      ROS_ERROR_STREAM("contact_field_k60 request timed out: " << contact_field_request_id_
                       << "; no correction/capture and no fallback");
      contact_field_status_ = "timeout";
      contact_field_error_ = "request deadline reached before result consumption";
      registration_future_ = std::future<TimedCorrectionResult>();
      setPhase(Phase::kFailed);
      publishInactiveReference(true);
      return;
    }
    if (!registration_result_ready_) {
      if (!registration_future_.valid()) {
        ROS_ERROR("contact_manifold_task: registration future is invalid");
        setPhase(Phase::kFailed);
        publishInactiveReference(true);
        return;
      }
      if (registration_future_.wait_for(std::chrono::seconds(0)) !=
          std::future_status::ready) {
        if (ros::WallTime::now() >= recovery_transition_earliest_time_) {
          ROS_WARN_STREAM_THROTTLE(
              1.0, "contact_manifold_task: registration exceeded the shared "
                   "retract interval; holding until the result is ready");
        }
        return;
      }
      try {
        TimedCorrectionResult timed_result = registration_future_.get();
        registration_result_ = std::move(timed_result.correction);
        registration_compute_time_ = timed_result.compute_time;
        contact_field_round_trip_seconds_ = timed_result.request_round_trip_seconds;
        contact_field_worker_processing_seconds_ = timed_result.worker_processing_seconds;
        contact_field_diagnostics_json_ = std::move(timed_result.diagnostics_json);
        if (config_.capture_controller == "registration_anchor") {
          if (!timed_result.has_capture_anchor) {
            throw std::runtime_error("registration completed without required capture anchor");
          }
          capture_anchor_payload_ = std::move(timed_result.capture_anchor);
          capture_anchor_binding_ = std::move(timed_result.anchor_binding);
          has_capture_anchor_ = true;
        }
        if (config_.contact_field_k60) contact_field_status_ = "ok";
        registration_result_ready_ = true;
      } catch (const std::exception &error) {
        if (config_.contact_field_k60) {
          contact_field_status_ = "service_error";
          contact_field_error_ = error.what();
        }
        ROS_ERROR_STREAM("contact_manifold_task: registration failed safely: "
                         << error.what());
        setPhase(Phase::kFailed);
        publishInactiveReference(true);
        return;
      }

      if (!registration_result_.registration.sufficient_quality) {
        ROS_ERROR_STREAM("contact_manifold_task: contact field result failed quality checks; capture cancelled");
        setPhase(Phase::kFailed);
        publishInactiveReference(true);
        return;
      }
    }

    if (!retracted_and_unloaded) return;

    const estimation::CorrectionResult &result = registration_result_;
    registration_correction_applied_ =
        config_.shared_probe_mode != "collect" && appliesRegistrationCorrection(config_.experiment_variant);
    executed_registration_delta_.setZero();
    if (registration_correction_applied_) {
      transform_base_female_ = result.corrected_transform_base_female;
      executed_registration_delta_ = result.applied_delta;
    }
    registration_completed_ = registration_correction_applied_;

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

    const Eigen::Matrix4d pre_capture = estimation::commonPreCapturePose(
        capture_approach_frame_, config_.preapproach_z);
    commandPreCapturePose(pre_capture, config_.recovery_recenter_duration,
                          "contact_manifold_return_common_preapproach");
    setPhase(Phase::kPreCaptureAlign);
    publishInactiveReference(true);
  }

  void startFinalContactReference(const space_assembly_msgs::FtWrenchStamped &contact,
                                  bool confirmed_contact = true) {
    const ros::WallTime now = ros::WallTime::now();
    const double descent_elapsed = (now - final_descent_start_time_).toSec();
    const double remaining = estimation::remainingCaptureBudget(
        descent_elapsed, config_.wrench_reference.capture_duration);
    if (remaining <= 0.0) {
      setPhase(Phase::kFailed);
      publishInactiveReference(true);
      return;
    }
    auto reference_config = config_.wrench_reference;
    reference_config.capture_duration = remaining;
    reference_config.motion_duration = std::min(remaining, std::max(0.001,
        config_.final_descent_duration - descent_elapsed));
    wrench_reference_generator_ = std::make_unique<estimation::WrenchReferenceGenerator>(reference_config);
    const Phase phase = usesWrenchGuidance(config_.post_registration_policy)
        ? Phase::kGuide : Phase::kDirectInsert;
    // Early contact starts from its paired actual pose; the timed no-contact
    // switch retains the planned terminal reference.
    const Eigen::Matrix4d measured_attachment =
        transformations::transformFromPose(contact.paired_tcp_pose.pose);
    const Eigen::Matrix4d measured_male = measured_attachment *
        docking_interface_.transform_attachment_male;
    // At the timed switch preserve the planned terminal reference; do not
    // replace the goal by an off-target measured pose when contact is absent.
    const Eigen::Matrix4d transform_base_reference_male = confirmed_contact
        ? measured_male : transform_base_female_ * malePose(0.0, 0.0, config_.insertion_z);
    if (confirmed_contact) final_contact_base_male_ = measured_male;
    const lie::Vector6d initial_wrench = transformations::wrenchInTargetFrame(
        transform_base_reference_male.inverse() * measured_attachment,
        transformations::vectorFromWrench(contact.wrench));
    if (config_.capture_controller == "registration_anchor") {
      try {
        if (!has_capture_anchor_ ||
            (capture_anchor_payload_.applied_target - transform_base_female_).cwiseAbs().maxCoeff() > 1e-12) {
          throw std::runtime_error("capture anchor does not match the actual applied target");
        }
        if (recording_output_directory_.empty()) {
          throw std::runtime_error("capture anchor requires the recorder directory before capture");
        }
        wrench_reference_generator_->enableResearchRegistrationAnchor(
            capture_anchor_binding_.stiffness, capture_anchor_payload_.anchor_id);
        openCaptureAnchorLog();
      } catch (const std::exception &error) {
        ROS_ERROR_STREAM("contact_manifold_task: capture anchor binding rejected: " << error.what());
        setPhase(Phase::kFailed);
        publishInactiveReference(true);
        return;
      }
    }
    wrench_reference_generator_->reset(transform_base_female_,
                                       transform_base_reference_male,
                                       malePose(0.0, 0.0, config_.insertion_z));
    last_reference_sample_ = wrench_reference_generator_->update(
        0.0, 0.0, initial_wrench, true, confirmed_contact, 0.0);
    ++reference_generation_;
    if (reference_generation_ == 0U) {
      ++reference_generation_;
    }
    has_last_guidance_source_frame_ = true;
    last_guidance_source_frame_ = contact.source_frame_number;
    has_last_guidance_time_ = true;
    has_latest_guidance_wrench_ = true;
    latest_guidance_wrench_reference_male_ = initial_wrench;
    latest_guidance_wrench_attachment_ = transformations::vectorFromWrench(contact.wrench);
    latest_guidance_transform_base_attachment_ = transformations::transformFromPose(contact.paired_tcp_pose.pose);
    latest_guidance_source_stamp_ = contact.header.stamp;
    latest_guidance_pose_stamp_ = contact.paired_tcp_pose.header.stamp;
    final_axial_contact_established_ = confirmed_contact;
    final_axial_contact_established_time_ = confirmed_contact ? now : ros::WallTime{};
    force_quality_since_ = ros::WallTime{};
    force_quality_last_ = ros::WallTime{};
    force_quality_max_duration_ = 0.0;
    guidance_start_time_ = now;
    last_guidance_time_ = latest_guidance_wrench_time_ = guidance_start_time_;
    final_descent_elapsed_ = (guidance_start_time_ - final_descent_start_time_).toSec();
    setPhase(phase);
    publishReference(contact.source_frame_number);
    ROS_INFO_STREAM(
        "contact_manifold_task: "
        << experimentVariantName(config_.experiment_variant)
        << " starts fixed-budget adjustment; confirmed_contact=" << confirmed_contact
        << ", target Fz(attachment)="
        << config_.target_force_z_attachment
        << " N, capture=" << config_.final_contact_capture_force_z << " N for "
        << config_.final_contact_capture_debounce << " s, policy="
        << postRegistrationPolicyName(config_.post_registration_policy));
  }

  void
  wrenchCallback(const space_assembly_msgs::FtWrenchStampedConstPtr &message) {
    if (message && message->header.frame_id == robot_profile_.tcp.frame_id &&
        message->paired_tcp_pose.header.frame_id == robot_profile_.base_frame_id) {
      const auto &pose = message->paired_tcp_pose.pose;
      const Eigen::Vector3d p(pose.position.x, pose.position.y, pose.position.z);
      const Eigen::Vector4d r(pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
      const auto w = transformations::vectorFromWrench(message->wrench);
      const ros::Time received = ros::Time::now();
      const bool fresh = !received.isZero() && !message->header.stamp.isZero() &&
          !message->paired_tcp_pose.header.stamp.isZero() &&
          p.allFinite() && r.allFinite() && std::abs(r.norm() - 1.) <= 1e-8 && w.allFinite() &&
          (received - message->header.stamp).toSec() <= kMaxFreshStateAge &&
          (received - message->paired_tcp_pose.header.stamp).toSec() <= kMaxFreshStateAge &&
          (message->header.stamp - received).toSec() <= 0.001 &&
          (message->paired_tcp_pose.header.stamp - received).toSec() <= 0.001;
      if (fresh) {
        precontact_wrench_time_ = ros::WallTime::now();
        precontact_force_norm_ = w.head<3>().norm();
        latest_precontact_message_ = message;
      }
      if ((phase_ == Phase::kDirectInsert || phase_ == Phase::kGuide) &&
          !final_axial_contact_established_ && fresh && final_descent_gate_.observe(
              received.toSec(), message->header.stamp.toSec(),
              message->paired_tcp_pose.header.stamp.toSec(), message->source_frame_number,
              std::copysign(1.0, config_.target_force_z_attachment) * w.z())) {
        final_axial_contact_established_ = true;
        final_axial_contact_established_time_ = ros::WallTime::now();
        final_contact_base_male_ = transformations::transformFromPose(message->paired_tcp_pose.pose) *
            docking_interface_.transform_attachment_male;
        // Only the force ramp starts here. The common execution clock is unchanged.
      }
      if (phase_ == Phase::kResetRetract || phase_ == Phase::kRegister || phase_ == Phase::kPreCaptureAlign || phase_ == Phase::kContactProbe) {
        if (fresh && precontact_force_norm_ >= config_.final_contact_abort_force_norm) {
          ROS_ERROR("contact_manifold_task: force limit exceeded during capture preparation");
          setPhase(Phase::kFailed);
          publishInactiveReference(true);
          return;
        }
        if (phase_ == Phase::kContactProbe && fresh && final_descent_gate_.observe(
                received.toSec(), message->header.stamp.toSec(),
                message->paired_tcp_pose.header.stamp.toSec(), message->source_frame_number,
                std::copysign(1.0, config_.target_force_z_attachment) * w.z())) {
          startFinalContactReference(*message);
        }
        return;
      }
    }
    if (phase_ == Phase::kHold && message != nullptr &&
        message->header.frame_id == robot_profile_.tcp.frame_id) {
      const lie::Vector6d wrench = transformations::vectorFromWrench(message->wrench);
      if (!wrench.allFinite() || wrench.head<3>().norm() >= config_.final_contact_abort_force_norm) {
        ROS_ERROR("contact_manifold_task: hold force exceeded the shared abort condition");
        setPhase(Phase::kFailed);
        publishInactiveReference(true);
      }
      return;
    }
    if ((phase_ != Phase::kDirectInsert && phase_ != Phase::kGuide) ||
        message == nullptr ||
        message->header.frame_id != robot_profile_.tcp.frame_id ||
        message->paired_tcp_pose.header.frame_id !=
            robot_profile_.base_frame_id ||
        (has_last_guidance_source_frame_ &&
         message->source_frame_number == last_guidance_source_frame_)) {
      return;
    }
    if (config_.capture_controller == "registration_anchor") {
      const auto &pose = message->paired_tcp_pose.pose;
      const Eigen::Vector3d position(pose.position.x, pose.position.y, pose.position.z);
      const Eigen::Vector4d quaternion(pose.orientation.w, pose.orientation.x,
                                       pose.orientation.y, pose.orientation.z);
      const ros::Time received = ros::Time::now();
      const auto &force_stamp = message->header.stamp;
      const auto &pose_stamp = message->paired_tcp_pose.header.stamp;
      if (received.isZero() || force_stamp.isZero() || pose_stamp.isZero() ||
          !position.allFinite() || !quaternion.allFinite() ||
          std::abs(quaternion.norm() - 1.0) > 1e-8 ||
          !transformations::vectorFromWrench(message->wrench).allFinite() ||
          (received - force_stamp).toSec() > kMaxFreshStateAge ||
          (received - pose_stamp).toSec() > kMaxFreshStateAge ||
          (force_stamp - received).toSec() > 0.001 ||
          (pose_stamp - received).toSec() > 0.001 ||
          (has_last_guidance_source_frame_ &&
           message->source_frame_number <= last_guidance_source_frame_)) {
        ROS_WARN_STREAM_THROTTLE(1.0, "contact_manifold_task: ignoring invalid/stale paired capture wrench");
        return;
      }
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
    // Quality is measured from fresh, unique samples, not inferred from elapsed time.
    if (final_axial_contact_established_ &&
        (now - final_axial_contact_established_time_).toSec() >=
            config_.wrench_reference.axial_force_activation_duration &&
        std::abs(wrench_attachment.z() - config_.target_force_z_attachment) <= 0.3) {
      if (force_quality_since_.isZero() || force_quality_last_.isZero() ||
          (now - force_quality_last_).toSec() > kMaxWrenchUpdateInterval) {
        force_quality_since_ = now;
      }
      force_quality_max_duration_ = std::max(force_quality_max_duration_,
          (now - force_quality_since_).toSec());
    } else {
      force_quality_since_ = ros::WallTime{};
    }
    force_quality_last_ = now;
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
    if (config_.capture_controller == "registration_anchor") {
      latest_guidance_wrench_attachment_ = wrench_attachment;
      latest_guidance_transform_base_attachment_ = transform_base_actual_attachment;
      latest_guidance_source_stamp_ = message->header.stamp;
      latest_guidance_pose_stamp_ = message->paired_tcp_pose.header.stamp;
    }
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
    bool wrench_fresh = has_latest_guidance_wrench_ &&
                        !latest_guidance_wrench_time_.isZero() &&
                        (now - latest_guidance_wrench_time_).toSec() <= kMaxWrenchUpdateInterval;
    lie::Vector6d wrench_reference_male =
        wrench_fresh ? latest_guidance_wrench_reference_male_ : lie::Vector6d::Zero();
    if (config_.capture_controller == "registration_anchor" && wrench_fresh) {
      const ros::Time source_now = ros::Time::now();
      wrench_fresh = (source_now - latest_guidance_source_stamp_).toSec() <= kMaxFreshStateAge &&
                     (source_now - latest_guidance_pose_stamp_).toSec() <= kMaxFreshStateAge;
      // Re-express the paired measured wrench at this update's reference.
      // A timer update must not reuse components at the previous reference origin.
      const Eigen::Matrix4d transform_reference_male_attachment =
          last_reference_sample_.transform_base_reference_male.inverse() *
          latest_guidance_transform_base_attachment_;
      wrench_reference_male = transformations::wrenchInTargetFrame(
          transform_reference_male_attachment, latest_guidance_wrench_attachment_);
    }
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
    const capture_research::V5 previous_anchor_q =
        last_reference_sample_.has_anchor_diagnostics
            ? last_reference_sample_.anchor_diagnostics.q_new : capture_research::V5::Zero();
    const Eigen::Matrix4d previous_anchor_reference = last_reference_sample_.transform_base_reference_male;
    try {
      last_reference_sample_ = wrench_reference_generator_->update(
          wrench_integration_dt, motion_elapsed, wrench_reference_male,
          wrench_fresh, final_axial_contact_established_, axial_contact_elapsed);
      if (config_.capture_controller == "registration_anchor" &&
          last_reference_sample_.has_anchor_diagnostics) {
        appendCaptureAnchorLog((now - final_descent_start_time_).toSec(), last_reference_sample_.anchor_step_dt, previous_anchor_q,
                               previous_anchor_reference, wrench_reference_male);
      }
    } catch (const std::exception &error) {
      ROS_ERROR_STREAM("contact_manifold_task: reference update rejected: " << error.what());
      setPhase(Phase::kFailed);
      publishInactiveReference(true);
      return;
    }
    if (last_reference_sample_.motion_finished) {
      if (!final_axial_contact_established_) {
        ROS_WARN_STREAM("contact_manifold_task: no confirmed axial contact within the "
                        << config_.wrench_reference.capture_duration
                        << " s capture budget; freezing reference for evaluation");
      } else if (axial_contact_elapsed <
                 config_.wrench_reference.axial_force_activation_duration +
                     config_.wrench_reference.axial_force_hold_duration) {
        ROS_WARN_STREAM("contact_manifold_task: axial force ramp/quality interval incomplete "
                        "at the fixed capture deadline; no time extension");
      }
      const Phase finished_phase = phase_;
      ROS_INFO_STREAM("contact_manifold_task: target force quality: longest continuous interval="
                      << force_quality_max_duration_ << " s within 0.3 N; required="
                      << config_.wrench_reference.axial_force_hold_duration << " s");
      last_reference_sample_.reference_male_body_twist.setZero();
      setPhase(Phase::kHold);
      ROS_INFO_STREAM(
          "contact_manifold_task: shared final contact control finished; "
          "holding online reference after "
          << phaseName(finished_phase));
    }
    publishReference(source_frame_number);
  }

  void openCaptureAnchorLog() {
    capture_anchor_log_.open(recording_output_directory_ + "/capture_anchor_steps.csv",
                             std::ios::out | std::ios::trunc);
    if (!capture_anchor_log_) throw std::runtime_error("cannot open capture anchor diagnostics");
    capture_anchor_log_ << "capture_time,dt";
    for (const auto &group : {"q_before", "q_after", "generalized_effort", "anchor_before", "anchor_after"})
      for (int j = 0; j < 5; ++j) capture_anchor_log_ << ',' << group << '_' << j;
    for (int j = 0; j < 6; ++j) capture_anchor_log_ << ",signed_wrench_" << j;
    for (int j = 0; j < 9; ++j) capture_anchor_log_ << ",target_R_reference_" << j;
    capture_anchor_log_ << ",storage_before_j,storage_after_j,work_j,dissipation_j,certificate_margin_j,kkt,iterations,finite_step_fraction,reference_dissipation_j,anchor_dissipation_j,quadratic_remainder_j,relative_dissipation_j\n";
    capture_anchor_log_ << std::setprecision(17);
  }

  void appendCaptureAnchorLog(double elapsed, double dt, const capture_research::V5 &previous_q,
                              const Eigen::Matrix4d &previous_reference,
                              const lie::Vector6d &wrench) {
    const auto &d = last_reference_sample_.anchor_diagnostics;
    lie::Vector6d signed_wrench = wrench;
    signed_wrench.head<3>() *= config_.wrench_reference.force_sign;
    signed_wrench.tail<3>() *= config_.wrench_reference.moment_sign;
    const Eigen::Matrix3d R = transform_base_female_.block<3,3>(0,0).transpose() *
                              previous_reference.block<3,3>(0,0);
    capture_anchor_log_ << elapsed << ',' << dt;
    for (int j = 0; j < 5; ++j) capture_anchor_log_ << ',' << previous_q[j];
    for (int j = 0; j < 5; ++j) capture_anchor_log_ << ',' << d.q_new[j];
    for (int j = 0; j < 5; ++j) capture_anchor_log_ << ',' << d.generalized_effort[j];
    for (int j = 0; j < 5; ++j) capture_anchor_log_ << ',' << d.anchor_before[j];
    for (int j = 0; j < 5; ++j) capture_anchor_log_ << ',' << d.anchor_after[j];
    for (int j = 0; j < 6; ++j) capture_anchor_log_ << ',' << signed_wrench[j];
    for (int j = 0; j < 9; ++j) capture_anchor_log_ << ',' << R(j/3,j%3);
    capture_anchor_log_ << ',' << d.storage_before_j << ',' << d.storage_after_j
      << ',' << d.sampled_generalized_work_j << ',' << d.dissipation_j
      << ',' << d.certificate_margin_j << ',' << d.kkt << ',' << d.iterations
      << ',' << d.finite_step_fraction << ',' << d.reference_dissipation_j
      << ',' << d.anchor_dissipation_j << ',' << d.quadratic_remainder_j
      << ',' << d.relative_dissipation_j << '\n';
    if (!capture_anchor_log_) throw std::runtime_error("capture anchor diagnostics write failed");
  }

  void
  appendOnlineContactPoint(const space_assembly_msgs::ContactState &message,
                           bool spiral_observation) {
    if (!validPairedContactPose(message) || !message.in_contact ||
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
    case Phase::kResetRetract:
      return "reset_retract";
    case Phase::kPrepared:
      return "prepared";
    case Phase::kApproach:
      return "approach";
    case Phase::kContactProbe:
      return "contact_probe";
    case Phase::kExplore:
      return "explore";
    case Phase::kRegister:
      return "register";
    case Phase::kPreCaptureAlign:
      return "pre_capture_align";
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
    stream << "shared_probe_mode: " << std::quoted(config_.shared_probe_mode) << '\n';
    stream << "shared_probe_path: " << std::quoted(config_.shared_probe_path) << '\n';
    stream << "shared_block_id: " << std::quoted(config_.shared_block_id) << '\n';
    stream << "observations_reused: " << ((config_.shared_probe_mode == "reuse" || !config_.precomputed_capture_path.empty()) ? "true" : "false") << '\n';
    if (!config_.precomputed_capture_path.empty()) {
      stream << "registration_source: precomputed\n";
      stream << "precomputed_capture_path: " << std::quoted(config_.precomputed_capture_path) << '\n';
      stream << "precomputed_capture_block: " << std::quoted(config_.precomputed_capture_block) << '\n';
      stream << "precomputed_source_content_digest: " << precomputed_capture_.source_digest << '\n';
      stream << "precomputed_observation_count: " << precomputed_capture_.observations << '\n';
      stream << "model_training_source_overlap: " << (precomputed_capture_.training_overlap ? "true" : "false") << '\n';
      stream << "runtime_manifold_loaded: false\nregistration_recomputed: false\n";
    }
    stream << "coordinate: lambda_fm\n";
    stream << "csv_columns: legacy_xi_alias_lambda_fm\n";
    stream << "coordinate_convention: taught_alignment_is_identity\n";
    stream << "sample_rule: valid_frame_matched_in_contact_force_gated_"
              "unique_source_and_robot_pose\n";
    stream << "followup_phases: ";
    if (config_.shared_probe_mode == "collect") {
      stream << "[register, pre_capture_align, prepared]\n";
    } else if (bypassesExplorationAndRegistration(config_.experiment_variant) || !config_.precomputed_capture_path.empty()) {
      stream << (usesWrenchGuidance(config_.post_registration_policy)
                     ? "[pre_capture_align, contact_probe, wrench_guide, hold]\n"
                     : "[pre_capture_align, contact_probe, direct_insert, hold]\n");
    } else if (usesWrenchGuidance(config_.post_registration_policy)) {
      stream << "[register, pre_capture_align, contact_probe, wrench_guide, hold]\n";
    } else {
      stream << "[register, pre_capture_align, contact_probe, direct_insert, hold]\n";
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
           << ((config_.experiment_variant == ExperimentVariant::kCmrRac) ? "symmetric_cmr_nearest_group6_single60" :
               registrationBackendLabel(config_.experiment_variant, config_.registration_backend))
           << '\n';
    stream << "registration_effective_knn_neighbors: "
           << (bypassesExplorationAndRegistration(config_.experiment_variant) ? 0U :
               (config_.contact_field_k60 || !config_.precomputed_capture_path.empty()) ? 60U : config_.local_normal_registration.knn_neighbors)
           << '\n';
    if (config_.contact_field_k60 || !config_.precomputed_capture_path.empty()) {
      stream << "registration_method: " << ((config_.experiment_variant == ExperimentVariant::kCmrRac)
          ? "symmetric_cmr_nearest_group6_single60" : "contact_field_k60") << '\n';
      if (registration_result_ready_) {
        const auto& reg = registration_result_.registration;
        stream << "registration_solver_version: " << reg.solver_version << '\n';
        stream << "registration_dof: " << reg.registration_dof << '\n';
        stream << "registration_initial_guesses: " << reg.initial_guesses << '\n';
      }
      stream << "experiment_variant_is_legacy_flow_role: true\n";
      stream << "registration_model_id: " << config_.contact_field_model_id << '\n';
      stream << "registration_run_id: " << config_.contact_field_run_id << '\n';
      stream << "registration_request_id: " << contact_field_request_id_ << '\n';
      stream << "registration_service_status: " << contact_field_status_ << '\n';
      stream << "registration_service_error: " << std::quoted(contact_field_error_) << '\n';
      stream << "registration_input_base_frame: " << robot_profile_.base_frame_id << '\n';
      stream << "registration_solver_seconds: " << registration_compute_time_ << '\n';
      stream << "registration_request_round_trip_seconds: " << contact_field_round_trip_seconds_ << '\n';
      stream << "registration_worker_processing_seconds: " << contact_field_worker_processing_seconds_ << '\n';
      stream << "registration_timeout_seconds: " << config_.contact_field_timeout_s << '\n';
      stream << "registration_quality_semantics: input_gate_and_finite_solver_not_pose_accuracy\n";
      stream << "registration_diagnostics_json: " << std::quoted(contact_field_diagnostics_json_) << '\n';
      const auto write_matrix = [&stream](const std::string &name, const Eigen::Matrix4d &matrix) {
        stream << name << ": [";
        for (std::size_t i = 0U; i < 16U; ++i) {
          if (i > 0U) stream << ", ";
          stream << matrix(i / 4U, i % 4U);
        }
        stream << "]\n";
      };
      if (has_first_contact_pose_) {
        write_matrix("first_contact_base_male_row_major", first_contact_base_male_);
        write_matrix("capture_recovery_base_male_row_major", recovery_base_male_);
      }
      write_matrix("registration_prior_base_target_row_major", registration_prior_base_target_);
      if (registration_result_ready_) {
        write_matrix("registration_raw_estimate_base_target_row_major", registration_result_.estimated_transform_base_female);
        write_matrix("registration_limited_target_row_major", registration_result_.corrected_transform_base_female);
      }
    }
    stream << "capture_controller: " << config_.capture_controller << '\n';
    if (config_.capture_controller == "registration_anchor") {
      stream << "capture_anchor_bound: " << (has_capture_anchor_ ? "true" : "false") << '\n';
      stream << "capture_anchor_input: full_signed_filtered_wrench_at_reference_male_before_legacy_deadzone_and_clamp\n";
      stream << "capture_anchor_model: registration_shaped_damping_v1\n";
      stream << "capture_anchor_steps_schema_version: 5\n";
      stream << "capture_shape_time_s: "
             << config_.wrench_reference.capture_shape_time_s << '\n';
      stream << "capture_anchor_state_present: false\n";
      stream << "capture_anchor_storage: zero_no_elastic_storage\n";
      stream << "capture_damping_metric: inverse_G_plus_shape_time_K\n";
      stream << "capture_anchor_mobility_schedule: constant\n";
      stream << "capture_anchor_dissipation: delta_q_transpose_D_delta_q_over_dt\n";
      stream << "capture_anchor_hold_policy: freeze_reference\n";
      stream << "capture_anchor_drift_scope: calibrated_short_duration_no_drift_claim\n";
      if (has_capture_anchor_) {
        stream << "capture_anchor_id: " << std::quoted(capture_anchor_payload_.anchor_id) << '\n';
        stream << "capture_anchor_information_seconds: " << capture_anchor_payload_.processing_seconds << '\n';
        stream << "capture_anchor_information_coordinates: target_local_right_x_y_z_rx_ry_rz\n";
        stream << "capture_anchor_time_constant_s: 5\n";
        stream << "capture_anchor_covariance_interpretation: false\n";
        stream << "capture_anchor_diagnostics_json: " << std::quoted(capture_anchor_payload_.diagnostics_json) << '\n';
        const auto write_dense = [&stream](const std::string &name, const auto &matrix) {
          stream << name << ": [" << std::setprecision(17);
          for (Eigen::Index r = 0; r < matrix.rows(); ++r)
            for (Eigen::Index c = 0; c < matrix.cols(); ++c) {
              if (r || c) stream << ", ";
              stream << matrix(r,c);
            }
          stream << "]\n";
        };
        write_dense("capture_anchor_applied_target_row_major", capture_anchor_payload_.applied_target);
        write_dense("capture_information_evaluation_target_row_major", capture_anchor_payload_.information_target);
        stream << "capture_information_source: " << capture_anchor_payload_.information_source << '\n';
        write_dense("capture_anchor_nominal_goal_row_major", malePose(0.0, 0.0, config_.insertion_z));
        write_dense("capture_anchor_information_target6_row_major", capture_anchor_payload_.information_target6);
        write_dense("capture_anchor_information_q5_row_major", capture_anchor_binding_.information_q5);
        write_dense("capture_registration_shape_metric_row_major", capture_anchor_binding_.stiffness);
        capture_research::V5 D;
        D << config_.wrench_reference.force_velocity_gain, config_.wrench_reference.moment_velocity_gain;
        write_dense("capture_anchor_mobility", D);
        capture_research::M5 damping = D.cwiseInverse().asDiagonal();
        damping += config_.wrench_reference.capture_shape_time_s * capture_anchor_binding_.stiffness;
        write_dense("capture_damping_row_major", damping);
      }
    }
    stream << "registration_correction_policy: "
           << (appliesRegistrationCorrection(config_.experiment_variant) ? "apply_estimate" :
               (config_.experiment_variant == ExperimentVariant::kRacOnly ? "prior_information_only" : "not_run"))
           << '\n';
    stream << "exploration_performed: "
           << ((bypassesExplorationAndRegistration(config_.experiment_variant) || !config_.precomputed_capture_path.empty())
                   ? "false"
                   : "true")
           << '\n';
    stream << "registration_performed: "
           << (config_.precomputed_capture_path.empty() && appliesRegistrationCorrection(config_.experiment_variant) && registration_result_ready_ ? "true" : "false")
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
    stream << "camera_bias_scale: " << camera_bias_scale_ << '\n';
    stream << "bias_id: " << std::quoted(bias_id_) << '\n';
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
           << ((bypassesExplorationAndRegistration(config_.experiment_variant) || !config_.precomputed_capture_path.empty())
                   ? 0.0
                   : config_.observation_duration)
           << '\n';
    stream << "capture_approach_frame_base_row_major: [";
    for (int i = 0; i < 16; ++i) stream << (i ? ", " : "") << capture_approach_frame_(i / 4, i % 4);
    stream << "]\n";
    stream << "final_contact_base_male_row_major: [";
    for (int i = 0; i < 16; ++i) stream << (i ? ", " : "") << final_contact_base_male_(i / 4, i % 4);
    stream << "]\n";
    stream << "capture_preparation: return_common_prior_preapproach_then_move_to_adopted_target\n";
    stream << "capture_plot_time_origin: contact_probe_event\n";
    stream << "capture_anchor_step_time_origin: contact_probe_event\n";
    stream << "capture_nominal_motion_duration_s: " << config_.final_descent_duration << '\n';
    stream << "capture_execution_from_preapproach_s: " << config_.wrench_reference.capture_duration << '\n';
    stream << "capture_hold_duration_s: 2\n";
    stream << "capture_hold_window_s: [" << config_.wrench_reference.capture_duration
           << ", " << config_.wrench_reference.capture_duration + 2.0 << "]\n";
    stream << "capture_preapproach_height_prior_m: " << config_.preapproach_z << '\n';
    stream << "adjustment_start_from_preapproach_s: " << final_descent_elapsed_ << '\n';
    stream << "confirmed_contact_from_preapproach_s: "
           << (final_axial_contact_established_ ?
               (final_axial_contact_established_time_ - final_descent_start_time_).toSec() : -1.0) << '\n';
    stream << "capture_protocol: preapproach_fixed_18s_execute_2s_hold_v6\n";
    stream << "no_contact_timeout_policy: start_adjustment_at_5s_hold_at_18s_report_no_contact\n";
    stream << "final_contact_force_quality_tolerance_n: 0.3\n";
    stream << "final_contact_force_quality_max_continuous_s: " << force_quality_max_duration_ << '\n';
    stream << "final_contact_force_quality_passed: "
           << (force_quality_max_duration_ >= config_.wrench_reference.axial_force_hold_duration ? "true" : "false") << '\n';
    stream << "capture_hold_reference_refresh_hz: 20\n";
    stream << "capture_hold_reference_policy: frozen_pose_zero_twist_no_integration\n";
    stream << "capture_clock_origin: preapproach_final_descent_command\n";
    stream << "capture_contact_loss_policy: continue_clock_without_restart\n";
    stream << "capture_execution_duration: " << config_.wrench_reference.capture_duration << '\n';
    stream << "capture_hold_duration: 2\n";
    stream << "capture_evaluation: time_integral_rms_hold_first_2s\n";
    stream << "registration_rotation_limit: right_rotvec_componentwise\n";
    stream << "registration_executed: " << (config_.precomputed_capture_path.empty() && appliesRegistrationCorrection(config_.experiment_variant) && registration_result_ready_ ? "true" : "false") << '\n';
    stream << "capture_evaluation_window_relative_to_capture: [" << config_.wrench_reference.capture_duration
           << ", " << config_.wrench_reference.capture_duration + 2.0
           << "]\ncapture_evaluation_window_relative_to_hold: [0, 2]\n";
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
    if (phase == Phase::kFailed) cancel_publisher_.publish(std_msgs::Empty{});
    std_msgs::String message;
    message.data = phaseName(phase_);
    phase_publisher_.publish(message);
    ROS_INFO_STREAM("contact_manifold_task: phase=" << message.data);
    if (phase_ == Phase::kHold || phase_ == Phase::kFailed || phase_ == Phase::kPrepared) {
      if (capture_anchor_log_.is_open()) capture_anchor_log_.flush();
      writeOnlineContactDatasets(message.data);
    }
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  std::string interface_namespace_;
  std::string bias_set_;
  std::string bias_id_;
  double camera_bias_scale_{1.0};
  Eigen::Vector3d initial_bias_translation_target_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d initial_bias_rotation_vector_target_ =
      Eigen::Vector3d::Zero();
  space_assembly_common::InterfaceNames interface_names_;
  space_assembly_common::RobotKinematicsProfile robot_profile_;
  runtime_manifold::DockingInterfaceConfig docking_interface_;
  TaskConfig config_;
  estimation::TransformVector shared_observations_;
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
  ros::ServiceClient contact_field_client_;
  ros::ServiceClient capture_anchor_client_;
  bool has_capture_anchor_ = false;
  capture_research::PrecomputedCapture precomputed_capture_;
  capture_research::AnchorPayload capture_anchor_payload_;
  capture_research::AnchorBinding capture_anchor_binding_;
  std::ofstream capture_anchor_log_;
  ros::WallTime contact_field_deadline_;
  std::string contact_field_request_id_;
  std::string contact_field_diagnostics_json_;
  std::string contact_field_status_ = "not_requested";
  std::string contact_field_error_;
  double contact_field_round_trip_seconds_ = 0.0;
  double contact_field_worker_processing_seconds_ = 0.0;
  Eigen::Matrix4d registration_prior_base_target_ = Eigen::Matrix4d::Identity();
  estimation::WrenchReferenceSample last_reference_sample_;
  lie::Vector6d latest_guidance_wrench_reference_male_ = lie::Vector6d::Zero();
  lie::Vector6d latest_guidance_wrench_attachment_ = lie::Vector6d::Zero();
  Eigen::Matrix4d latest_guidance_transform_base_attachment_ = Eigen::Matrix4d::Identity();
  ros::Time latest_guidance_source_stamp_;
  ros::Time latest_guidance_pose_stamp_;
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
  bool has_first_contact_pose_ = false;
  ros::Time exploration_command_stamp_;
  Eigen::Matrix4d first_contact_base_male_ = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d recovery_base_male_ = Eigen::Matrix4d::Identity();
  bool has_state_ = false;
  Phase phase_ = Phase::kWaiting;
  ros::WallTime exploration_start_time_;
  ros::WallTime contact_probe_deadline_;
  ros::WallTime approach_transition_earliest_time_;
  ros::WallTime approach_deadline_;
  ros::WallTime approach_pose_reached_since_;
  ros::WallTime recovery_transition_earliest_time_;
  ros::WallTime recovery_deadline_;
  ros::WallTime recovery_pose_reached_since_;
  ros::WallTime precontact_wrench_time_;
  double precontact_force_norm_ = std::numeric_limits<double>::infinity();
  space_assembly_msgs::FtWrenchStampedConstPtr latest_precontact_message_;
  estimation::FinalContactGate final_descent_gate_;
  ros::WallTime final_descent_start_time_;
  double final_descent_elapsed_ = 0.;
  Eigen::Matrix4d capture_approach_frame_ = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d final_contact_base_male_ = Eigen::Matrix4d::Identity();
  ros::WallTime last_guidance_time_;
  ros::WallTime latest_guidance_wrench_time_;
  ros::WallTime guidance_start_time_;
  ros::WallTime final_axial_contact_established_time_;
  ros::WallTime force_quality_since_;
  ros::WallTime force_quality_last_;
  double force_quality_max_duration_{0.0};
  ros::WallTime latest_state_wall_time_;
  double active_initial_approach_duration_{0.0};
  ros::Subscriber state_subscriber_;
  ros::Subscriber contact_subscriber_;
  ros::Subscriber wrench_subscriber_;
  ros::Subscriber recording_directory_subscriber_;
  ros::Publisher command_publisher_;
  ros::Publisher phase_publisher_;
  ros::Publisher cancel_publisher_;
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
