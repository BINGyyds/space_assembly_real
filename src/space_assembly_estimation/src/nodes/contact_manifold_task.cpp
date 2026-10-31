// Online docking task shared by the five systems: preapproach, exploration,
// registration, return to the common preapproach, final descent, capture
// (axial-only or RAC) and the frozen hold. The registration-only variant
// explores around the taught target, solves PCF and CMR on the same
// observations and retracts without a capture.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <future>
#include <iomanip>
#include <limits>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <franka_msgs/FrankaState.h>
#include <json/json.h>
#include <ros/ros.h>
#include <space_assembly_common/geometry.h>
#include <space_assembly_common/robot_config.h>
#include <space_assembly_common/ros_utils.h>
#include <space_assembly_msgs/ContactManifoldReference.h>
#include <space_assembly_msgs/ContactState.h>
#include <space_assembly_msgs/FtWrenchStamped.h>
#include <space_assembly_msgs/TrajectoryCommand.h>
#include <space_assembly_runtime/contact_manifold.h>
#include <space_assembly_runtime/trajectory.h>
#include <std_msgs/Empty.h>
#include <std_msgs/String.h>

#include "space_assembly_estimation/capture.h"
#include "space_assembly_estimation/contact_field_model.h"
#include "space_assembly_estimation/contact_field_registration.h"
#include "space_assembly_estimation/symmetric_cmr.h"

namespace {

namespace lie = space_assembly_common::lie_group;
namespace tcp_frame = space_assembly_common::tcp_frame;
namespace transformations = space_assembly_common::transformations;
namespace runtime_manifold = space_assembly_runtime::contact_manifold;
namespace estimation = space_assembly_estimation;
namespace cf = space_assembly_estimation::contact_field;

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegreesToRadians = kPi / 180.0;
constexpr double kMaxWrenchUpdateInterval = 0.1;
constexpr double kMaxFreshStateAge = 0.1;
constexpr double kRegistrationTimeout = 30.0;
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

enum class Solver { kNone, kPcf, kCmr, kPcfAndCmr, kCmrMean };

// The five docking systems and the registration-only comparison. The backend
// labels are written to the metadata and task_events.csv and are read by
// tools/run_target_matrix.py.
struct System {
  const char *name;
  const char *backend;
  bool explores;  // explore and register before capture
  Solver solver;  // kNone keeps the visual prior
  bool rac;       // RAC correction during capture
  bool capture;   // false: explore around the taught target, register and retract
};

constexpr System kSystems[] = {
    {"compliance", "none", false, Solver::kNone, false, true},
    {"pcf_compliance", "contact_field_k60_starts8", true, Solver::kPcf, false, true},
    {"rac_only", "none_prior_information_k60", true, Solver::kNone, true, true},
    // PCF and CMR share eight starts (prior and seven fixed right perturbations): PCF keeps the
    // prior-start estimate unless another start halves its loss; CMR takes the SE(3) mean.
    {"cmr_rac", "symmetric_cmr_nearest_group6_mean8_single60", true, Solver::kCmrMean, true, true},
    {"pcf_rac", "contact_field_k60_starts8", true, Solver::kPcf, true, true},
    {"registration", "none_exploration_only", true, Solver::kNone, false, false},
};

const System &parseSystem(const std::string &name) {
  for (const System &system : kSystems) {
    if (name == system.name) return system;
  }
  throw std::runtime_error(
      "experiment_variant must be compliance, pcf_compliance, rac_only, cmr_rac, pcf_rac or registration");
}

// Duration bounds and speed caps of one quintic Cartesian segment.
struct MotionLimits {
  double min_duration;
  double max_duration;
  double max_translation_speed;
  double max_rotation_speed;
};

struct TaskConfig {
  const System *system = &kSystems[4];
  std::string shared_probe_mode, shared_probe_path, shared_block_id;
  // PCF and CMR systems: JSON object of seven [v, w] right perturbations per key (block id).
  std::string start_perturbation_path, start_perturbation_key;
  std::string interface;  // interfaces/<name>/experiment.yaml
  std::string model_root;
  std::string capture_protocol;
  std::string approach_profile = "contact_manifold_preapproach";
  std::string exploration_profile = "online_contact_probe";
  std::string contact_probe_profile = "online_contact_capture";
  bool exploration_starts_from_current_pose = false;
  double observation_duration = 20.0;
  double final_descent_duration = 5.0;
  double recovery_retract_duration = 3.0;
  double recovery_recenter_duration = 3.0;
  double recovery_settle_duration = 1.0;
  // short_preparation: the reset retract and the preapproach move use these
  // limits, the pre-capture gate settles for short_settle_duration, and reuse
  // starts the capture right after registration. Exploration and capture keep
  // their own timing.
  bool short_preparation = false;
  double short_min_duration = 1.0;
  double short_max_translation_speed = 0.05;
  double short_max_rotation_speed = 0.30;
  double short_settle_duration = 0.25;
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
  double min_observation_force_norm = 1.0;
  double max_observation_force_norm = 3.0;
  double dedup_translation = 0.0001;
  double dedup_rotation = 0.02 * kDegreesToRadians;
  double minimum_coverage_translation = 0.005;
  double minimum_coverage_rotation = 2.0 * kDegreesToRadians;
  double insertion_z = -0.03;
  estimation::CaptureConfig capture;
  double target_force_z_attachment = -2.0;
  double final_contact_capture_force_z = 0.8;
  double final_contact_capture_debounce = 0.05;
  double final_contact_abort_force_norm = 5.0;
};

template <int N>
void readVector(const ros::NodeHandle &node, const std::string &name, Eigen::Matrix<double, N, 1> *value,
                double scale = 1.0) {
  std::vector<double> values;
  if (!node.getParam(name, values)) return;
  if (values.size() != static_cast<std::size_t>(N)) {
    throw std::runtime_error(name + " must have " + std::to_string(N) + " values");
  }
  for (int i = 0; i < N; ++i) (*value)[i] = scale * values[static_cast<std::size_t>(i)];
}

TaskConfig loadTaskConfig(const ros::NodeHandle &private_node, const ros::NodeHandle &experiment_root) {
  const ros::NodeHandle common(experiment_root, "online_contact_manifold/common");
  const ros::NodeHandle final_contact(experiment_root, "online_contact_manifold/final_contact");
  const ros::NodeHandle rac(experiment_root, "online_contact_manifold/wrench_guided");
  TaskConfig c;
  std::string variant;
  if (!private_node.getParam("experiment_variant", variant)) {
    throw std::runtime_error("private parameter experiment_variant is missing");
  }
  c.system = &parseSystem(variant);
  private_node.param<std::string>("shared_probe_mode", c.shared_probe_mode, "");
  private_node.param<std::string>("shared_probe_path", c.shared_probe_path, "");
  private_node.param<std::string>("shared_block_id", c.shared_block_id, "");
  private_node.param<std::string>("start_perturbation_path", c.start_perturbation_path, "");
  private_node.param<std::string>("start_perturbation_key", c.start_perturbation_key, "");
  private_node.param("short_preparation", c.short_preparation, false);
  private_node.param<std::string>("model_root", c.model_root, "");
  experiment_root.param<std::string>("interface", c.interface, "");

  common.param<std::string>("approach_profile", c.approach_profile, c.approach_profile);
  common.param<std::string>("exploration_profile", c.exploration_profile, c.exploration_profile);
  common.param<std::string>("contact_probe_profile", c.contact_probe_profile, c.contact_probe_profile);
  common.param<std::string>("capture_protocol", c.capture_protocol, "");
  common.param("approach_position_tolerance", c.approach_position_tolerance, c.approach_position_tolerance);
  double degrees = 0.5;
  common.param("approach_rotation_tolerance_deg", degrees, degrees);
  c.approach_rotation_tolerance = degrees * kDegreesToRadians;
  common.param("approach_settle_duration", c.approach_settle_duration, c.approach_settle_duration);
  common.param("approach_timeout_margin", c.approach_timeout_margin, c.approach_timeout_margin);
  common.param("insertion_duration", c.capture.motion_duration, c.capture.motion_duration);
  common.param("capture_execution_duration", c.capture.capture_duration, c.capture.capture_duration);
  common.param("dedup_translation", c.dedup_translation, c.dedup_translation);
  degrees = 0.02;
  common.param("dedup_rotation_deg", degrees, degrees);
  c.dedup_rotation = degrees * kDegreesToRadians;
  Eigen::Vector2d coverage(c.minimum_coverage_translation, c.minimum_coverage_rotation / kDegreesToRadians);
  readVector<2>(common, "minimum_coverage", &coverage);
  c.minimum_coverage_translation = coverage[0];
  c.minimum_coverage_rotation = coverage[1] * kDegreesToRadians;
  common.param("insertion_z", c.insertion_z, c.insertion_z);

  ros::NodeHandle(experiment_root, "trajectory/planner")
      .param("trajectory_start_delay", c.trajectory_start_delay, c.trajectory_start_delay);
  ros::NodeHandle(experiment_root, "trajectory/profiles/" + c.contact_probe_profile + "/spiral")
      .param("approach_duration", c.final_descent_duration, 5.0);

  const ros::NodeHandle spiral(experiment_root, "trajectory/profiles/" + c.exploration_profile + "/spiral");
  // The observation window is the exploration itself.
  spiral.param("exploration_duration", c.observation_duration, c.observation_duration);
  spiral.param("retract_duration", c.recovery_retract_duration, 3.0);
  spiral.param("recenter_duration", c.recovery_recenter_duration, 3.0);
  spiral.param("settle_duration", c.recovery_settle_duration, 1.0);
  spiral.param("start_from_current_pose", c.exploration_starts_from_current_pose,
               c.exploration_starts_from_current_pose);
  spiral.param("preapproach_z", c.preapproach_z, c.preapproach_z);
  spiral.param("transfer_min_duration", c.transfer_min_duration, c.transfer_min_duration);
  spiral.param("transfer_max_duration", c.transfer_max_duration, c.transfer_max_duration);
  spiral.param("transfer_max_translation_speed", c.transfer_max_translation_speed,
               c.transfer_max_translation_speed);
  spiral.param("transfer_max_rotation_speed", c.transfer_max_rotation_speed, c.transfer_max_rotation_speed);
  spiral.param("approach_duration", c.approach_duration, c.approach_duration);
  spiral.param("contact_establish_duration", c.contact_establish_duration, c.contact_establish_duration);

  // The preapproach profile uses either a fixed or a speed-limited duration.
  const ros::NodeHandle approach(experiment_root, "trajectory/profiles/" + c.approach_profile);
  c.initial_approach_adaptive = approach.getParam("approach_min_duration", c.initial_approach_min_duration);
  approach.param("approach_duration", c.initial_approach_duration, c.initial_approach_duration);
  approach.param("approach_max_duration", c.initial_approach_max_duration, c.initial_approach_max_duration);
  approach.param("approach_max_translation_speed", c.initial_approach_max_translation_speed,
                 c.initial_approach_max_translation_speed);
  approach.param("approach_max_rotation_speed", c.initial_approach_max_rotation_speed,
                 c.initial_approach_max_rotation_speed);

  const ros::NodeHandle short_preparation(experiment_root, "online_contact_manifold/short_preparation");
  short_preparation.param("min_duration", c.short_min_duration, c.short_min_duration);
  short_preparation.param("max_translation_speed", c.short_max_translation_speed, c.short_max_translation_speed);
  short_preparation.param("max_rotation_speed", c.short_max_rotation_speed, c.short_max_rotation_speed);
  short_preparation.param("settle_duration", c.short_settle_duration, c.short_settle_duration);

  const ros::NodeHandle offline(experiment_root, "offline_contact_manifold");
  offline.param("min_sample_force_norm", c.min_observation_force_norm, c.min_observation_force_norm);
  offline.param("max_sample_force_norm", c.max_observation_force_norm, c.max_observation_force_norm);

  final_contact.param("target_force_z_attachment", c.target_force_z_attachment, c.target_force_z_attachment);
  final_contact.param("capture_force_z", c.final_contact_capture_force_z, c.final_contact_capture_force_z);
  final_contact.param("capture_debounce_duration", c.final_contact_capture_debounce,
                      c.final_contact_capture_debounce);
  final_contact.param("target_ramp_duration", c.capture.axial_force_activation_duration,
                      c.capture.axial_force_activation_duration);
  final_contact.param("force_hold_duration", c.capture.axial_force_hold_duration, c.capture.axial_force_hold_duration);
  final_contact.param("axial_force_velocity_gain", c.capture.axial_force_velocity_gain,
                      c.capture.axial_force_velocity_gain);
  final_contact.param("force_deadzone", c.capture.axial_force_deadzone, c.capture.axial_force_deadzone);
  final_contact.param("force_error_limit", c.capture.axial_force_limit, c.capture.axial_force_limit);
  final_contact.param("max_axial_speed", c.capture.max_axial_speed, c.capture.max_axial_speed);
  final_contact.param("max_axial_offset", c.capture.max_axial_offset, c.capture.max_axial_offset);
  final_contact.param("abort_force_norm", c.final_contact_abort_force_norm, c.final_contact_abort_force_norm);

  readVector<2>(rac, "force_velocity_gain", &c.capture.force_velocity_gain);
  readVector<3>(rac, "moment_velocity_gain", &c.capture.moment_velocity_gain);
  readVector<2>(rac, "max_lateral_speed", &c.capture.max_lateral_speed);
  readVector<3>(rac, "max_angular_speed", &c.capture.max_angular_speed);
  readVector<2>(rac, "max_lateral_offset", &c.capture.max_lateral_offset);
  readVector<3>(rac, "max_angular_offset_deg", &c.capture.max_angular_offset, kDegreesToRadians);
  rac.param("force_sign", c.capture.force_sign, c.capture.force_sign);
  rac.param("moment_sign", c.capture.moment_sign, c.capture.moment_sign);
  rac.param("capture_shape_time_s", c.capture.capture_shape_time_s, c.capture.capture_shape_time_s);

  if ((c.system->solver != Solver::kNone || c.system->rac) && c.model_root.empty())
    throw std::runtime_error("~model_root is required");
  if ((c.system->solver == Solver::kPcf || c.system->solver == Solver::kCmrMean) &&
      (c.start_perturbation_path.empty() || c.start_perturbation_key.empty()))
    throw std::runtime_error(std::string(c.system->name) + " requires start_perturbation_path and start_perturbation_key");
  if (!c.shared_probe_mode.empty() && c.shared_probe_mode != "direct" && c.shared_probe_path.empty()) {
    throw std::runtime_error("shared_probe_path is required for collect/reuse");
  }
  if (c.final_descent_duration <= c.trajectory_start_delay) {
    throw std::runtime_error("the final descent must be longer than the planner start delay");
  }
  if (c.short_preparation) {
    if (!(c.short_min_duration > 0.0 && c.short_min_duration <= c.transfer_max_duration &&
          c.short_max_translation_speed > 0.0 && c.short_max_rotation_speed > 0.0 &&
          c.short_settle_duration >= 0.0 && std::isfinite(c.short_settle_duration))) {
      throw std::runtime_error("online_contact_manifold/short_preparation limits are invalid");
    }
    c.recovery_settle_duration = c.short_settle_duration;
  }
  return c;
}

// Keeps a pose when it moved at least one threshold from the last kept pose.
estimation::TransformVector filterByPoseChange(const estimation::TransformVector &observations,
                                               double minimum_translation, double minimum_rotation) {
  estimation::TransformVector filtered;
  for (const Eigen::Matrix4d &observation : observations) {
    if (!filtered.empty()) {
      const Eigen::Matrix4d delta = filtered.back().inverse() * observation;
      if (delta.block<3, 1>(0, 3).norm() < minimum_translation &&
          lie::logRotation(delta.block<3, 3>(0, 0)).norm() < minimum_rotation) {
        continue;
      }
    }
    filtered.push_back(observation);
  }
  return filtered;
}

Eigen::Matrix4d malePose(double x, double y, double z) {
  Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
  transform.block<3, 1>(0, 3) = Eigen::Vector3d(x, y, z);
  return transform;
}

Json::Value rowMajor(const Eigen::Matrix4d &matrix) {
  Json::Value values(Json::arrayValue);
  for (int i = 0; i < 16; ++i) values.append(matrix(i / 4, i % 4));
  return values;
}

Eigen::Matrix4d matrixFromJson(const Json::Value &values) {
  if (!values.isArray() || values.size() != 16U) throw std::runtime_error("shared probe matrix needs 16 values");
  Eigen::Matrix4d matrix;
  for (Json::ArrayIndex i = 0; i < 16U; ++i) matrix(i / 4, i % 4) = values[i].asDouble();
  return matrix;
}

// Flat YAML list of all entries of a matrix in row-major order.
template <typename Matrix>
void writeList(std::ostream &stream, const std::string &name, const Matrix &matrix) {
  stream << name << ": [";
  for (Eigen::Index r = 0; r < matrix.rows(); ++r) {
    for (Eigen::Index c = 0; c < matrix.cols(); ++c) stream << (r || c ? ", " : "") << matrix(r, c);
  }
  stream << "]\n";
}

struct RegistrationOutcome {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Eigen::Matrix4d estimate = Eigen::Matrix4d::Identity();  // the prior when no solver runs
  std::size_t iterations = 0U;
  double final_loss = kNaN;
  int final_rank = 0;
  double final_condition = std::numeric_limits<double>::infinity();
  double solver_seconds = 0.0;
  double information_seconds = 0.0;
  double total_seconds = 0.0;
  bool has_damping = false;
  Eigen::Matrix<double, 6, 6> information = Eigen::Matrix<double, 6, 6>::Zero();
  estimation::Matrix5d damping = estimation::Matrix5d::Zero();
  // PCF from several starts: final losses and the start whose estimate is kept.
  std::vector<double> start_losses;
  std::size_t chosen_start = 0U;
  // Registration-only: CMR on the same observations and prior.
  bool has_cmr = false;
  Eigen::Matrix4d cmr_estimate = Eigen::Matrix4d::Identity();
  std::size_t cmr_iterations = 0U;
  double cmr_seconds = 0.0;
};

double secondsSince(const std::chrono::steady_clock::time_point &start) {
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
}

// Registration of one system and, for RAC, the damping at the adopted target.
RegistrationOutcome registerAndShape(const cf::ContactFieldModel *model, const cf::SymmetricCmr *cmr,
                                     const System &system, const estimation::TransformVector &observations,
                                     const Eigen::Matrix4d &prior, const estimation::CaptureConfig &capture,
                                     const Eigen::Matrix4d &goal, const estimation::TransformVector &starts) {
  const auto started = std::chrono::steady_clock::now();
  RegistrationOutcome outcome;
  outcome.estimate = prior;
  if (system.solver == Solver::kPcf) {
    const cf::PcfStartsResult result = cf::estimatePcfStarts(*model, observations, starts);
    const cf::PcfResult &pcf = result.starts[result.chosen];
    outcome.estimate = result.estimate_base_target;
    for (const cf::PcfResult &start : result.starts) outcome.iterations += start.history.size();
    outcome.final_loss = pcf.history.back().loss;
    outcome.final_rank = pcf.history.back().rank;
    outcome.final_condition = pcf.history.back().condition;
    outcome.start_losses = result.losses;
    outcome.chosen_start = result.chosen;
  } else if (system.solver == Solver::kPcfAndCmr) {
    const cf::PcfResult pcf = cf::estimatePcf(*model, observations, prior);
    outcome.estimate = pcf.estimate_base_target;
    outcome.iterations = pcf.history.size();
    outcome.final_loss = pcf.history.back().loss;
    outcome.final_rank = pcf.history.back().rank;
    outcome.final_condition = pcf.history.back().condition;
  } else if (system.solver == Solver::kCmr) {
    const cf::CmrResult result = cmr->solve(observations, prior);
    outcome.estimate = result.estimate_base_target;
    outcome.iterations = result.history.size();
  } else if (system.solver == Solver::kCmrMean) {
    const cf::CmrMeanResult result = cf::solveCmrMean(*cmr, observations, starts);
    outcome.estimate = result.estimate_base_target;
    for (const std::size_t iterations : result.iterations) outcome.iterations += iterations;
  }
  outcome.solver_seconds = secondsSince(started);
  if (system.solver == Solver::kPcfAndCmr) {
    const auto cmr_started = std::chrono::steady_clock::now();
    const cf::CmrResult result = cmr->solve(observations, prior);
    outcome.cmr_estimate = result.estimate_base_target;
    outcome.cmr_iterations = result.history.size();
    outcome.cmr_seconds = secondsSince(cmr_started);
    outcome.has_cmr = true;
    if (!outcome.cmr_estimate.allFinite()) throw std::runtime_error("CMR returned a nonfinite target");
  }
  if (system.rac) {
    const auto information_started = std::chrono::steady_clock::now();
    outcome.information = cf::extractInformation(*model, observations, outcome.estimate).information;
    outcome.damping = estimation::racDamping(outcome.information, goal, capture.mobility(),
                                             capture.capture_shape_time_s);
    outcome.has_damping = true;
    outcome.information_seconds = secondsSince(information_started);
  }
  if (!outcome.estimate.allFinite()) throw std::runtime_error("registration returned a nonfinite target");
  outcome.total_seconds = secondsSince(started);
  return outcome;
}

struct OnlineContactPoint {
  ros::Time source_stamp;
  std::uint64_t source_frame_number = 0U;
  ros::Time robot_pose_source_stamp;
  Eigen::Matrix4d transform_base_male = Eigen::Matrix4d::Identity();
};

} // namespace

class ContactManifoldTaskNode {
public:
  ContactManifoldTaskNode(ros::NodeHandle node_handle, ros::NodeHandle private_node_handle)
      : node_handle_(std::move(node_handle)), private_node_handle_(std::move(private_node_handle)) {
    loadParameters();
    if (!config_.shared_probe_mode.empty() && bias_set_ != "target_matrix" && bias_set_ != "camera_conjugated") {
      throw std::runtime_error("shared exploration is only defined for target_matrix and camera_conjugated");
    }
    if (config_.shared_probe_mode == "reuse") loadSharedProbe();
    if (system().solver != Solver::kNone || system().rac) {
      model_ = std::make_unique<cf::ContactFieldModel>(cf::ContactFieldModel::load(config_.model_root));
      if (system().solver == Solver::kCmr || system().solver == Solver::kPcfAndCmr ||
          system().solver == Solver::kCmrMean) {
        cmr_ = std::make_unique<cf::SymmetricCmr>(*model_);
      }
    }
    if (system().solver == Solver::kPcf || system().solver == Solver::kCmrMean) loadStartPerturbations();

    ros::NodeHandle public_node(interface_namespace_);
    state_subscriber_ = node_handle_.subscribe("franka_states", 1, &ContactManifoldTaskNode::stateCallback, this);
    contact_subscriber_ = public_node.subscribe(interface_names_.contact_state, 10,
                                                &ContactManifoldTaskNode::contactCallback, this);
    wrench_subscriber_ = public_node.subscribe(interface_names_.contact_wrench, 1,
                                               &ContactManifoldTaskNode::wrenchCallback, this,
                                               ros::TransportHints().reliable().tcpNoDelay());
    command_publisher_ =
        public_node.advertise<space_assembly_msgs::TrajectoryCommand>(interface_names_.planner_command, 1, false);
    cancel_publisher_ = public_node.advertise<std_msgs::Empty>(interface_names_.controller_cancel, 1, false);
    phase_publisher_ = public_node.advertise<std_msgs::String>("estimation/state", 1, true);
    reference_publisher_ = public_node.advertise<space_assembly_msgs::ContactManifoldReference>(
        interface_names_.contact_manifold_reference, 1, true);
    recording_directory_subscriber_ = public_node.subscribe(
        "data/trajectory_tracking_output_directory", 1, &ContactManifoldTaskNode::recordingDirectoryCallback, this);
    task_timer_ =
        node_handle_.createWallTimer(ros::WallDuration(0.05), &ContactManifoldTaskNode::taskTimerCallback, this);

    setPhase(Phase::kWaiting);
    publishInactiveReference();
    if (model_) {
      ROS_INFO_STREAM("contact_manifold_task: loaded model " << model_->modelId() << " with " << model_->size()
                                                             << " offline poses from " << config_.model_root);
    } else if (system().explores) {
      ROS_INFO("contact_manifold_task: collection only; no model or registration solver");
    } else {
      ROS_INFO("contact_manifold_task: Compliance skips the model, exploration and registration");
    }
  }

  ~ContactManifoldTaskNode() {
    // Withdraw the online reference so the next trial does not inherit it.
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

  const System &system() const { return *config_.system; }

  void loadParameters() {
    private_node_handle_.param<std::string>("interface_namespace", interface_namespace_, "/space_assembly");
    std::string detail;
    if (!space_assembly_common::makeInterfaceNames(interface_namespace_, &interface_names_, &detail)) {
      throw std::runtime_error("contact_manifold_task: " + detail);
    }
    std::string robot_config_root = "/space_assembly/config/robot";
    std::string experiment_config_root = "/space_assembly/config/experiment";
    private_node_handle_.param("robot_config_root", robot_config_root, robot_config_root);
    private_node_handle_.param("experiment_config_root", experiment_config_root, experiment_config_root);
    const ros::NodeHandle robot_node(robot_config_root);
    const ros::NodeHandle experiment_node(experiment_config_root);
    if (!space_assembly_common::loadRobotKinematicsProfile(robot_node, &robot_profile_, &detail) ||
        !runtime_manifold::loadDockingInterfaceConfig(robot_node, robot_profile_.tcp.frame_id, &docking_interface_,
                                                      &detail)) {
      throw std::runtime_error("contact_manifold_task: " + detail);
    }
    Eigen::Matrix4d transform_base_aligned_attachment = Eigen::Matrix4d::Identity();
    if (!runtime_manifold::loadAlignedAttachmentPose(experiment_node, robot_profile_.base_frame_id,
                                                     robot_profile_.tcp.frame_id, &transform_base_aligned_attachment,
                                                     &detail)) {
      throw std::runtime_error("contact_manifold_task: " + detail);
    }
    transform_base_taught_female_ = runtime_manifold::deriveBaseFemaleTransform(
        transform_base_aligned_attachment, docking_interface_.transform_attachment_male);
    config_ = loadTaskConfig(private_node_handle_, experiment_node);
    lie::Vector6d target_wrench_attachment = lie::Vector6d::Zero();
    target_wrench_attachment.z() = config_.target_force_z_attachment;
    config_.capture.target_axial_force =
        transformations::wrenchInTargetFrame(docking_interface_.transform_attachment_male.inverse(),
                                             target_wrench_attachment)
            .z();

    std::string requested_bias_set;
    std::string requested_bias_id;
    private_node_handle_.param<std::string>("bias_set", requested_bias_set, "");
    private_node_handle_.param<std::string>("bias_id", requested_bias_id, "");
    private_node_handle_.param("camera_bias_scale", camera_bias_scale_, 1.0);
    Eigen::Matrix4d transform_target_bias = Eigen::Matrix4d::Identity();
    if (!runtime_manifold::loadBenchmarkTargetBiasTransform(
            experiment_node, robot_profile_.base_frame_id, transform_base_aligned_attachment,
            transform_base_taught_female_, requested_bias_set, requested_bias_id, &bias_set_, &bias_id_,
            &transform_target_bias, &detail, camera_bias_scale_)) {
      throw std::runtime_error("contact_manifold_task: " + detail);
    }
    transform_base_female_ = transform_base_taught_female_ * transform_target_bias;
    initial_bias_translation_target_ = transform_target_bias.block<3, 1>(0, 3);
    initial_bias_rotation_vector_target_ = lie::logRotation(transform_target_bias.block<3, 3>(0, 0));
    ROS_INFO_STREAM("contact_manifold_task: system=" << system().name << ", backend=" << system().backend
                                                     << ", bias=" << bias_set_ << "/" << bias_id_
                                                     << ", initial_female_error="
                                                     << lie::logTransform(transform_target_bias).transpose()
                                                     << ", final_contact_fz_attachment="
                                                     << config_.target_force_z_attachment << " N");
    if (config_.short_preparation) {
      ROS_INFO_STREAM("contact_manifold_task: short preparation: reset and preapproach moves take at least "
                      << config_.short_min_duration << " s at up to " << config_.short_max_translation_speed
                      << " m/s and " << config_.short_max_rotation_speed << " rad/s, settle "
                      << config_.short_settle_duration << " s; capture timing unchanged");
    }
  }

  void stateCallback(const franka_msgs::FrankaStateConstPtr &message) {
    latest_transform_base_attachment_ = tcp_frame::transformBaseTcp(
        transformations::transformFromFrankaArray(message->O_T_EE), robot_profile_.tcp.transform_ee_tcp);
    latest_state_wall_time_ = ros::WallTime::now();
    has_state_ = true;
  }

  void recordingDirectoryCallback(const std_msgs::StringConstPtr &message) {
    if (!message || message->data.empty()) return;
    recording_output_directory_ = message->data;
    if (phase_ == Phase::kHold || phase_ == Phase::kFailed || phase_ == Phase::kPrepared) {
      writeOnlineContactDatasets("recording_directory_available");
    }
  }

  bool stateFresh(const ros::WallTime &now) const {
    return has_state_ && !latest_state_wall_time_.isZero() &&
           (now - latest_state_wall_time_).toSec() <= kMaxFreshStateAge;
  }

  void fail(bool include_registration = true) {
    setPhase(Phase::kFailed);
    publishInactiveReference(include_registration);
  }

  void taskTimerCallback(const ros::WallTimerEvent &) {
    const ros::WallTime now = ros::WallTime::now();
    switch (phase_) {
    case Phase::kPrepared:
      publishInactiveReference();
      return;
    case Phase::kResetRetract:
      if (preCapturePoseReady()) startApproach();
      return;
    case Phase::kHold:
      // Keep the frozen reference alive; the controller drops it after 0.5 s.
      last_reference_sample_.reference_male_body_twist.setZero();
      publishReference(last_guidance_source_frame_);
      return;
    case Phase::kWaiting:
      if (!has_state_ || command_publisher_.getNumSubscribers() == 0U) return;
      if (config_.shared_probe_mode.empty()) {
        startApproach();
      } else if (stateFresh(now)) {
        // Unload vertically at the current lateral pose before recentering.
        capture_approach_frame_ = transform_base_female_;
        Eigen::Matrix4d local = capture_approach_frame_.inverse() * latest_transform_base_attachment_ *
                                docking_interface_.transform_attachment_male;
        local(2, 3) = std::max(local(2, 3), config_.preapproach_z);
        commandPreCapturePath({capture_approach_frame_ * local},
                              config_.short_preparation ? shortPreparationLimits(config_.transfer_max_duration)
                                                        : transferLimits(config_.recovery_retract_duration),
                              "shared_matrix_reset_retract");
        setPhase(Phase::kResetRetract);
        publishInactiveReference();
      }
      return;
    case Phase::kApproach:
      updateApproach();
      return;
    case Phase::kContactProbe:
      if (precontact_wrench_time_.isZero() || (now - precontact_wrench_time_).toSec() > kMaxFreshStateAge) {
        ROS_ERROR("contact_manifold_task: final descent lost fresh paired wrench");
        fail();
        return;
      }
      // Contact may start the adjustment early; without contact it starts at
      // the end of the nominal five-second descent.
      if ((now - final_descent_start_time_).toSec() >= config_.final_descent_duration && latest_precontact_message_) {
        startFinalContactReference(*latest_precontact_message_, false);
        return;
      }
      if (now >= contact_probe_deadline_) {
        ROS_ERROR_STREAM("contact_manifold_task: capture window ended after " << config_.capture.capture_duration
                                                                             << " s without valid contact");
        fail(false);
      }
      return;
    case Phase::kPreCaptureAlign:
      if (preCapturePoseReady()) {
        if (config_.shared_probe_mode == "collect" || !system().capture) {
          setPhase(Phase::kPrepared);
          publishInactiveReference();
        } else {
          startContactProbe();
        }
      }
      return;
    case Phase::kRegister:
      finishRegistration();
      return;
    case Phase::kDirectInsert:
    case Phase::kGuide:
      updateCapture(now, last_guidance_source_frame_);
      return;
    case Phase::kExplore:
      if (!registration_started_ && now >= exploration_start_time_ &&
          (now - exploration_start_time_).toSec() >= config_.observation_duration) {
        registration_started_ = true;
        startRegistration();
      }
      return;
    case Phase::kFailed:
      return;
    }
  }

  // Capture systems move around the visual prior. The registration-only
  // variant moves around the taught target (the planner applies no bias), as
  // the simulation does; its prior enters only the solvers.
  const Eigen::Matrix4d &motionFrame() const {
    return system().capture ? transform_base_female_ : transform_base_taught_female_;
  }

  void startApproach() {
    capture_approach_frame_ = motionFrame();
    expected_preapproach_transform_ = attachmentTarget(capture_approach_frame_, malePose(0.0, 0.0, config_.preapproach_z));
    const ros::WallTime now = ros::WallTime::now();
    double duration = 0.0;
    if (config_.short_preparation) {
      // The same preapproach target as the profile, as one segment under the short-preparation limits.
      duration = commandPreCapturePath({capture_approach_frame_ * malePose(0.0, 0.0, config_.preapproach_z)},
                                       shortPreparationLimits(config_.initial_approach_max_duration),
                                       "contact_manifold_approach");
    } else {
      duration = config_.initial_approach_adaptive
                     ? space_assembly_runtime::adaptiveQuinticDuration(
                           latest_transform_base_attachment_, expected_preapproach_transform_,
                           config_.initial_approach_min_duration, config_.initial_approach_max_duration,
                           config_.initial_approach_max_translation_speed, config_.initial_approach_max_rotation_speed)
                     : config_.initial_approach_duration;
      space_assembly_msgs::TrajectoryCommand command;
      command.header.stamp = ros::Time::now();
      command.header.frame_id = robot_profile_.base_frame_id;
      command.command_id = "contact_manifold_approach";
      command.mode = space_assembly_msgs::TrajectoryCommand::MODE_PROFILE;
      command.profile_name = config_.approach_profile;
      if (system().capture) {
        command.bias_set = bias_set_;
        command.bias_id = bias_id_;
        command.camera_bias_scale = camera_bias_scale_;
      }
      command.hold_last_point = true;
      command_publisher_.publish(command);
    }
    approach_transition_earliest_time_ = now + ros::WallDuration(config_.trajectory_start_delay + duration);
    approach_deadline_ = approach_transition_earliest_time_ + ros::WallDuration(config_.approach_timeout_margin);
    approach_pose_reached_since_ = ros::WallTime();
    setPhase(Phase::kApproach);
    publishInactiveReference();
    ROS_INFO_STREAM("contact_manifold_task: moving to the " << (system().capture ? "estimated" : "taught")
                                                             << "-female preapproach with `"
                    << (config_.short_preparation ? std::string("short_preparation") : config_.approach_profile)
                    << "` for " << duration << " s");
  }

  void updateApproach() {
    const ros::WallTime now = ros::WallTime::now();
    if (now < approach_transition_earliest_time_) return;
    if (!stateFresh(now)) {
      if (now >= approach_deadline_) {
        ROS_ERROR("contact_manifold_task: preapproach timed out with stale robot state");
        fail(false);
      } else {
        ROS_WARN_THROTTLE(1.0, "contact_manifold_task: waiting for fresh robot state");
      }
      return;
    }
    const double translation_error = (latest_transform_base_attachment_.block<3, 1>(0, 3) -
                                      expected_preapproach_transform_.block<3, 1>(0, 3))
                                         .norm();
    const double rotation_error = lie::logRotation(expected_preapproach_transform_.block<3, 3>(0, 0).transpose() *
                                                   latest_transform_base_attachment_.block<3, 3>(0, 0))
                                      .norm();
    if (translation_error > config_.approach_position_tolerance ||
        rotation_error > config_.approach_rotation_tolerance) {
      approach_pose_reached_since_ = ros::WallTime();
      if (now >= approach_deadline_) {
        ROS_ERROR_STREAM("contact_manifold_task: preapproach pose not reached, translation_error="
                         << 1000.0 * translation_error << " mm, rotation_error="
                         << rotation_error / kDegreesToRadians << " deg");
        fail(false);
      } else {
        ROS_INFO_STREAM_THROTTLE(1.0, "contact_manifold_task: waiting for preapproach pose, translation_error="
                                          << 1000.0 * translation_error << " mm, rotation_error="
                                          << rotation_error / kDegreesToRadians << " deg");
      }
      return;
    }
    if (approach_pose_reached_since_.isZero()) {
      approach_pose_reached_since_ = now;
      return;
    }
    if ((now - approach_pose_reached_since_).toSec() < config_.approach_settle_duration) return;

    if (!system().explores) {
      ROS_INFO("contact_manifold_task: preapproach settled; Compliance goes straight to the final descent");
      resetRunData();
      recovery_base_male_ = estimation::commonPreCapturePose(capture_approach_frame_, config_.preapproach_z);
      recovery_transition_earliest_time_ = now;
      recovery_deadline_ = now + ros::WallDuration(config_.approach_timeout_margin);
      recovery_pose_reached_since_ = ros::WallTime{};
      setPhase(Phase::kPreCaptureAlign);
      publishInactiveReference();
    } else if (config_.shared_probe_mode == "reuse") {
      resetRunData();
      observations_ = shared_observations_;
      startRegistration();
    } else {
      ROS_INFO("contact_manifold_task: preapproach settled; starting the descent and exploration");
      startExploration();
    }
  }

  bool validPairedContactPose(const space_assembly_msgs::ContactState &message) const {
    const auto &pose = message.paired_tcp_pose.pose;
    const Eigen::Vector3d position(pose.position.x, pose.position.y, pose.position.z);
    const Eigen::Vector4d quaternion(pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
    return message.valid && !message.header.stamp.isZero() && !message.paired_tcp_pose.header.stamp.isZero() &&
           message.paired_tcp_pose.header.frame_id == robot_profile_.base_frame_id &&
           std::isfinite(message.force_norm) && position.allFinite() && quaternion.allFinite() &&
           std::abs(quaternion.norm() - 1.0) <= 1e-8;
  }

  Eigen::Matrix4d pairedMalePose(const space_assembly_msgs::ContactState &message) const {
    return transformations::transformFromPose(message.paired_tcp_pose.pose) *
           docking_interface_.transform_attachment_male;
  }

  void contactCallback(const space_assembly_msgs::ContactStateConstPtr &message) {
    if (!message->valid || !has_state_) return;
    const ros::WallTime now = ros::WallTime::now();
    if (phase_ == Phase::kApproach) {
      ROS_WARN_THROTTLE(1.0, "contact_manifold_task: contact during preapproach; waiting for the planned pose");
      return;
    }
    const bool in_window = phase_ == Phase::kExplore && now >= exploration_start_time_ &&
                           (now - exploration_start_time_).toSec() < config_.observation_duration;
    if (in_window && !message->in_contact) {
      ROS_WARN_STREAM_THROTTLE(1.0, "contact_manifold_task: contact interrupted; pausing with "
                                        << observations_.size() << " observations");
      return;
    }
    if (!message->in_contact) return;
    if (phase_ == Phase::kExplore && !has_first_contact_pose_ &&
        message->paired_tcp_pose.header.stamp >= exploration_command_stamp_ && validPairedContactPose(*message)) {
      first_contact_base_male_ = pairedMalePose(*message);
      has_first_contact_pose_ = true;
    }
    if (phase_ == Phase::kContactProbe || phase_ == Phase::kPreCaptureAlign || phase_ == Phase::kRegister ||
        phase_ == Phase::kDirectInsert || phase_ == Phase::kGuide || phase_ == Phase::kHold) {
      appendOnlineContactPoint(*message, false);  // recorded only
      return;
    }
    if (!in_window || (has_last_contact_source_frame_ && message->source_frame_number == last_contact_source_frame_) ||
        message->force_norm < config_.min_observation_force_norm ||
        message->force_norm > config_.max_observation_force_norm || !validPairedContactPose(*message)) {
      return;
    }
    last_contact_source_frame_ = message->source_frame_number;
    has_last_contact_source_frame_ = true;
    observations_.push_back(pairedMalePose(*message));
    appendOnlineContactPoint(*message, true);
    ROS_INFO_STREAM_THROTTLE(1.0, "contact_manifold_task: raw observations=" << observations_.size());
  }

  void resetRunData() {
    has_first_contact_pose_ = false;
    observations_.clear();
    processed_observations_.clear();
    online_spiral_contact_points_.clear();
    online_combined_contact_points_.clear();
    seen_online_contact_identities_.clear();
    seen_online_robot_pose_identities_.clear();
    distinct_observation_count_ = 0U;
    registration_ = RegistrationOutcome{};
    registration_error_.clear();
    coverage_.setZero();
    registration_delta_.setZero();
    has_last_contact_source_frame_ = false;
    registration_started_ = false;
    registration_result_ready_ = false;
    registration_completed_ = false;
    registration_correction_applied_ = false;
  }

  bool preCapturePoseReady() {
    const ros::WallTime now = ros::WallTime::now();
    if (now < recovery_transition_earliest_time_) return false;
    const Eigen::Matrix4d actual = latest_transform_base_attachment_ * docking_interface_.transform_attachment_male;
    const bool ready =
        stateFresh(now) && !precontact_wrench_time_.isZero() &&
        (now - precontact_wrench_time_).toSec() <= kMaxFreshStateAge &&
        precontact_force_norm_ < config_.final_contact_capture_force_z &&
        (actual.block<3, 1>(0, 3) - recovery_base_male_.block<3, 1>(0, 3)).norm() <= 0.0005 &&
        lie::logRotation(recovery_base_male_.block<3, 3>(0, 0).transpose() * actual.block<3, 3>(0, 0)).norm() <=
            0.5 * kDegreesToRadians;
    if (!ready) {
      recovery_pose_reached_since_ = ros::WallTime{};
    } else if (recovery_pose_reached_since_.isZero()) {
      recovery_pose_reached_since_ = now;
    }
    if (ready && (now - recovery_pose_reached_since_).toSec() >= config_.recovery_settle_duration) return true;
    if (now >= recovery_deadline_) {
      ROS_ERROR("contact_manifold_task: pre-capture pose/unloaded-wrench gate timed out");
      fail();
    }
    return false;
  }

  MotionLimits transferLimits(double minimum_duration) const {
    return {minimum_duration, config_.transfer_max_duration, config_.transfer_max_translation_speed,
            config_.transfer_max_rotation_speed};
  }

  MotionLimits shortPreparationLimits(double maximum_duration) const {
    return {config_.short_min_duration, maximum_duration, config_.short_max_translation_speed,
            config_.short_max_rotation_speed};
  }

  void commandPreCapturePose(const Eigen::Matrix4d &pose, double minimum_duration, const std::string &command_id) {
    commandPreCapturePath({pose}, transferLimits(minimum_duration), command_id);
  }

  // Male-pose waypoints; each segment is a quintic within the given limits.
  // Returns the planned duration.
  double commandPreCapturePath(const estimation::TransformVector &poses, const MotionLimits &limits,
                               const std::string &command_id) {
    space_assembly_msgs::TrajectoryCommand command;
    command.header.stamp = ros::Time::now();
    command.header.frame_id = robot_profile_.base_frame_id;
    command.command_id = command_id;
    command.mode = space_assembly_msgs::TrajectoryCommand::MODE_MULTI_CARTESIAN;
    command.target_type = space_assembly_msgs::TrajectoryCommand::TARGET_TYPE_ABSOLUTE;
    command.hold_last_point = true;
    Eigen::Matrix4d previous = latest_transform_base_attachment_;
    double duration = 0.0;
    for (const Eigen::Matrix4d &pose : poses) {
      const Eigen::Matrix4d attachment = pose * docking_interface_.transform_attachment_male.inverse();
      const double segment = space_assembly_runtime::adaptiveQuinticDuration(
          previous, attachment, limits.min_duration, limits.max_duration, limits.max_translation_speed,
          limits.max_rotation_speed);
      space_assembly_msgs::CartesianWaypoint waypoint;
      waypoint.pose = transformations::poseFromTransform(attachment);
      waypoint.duration_from_previous = ros::Duration(segment);
      command.waypoints.push_back(waypoint);
      previous = attachment;
      duration += segment;
    }
    recovery_base_male_ = poses.back();
    recovery_transition_earliest_time_ =
        ros::WallTime::now() + ros::WallDuration(config_.trajectory_start_delay + duration);
    recovery_deadline_ = recovery_transition_earliest_time_ +
                         ros::WallDuration(config_.recovery_settle_duration + config_.approach_timeout_margin);
    recovery_pose_reached_since_ = ros::WallTime{};
    command_publisher_.publish(command);
    return duration;
  }

  void startContactProbe() {
    // Every system starts from the common prior preapproach; this command
    // starts the shared execution clock.
    space_assembly_msgs::TrajectoryCommand command;
    command.header.stamp = ros::Time::now();
    command.header.frame_id = robot_profile_.base_frame_id;
    command.command_id = "contact_manifold_final_descent";
    command.mode = space_assembly_msgs::TrajectoryCommand::MODE_MULTI_CARTESIAN;
    command.target_type = space_assembly_msgs::TrajectoryCommand::TARGET_TYPE_ABSOLUTE;
    command.hold_last_point = true;
    space_assembly_msgs::CartesianWaypoint waypoint;
    waypoint.pose = transformations::poseFromTransform(attachmentTarget(transform_base_female_,
                                                                        malePose(0.0, 0.0, config_.insertion_z)));
    // The planner start delay is part of the nominal descent time.
    waypoint.duration_from_previous = ros::Duration(config_.final_descent_duration - config_.trajectory_start_delay);
    command.waypoints.push_back(waypoint);
    final_descent_gate_.begin(command.header.stamp.toSec() + config_.trajectory_start_delay,
                              config_.final_contact_capture_force_z, config_.final_contact_capture_debounce);
    final_descent_start_time_ = ros::WallTime::now();
    contact_probe_deadline_ = final_descent_start_time_ + ros::WallDuration(config_.capture.capture_duration);
    command_publisher_.publish(command);
    setPhase(Phase::kContactProbe);
    publishInactiveReference(true);
    ROS_INFO_STREAM("contact_manifold_task: final descent; adjustment starts at contact (Fz "
                    << config_.final_contact_capture_force_z << " N for " << config_.final_contact_capture_debounce
                    << " s) or after " << config_.final_descent_duration << " s; deadline "
                    << config_.capture.capture_duration << " s");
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
    if (system().capture) {
      command.bias_set = bias_set_;
      command.bias_id = bias_id_;
      command.camera_bias_scale = camera_bias_scale_;
    }
    command.spiral_episode_count = 1U;
    command.hold_last_point = true;
    command_publisher_.publish(command);

    double delay = config_.trajectory_start_delay + config_.contact_establish_duration;
    if (!config_.exploration_starts_from_current_pose) {
      const Eigen::Matrix4d preapproach =
          attachmentTarget(capture_approach_frame_, malePose(0.0, 0.0, config_.preapproach_z));
      delay += space_assembly_runtime::adaptiveQuinticDuration(
                   latest_transform_base_attachment_, preapproach, config_.transfer_min_duration,
                   config_.transfer_max_duration, config_.transfer_max_translation_speed,
                   config_.transfer_max_rotation_speed) +
               config_.approach_duration;
    }
    exploration_start_time_ = ros::WallTime::now() + ros::WallDuration(delay);
    setPhase(Phase::kExplore);
    publishInactiveReference();
    ROS_INFO_STREAM("contact_manifold_task: exploring with `" << config_.exploration_profile << "` for "
                                                             << config_.observation_duration
                                                             << " s; the observation window starts in " << delay
                                                             << " s");
  }

  void loadSharedProbe() {
    std::ifstream stream(config_.shared_probe_path);
    Json::Value probe;
    Json::Reader reader;
    if (!stream || !reader.parse(stream, probe, false)) {
      throw std::runtime_error("cannot read shared probe " + config_.shared_probe_path);
    }
    // Reuse is only valid for the same visual prior as the collection trial.
    if ((matrixFromJson(probe["prior_row_major"]) - transform_base_female_).cwiseAbs().maxCoeff() > 1e-12) {
      throw std::runtime_error("shared probe visual prior differs from this trial");
    }
    for (const Json::Value &entry : probe["observations_row_major"]) {
      shared_observations_.push_back(matrixFromJson(entry));
    }
  }

  // Seven fixed right perturbations of the prior for the eight PCF and CMR starts;
  // the runner selects them per block so that the starts are reproducible offline.
  void loadStartPerturbations() {
    std::ifstream stream(config_.start_perturbation_path);
    Json::Value document;
    Json::Reader reader;
    if (!stream || !reader.parse(stream, document, false) || !document.isObject() ||
        !document.isMember(config_.start_perturbation_key)) {
      throw std::runtime_error("cannot read start perturbations `" + config_.start_perturbation_key + "` from " +
                               config_.start_perturbation_path);
    }
    const Json::Value &rows = document[config_.start_perturbation_key];
    if (!rows.isArray() || rows.size() != 7U) throw std::runtime_error("start perturbations must hold seven rows");
    for (const Json::Value &row : rows) {
      if (!row.isArray() || row.size() != 6U) throw std::runtime_error("each start perturbation needs six values");
      cf::Vector6d perturbation;
      for (Json::ArrayIndex k = 0; k < 6U; ++k) perturbation[static_cast<Eigen::Index>(k)] = row[k].asDouble();
      if (!perturbation.allFinite()) throw std::runtime_error("start perturbations must be finite");
      start_perturbations_.push_back(perturbation);
    }
  }

  // Collection keeps the exact registration input for the other systems of
  // the block and never replaces an existing probe.
  void writeSharedProbe() const {
    const std::filesystem::path path(config_.shared_probe_path);
    if (std::filesystem::exists(path)) throw std::runtime_error("shared probe already exists: " + path.string());
    std::filesystem::create_directories(path.parent_path());
    Json::Value probe(Json::objectValue);
    probe["block_id"] = config_.shared_block_id;
    probe["bias_id"] = bias_id_;
    probe["base_frame"] = robot_profile_.base_frame_id;
    probe["prior_row_major"] = rowMajor(transform_base_female_);
    probe["observations_row_major"] = Json::Value(Json::arrayValue);
    for (const Eigen::Matrix4d &observation : processed_observations_) {
      probe["observations_row_major"].append(rowMajor(observation));
    }
    Json::StreamWriterBuilder builder;
    builder["indentation"] = "";
    const std::string temporary = path.string() + ".tmp";
    std::ofstream(temporary) << Json::writeString(builder, probe) << '\n';
    std::filesystem::rename(temporary, path);
  }

  void startRegistration() {
    const bool reuse = config_.shared_probe_mode == "reuse";
    if ((!reuse && !has_first_contact_pose_) || !stateFresh(ros::WallTime::now())) {
      ROS_ERROR("contact_manifold_task: missing first-contact pose or fresh state; capture cancelled");
      fail();
      return;
    }
    // Lift without changing lateral pose or attitude while the estimate is
    // computed; after unloading, return to the common preapproach.
    if (reuse) {
      recovery_base_male_ = estimation::commonPreCapturePose(capture_approach_frame_, config_.preapproach_z);
      recovery_transition_earliest_time_ = ros::WallTime::now();
      recovery_deadline_ = recovery_transition_earliest_time_ + ros::WallDuration(config_.approach_timeout_margin);
      recovery_pose_reached_since_ = ros::WallTime{};
    } else {
      Eigen::Matrix4d lift = capture_approach_frame_.inverse() * latest_transform_base_attachment_ *
                             docking_interface_.transform_attachment_male;
      if (!system().capture && lift(2, 3) > 0.0) {
        // Partially inserted: recenter on the taught axis at the current
        // depth, then withdraw along it.
        commandPreCapturePath({capture_approach_frame_ * malePose(0.0, 0.0, lift(2, 3)),
                               estimation::commonPreCapturePose(capture_approach_frame_, config_.preapproach_z)},
                              transferLimits(config_.recovery_retract_duration), "contact_manifold_withdraw");
      } else {
        lift(2, 3) = std::max(config_.preapproach_z, lift(2, 3) + 0.005);
        commandPreCapturePose(capture_approach_frame_ * lift, config_.recovery_retract_duration,
                              "contact_manifold_retract");
      }
    }
    // Every registration system uses the same force gate, pose-change filter and all kept poses.
    processed_observations_ =
        reuse ? shared_observations_
              : filterByPoseChange(observations_, config_.dedup_translation, config_.dedup_rotation);
    try {
      const cf::ObservationGate gate = cf::validateObservations(
          processed_observations_, config_.minimum_coverage_translation, config_.minimum_coverage_rotation);
      distinct_observation_count_ = gate.distinct;
      coverage_ << gate.translation_coverage, gate.rotation_coverage;
      if (config_.shared_probe_mode == "collect") writeSharedProbe();
    } catch (const std::exception &error) {
      const std::string reason = error.what();
      const bool quality_warning = !system().capture &&
          (reason == "Need 100--10000 selected observations" ||
           reason == "Fewer than 100 distinct observation matrices" ||
           reason.rfind("Input coverage ", 0) == 0);
      if (quality_warning) {
        registration_error_ = reason;
        ROS_WARN_STREAM("contact_manifold_task: collection quality warning: " << reason
                        << "; retaining observations and completing retraction");
      } else {
        ROS_ERROR_STREAM("contact_manifold_task: " << observations_.size() << " raw / "
                                                   << processed_observations_.size()
                                                   << " processed observations rejected: " << error.what());
        fail();
        return;
      }
    }
    setPhase(Phase::kRegister);
    publishInactiveReference();
    registration_prior_ = transform_base_female_;
    registration_starts_.clear();
    if (system().solver == Solver::kPcf || system().solver == Solver::kCmrMean) {
      registration_starts_.push_back(registration_prior_);
      for (const cf::Vector6d &perturbation : start_perturbations_)
        registration_starts_.push_back(registration_prior_ * cf::cmrExp(perturbation));
    }
    registration_status_ = "pending";
    registration_deadline_ = ros::WallTime::now() + ros::WallDuration(kRegistrationTimeout);
    registration_future_ = std::async(std::launch::async, registerAndShape, model_.get(), cmr_.get(), system(),
                                      processed_observations_, registration_prior_, config_.capture,
                                      malePose(0.0, 0.0, config_.insertion_z), registration_starts_);
    ROS_INFO_STREAM("contact_manifold_task: " << (system().capture ? "registering " : "retaining ")
                                                          << processed_observations_.size()
                                                          << " observations during the retraction");
  }

  void finishRegistration() {
    const bool retracted = preCapturePoseReady();
    if (phase_ == Phase::kFailed) return;
    if (!registration_result_ready_) {
      if (registration_future_.wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
        if (ros::WallTime::now() >= registration_deadline_) {
          ROS_ERROR("contact_manifold_task: registration timed out; capture cancelled");
          registration_status_ = "timeout";
          fail();
        }
        return;
      }
      try {
        registration_ = registration_future_.get();
        registration_status_ = !system().capture ? "skipped_collection_only" : "ok";
        registration_result_ready_ = true;
      } catch (const std::exception &error) {
        registration_status_ = "error";
        registration_error_ = error.what();
        ROS_ERROR_STREAM("contact_manifold_task: registration failed: " << error.what());
        fail();
        return;
      }
    }
    if (!retracted) return;

    registration_delta_ = lie::logTransform(registration_prior_.inverse() * registration_.estimate);
    registration_correction_applied_ =
        config_.shared_probe_mode != "collect" && system().capture && system().solver != Solver::kNone;
    if (registration_correction_applied_) transform_base_female_ = registration_.estimate;
    registration_completed_ = registration_correction_applied_;
    ROS_INFO_STREAM("contact_manifold_task: " << system().name
                                              << (system().capture ? " registered " : " collected ")
                                              << processed_observations_.size()
                                              << " observations (" << observations_.size() << " raw) in "
                                              << registration_.total_seconds << " s, iterations="
                                              << registration_.iterations << ", delta="
                                              << registration_delta_.transpose() << ", applied="
                                              << (registration_correction_applied_ ? "true" : "false"));
    if (config_.short_preparation && config_.shared_probe_mode == "reuse" && system().capture) {
      // Reuse registers at the common preapproach (gated above), so the capture starts here.
      startContactProbe();
      return;
    }
    commandPreCapturePose(estimation::commonPreCapturePose(capture_approach_frame_, config_.preapproach_z),
                          config_.recovery_recenter_duration, "contact_manifold_return_common_preapproach");
    setPhase(Phase::kPreCaptureAlign);
    publishInactiveReference(true);
  }

  void startFinalContactReference(const space_assembly_msgs::FtWrenchStamped &contact, bool confirmed_contact = true) {
    const ros::WallTime now = ros::WallTime::now();
    const double descent_elapsed = (now - final_descent_start_time_).toSec();
    const double remaining = estimation::remainingCaptureBudget(descent_elapsed, config_.capture.capture_duration);
    if (remaining <= 0.0) {
      fail();
      return;
    }
    estimation::CaptureConfig capture = config_.capture;
    capture.capture_duration = remaining;
    capture.motion_duration = std::min(remaining, std::max(0.001, config_.final_descent_duration - descent_elapsed));
    capture_reference_ = std::make_unique<estimation::CaptureReference>(capture);
    if (system().rac) {
      capture_reference_->enableRac(registration_.damping);
      openRacLog();
    }
    // Early contact starts from its paired measured pose; the timed switch
    // keeps the planned terminal reference.
    const Eigen::Matrix4d measured_attachment = transformations::transformFromPose(contact.paired_tcp_pose.pose);
    const Eigen::Matrix4d measured_male = measured_attachment * docking_interface_.transform_attachment_male;
    const Eigen::Matrix4d reference_male =
        confirmed_contact ? measured_male : transform_base_female_ * malePose(0.0, 0.0, config_.insertion_z);
    if (confirmed_contact) final_contact_base_male_ = measured_male;
    const lie::Vector6d initial_wrench = transformations::wrenchInTargetFrame(
        reference_male.inverse() * measured_attachment, transformations::vectorFromWrench(contact.wrench));
    capture_reference_->reset(transform_base_female_, reference_male, malePose(0.0, 0.0, config_.insertion_z));
    last_reference_sample_ = capture_reference_->update(0.0, 0.0, initial_wrench, true, confirmed_contact, 0.0);
    if (++reference_generation_ == 0U) ++reference_generation_;
    has_last_guidance_source_frame_ = true;
    last_guidance_source_frame_ = contact.source_frame_number;
    has_last_guidance_time_ = true;
    has_latest_guidance_wrench_ = true;
    latest_guidance_wrench_reference_male_ = initial_wrench;
    latest_guidance_wrench_attachment_ = transformations::vectorFromWrench(contact.wrench);
    latest_guidance_transform_base_attachment_ = measured_attachment;
    latest_guidance_source_stamp_ = contact.header.stamp;
    latest_guidance_pose_stamp_ = contact.paired_tcp_pose.header.stamp;
    final_axial_contact_established_ = confirmed_contact;
    final_axial_contact_established_time_ = confirmed_contact ? now : ros::WallTime{};
    force_quality_since_ = ros::WallTime{};
    force_quality_last_ = ros::WallTime{};
    force_quality_max_duration_ = 0.0;
    guidance_start_time_ = now;
    last_guidance_time_ = latest_guidance_wrench_time_ = now;
    final_descent_elapsed_ = descent_elapsed;
    setPhase(system().rac ? Phase::kGuide : Phase::kDirectInsert);
    publishReference(contact.source_frame_number);
    ROS_INFO_STREAM("contact_manifold_task: " << system().name
                                              << " starts the capture adjustment; confirmed_contact="
                                              << confirmed_contact << ", target Fz(attachment)="
                                              << config_.target_force_z_attachment << " N, rac="
                                              << (system().rac ? "true" : "false"));
  }

  bool freshPairedWrench(const space_assembly_msgs::FtWrenchStamped &message, const ros::Time &received) const {
    const auto &pose = message.paired_tcp_pose.pose;
    const Eigen::Vector3d position(pose.position.x, pose.position.y, pose.position.z);
    const Eigen::Vector4d quaternion(pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);
    return !received.isZero() && !message.header.stamp.isZero() && !message.paired_tcp_pose.header.stamp.isZero() &&
           position.allFinite() && quaternion.allFinite() && std::abs(quaternion.norm() - 1.0) <= 1e-8 &&
           transformations::vectorFromWrench(message.wrench).allFinite() &&
           (received - message.header.stamp).toSec() <= kMaxFreshStateAge &&
           (received - message.paired_tcp_pose.header.stamp).toSec() <= kMaxFreshStateAge &&
           (message.header.stamp - received).toSec() <= 0.001 &&
           (message.paired_tcp_pose.header.stamp - received).toSec() <= 0.001;
  }

  void wrenchCallback(const space_assembly_msgs::FtWrenchStampedConstPtr &message) {
    if (!message || message->header.frame_id != robot_profile_.tcp.frame_id ||
        message->paired_tcp_pose.header.frame_id != robot_profile_.base_frame_id) {
      return;
    }
    const lie::Vector6d wrench_attachment = transformations::vectorFromWrench(message->wrench);
    const ros::Time received = ros::Time::now();
    const bool fresh = freshPairedWrench(*message, received);
    const double directed_force = std::copysign(1.0, config_.target_force_z_attachment) * wrench_attachment.z();
    if (fresh) {
      precontact_wrench_time_ = ros::WallTime::now();
      precontact_force_norm_ = wrench_attachment.head<3>().norm();
      latest_precontact_message_ = message;
    }
    if ((phase_ == Phase::kDirectInsert || phase_ == Phase::kGuide) && !final_axial_contact_established_ && fresh &&
        final_descent_gate_.observe(received.toSec(), message->header.stamp.toSec(),
                                    message->paired_tcp_pose.header.stamp.toSec(), message->source_frame_number,
                                    directed_force)) {
      // Only the force ramp starts here; the execution clock is unchanged.
      final_axial_contact_established_ = true;
      final_axial_contact_established_time_ = ros::WallTime::now();
      final_contact_base_male_ = transformations::transformFromPose(message->paired_tcp_pose.pose) *
                                 docking_interface_.transform_attachment_male;
    }
    if (phase_ == Phase::kExplore && fresh && precontact_force_norm_ >= config_.final_contact_abort_force_norm) {
      ROS_ERROR("contact_manifold_task: force limit exceeded during exploration");
      fail();
      return;
    }
    if (phase_ == Phase::kResetRetract || phase_ == Phase::kRegister || phase_ == Phase::kPreCaptureAlign ||
        phase_ == Phase::kContactProbe) {
      if (fresh && precontact_force_norm_ >= config_.final_contact_abort_force_norm) {
        ROS_ERROR("contact_manifold_task: force limit exceeded during capture preparation");
        fail();
        return;
      }
      if (phase_ == Phase::kContactProbe && fresh &&
          final_descent_gate_.observe(received.toSec(), message->header.stamp.toSec(),
                                      message->paired_tcp_pose.header.stamp.toSec(), message->source_frame_number,
                                      directed_force)) {
        startFinalContactReference(*message);
      }
      return;
    }
    if (phase_ == Phase::kHold) {
      if (!wrench_attachment.allFinite() ||
          wrench_attachment.head<3>().norm() >= config_.final_contact_abort_force_norm) {
        ROS_ERROR("contact_manifold_task: hold force exceeded the abort threshold");
        fail();
      }
      return;
    }
    if ((phase_ != Phase::kDirectInsert && phase_ != Phase::kGuide) ||
        (has_last_guidance_source_frame_ && message->source_frame_number == last_guidance_source_frame_)) {
      return;
    }
    if (system().rac && (!fresh || (has_last_guidance_source_frame_ &&
                                    message->source_frame_number <= last_guidance_source_frame_))) {
      ROS_WARN_THROTTLE(1.0, "contact_manifold_task: ignoring stale paired capture wrench");
      return;
    }
    last_guidance_source_frame_ = message->source_frame_number;
    has_last_guidance_source_frame_ = true;

    const ros::WallTime now = ros::WallTime::now();
    const Eigen::Matrix4d actual_attachment = transformations::transformFromPose(message->paired_tcp_pose.pose);
    const double force_norm = wrench_attachment.head<3>().norm();
    // Force quality is measured on fresh unique samples after the ramp.
    if (final_axial_contact_established_ &&
        (now - final_axial_contact_established_time_).toSec() >=
            config_.capture.axial_force_activation_duration &&
        std::abs(wrench_attachment.z() - config_.target_force_z_attachment) <= 0.3) {
      if (force_quality_since_.isZero() || force_quality_last_.isZero() ||
          (now - force_quality_last_).toSec() > kMaxWrenchUpdateInterval) {
        force_quality_since_ = now;
      }
      force_quality_max_duration_ = std::max(force_quality_max_duration_, (now - force_quality_since_).toSec());
    } else {
      force_quality_since_ = ros::WallTime{};
    }
    force_quality_last_ = now;
    if (!std::isfinite(force_norm) || force_norm >= config_.final_contact_abort_force_norm) {
      ROS_ERROR_STREAM("contact_manifold_task: contact force " << force_norm << " N reached the abort threshold "
                                                               << config_.final_contact_abort_force_norm << " N");
      fail();
      return;
    }
    const Eigen::Matrix4d actual_male = actual_attachment * docking_interface_.transform_attachment_male;
    lie::Vector6d wrench_reference_male = transformations::wrenchInTargetFrame(
        last_reference_sample_.transform_base_reference_male.inverse() * actual_male,
        transformations::wrenchInTargetFrame(docking_interface_.transform_attachment_male.inverse(),
                                             wrench_attachment));
    if (phase_ == Phase::kDirectInsert) {
      wrench_reference_male.x() = 0.0;
      wrench_reference_male.y() = 0.0;
      wrench_reference_male.tail<3>().setZero();
    }
    latest_guidance_wrench_reference_male_ = wrench_reference_male;
    if (system().rac) {
      latest_guidance_wrench_attachment_ = wrench_attachment;
      latest_guidance_transform_base_attachment_ = actual_attachment;
      latest_guidance_source_stamp_ = message->header.stamp;
      latest_guidance_pose_stamp_ = message->paired_tcp_pose.header.stamp;
    }
    latest_guidance_wrench_time_ = now;
    has_latest_guidance_wrench_ = true;
    updateCapture(now, message->source_frame_number);
  }

  void updateCapture(const ros::WallTime &now, std::uint64_t source_frame_number) {
    if ((phase_ != Phase::kDirectInsert && phase_ != Phase::kGuide) || guidance_start_time_.isZero()) return;
    const double dt = has_last_guidance_time_
                          ? std::min(std::max(0.0, (now - last_guidance_time_).toSec()), kMaxWrenchUpdateInterval)
                          : 0.0;
    bool wrench_fresh = has_latest_guidance_wrench_ && !latest_guidance_wrench_time_.isZero() &&
                        (now - latest_guidance_wrench_time_).toSec() <= kMaxWrenchUpdateInterval;
    lie::Vector6d wrench = wrench_fresh ? latest_guidance_wrench_reference_male_ : lie::Vector6d::Zero();
    if (system().rac && wrench_fresh) {
      const ros::Time source_now = ros::Time::now();
      wrench_fresh = (source_now - latest_guidance_source_stamp_).toSec() <= kMaxFreshStateAge &&
                     (source_now - latest_guidance_pose_stamp_).toSec() <= kMaxFreshStateAge;
      // Re-express the paired measured wrench at the current reference.
      wrench = transformations::wrenchInTargetFrame(
          last_reference_sample_.transform_base_reference_male.inverse() * latest_guidance_transform_base_attachment_,
          latest_guidance_wrench_attachment_);
    }
    const double motion_elapsed = std::max(0.0, (now - guidance_start_time_).toSec());
    const double axial_contact_elapsed =
        final_axial_contact_established_ && !final_axial_contact_established_time_.isZero()
            ? std::max(0.0, (now - final_axial_contact_established_time_).toSec())
            : 0.0;
    last_guidance_time_ = now;
    has_last_guidance_time_ = true;
    const estimation::Vector5d previous_q =
        last_reference_sample_.has_rac_step ? last_reference_sample_.rac.q_new : estimation::Vector5d::Zero();
    const Eigen::Matrix4d previous_reference = last_reference_sample_.transform_base_reference_male;
    try {
      last_reference_sample_ = capture_reference_->update(dt, motion_elapsed, wrench, wrench_fresh,
                                                          final_axial_contact_established_, axial_contact_elapsed);
      if (last_reference_sample_.has_rac_step) {
        appendRacLog((now - final_descent_start_time_).toSec(), previous_q, previous_reference, wrench);
      }
    } catch (const std::exception &error) {
      ROS_ERROR_STREAM("contact_manifold_task: capture update rejected: " << error.what());
      fail();
      return;
    }
    if (last_reference_sample_.motion_finished) {
      if (!final_axial_contact_established_) {
        ROS_WARN("contact_manifold_task: no confirmed axial contact within the capture budget");
      }
      ROS_INFO_STREAM("contact_manifold_task: capture finished; longest force interval within 0.3 N="
                      << force_quality_max_duration_ << " s; holding the frozen reference");
      last_reference_sample_.reference_male_body_twist.setZero();
      setPhase(Phase::kHold);
    }
    publishReference(source_frame_number);
  }

  void openRacLog() {
    if (recording_output_directory_.empty()) {
      ROS_WARN("contact_manifold_task: no recording directory; rac_steps.csv is not written");
      return;
    }
    rac_log_.open(recording_output_directory_ + "/rac_steps.csv", std::ios::out | std::ios::trunc);
    rac_log_ << "capture_time,dt";
    for (const char *group : {"q_before", "q_after", "effort"}) {
      for (int j = 0; j < 5; ++j) rac_log_ << ',' << group << '_' << j;
    }
    for (int j = 0; j < 6; ++j) rac_log_ << ",signed_wrench_" << j;
    for (int j = 0; j < 9; ++j) rac_log_ << ",target_R_reference_" << j;
    rac_log_ << ",status,step_fraction,qp_iterations,work_j,dissipation_j\n" << std::setprecision(17);
  }

  void appendRacLog(double capture_time, const estimation::Vector5d &previous_q,
                    const Eigen::Matrix4d &previous_reference, const lie::Vector6d &wrench) {
    if (!rac_log_.is_open()) return;
    const estimation::RacStepResult &step = last_reference_sample_.rac;
    lie::Vector6d signed_wrench = wrench;
    signed_wrench.head<3>() *= config_.capture.force_sign;
    signed_wrench.tail<3>() *= config_.capture.moment_sign;
    const Eigen::Matrix3d R = transform_base_female_.block<3, 3>(0, 0).transpose() * previous_reference.block<3, 3>(0, 0);
    rac_log_ << capture_time << ',' << last_reference_sample_.rac_dt;
    for (int j = 0; j < 5; ++j) rac_log_ << ',' << previous_q[j];
    for (int j = 0; j < 5; ++j) rac_log_ << ',' << step.q_new[j];
    for (int j = 0; j < 5; ++j) rac_log_ << ',' << step.generalized_effort[j];
    for (int j = 0; j < 6; ++j) rac_log_ << ',' << signed_wrench[j];
    for (int j = 0; j < 9; ++j) rac_log_ << ',' << R(j / 3, j % 3);
    rac_log_ << ',' << step.status << ',' << step.step_fraction << ',' << step.qp_iterations << ',' << step.work_j
             << ',' << step.dissipation_j << '\n';
  }

  void appendOnlineContactPoint(const space_assembly_msgs::ContactState &message, bool spiral_observation) {
    if (!validPairedContactPose(message) || !message.in_contact ||
        message.force_norm < config_.min_observation_force_norm ||
        message.force_norm > config_.max_observation_force_norm) {
      return;
    }
    if (!seen_online_contact_identities_
             .insert(std::make_tuple(message.header.stamp.sec, message.header.stamp.nsec, message.source_frame_number))
             .second ||
        !seen_online_robot_pose_identities_
             .insert(std::make_pair(message.paired_tcp_pose.header.stamp.sec, message.paired_tcp_pose.header.stamp.nsec))
             .second) {
      return;
    }
    OnlineContactPoint point;
    point.source_stamp = message.header.stamp;
    point.source_frame_number = message.source_frame_number;
    point.robot_pose_source_stamp = message.paired_tcp_pose.header.stamp;
    point.transform_base_male = pairedMalePose(message);
    if (spiral_observation) online_spiral_contact_points_.push_back(point);
    online_combined_contact_points_.push_back(std::move(point));
  }

  // index,xi_* rows of Log(^F_T_M) relative to the taught female (lambda_fm),
  // the same columns as the offline collection.
  bool writePoseCsv(const std::string &path, const estimation::TransformVector &poses) const {
    std::ofstream stream(path + ".tmp", std::ios::out | std::ios::trunc);
    stream << "index,xi_x,xi_y,xi_z,xi_rx,xi_ry,xi_rz\n" << std::fixed << std::setprecision(9);
    const Eigen::Matrix4d transform_female_base = transform_base_taught_female_.inverse();
    for (std::size_t index = 0U; index < poses.size(); ++index) {
      const lie::Vector6d xi = lie::logTransform(transform_female_base * poses[index]);
      stream << index;
      for (Eigen::Index axis = 0; axis < 6; ++axis) stream << ',' << xi[axis];
      stream << '\n';
    }
    stream.close();
    if (!stream || std::rename((path + ".tmp").c_str(), path.c_str()) != 0) {
      ROS_ERROR_STREAM("contact_manifold_task: failed to write " << path);
      return false;
    }
    return true;
  }

  bool writeOnlineContactCsv(const std::string &path, const std::vector<OnlineContactPoint> &points) const {
    estimation::TransformVector poses;
    for (const OnlineContactPoint &point : points) poses.push_back(point.transform_base_male);
    if (!writePoseCsv(path, poses)) return false;
    std::ofstream sources(path + ".sources.csv");
    sources << "index,source_sec,source_nsec,source_frame_number,pose_sec,pose_nsec\n";
    for (std::size_t i = 0; i < points.size(); ++i) {
      const OnlineContactPoint &p = points[i];
      sources << i << ',' << p.source_stamp.sec << ',' << p.source_stamp.nsec << ',' << p.source_frame_number << ','
              << p.robot_pose_source_stamp.sec << ',' << p.robot_pose_source_stamp.nsec << '\n';
    }
    return static_cast<bool>(sources);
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
    const std::string path = recording_output_directory_ + "/online_contact_points_metadata.yaml";
    std::ofstream stream(path + ".tmp", std::ios::out | std::ios::trunc);
    const auto flag = [](bool value) { return value ? "true" : "false"; };
    const estimation::CaptureConfig &capture = config_.capture;
    stream << std::setprecision(17);
    stream << "schema_version: 3\n";
    stream << "interface: " << config_.interface << '\n';
    writeList(stream, "taught_target_base_row_major", transform_base_taught_female_);
    stream << "experiment_variant: " << system().name << '\n';
    stream << "registration_backend: " << system().backend << '\n';
    stream << "capture_controller: " << (system().rac ? "rac" : "none") << '\n';
    stream << "capture_protocol: " << config_.capture_protocol << '\n';
    stream << "shared_probe_mode: " << std::quoted(config_.shared_probe_mode) << '\n';
    stream << "shared_probe_path: " << std::quoted(config_.shared_probe_path) << '\n';
    stream << "shared_block_id: " << std::quoted(config_.shared_block_id) << '\n';
    stream << "short_preparation: " << flag(config_.short_preparation) << '\n';
    if (config_.short_preparation) {
      writeList(stream, "short_preparation_limits_s_mps_radps_s",
                Eigen::Vector4d(config_.short_min_duration, config_.short_max_translation_speed,
                                config_.short_max_rotation_speed, config_.short_settle_duration)
                    .transpose());
    }
    stream << "coordinate: lambda_fm\n";
    stream << "spiral_contact_points: " << online_spiral_contact_points_.size() << '\n';
    stream << "spiral_plus_followup_contact_points: " << online_combined_contact_points_.size() << '\n';
    stream << "registration_raw_observations: " << observations_.size() << '\n';
    stream << "registration_processed_observations: " << processed_observations_.size() << '\n';
    stream << "registration_selected_observations: " << processed_observations_.size() << '\n';
    stream << "registration_distinct_observations: " << distinct_observation_count_ << '\n';
    stream << "registration_coverage_m_rad: [" << coverage_[0] << ", " << coverage_[1] << "]\n";
    stream << "force_norm_min: " << config_.min_observation_force_norm << '\n';
    stream << "force_norm_max: " << config_.max_observation_force_norm << '\n';
    if (model_) stream << "registration_model_id: " << model_->modelId() << '\n';
    if (system().explores) {
      const bool solves = system().solver != Solver::kNone;
      stream << "registration_solver_version: "
             << (system().solver == Solver::kPcf   ? std::string(cf::kPcfStartsSolverVersion)
                 : system().solver == Solver::kCmr ? std::string(cf::kCmrSolverVersion)
                 : system().solver == Solver::kCmrMean ? std::string(cf::kCmrMeanSolverVersion)
                 : system().solver == Solver::kPcfAndCmr
                     ? std::string(cf::kPcfSolverVersion) + "+" + cf::kCmrSolverVersion
                     : std::string("none"))
             << '\n';
      writeList(stream, "registration_minimum_coverage_m_rad",
                Eigen::Vector2d(config_.minimum_coverage_translation, config_.minimum_coverage_rotation).transpose());
      stream << "registration_dof: " << (solves ? 6 : 0) << '\n';
      stream << "registration_initial_guesses: "
             << (solves ? registration_starts_.empty() ? 1U : registration_starts_.size() : 0U) << '\n';
      if (!registration_starts_.empty()) {
        stream << "registration_start_perturbation_key: " << std::quoted(config_.start_perturbation_key) << '\n';
        Eigen::Matrix<double, Eigen::Dynamic, 16, Eigen::RowMajor> starts(registration_starts_.size(), 16);
        for (std::size_t i = 0; i < registration_starts_.size(); ++i)
          for (int r = 0; r < 4; ++r)
            for (int c = 0; c < 4; ++c) starts(static_cast<Eigen::Index>(i), 4 * r + c) = registration_starts_[i](r, c);
        writeList(stream, "registration_starts_row_major", starts);
      }
      stream << "registration_status: " << registration_status_ << '\n';
      stream << "registration_error: " << std::quoted(registration_error_) << '\n';
      writeList(stream, "registration_prior_base_target_row_major", registration_prior_);
      if (has_first_contact_pose_) {
        writeList(stream, "first_contact_base_male_row_major", first_contact_base_male_);
        writeList(stream, "capture_recovery_base_male_row_major", recovery_base_male_);
      }
    }
    if (registration_result_ready_) {
      stream << "registration_iterations: " << registration_.iterations << '\n';
      stream << "registration_final_loss: " << registration_.final_loss << '\n';
      if (!registration_.start_losses.empty()) {
        writeList(stream, "registration_start_losses",
                  Eigen::Map<const Eigen::RowVectorXd>(registration_.start_losses.data(),
                                                       static_cast<Eigen::Index>(registration_.start_losses.size())));
        stream << "registration_chosen_start: " << registration_.chosen_start << '\n';
      }
      stream << "registration_final_rank: " << registration_.final_rank << '\n';
      stream << "registration_solver_seconds: " << registration_.solver_seconds << '\n';
      stream << "registration_information_seconds: " << registration_.information_seconds << '\n';
      stream << "registration_total_seconds: " << registration_.total_seconds << '\n';
      writeList(stream, "registration_raw_estimate_base_target_row_major", registration_.estimate);
      writeList(stream, "registration_adopted_target_row_major",
                system().solver != Solver::kNone ? registration_.estimate : registration_prior_);
      writeList(stream, "registration_delta", registration_delta_.transpose());
      if (registration_.has_cmr) {
        writeList(stream, "registration_pcf_target_row_major", registration_.estimate);
        writeList(stream, "registration_cmr_target_row_major", registration_.cmr_estimate);
        stream << "registration_cmr_iterations: " << registration_.cmr_iterations << '\n';
        stream << "registration_cmr_seconds: " << registration_.cmr_seconds << '\n';
      }
      if (registration_.has_damping) {
        writeList(stream, "rac_information_target6_row_major", registration_.information);
        writeList(stream, "capture_damping_row_major", registration_.damping);
      }
    }
    stream << "registration_performed: " << flag(system().solver != Solver::kNone && registration_result_ready_)
           << '\n';
    stream << "registration_correction_applied: " << flag(registration_correction_applied_) << '\n';
    if (system().rac) {
      writeList(stream, "capture_mobility", capture.mobility().transpose());
      stream << "capture_shape_time_s: " << capture.capture_shape_time_s << '\n';
    }
    stream << "bias_set: " << bias_set_ << '\n';
    stream << "camera_bias_scale: " << camera_bias_scale_ << '\n';
    stream << "bias_id: " << std::quoted(bias_id_) << '\n';
    writeList(stream, "bias_translation_target_m", initial_bias_translation_target_.transpose());
    writeList(stream, "bias_rotation_vector_target_rad", initial_bias_rotation_vector_target_.transpose());
    stream << "exploration_profile: " << config_.exploration_profile << '\n';
    stream << "contact_probe_profile: " << config_.contact_probe_profile << '\n';
    stream << "observation_duration: " << (system().explores ? config_.observation_duration : 0.0) << '\n';
    writeList(stream, "capture_approach_frame_base_row_major", capture_approach_frame_);
    writeList(stream, "final_contact_base_male_row_major", final_contact_base_male_);
    stream << "adjustment_start_from_preapproach_s: " << final_descent_elapsed_ << '\n';
    stream << "confirmed_contact_from_preapproach_s: "
           << (final_axial_contact_established_
                   ? (final_axial_contact_established_time_ - final_descent_start_time_).toSec()
                   : -1.0)
           << '\n';
    stream << "capture_execution_duration: " << capture.capture_duration << '\n';
    stream << "capture_hold_duration: 2\n";
    stream << "final_contact_target_force_z_attachment: " << config_.target_force_z_attachment << '\n';
    stream << "final_contact_capture_force_z: " << config_.final_contact_capture_force_z << '\n';
    stream << "final_contact_capture_debounce_duration: " << config_.final_contact_capture_debounce << '\n';
    stream << "final_contact_target_ramp_duration: " << capture.axial_force_activation_duration << '\n';
    stream << "final_contact_force_hold_duration: " << capture.axial_force_hold_duration << '\n';
    stream << "final_contact_axial_force_velocity_gain: " << capture.axial_force_velocity_gain << '\n';
    stream << "final_contact_force_deadzone: " << capture.axial_force_deadzone << '\n';
    stream << "final_contact_max_axial_speed: " << capture.max_axial_speed << '\n';
    stream << "final_contact_max_axial_offset: " << capture.max_axial_offset << '\n';
    stream << "final_contact_abort_force_norm: " << config_.final_contact_abort_force_norm << '\n';
    stream << "final_contact_force_quality_max_continuous_s: " << force_quality_max_duration_ << '\n';
    stream << "final_contact_force_quality_passed: "
           << flag(force_quality_max_duration_ >= capture.axial_force_hold_duration) << '\n';
    stream << "final_contact_established: " << flag(final_axial_contact_established_) << '\n';
    stream << "task_phase: " << phaseName(phase_) << '\n';
    stream << "write_reason: " << reason << '\n';
    stream.close();
    if (!stream || std::rename((path + ".tmp").c_str(), path.c_str()) != 0) {
      ROS_ERROR_STREAM("contact_manifold_task: failed to write " << path);
      return false;
    }
    return true;
  }

  void writeOnlineContactDatasets(const std::string &reason) const {
    if (recording_output_directory_.empty()) {
      if (!online_combined_contact_points_.empty()) {
        ROS_WARN("contact_manifold_task: online contact points are buffered but no recording directory is known");
      }
      return;
    }
    const std::string &directory = recording_output_directory_;
    const bool written = writeOnlineContactCsv(directory + "/online_spiral_contact_data.csv",
                                               online_spiral_contact_points_) &&
                         writeOnlineContactCsv(directory + "/online_spiral_plus_followup_contact_data.csv",
                                               online_combined_contact_points_) &&
                         writePoseCsv(directory + "/registration_used_observations.csv", processed_observations_) &&
                         writeOnlineContactMetadata(reason);
    if (written) {
      ROS_INFO_STREAM("contact_manifold_task: wrote " << online_spiral_contact_points_.size() << " spiral and "
                                                      << online_combined_contact_points_.size()
                                                      << " total contact points and the registration input to "
                                                      << directory);
    }
  }

  Eigen::Matrix4d attachmentTarget(const Eigen::Matrix4d &transform_base_female,
                                   const Eigen::Matrix4d &transform_female_male) const {
    return transform_base_female * transform_female_male * docking_interface_.transform_attachment_male.inverse();
  }

  void fillRegistrationDiagnostics(space_assembly_msgs::ContactManifoldReference *message) const {
    message->registration_backend = system().backend;
    message->raw_observation_count = static_cast<std::uint32_t>(observations_.size());
    message->unique_observation_count = static_cast<std::uint32_t>(distinct_observation_count_);
    message->selected_observation_count = static_cast<std::uint32_t>(processed_observations_.size());
    // Fields of the retired projection solver stay empty.
    message->mean_projection_distance = kNaN;
    message->quality_observation_count = 0U;
    message->inlier_observation_count = 0U;
    message->robust_loss_initial = kNaN;
    message->median_eigenvalue_ratio = kNaN;
    message->median_knn_distance = kNaN;
    message->robust_loss_final = registration_.final_loss;
    message->scaled_jacobian_rank = static_cast<std::uint32_t>(registration_.final_rank);
    message->scaled_jacobian_condition = registration_.final_condition;
    message->registration_compute_time = registration_.solver_seconds;
    for (std::size_t axis = 0U; axis < 6U; ++axis) {
      message->raw_delta[axis] = registration_delta_[static_cast<Eigen::Index>(axis)];
      message->applied_delta[axis] =
          registration_correction_applied_ ? registration_delta_[static_cast<Eigen::Index>(axis)] : 0.0;
    }
  }

  void fillHeader(space_assembly_msgs::ContactManifoldReference *message) const {
    message->header.stamp = ros::Time::now();
    message->header.frame_id = robot_profile_.base_frame_id;
    message->method = system().name;
    message->experiment_variant = system().name;
    message->registration_completed = registration_completed_;
    message->task_phase = phaseName(phase_);
    message->registration_backend = system().backend;
    message->generation = reference_generation_;
  }

  void publishInactiveReference(bool include_registration = false) {
    space_assembly_msgs::ContactManifoldReference message;
    fillHeader(&message);
    message.active = false;
    if (include_registration) fillRegistrationDiagnostics(&message);
    reference_publisher_.publish(message);
  }

  void publishReference(std::uint64_t source_frame_number) {
    const lie::Vector6d twist =
        lie::adjoint(docking_interface_.transform_attachment_male) * last_reference_sample_.reference_male_body_twist;
    const lie::Vector6d &residual = last_reference_sample_.residual_wrench_reference_male;
    space_assembly_msgs::ContactManifoldReference message;
    fillHeader(&message);
    message.active = true;
    message.reference_pose = transformations::poseFromTransform(
        last_reference_sample_.transform_base_reference_male * docking_interface_.transform_attachment_male.inverse());
    message.reference_body_twist.linear.x = twist[0];
    message.reference_body_twist.linear.y = twist[1];
    message.reference_body_twist.linear.z = twist[2];
    message.reference_body_twist.angular.x = twist[3];
    message.reference_body_twist.angular.y = twist[4];
    message.reference_body_twist.angular.z = twist[5];
    message.residual_wrench_reference_male.force.x = residual[0];
    message.residual_wrench_reference_male.force.y = residual[1];
    message.residual_wrench_reference_male.force.z = residual[2];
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
      if (rac_log_.is_open()) rac_log_.flush();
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
  Eigen::Vector3d initial_bias_rotation_vector_target_ = Eigen::Vector3d::Zero();
  space_assembly_common::InterfaceNames interface_names_;
  space_assembly_common::RobotKinematicsProfile robot_profile_;
  runtime_manifold::DockingInterfaceConfig docking_interface_;
  TaskConfig config_;
  // The model outlives the registration future declared below it.
  std::unique_ptr<cf::ContactFieldModel> model_;
  std::unique_ptr<cf::SymmetricCmr> cmr_;
  std::future<RegistrationOutcome> registration_future_;
  RegistrationOutcome registration_;
  std::string registration_status_ = "not_run";
  std::string registration_error_;
  ros::WallTime registration_deadline_;
  Eigen::Matrix4d registration_prior_ = Eigen::Matrix4d::Identity();
  lie::Vector6d registration_delta_ = lie::Vector6d::Zero();
  estimation::TransformVector shared_observations_;
  std::vector<cf::Vector6d, Eigen::aligned_allocator<cf::Vector6d>> start_perturbations_;
  estimation::TransformVector registration_starts_;
  std::unique_ptr<estimation::CaptureReference> capture_reference_;
  estimation::CaptureSample last_reference_sample_;
  std::ofstream rac_log_;
  Eigen::Matrix4d transform_base_taught_female_ = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d transform_base_female_ = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d latest_transform_base_attachment_ = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d expected_preapproach_transform_ = Eigen::Matrix4d::Identity();
  estimation::TransformVector observations_;
  estimation::TransformVector processed_observations_;
  std::size_t distinct_observation_count_ = 0U;
  Eigen::Vector2d coverage_ = Eigen::Vector2d::Zero();
  std::vector<OnlineContactPoint> online_spiral_contact_points_;
  std::vector<OnlineContactPoint> online_combined_contact_points_;
  std::set<std::tuple<std::uint32_t, std::uint32_t, std::uint64_t>> seen_online_contact_identities_;
  std::set<std::pair<std::uint32_t, std::uint32_t>> seen_online_robot_pose_identities_;
  lie::Vector6d latest_guidance_wrench_reference_male_ = lie::Vector6d::Zero();
  lie::Vector6d latest_guidance_wrench_attachment_ = lie::Vector6d::Zero();
  Eigen::Matrix4d latest_guidance_transform_base_attachment_ = Eigen::Matrix4d::Identity();
  ros::Time latest_guidance_source_stamp_;
  ros::Time latest_guidance_pose_stamp_;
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
  bool has_first_contact_pose_ = false;
  bool has_state_ = false;
  ros::Time exploration_command_stamp_;
  Eigen::Matrix4d first_contact_base_male_ = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d recovery_base_male_ = Eigen::Matrix4d::Identity();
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
  double final_descent_elapsed_ = 0.0;
  Eigen::Matrix4d capture_approach_frame_ = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d final_contact_base_male_ = Eigen::Matrix4d::Identity();
  ros::WallTime last_guidance_time_;
  ros::WallTime latest_guidance_wrench_time_;
  ros::WallTime guidance_start_time_;
  ros::WallTime final_axial_contact_established_time_;
  ros::WallTime force_quality_since_;
  ros::WallTime force_quality_last_;
  double force_quality_max_duration_ = 0.0;
  ros::WallTime latest_state_wall_time_;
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
  // Outlives the task so that a startup error is still logged before shutdown.
  ros::NodeHandle node_handle;
  try {
    ContactManifoldTaskNode node(node_handle, ros::NodeHandle{"~"});
    ros::spin();
  } catch (const std::exception &error) {
    ROS_FATAL_STREAM("contact_manifold_task: " << error.what());
    return 1;
  }
  return 0;
}
