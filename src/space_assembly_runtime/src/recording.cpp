#include "space_assembly_runtime/recording.h"

// 记录与时序配对实现

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <ctime>
#include <iomanip>
#include <stdexcept>
#include <sys/stat.h>
#include <sys/types.h>

#include <space_assembly_common/geometry.h>
#include <yaml-cpp/yaml.h>

namespace space_assembly_runtime {
namespace recording {

namespace math_utils = space_assembly_common::math_utils;
namespace transformations = space_assembly_common::transformations;

namespace {

const char *benchmarkStateName(std::uint8_t state) {
  switch (state) {
  case space_assembly_msgs::BenchmarkStatus::STATE_WAITING_READY:
    return "waiting_ready";
  case space_assembly_msgs::BenchmarkStatus::STATE_CHECKING_HOME:
    return "checking_home";
  case space_assembly_msgs::BenchmarkStatus::STATE_CAPTURING_OBSERVATION:
    return "capturing_observation";
  case space_assembly_msgs::BenchmarkStatus::STATE_EXECUTING:
    return "executing";
  case space_assembly_msgs::BenchmarkStatus::STATE_STABILIZING:
    return "stabilizing";
  case space_assembly_msgs::BenchmarkStatus::STATE_SUCCESS:
    return "success";
  case space_assembly_msgs::BenchmarkStatus::STATE_FAILED:
    return "failed";
  case space_assembly_msgs::BenchmarkStatus::STATE_ABORTED:
    return "aborted";
  default:
    return "unknown";
  }
}

YAML::Node vectorNode(double x, double y, double z) {
  YAML::Node output(YAML::NodeType::Sequence);
  output.push_back(x);
  output.push_back(y);
  output.push_back(z);
  return output;
}

YAML::Node poseNode(const geometry_msgs::Pose &pose,
                    const std::string &frame_id) {
  YAML::Node output(YAML::NodeType::Map);
  output["frame_id"] = frame_id;
  output["position"] =
      vectorNode(pose.position.x, pose.position.y, pose.position.z);
  YAML::Node orientation(YAML::NodeType::Sequence);
  orientation.push_back(pose.orientation.x);
  orientation.push_back(pose.orientation.y);
  orientation.push_back(pose.orientation.z);
  orientation.push_back(pose.orientation.w);
  output["orientation_xyzw"] = orientation;
  return output;
}

} // namespace

std::string sanitizePathToken(const std::string &value) {
  std::string output;
  output.reserve(value.size());
  for (const unsigned char character : value) {
    output.push_back(std::isalnum(character) || character == '-' ||
                             character == '_'
                         ? static_cast<char>(character)
                         : '_');
  }
  return output.empty() ? "run" : output;
}

std::string localTimestampString() {
  const std::time_t now =
      std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
  std::tm local_time{};
  localtime_r(&now, &local_time);
  char buffer[32]{};
  std::strftime(buffer, sizeof(buffer), "%Y%m%d_%H%M%S", &local_time);
  return buffer;
}

bool createDirectories(const std::string &path) {
  if (path.empty()) {
    return false;
  }
  std::string current;
  if (path.front() == '/') {
    current = "/";
  }
  std::size_t begin = path.front() == '/' ? 1 : 0;
  while (begin <= path.size()) {
    const std::size_t end = path.find('/', begin);
    const std::string component = path.substr(begin, end - begin);
    if (!component.empty()) {
      if (!current.empty() && current.back() != '/') {
        current.push_back('/');
      }
      current += component;
      if (::mkdir(current.c_str(), 0755) != 0 && errno != EEXIST) {
        return false;
      }
    }
    if (end == std::string::npos) {
      break;
    }
    begin = end + 1;
  }
  return true;
}

std::string
benchmarkSummaryYaml(const space_assembly_msgs::BenchmarkStatus &status) {
  YAML::Node summary(YAML::NodeType::Map);
  summary["trial_id"] = status.trial_id;
  summary["bias_id"] = status.bias_id;
  summary["repeat_index"] = status.repeat_index;
  summary["state"] = benchmarkStateName(status.state);
  summary["success"] = static_cast<bool>(status.success);
  summary["failure_reason"] = status.failure_reason;
  summary["elapsed_time"] = status.elapsed_time;
  summary["axial_error"] = status.axial_error;
  summary["force_norm"] = status.force_norm;
  summary["peak_force_norm"] = status.peak_force_norm;
  summary["stable_elapsed_time"] = status.stable_elapsed_time;
  summary["home_camera_target_distance"] = status.home_camera_target_distance;

  YAML::Node bias(YAML::NodeType::Map);
  bias["translation_camera"] = vectorNode(status.bias_translation_camera.x,
                                          status.bias_translation_camera.y,
                                          status.bias_translation_camera.z);
  bias["rpy_camera_deg"] =
      vectorNode(status.bias_rpy_camera_deg.x, status.bias_rpy_camera_deg.y,
                 status.bias_rpy_camera_deg.z);
  summary["bias"] = bias;
  summary["true_target"] =
      poseNode(status.true_target_pose, status.header.frame_id);
  summary["estimated_target"] =
      poseNode(status.estimated_target_pose, status.header.frame_id);

  YAML::Emitter emitter;
  emitter << summary;
  if (!emitter.good()) {
    throw std::runtime_error("failed to emit benchmark summary YAML");
  }
  return emitter.c_str();
}

PoseRow poseRowFromTransform(const Eigen::Matrix4d &transform, double t) {
  const Eigen::Vector3d rpy =
      transformations::rollPitchYawZyx(transform.block<3, 3>(0, 0));
  PoseRow row;
  row.t = t;
  row.x = transform(0, 3);
  row.y = transform(1, 3);
  row.z = transform(2, 3);
  row.roll = rpy.x();
  row.pitch = rpy.y();
  row.yaw = rpy.z();
  return row;
}

PoseRow poseError(const PoseRow &desired, const PoseRow &actual) {
  PoseRow error;
  error.t = desired.t;
  error.x = desired.x - actual.x;
  error.y = desired.y - actual.y;
  error.z = desired.z - actual.z;
  error.roll = math_utils::normalizeAngle(desired.roll - actual.roll);
  error.pitch = math_utils::normalizeAngle(desired.pitch - actual.pitch);
  error.yaw = math_utils::normalizeAngle(desired.yaw - actual.yaw);
  return error;
}

JointStateTorqueRow
jointStateTorqueRowFromFrankaState(const franka_msgs::FrankaState &state,
                                   double t) {
  JointStateTorqueRow row;
  row.t = t;
  for (std::size_t index = 0; index < 7; ++index) {
    row.q[index] = state.q[index];
    row.dq[index] = state.dq[index];
    row.tau_commanded[index] = state.tau_J_d[index];
    row.tau_measured[index] = state.tau_J[index];
  }
  return row;
}

namespace recording_utils_detail {

bool isFinite(const WrenchRow &wrench) {
  return std::isfinite(wrench.fx) && std::isfinite(wrench.fy) &&
         std::isfinite(wrench.fz) && std::isfinite(wrench.tx) &&
         std::isfinite(wrench.ty) && std::isfinite(wrench.tz);
}

bool sameWrench(const WrenchRow &left, const WrenchRow &right) {
  return left.fx == right.fx && left.fy == right.fy && left.fz == right.fz &&
         left.tx == right.tx && left.ty == right.ty && left.tz == right.tz;
}

bool isRejectedContactIdentity(
    const std::deque<ContactSourceIdentity> &rejected_identities,
    const ros::Time &source_stamp, std::uint64_t source_frame_number) {
  return std::any_of(
      rejected_identities.begin(), rejected_identities.end(),
      [&](const ContactSourceIdentity &identity) {
        return identity.source_frame_number == source_frame_number &&
               (identity.source_stamp - source_stamp).toSec() == 0.0;
      });
}

void rememberRejectedContactIdentity(
    std::deque<ContactSourceIdentity> *rejected_identities,
    const ros::Time &source_stamp, std::uint64_t source_frame_number) {
  if (rejected_identities == nullptr ||
      isRejectedContactIdentity(*rejected_identities, source_stamp,
                                source_frame_number)) {
    return;
  }
  rejected_identities->push_back(
      ContactSourceIdentity{source_stamp, source_frame_number});
  while (rejected_identities->size() > kRejectedContactIdentityCapacity) {
    rejected_identities->pop_front();
  }
}

bool isFinite(const ContactStateSnapshot &state) {
  return std::isfinite(state.force_norm) && std::isfinite(state.on_threshold) &&
         std::isfinite(state.off_threshold);
}

bool isFreshStampedSample(const ros::Time &source_stamp,
                          double receipt_steady_seconds,
                          const ros::Time &ros_now, double steady_now_seconds,
                          double source_past_ttl_seconds,
                          double receipt_ttl_seconds,
                          double future_tolerance_seconds) {
  constexpr double kComparisonToleranceSeconds = 1.0e-12;
  if (source_stamp.isZero() || ros_now.isZero() ||
      !std::isfinite(receipt_steady_seconds) ||
      !std::isfinite(steady_now_seconds)) {
    return false;
  }

  const double source_age_seconds = (ros_now - source_stamp).toSec();
  const double receipt_age_seconds =
      steady_now_seconds - receipt_steady_seconds;
  if (!std::isfinite(source_age_seconds) ||
      !std::isfinite(receipt_age_seconds)) {
    return false;
  }
  return source_age_seconds >=
             -future_tolerance_seconds - kComparisonToleranceSeconds &&
         source_age_seconds <=
             source_past_ttl_seconds + kComparisonToleranceSeconds &&
         receipt_age_seconds >= -kComparisonToleranceSeconds &&
         receipt_age_seconds <=
             receipt_ttl_seconds + kComparisonToleranceSeconds;
}

RobotPoseObservation
evaluateRobotPoseSnapshot(const RobotPoseSnapshot &snapshot,
                          const ros::Time &ros_now, double steady_now_seconds) {
  if (!isFreshStampedSample(
          snapshot.source_stamp, snapshot.receipt_steady_seconds, ros_now,
          steady_now_seconds, kRobotPoseSourcePastTtlSeconds,
          kRobotPoseReceiptTtlSeconds, kRobotPoseFutureToleranceSeconds)) {
    return RobotPoseObservation{};
  }
  RobotPoseObservation observation;
  observation.valid = true;
  observation.source_stamp = snapshot.source_stamp;
  observation.source_age_seconds = (ros_now - snapshot.source_stamp).toSec();
  observation.transform = snapshot.transform;
  return observation;
}

bool isFreshPendingContact(const ContactObservation &contact,
                           const ros::Time &ros_now,
                           double steady_now_seconds) {
  return contact.wrench_valid && contact.state_valid && contact.rising_edge &&
         isFreshStampedSample(
             contact.source_stamp, contact.wrench_receipt_steady_seconds,
             ros_now, steady_now_seconds, kFtSourcePastTtlSeconds,
             kFtReceiptTtlSeconds, kFtFutureToleranceSeconds) &&
         isFreshStampedSample(contact.source_stamp,
                              contact.state_receipt_steady_seconds, ros_now,
                              steady_now_seconds, kFtSourcePastTtlSeconds,
                              kFtReceiptTtlSeconds, kFtFutureToleranceSeconds);
}

} // namespace recording_utils_detail
using namespace recording_utils_detail;

WrenchRow wrenchRowFromWrench(const geometry_msgs::Wrench &wrench) {
  WrenchRow row;
  row.fx = wrench.force.x;
  row.fy = wrench.force.y;
  row.fz = wrench.force.z;
  row.tx = wrench.torque.x;
  row.ty = wrench.torque.y;
  row.tz = wrench.torque.z;
  return row;
}

double forceNorm(const WrenchRow &wrench) {
  return std::sqrt(wrench.fx * wrench.fx + wrench.fy * wrench.fy +
                   wrench.fz * wrench.fz);
}

bool isFreshSourceSample(const ros::Time &source_stamp,
                         double receipt_steady_seconds,
                         const ros::Time &ros_now, double steady_now_seconds) {
  return isFreshStampedSample(source_stamp, receipt_steady_seconds, ros_now,
                              steady_now_seconds, kFtSourcePastTtlSeconds,
                              kFtReceiptTtlSeconds, kFtFutureToleranceSeconds);
}

bool contactStateSnapshotsEqual(const ContactStateSnapshot &left,
                                const ContactStateSnapshot &right) {
  return left.received == right.received && left.valid == right.valid &&
         left.source_frame_number == right.source_frame_number &&
         (left.source_stamp - right.source_stamp).toSec() == 0.0 &&
         left.in_contact == right.in_contact &&
         left.rising_edge == right.rising_edge &&
         left.falling_edge == right.falling_edge &&
         left.force_norm == right.force_norm &&
         left.on_threshold == right.on_threshold &&
         left.off_threshold == right.off_threshold;
}

ContactObservation evaluateContactObservation(
    const ContactWrenchSnapshot &wrench, const ContactStateSnapshot *state,
    const ros::Time &ros_now, double steady_now_seconds) {
  ContactObservation observation;
  if (!wrench.received || !isFinite(wrench.wrench) ||
      !isFreshSourceSample(wrench.source_stamp, wrench.receipt_steady_seconds,
                           ros_now, steady_now_seconds)) {
    return observation;
  }

  observation.wrench_valid = true;
  observation.source_stamp = wrench.source_stamp;
  observation.source_frame_number = wrench.source_frame_number;
  observation.source_age_seconds = (ros_now - wrench.source_stamp).toSec();
  observation.wrench_receipt_steady_seconds = wrench.receipt_steady_seconds;
  observation.wrench = wrench.wrench;
  observation.force_norm = forceNorm(wrench.wrench);
  if (!std::isfinite(observation.force_norm)) {
    return ContactObservation{};
  }

  if (state == nullptr || !state->received || !state->valid ||
      (state->source_stamp - wrench.source_stamp).toSec() != 0.0 ||
      state->source_frame_number != wrench.source_frame_number ||
      !isFinite(*state) ||
      !isFreshSourceSample(state->source_stamp, state->receipt_steady_seconds,
                           ros_now, steady_now_seconds)) {
    return observation;
  }

  observation.state_valid = true;
  observation.state_receipt_steady_seconds = state->receipt_steady_seconds;
  observation.in_contact = state->in_contact;
  observation.rising_edge = state->rising_edge;
  observation.falling_edge = state->falling_edge;
  observation.on_threshold = state->on_threshold;
  observation.off_threshold = state->off_threshold;
  return observation;
}

bool ContactWrenchHistory::add(const ContactWrenchSnapshot &snapshot) {
  constexpr double kComparisonToleranceSeconds = 1.0e-12;
  if (!snapshot.received || snapshot.source_stamp.isZero() ||
      !std::isfinite(snapshot.receipt_steady_seconds)) {
    return false;
  }
  if (isRejectedContactIdentity(rejected_identities_, snapshot.source_stamp,
                                snapshot.source_frame_number)) {
    clear();
    return true;
  }

  bool epoch_reset = false;
  if (!snapshots_.empty()) {
    const ContactWrenchSnapshot &last = snapshots_.back();
    const double source_delta_seconds =
        (snapshot.source_stamp - last.source_stamp).toSec();
    const double receipt_delta_seconds =
        snapshot.receipt_steady_seconds - last.receipt_steady_seconds;
    const bool repeated_identity =
        snapshot.source_frame_number == last.source_frame_number &&
        source_delta_seconds == 0.0;
    const bool repeated_receipt_is_continuous =
        std::isfinite(receipt_delta_seconds) && receipt_delta_seconds >= 0.0 &&
        receipt_delta_seconds <=
            kFtReceiptTtlSeconds + kComparisonToleranceSeconds;
    if (repeated_identity && sameWrench(snapshot.wrench, last.wrench) &&
        repeated_receipt_is_continuous) {
      return false;
    }
    if (repeated_identity) {
      clear();
      rememberRejectedContactIdentity(&rejected_identities_,
                                      snapshot.source_stamp,
                                      snapshot.source_frame_number);
      return true;
    }
    const bool discontinuity =
        snapshot.source_frame_number <= last.source_frame_number ||
        !std::isfinite(source_delta_seconds) || source_delta_seconds <= 0.0 ||
        source_delta_seconds >
            kFtSourcePastTtlSeconds + kComparisonToleranceSeconds ||
        !std::isfinite(receipt_delta_seconds) || receipt_delta_seconds < 0.0 ||
        receipt_delta_seconds >
            kFtReceiptTtlSeconds + kComparisonToleranceSeconds;
    if (discontinuity) {
      clear();
      epoch_reset = true;
    }
  }
  last_receipt_steady_seconds_ = snapshot.receipt_steady_seconds;
  snapshots_.push_back(snapshot);
  while (snapshots_.size() > kContactWrenchHistoryCapacity) {
    snapshots_.pop_front();
  }
  return epoch_reset;
}

ContactObservation
ContactWrenchHistory::latest(const ContactStateSnapshot *state,
                             const ros::Time &ros_now,
                             double steady_now_seconds) {
  if (!prepareEvaluation(steady_now_seconds) || snapshots_.empty()) {
    return ContactObservation{};
  }
  return evaluateContactObservation(snapshots_.back(), state, ros_now,
                                    steady_now_seconds);
}

ContactObservation
ContactWrenchHistory::matching(const ContactStateSnapshot &state,
                               const ros::Time &ros_now,
                               double steady_now_seconds) {
  if (!prepareEvaluation(steady_now_seconds)) {
    return ContactObservation{};
  }
  for (auto iterator = snapshots_.crbegin(); iterator != snapshots_.crend();
       ++iterator) {
    if (iterator->source_frame_number == state.source_frame_number &&
        (iterator->source_stamp - state.source_stamp).toSec() == 0.0) {
      return evaluateContactObservation(*iterator, &state, ros_now,
                                        steady_now_seconds);
    }
  }
  return ContactObservation{};
}

bool ContactWrenchHistory::prepareEvaluation(double steady_now_seconds) {
  if (!std::isfinite(steady_now_seconds)) {
    return false;
  }
  const bool evaluation_rollback =
      std::isfinite(last_evaluation_steady_seconds_) &&
      steady_now_seconds < last_evaluation_steady_seconds_;
  const bool before_latest_receipt =
      std::isfinite(last_receipt_steady_seconds_) &&
      steady_now_seconds < last_receipt_steady_seconds_;
  if (evaluation_rollback || before_latest_receipt) {
    clear();
    last_evaluation_steady_seconds_ = steady_now_seconds;
    return false;
  }
  last_evaluation_steady_seconds_ = steady_now_seconds;
  return true;
}

void ContactWrenchHistory::clear() noexcept {
  snapshots_.clear();
  last_receipt_steady_seconds_ = kNaN;
  last_evaluation_steady_seconds_ = kNaN;
}

void RobotPoseHistory::add(const RobotPoseSnapshot &snapshot) {
  if (!snapshot.received || snapshot.source_stamp.isZero() ||
      !std::isfinite(snapshot.receipt_steady_seconds) ||
      !snapshot.transform.allFinite()) {
    return;
  }
  const bool source_rollback =
      !last_source_stamp_.isZero() &&
      (snapshot.source_stamp - last_source_stamp_).toSec() < 0.0;
  const bool receipt_rollback =
      std::isfinite(last_receipt_steady_seconds_) &&
      snapshot.receipt_steady_seconds < last_receipt_steady_seconds_;
  if (source_rollback || receipt_rollback) {
    clear();
  }
  last_source_stamp_ = snapshot.source_stamp;
  last_receipt_steady_seconds_ = snapshot.receipt_steady_seconds;
  snapshots_.push_back(snapshot);
  while (snapshots_.size() > kRobotPoseHistoryCapacity) {
    snapshots_.pop_front();
  }
}

RobotPoseObservation
RobotPoseHistory::matching(const ros::Time &reference_stamp,
                           const ros::Time &ros_now,
                           double steady_now_seconds) {
  constexpr double kComparisonToleranceSeconds = 1.0e-12;
  if (reference_stamp.isZero() || !prepareEvaluation(steady_now_seconds) ||
      snapshots_.empty()) {
    return RobotPoseObservation{};
  }

  const RobotPoseObservation watermark =
      evaluateRobotPoseSnapshot(snapshots_.back(), ros_now, steady_now_seconds);
  const double watermark_delta_seconds =
      (last_source_stamp_ - reference_stamp).toSec();
  if (!watermark.valid || !std::isfinite(watermark_delta_seconds) ||
      watermark_delta_seconds < 0.0) {
    return RobotPoseObservation{};
  }

  const RobotPoseSnapshot *best_snapshot = nullptr;
  double best_skew_seconds = kNaN;
  for (auto iterator = snapshots_.crbegin(); iterator != snapshots_.crend();
       ++iterator) {
    const RobotPoseObservation candidate =
        evaluateRobotPoseSnapshot(*iterator, ros_now, steady_now_seconds);
    if (!candidate.valid) {
      continue;
    }
    const double skew_seconds =
        std::abs((iterator->source_stamp - reference_stamp).toSec());
    if (!std::isfinite(skew_seconds) ||
        skew_seconds >
            kRobotPoseContactSkewSeconds + kComparisonToleranceSeconds) {
      continue;
    }
    if (best_snapshot == nullptr ||
        skew_seconds < best_skew_seconds - kComparisonToleranceSeconds) {
      best_snapshot = &*iterator;
      best_skew_seconds = skew_seconds;
    }
  }
  if (best_snapshot == nullptr) {
    return RobotPoseObservation{};
  }

  RobotPoseObservation observation;
  observation.valid = true;
  observation.source_stamp = best_snapshot->source_stamp;
  observation.source_age_seconds =
      (ros_now - best_snapshot->source_stamp).toSec();
  observation.source_skew_seconds = best_skew_seconds;
  observation.transform = best_snapshot->transform;
  return observation;
}

RobotPoseObservation RobotPoseHistory::latest(const ros::Time &ros_now,
                                              double steady_now_seconds) {
  if (!prepareEvaluation(steady_now_seconds) || snapshots_.empty()) {
    return RobotPoseObservation{};
  }
  return evaluateRobotPoseSnapshot(snapshots_.back(), ros_now,
                                   steady_now_seconds);
}

bool RobotPoseHistory::prepareEvaluation(double steady_now_seconds) {
  if (!std::isfinite(steady_now_seconds)) {
    return false;
  }
  const bool evaluation_rollback =
      std::isfinite(last_evaluation_steady_seconds_) &&
      steady_now_seconds < last_evaluation_steady_seconds_;
  const bool before_latest_receipt =
      std::isfinite(last_receipt_steady_seconds_) &&
      steady_now_seconds < last_receipt_steady_seconds_;
  if (evaluation_rollback || before_latest_receipt) {
    clear();
    last_evaluation_steady_seconds_ = steady_now_seconds;
    return false;
  }
  last_evaluation_steady_seconds_ = steady_now_seconds;
  return true;
}

void RobotPoseHistory::clear() noexcept {
  snapshots_.clear();
  last_source_stamp_ = ros::Time{};
  last_receipt_steady_seconds_ = kNaN;
  last_evaluation_steady_seconds_ = kNaN;
}

void PendingContactBoundaryQueue::add(const ContactObservation &contact,
                                      const ContactSample &previous) {
  if (!contact.wrench_valid || !contact.state_valid || !contact.rising_edge ||
      contact.source_stamp.isZero() ||
      !std::isfinite(contact.wrench_receipt_steady_seconds) ||
      !std::isfinite(contact.state_receipt_steady_seconds)) {
    return;
  }

  const bool source_rollback =
      !last_source_stamp_.isZero() &&
      (contact.source_stamp - last_source_stamp_).toSec() < 0.0;
  const bool receipt_rollback =
      std::isfinite(last_receipt_steady_seconds_) &&
      contact.state_receipt_steady_seconds < last_receipt_steady_seconds_;
  if (source_rollback || receipt_rollback) {
    clear();
  }

  for (Entry &entry : entries_) {
    if (entry.contact.source_frame_number == contact.source_frame_number &&
        (entry.contact.source_stamp - contact.source_stamp).toSec() == 0.0) {
      entry.contact = contact;
      last_source_stamp_ = contact.source_stamp;
      last_receipt_steady_seconds_ = contact.state_receipt_steady_seconds;
      return;
    }
  }

  entries_.push_back(Entry{contact, previous});
  while (entries_.size() > kPendingContactBoundaryCapacity) {
    entries_.pop_front();
  }
  last_source_stamp_ = contact.source_stamp;
  last_receipt_steady_seconds_ = contact.state_receipt_steady_seconds;
}

std::vector<PendingContactBoundaryMatch>
PendingContactBoundaryQueue::takeReady(RobotPoseHistory *pose_history,
                                       const ros::Time &ros_now,
                                       double steady_now_seconds) {
  std::vector<PendingContactBoundaryMatch> ready;
  if (!std::isfinite(steady_now_seconds)) {
    return ready;
  }
  if ((std::isfinite(last_evaluation_steady_seconds_) &&
       steady_now_seconds < last_evaluation_steady_seconds_) ||
      (std::isfinite(last_receipt_steady_seconds_) &&
       steady_now_seconds < last_receipt_steady_seconds_)) {
    clear();
    last_evaluation_steady_seconds_ = steady_now_seconds;
    return ready;
  }
  last_evaluation_steady_seconds_ = steady_now_seconds;

  auto iterator = entries_.begin();
  while (iterator != entries_.end()) {
    if (!isFreshPendingContact(iterator->contact, ros_now,
                               steady_now_seconds)) {
      iterator = entries_.erase(iterator);
      continue;
    }
    const RobotPoseObservation pose =
        pose_history == nullptr
            ? RobotPoseObservation{}
            : pose_history->matching(iterator->contact.source_stamp, ros_now,
                                     steady_now_seconds);
    if (!pose.valid) {
      ++iterator;
      continue;
    }
    ContactObservation contact = iterator->contact;
    contact.source_age_seconds = (ros_now - contact.source_stamp).toSec();
    ready.push_back(
        PendingContactBoundaryMatch{contact, iterator->previous, pose});
    iterator = entries_.erase(iterator);
  }
  return ready;
}

void PendingContactBoundaryQueue::clear() noexcept {
  entries_.clear();
  last_source_stamp_ = ros::Time{};
  last_receipt_steady_seconds_ = kNaN;
  last_evaluation_steady_seconds_ = kNaN;
}

bool PendingRisingContactStateQueue::add(const ContactStateSnapshot &state,
                                         const ContactSample &previous) {
  constexpr double kComparisonToleranceSeconds = 1.0e-12;
  last_add_was_identical_duplicate_ = false;
  if (state.received &&
      isRejectedContactIdentity(rejected_identities_, state.source_stamp,
                                state.source_frame_number)) {
    clear();
    return true;
  }
  if (state.received &&
      (!state.valid || state.source_stamp.isZero() ||
       !std::isfinite(state.receipt_steady_seconds) || !isFinite(state))) {
    clear();
    rememberRejectedContactIdentity(&rejected_identities_, state.source_stamp,
                                    state.source_frame_number);
    return true;
  }
  if (!state.received) {
    return false;
  }

  const double source_delta_seconds =
      last_source_stamp_.isZero()
          ? 0.0
          : (state.source_stamp - last_source_stamp_).toSec();
  const double receipt_delta_seconds =
      std::isfinite(last_receipt_steady_seconds_)
          ? state.receipt_steady_seconds - last_receipt_steady_seconds_
          : 0.0;
  const bool repeated_identity =
      has_last_source_frame_number_ &&
      state.source_frame_number == last_source_frame_number_ &&
      source_delta_seconds == 0.0;
  const bool repeated_receipt_is_continuous =
      std::isfinite(receipt_delta_seconds) && receipt_delta_seconds >= 0.0 &&
      receipt_delta_seconds <=
          kFtReceiptTtlSeconds + kComparisonToleranceSeconds;
  if (repeated_identity) {
    if (repeated_receipt_is_continuous &&
        contactStateSnapshotsEqual(state, last_state_)) {
      last_add_was_identical_duplicate_ = true;
      return false;
    }
    clear();
    rememberRejectedContactIdentity(&rejected_identities_, state.source_stamp,
                                    state.source_frame_number);
    return true;
  }

  const bool epoch_reset =
      has_last_source_frame_number_ &&
      (state.source_frame_number <= last_source_frame_number_ ||
       !std::isfinite(source_delta_seconds) || source_delta_seconds <= 0.0 ||
       source_delta_seconds >
           kFtSourcePastTtlSeconds + kComparisonToleranceSeconds ||
       !std::isfinite(receipt_delta_seconds) || receipt_delta_seconds < 0.0 ||
       receipt_delta_seconds >
           kFtReceiptTtlSeconds + kComparisonToleranceSeconds);
  if (epoch_reset) {
    clear();
  }

  last_source_stamp_ = state.source_stamp;
  last_source_frame_number_ = state.source_frame_number;
  has_last_source_frame_number_ = true;
  last_state_ = state;
  last_receipt_steady_seconds_ = state.receipt_steady_seconds;

  if (state.rising_edge) {
    entries_.push_back(Entry{state, epoch_reset ? ContactSample{} : previous});
    while (entries_.size() > kPendingContactStateCapacity) {
      entries_.pop_front();
    }
  }
  return epoch_reset;
}

std::vector<PendingContactStateMatch>
PendingRisingContactStateQueue::takeMatched(
    ContactWrenchHistory *wrench_history, const ros::Time &ros_now,
    double steady_now_seconds) {
  std::vector<PendingContactStateMatch> matched;
  if (!std::isfinite(steady_now_seconds)) {
    return matched;
  }
  if ((std::isfinite(last_evaluation_steady_seconds_) &&
       steady_now_seconds < last_evaluation_steady_seconds_) ||
      (std::isfinite(last_receipt_steady_seconds_) &&
       steady_now_seconds < last_receipt_steady_seconds_)) {
    clear();
    last_evaluation_steady_seconds_ = steady_now_seconds;
    return matched;
  }
  last_evaluation_steady_seconds_ = steady_now_seconds;

  auto iterator = entries_.begin();
  while (iterator != entries_.end()) {
    if (!isFreshSourceSample(iterator->state.source_stamp,
                             iterator->state.receipt_steady_seconds, ros_now,
                             steady_now_seconds)) {
      iterator = entries_.erase(iterator);
      continue;
    }
    const ContactObservation observation =
        wrench_history == nullptr
            ? ContactObservation{}
            : wrench_history->matching(iterator->state, ros_now,
                                       steady_now_seconds);
    if (!observation.wrench_valid || !observation.state_valid ||
        !observation.rising_edge) {
      ++iterator;
      continue;
    }
    matched.push_back(
        PendingContactStateMatch{observation, iterator->previous});
    iterator = entries_.erase(iterator);
  }
  return matched;
}

void PendingRisingContactStateQueue::clear() noexcept {
  entries_.clear();
  last_source_stamp_ = ros::Time{};
  last_source_frame_number_ = 0U;
  has_last_source_frame_number_ = false;
  last_state_ = ContactStateSnapshot{};
  last_add_was_identical_duplicate_ = false;
  last_receipt_steady_seconds_ = kNaN;
  last_evaluation_steady_seconds_ = kNaN;
}

void ContactEpochCoordinator::advanceFromStateReset(
    ContactWrenchHistory *wrench_history,
    PendingContactBoundaryQueue *boundaries) {
  advance();
  if (wrench_history != nullptr) {
    wrench_history->clear();
  }
  if (boundaries != nullptr) {
    boundaries->clear();
  }
}

void ContactEpochCoordinator::advanceFromWrenchReset(
    PendingRisingContactStateQueue *states,
    PendingContactBoundaryQueue *boundaries) {
  advance();
  if (states != nullptr) {
    states->clear();
  }
  if (boundaries != nullptr) {
    boundaries->clear();
  }
}

void ContactEpochCoordinator::advance() noexcept { ++generation_; }

ContactBoundary interpolateContactBoundary(const ContactSample &previous,
                                           const ContactSample &current,
                                           double threshold) {
  constexpr double kComparisonToleranceSeconds = 1.0e-12;
  ContactBoundary boundary;
  boundary.stamp = current.stamp;
  boundary.contact_source_stamp = current.contact_source_stamp;
  boundary.contact_source_frame_number = current.contact_source_frame_number;
  boundary.contact_source_age_seconds = current.contact_source_age_seconds;
  boundary.transform = current.transform;
  boundary.wrench = current.wrench;
  boundary.force_norm = current.force_norm;

  const double source_delta_seconds =
      (current.contact_source_stamp - previous.contact_source_stamp).toSec();
  if (!previous.valid || !current.valid || !previous.contact_wrench_valid ||
      !current.contact_wrench_valid || previous.contact_source_stamp.isZero() ||
      current.contact_source_stamp.isZero() ||
      !std::isfinite(source_delta_seconds) || source_delta_seconds <= 0.0 ||
      source_delta_seconds >
          kContactBoundarySourceGapSeconds + kComparisonToleranceSeconds ||
      current.contact_source_frame_number <=
          previous.contact_source_frame_number ||
      current.contact_source_frame_number -
              previous.contact_source_frame_number !=
          1U ||
      !std::isfinite(previous.force_norm) ||
      !std::isfinite(current.force_norm) ||
      current.force_norm <= previous.force_norm) {
    return boundary;
  }

  boundary.alpha = std::clamp((threshold - previous.force_norm) /
                                  (current.force_norm - previous.force_norm),
                              0.0, 1.0);
  boundary.transform = transformations::interpolateTransform(
      previous.transform, current.transform, boundary.alpha);
  const auto interpolate = [alpha = boundary.alpha](double start, double end) {
    return (1.0 - alpha) * start + alpha * end;
  };
  boundary.wrench.fx = interpolate(previous.wrench.fx, current.wrench.fx);
  boundary.wrench.fy = interpolate(previous.wrench.fy, current.wrench.fy);
  boundary.wrench.fz = interpolate(previous.wrench.fz, current.wrench.fz);
  boundary.wrench.tx = interpolate(previous.wrench.tx, current.wrench.tx);
  boundary.wrench.ty = interpolate(previous.wrench.ty, current.wrench.ty);
  boundary.wrench.tz = interpolate(previous.wrench.tz, current.wrench.tz);
  boundary.force_norm = interpolate(previous.force_norm, current.force_norm);
  boundary.contact_source_stamp =
      previous.contact_source_stamp +
      ros::Duration(source_delta_seconds * boundary.alpha);
  boundary.stamp = boundary.contact_source_stamp;
  if (std::isfinite(current.contact_source_age_seconds)) {
    boundary.contact_source_age_seconds =
        current.contact_source_age_seconds +
        source_delta_seconds * (1.0 - boundary.alpha);
  }
  return boundary;
}

void writePoseCsvHeader(std::ostream &stream) {
  stream << "t,x,y,z,roll,pitch,yaw\n";
}

void writePoseCsvRow(std::ostream &stream, const PoseRow &row) {
  stream << std::fixed << std::setprecision(9) << row.t << ',' << row.x << ','
         << row.y << ',' << row.z << ',' << row.roll << ',' << row.pitch << ','
         << row.yaw << '\n';
}

void writeJointStateTorqueCsvHeader(std::ostream &stream) {
  stream << "t,q1,q2,q3,q4,q5,q6,q7,dq1,dq2,dq3,dq4,dq5,dq6,dq7,"
            "tau_commanded_1,tau_commanded_2,tau_commanded_3,"
            "tau_commanded_4,tau_commanded_5,tau_commanded_6,"
            "tau_commanded_7,tau_measured_1,tau_measured_2,"
            "tau_measured_3,tau_measured_4,tau_measured_5,"
            "tau_measured_6,tau_measured_7\n";
}

void writeJointStateTorqueCsvRow(std::ostream &stream,
                                 const JointStateTorqueRow &row) {
  stream << std::fixed << std::setprecision(9) << row.t;
  const auto write_vector =
      [&stream](const Eigen::Matrix<double, 7, 1> &values) {
        for (Eigen::Index index = 0; index < 7; ++index) {
          stream << ',' << values[index];
        }
      };
  write_vector(row.q);
  write_vector(row.dq);
  write_vector(row.tau_commanded);
  write_vector(row.tau_measured);
  stream << '\n';
}

void writePoseColumns(std::ostream &stream, const PoseRow &pose) {
  stream << ',' << pose.x << ',' << pose.y << ',' << pose.z << ',' << pose.roll
         << ',' << pose.pitch << ',' << pose.yaw;
}

void writeWrenchColumns(std::ostream &stream, const WrenchRow &wrench) {
  stream << ',' << wrench.fx << ',' << wrench.fy << ',' << wrench.fz << ','
         << wrench.tx << ',' << wrench.ty << ',' << wrench.tz;
}

void writeContactColumns(std::ostream &stream, const ContactSample &sample) {
  if (!sample.contact_wrench_valid) {
    writeNaNColumns(stream, 11);
    return;
  }
  stream << ',' << sample.contact_source_stamp.toSec() << ','
         << sample.contact_source_frame_number << ','
         << sample.contact_source_age_seconds;
  writeWrenchColumns(stream, sample.wrench);
  stream << ',' << sample.force_norm << ',';
  if (sample.contact_state_valid) {
    stream << (sample.in_contact ? 1 : 0);
  } else {
    stream << kNaN;
  }
}

void writeNaNColumns(std::ostream &stream, int count) {
  for (int index = 0; index < count; ++index) {
    stream << ',' << kNaN;
  }
}

} // namespace recording
} // namespace space_assembly_runtime
