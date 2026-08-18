#include "space_assembly_runtime/recording.h"

// 记录与时序配对实现

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <ctime>
#include <iomanip>
#include <sys/stat.h>
#include <sys/types.h>

#include <space_assembly_common/geometry.h>

namespace space_assembly_runtime {
namespace recording {

namespace math_utils = space_assembly_common::math_utils;
namespace transformations = space_assembly_common::transformations;

UniqueContactSampleCounter::UniqueContactSampleCounter(
    std::uint64_t max_samples) noexcept
    : max_samples_(max_samples) {}

bool UniqueContactSampleCounter::accept(
    const ros::Time &source_stamp, std::uint64_t source_frame_number,
    const ros::Time &robot_pose_source_stamp) noexcept {
  if (source_stamp.isZero() || robot_pose_source_stamp.isZero() ||
      targetReached()) {
    return false;
  }
  const auto contact_identity =
      std::make_tuple(source_stamp.sec, source_stamp.nsec, source_frame_number);
  if (!seen_contact_identities_.insert(contact_identity).second) {
    ++duplicate_count_;
    return false;
  }
  const auto robot_pose_identity =
      std::make_pair(robot_pose_source_stamp.sec, robot_pose_source_stamp.nsec);
  if (!accepted_robot_pose_identities_.insert(robot_pose_identity).second) {
    ++duplicate_robot_pose_count_;
    return false;
  }
  ++accepted_count_;
  return true;
}

bool UniqueContactSampleCounter::targetReached() const noexcept {
  return max_samples_ > 0U && accepted_count_ >= max_samples_;
}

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
  observation.wrench = wrench.wrench;
  observation.force_norm = forceNorm(wrench.wrench);
  if (!std::isfinite(observation.force_norm)) {
    return ContactObservation{};
  }

  if (wrench.paired_pose_received &&
      !wrench.paired_pose_source_stamp.isZero() &&
      wrench.paired_pose.allFinite()) {
    const double source_skew_seconds = std::abs(
        (wrench.paired_pose_source_stamp - wrench.source_stamp).toSec());
    if (std::isfinite(source_skew_seconds) &&
        source_skew_seconds <= kRobotPoseContactSkewSeconds) {
      observation.paired_pose_valid = true;
      observation.paired_pose_source_stamp = wrench.paired_pose_source_stamp;
      observation.paired_pose_source_skew_seconds = source_skew_seconds;
      observation.paired_pose = wrench.paired_pose;
    }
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
  observation.detection_force_norm = state->force_norm;
  observation.in_contact = state->in_contact;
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
    writeNaNColumns(stream, 12);
    return;
  }
  stream << ',' << sample.contact_source_stamp.toSec() << ','
         << sample.contact_source_frame_number << ','
         << sample.contact_source_age_seconds;
  writeWrenchColumns(stream, sample.wrench);
  stream << ',' << sample.force_norm << ',';
  if (sample.contact_state_valid) {
    stream << sample.detection_force_norm << ','
           << (sample.in_contact ? 1 : 0);
  } else {
    stream << kNaN << ',' << kNaN;
  }
}

void writeNaNColumns(std::ostream &stream, int count) {
  for (int index = 0; index < count; ++index) {
    stream << ',' << kNaN;
  }
}

} // namespace recording
} // namespace space_assembly_runtime
