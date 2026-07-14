#pragma once

// 记录文件与 FT/机器人状态时序配对工具。

#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <ostream>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <franka_msgs/FrankaState.h>
#include <geometry_msgs/Wrench.h>
#include <ros/time.h>
#include <space_assembly_msgs/BenchmarkStatus.h>

namespace space_assembly_runtime {
namespace recording {

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr double kFtSourcePastTtlSeconds = 0.050;
constexpr double kFtReceiptTtlSeconds = 0.050;
constexpr double kFtFutureToleranceSeconds = 0.005;
constexpr std::size_t kContactWrenchHistoryCapacity = 32U;
constexpr double kRobotPoseSourcePastTtlSeconds = 0.050;
constexpr double kRobotPoseReceiptTtlSeconds = 0.050;
constexpr double kRobotPoseFutureToleranceSeconds = 0.005;
constexpr double kRobotPoseContactSkewSeconds = 0.020;
constexpr std::size_t kRobotPoseHistoryCapacity = 32U;
constexpr double kContactBoundarySourceGapSeconds = 0.050;
constexpr std::size_t kPendingContactBoundaryCapacity = 8U;
constexpr std::size_t kPendingContactStateCapacity = 8U;
constexpr std::size_t kRejectedContactIdentityCapacity = 256U;

struct PoseRow {
  double t = kNaN;
  double x = kNaN;
  double y = kNaN;
  double z = kNaN;
  double roll = kNaN;
  double pitch = kNaN;
  double yaw = kNaN;
};

struct WrenchRow {
  double fx = kNaN;
  double fy = kNaN;
  double fz = kNaN;
  double tx = kNaN;
  double ty = kNaN;
  double tz = kNaN;
};

struct JointStateTorqueRow {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  double t = kNaN;
  Eigen::Matrix<double, 7, 1> q = Eigen::Matrix<double, 7, 1>::Constant(kNaN);
  Eigen::Matrix<double, 7, 1> dq = Eigen::Matrix<double, 7, 1>::Constant(kNaN);
  Eigen::Matrix<double, 7, 1> tau_commanded =
      Eigen::Matrix<double, 7, 1>::Constant(kNaN);
  Eigen::Matrix<double, 7, 1> tau_measured =
      Eigen::Matrix<double, 7, 1>::Constant(kNaN);
};

struct ContactWrenchSnapshot {
  bool received = false;
  ros::Time source_stamp;
  std::uint64_t source_frame_number = 0U;
  WrenchRow wrench;
  double receipt_steady_seconds = kNaN;
};

struct ContactStateSnapshot {
  bool received = false;
  bool valid = false;
  ros::Time source_stamp;
  std::uint64_t source_frame_number = 0U;
  double receipt_steady_seconds = kNaN;
  bool in_contact = false;
  bool rising_edge = false;
  bool falling_edge = false;
  double force_norm = kNaN;
  double on_threshold = kNaN;
  double off_threshold = kNaN;
};

struct ContactSourceIdentity {
  ros::Time source_stamp;
  std::uint64_t source_frame_number = 0U;
};

struct ContactObservation {
  bool wrench_valid = false;
  bool state_valid = false;
  ros::Time source_stamp;
  std::uint64_t source_frame_number = 0U;
  double source_age_seconds = kNaN;
  double wrench_receipt_steady_seconds = kNaN;
  double state_receipt_steady_seconds = kNaN;
  WrenchRow wrench;
  double force_norm = kNaN;
  bool in_contact = false;
  bool rising_edge = false;
  bool falling_edge = false;
  double on_threshold = kNaN;
  double off_threshold = kNaN;
};

bool isFreshSourceSample(const ros::Time &source_stamp,
                         double receipt_steady_seconds,
                         const ros::Time &ros_now, double steady_now_seconds);
bool contactStateSnapshotsEqual(const ContactStateSnapshot &left,
                                const ContactStateSnapshot &right);
ContactObservation
evaluateContactObservation(const ContactWrenchSnapshot &wrench,
                           const ContactStateSnapshot *state,
                           const ros::Time &ros_now, double steady_now_seconds);

class ContactWrenchHistory {
 public:
  // 新样本触发不连续源 epoch 复位时返回 true。
  bool add(const ContactWrenchSnapshot &snapshot);
  ContactObservation latest(const ContactStateSnapshot *state,
                            const ros::Time &ros_now,
                            double steady_now_seconds);
  ContactObservation matching(const ContactStateSnapshot &state,
                              const ros::Time &ros_now,
                              double steady_now_seconds);
  std::size_t size() const noexcept { return snapshots_.size(); }
  std::size_t rejectedIdentityCount() const noexcept {
    return rejected_identities_.size();
  }
  // 清除活动样本，但保留有界的 fail-closed 身份墓碑。
  void clear() noexcept;

 private:
  bool prepareEvaluation(double steady_now_seconds);
  std::deque<ContactWrenchSnapshot> snapshots_;
  std::deque<ContactSourceIdentity> rejected_identities_;
  double last_receipt_steady_seconds_ = kNaN;
  double last_evaluation_steady_seconds_ = kNaN;
};

struct RobotPoseSnapshot {
  bool received = false;
  ros::Time source_stamp;
  Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
  double receipt_steady_seconds = kNaN;
};

struct RobotPoseObservation {
  bool valid = false;
  ros::Time source_stamp;
  double source_age_seconds = kNaN;
  double source_skew_seconds = kNaN;
  Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
};

class RobotPoseHistory {
 public:
  void add(const RobotPoseSnapshot &snapshot);
  RobotPoseObservation latest(const ros::Time &ros_now,
                              double steady_now_seconds);
  RobotPoseObservation matching(const ros::Time &reference_stamp,
                                const ros::Time &ros_now,
                                double steady_now_seconds);
  std::size_t size() const noexcept { return snapshots_.size(); }
  void clear() noexcept;

 private:
  bool prepareEvaluation(double steady_now_seconds);
  std::deque<RobotPoseSnapshot> snapshots_;
  ros::Time last_source_stamp_;
  double last_receipt_steady_seconds_ = kNaN;
  double last_evaluation_steady_seconds_ = kNaN;
};

struct ContactSample {
  bool valid = false;
  bool contact_wrench_valid = false;
  bool contact_state_valid = false;
  ros::Time stamp;
  ros::Time contact_source_stamp;
  std::uint64_t contact_source_frame_number = 0U;
  double contact_source_age_seconds = kNaN;
  Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
  WrenchRow wrench;
  double force_norm = kNaN;
  bool in_contact = false;
  bool rising_edge = false;
  bool falling_edge = false;
  double on_threshold = kNaN;
  double off_threshold = kNaN;
};

struct PendingContactBoundaryMatch {
  ContactObservation contact;
  ContactSample previous;
  RobotPoseObservation pose;
};

class PendingContactBoundaryQueue {
 public:
  void add(const ContactObservation &contact, const ContactSample &previous);
  std::vector<PendingContactBoundaryMatch>
  takeReady(RobotPoseHistory *pose_history, const ros::Time &ros_now,
            double steady_now_seconds);
  std::size_t size() const noexcept { return entries_.size(); }
  void clear() noexcept;

 private:
  struct Entry {
    ContactObservation contact;
    ContactSample previous;
  };

  std::deque<Entry> entries_;
  ros::Time last_source_stamp_;
  double last_receipt_steady_seconds_ = kNaN;
  double last_evaluation_steady_seconds_ = kNaN;
};

struct PendingContactStateMatch {
  ContactObservation contact;
  ContactSample previous;
};

class PendingRisingContactStateQueue {
 public:
  // 非法或回退输入触发待定 epoch 复位时返回 true。
  bool add(const ContactStateSnapshot &state, const ContactSample &previous);
  std::vector<PendingContactStateMatch>
  takeMatched(ContactWrenchHistory *wrench_history, const ros::Time &ros_now,
              double steady_now_seconds);
  bool lastAddWasIdenticalDuplicate() const noexcept {
    return last_add_was_identical_duplicate_;
  }
  std::size_t size() const noexcept { return entries_.size(); }
  std::size_t rejectedIdentityCount() const noexcept {
    return rejected_identities_.size();
  }
  // 清除活动状态，但保留有界的 fail-closed 身份墓碑。
  void clear() noexcept;

 private:
  struct Entry {
    ContactStateSnapshot state;
    ContactSample previous;
  };

  std::deque<Entry> entries_;
  ros::Time last_source_stamp_;
  std::uint64_t last_source_frame_number_ = 0U;
  bool has_last_source_frame_number_ = false;
  ContactStateSnapshot last_state_;
  std::deque<ContactSourceIdentity> rejected_identities_;
  bool last_add_was_identical_duplicate_ = false;
  double last_receipt_steady_seconds_ = kNaN;
  double last_evaluation_steady_seconds_ = kNaN;
};

class ContactEpochCoordinator {
 public:
  void advanceFromStateReset(ContactWrenchHistory *wrench_history,
                             PendingContactBoundaryQueue *boundaries);
  void advanceFromWrenchReset(PendingRisingContactStateQueue *states,
                              PendingContactBoundaryQueue *boundaries);
  std::uint64_t generation() const noexcept { return generation_; }

 private:
  void advance() noexcept;
  std::uint64_t generation_ = 0U;
};

struct ContactBoundary {
  double alpha = 1.0;
  ros::Time stamp;
  ros::Time contact_source_stamp;
  std::uint64_t contact_source_frame_number = 0U;
  double contact_source_age_seconds = kNaN;
  Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
  WrenchRow wrench;
  double force_norm = kNaN;
};

std::string sanitizePathToken(const std::string &value);
std::string localTimestampString();
bool createDirectories(const std::string &path);
std::string
benchmarkSummaryYaml(const space_assembly_msgs::BenchmarkStatus &status);

PoseRow poseRowFromTransform(const Eigen::Matrix4d &transform, double t = kNaN);
PoseRow poseError(const PoseRow &desired, const PoseRow &actual);
JointStateTorqueRow
jointStateTorqueRowFromFrankaState(const franka_msgs::FrankaState &state,
                                   double t = kNaN);
WrenchRow wrenchRowFromWrench(const geometry_msgs::Wrench &wrench);
double forceNorm(const WrenchRow &wrench);
ContactBoundary interpolateContactBoundary(const ContactSample &previous,
                                           const ContactSample &current,
                                           double threshold);

void writePoseCsvHeader(std::ostream &stream);
void writePoseCsvRow(std::ostream &stream, const PoseRow &row);
void writeJointStateTorqueCsvHeader(std::ostream &stream);
void writeJointStateTorqueCsvRow(std::ostream &stream,
                                 const JointStateTorqueRow &row);
void writePoseColumns(std::ostream &stream, const PoseRow &pose);
void writeWrenchColumns(std::ostream &stream, const WrenchRow &wrench);
void writeContactColumns(std::ostream &stream, const ContactSample &sample);
void writeNaNColumns(std::ostream &stream, int count);

} // namespace recording
} // namespace space_assembly_runtime
