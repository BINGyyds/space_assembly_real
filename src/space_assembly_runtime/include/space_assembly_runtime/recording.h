#pragma once

// 记录文件与 FT/机器人状态时序配对工具。

#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <ostream>
#include <set>
#include <string>
#include <tuple>
#include <utility>

#include <Eigen/Core>
#include <franka_msgs/FrankaState.h>
#include <geometry_msgs/Wrench.h>
#include <ros/time.h>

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
  bool paired_pose_received = false;
  ros::Time paired_pose_source_stamp;
  Eigen::Matrix4d paired_pose = Eigen::Matrix4d::Identity();
};

struct ContactStateSnapshot {
  bool received = false;
  bool valid = false;
  ros::Time source_stamp;
  std::uint64_t source_frame_number = 0U;
  double receipt_steady_seconds = kNaN;
  bool in_contact = false;
  double force_norm = kNaN;
  double on_threshold = kNaN;
  double off_threshold = kNaN;
};

struct ContactSourceIdentity {
  ros::Time source_stamp;
  std::uint64_t source_frame_number = 0U;
};

/** 每个力源身份和机器人状态身份最多写入一次。 */
class UniqueContactSampleCounter {
public:
  explicit UniqueContactSampleCounter(std::uint64_t max_samples = 0U) noexcept;

  bool accept(const ros::Time &source_stamp, std::uint64_t source_frame_number,
              const ros::Time &robot_pose_source_stamp) noexcept;
  bool targetReached() const noexcept;
  std::uint64_t acceptedCount() const noexcept { return accepted_count_; }
  std::uint64_t duplicateCount() const noexcept { return duplicate_count_; }
  std::uint64_t duplicateRobotPoseCount() const noexcept {
    return duplicate_robot_pose_count_;
  }
  std::uint64_t maxSamples() const noexcept { return max_samples_; }

private:
  std::uint64_t max_samples_ = 0U;
  std::uint64_t accepted_count_ = 0U;
  std::uint64_t duplicate_count_ = 0U;
  std::uint64_t duplicate_robot_pose_count_ = 0U;
  std::set<std::tuple<std::uint32_t, std::uint32_t, std::uint64_t>>
      seen_contact_identities_;
  std::set<std::pair<std::uint32_t, std::uint32_t>>
      accepted_robot_pose_identities_;
};

struct ContactObservation {
  bool wrench_valid = false;
  bool state_valid = false;
  bool paired_pose_valid = false;
  ros::Time source_stamp;
  std::uint64_t source_frame_number = 0U;
  double source_age_seconds = kNaN;
  ros::Time paired_pose_source_stamp;
  double paired_pose_source_skew_seconds = kNaN;
  Eigen::Matrix4d paired_pose = Eigen::Matrix4d::Identity();
  WrenchRow wrench;
  double force_norm = kNaN;
  double detection_force_norm = kNaN;
  bool in_contact = false;
};

bool isFreshSourceSample(const ros::Time &source_stamp,
                         double receipt_steady_seconds,
                         const ros::Time &ros_now, double steady_now_seconds);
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
  ros::Time robot_pose_source_stamp;
  double robot_pose_contact_skew_seconds = kNaN;
  Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
  WrenchRow wrench;
  double force_norm = kNaN;
  double detection_force_norm = kNaN;
  bool in_contact = false;
};

std::string sanitizePathToken(const std::string &value);
std::string localTimestampString();
bool createDirectories(const std::string &path);

PoseRow poseRowFromTransform(const Eigen::Matrix4d &transform, double t = kNaN);
PoseRow poseError(const PoseRow &desired, const PoseRow &actual);
JointStateTorqueRow
jointStateTorqueRowFromFrankaState(const franka_msgs::FrankaState &state,
                                   double t = kNaN);
WrenchRow wrenchRowFromWrench(const geometry_msgs::Wrench &wrench);
double forceNorm(const WrenchRow &wrench);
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
