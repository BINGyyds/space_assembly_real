#pragma once


#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>

#include <franka_msgs/FrankaState.h>
#include <ros/time.h>
#include <space_assembly_msgs/FtWrenchStamped.h>

namespace space_assembly_sensor {

struct FtPairingLimits {
  double max_source_skew_s = 0.020;
  double receipt_ttl_s = 0.050;
  double max_future_offset_s = 0.005;
  std::size_t max_raw_samples = 64U;
  std::size_t max_state_samples = 256U;
};

enum class FtIngressStatus : std::uint8_t {
  kAccepted = 0,
  kReplacedPendingRaw,
  kSourceRestart,
  kInvalidPairer,
  kInvalidStamp,
  kNonFinite,
  kDuplicate,
  kSequenceConflict,
  kOutOfOrder,
  kReceiptRegression,
  kGenerationOverflow,
};

enum class FtPairStatus : std::uint8_t {
  kReady = 0,
  kNoPendingRaw,
  kWaitingForState,
  kInvalidPairer,
  kNullOutput,
  kRawStale,
  kStateStale,
  kSourceSkewExceeded,
  kRawFuture,
  kStateFuture,
  kRosClockRollback,
  kSteadyClockRegression,
  kGenerationOverflow,
};

struct FtSamplePair {
  space_assembly_msgs::FtWrenchStamped raw;
  franka_msgs::FrankaState state;
  std::uint64_t source_epoch = 0U;
  bool reset_filter = true;
  double source_skew_s = 0.0;
};

class FtSamplePairer {
 public:
  explicit FtSamplePairer(FtPairingLimits limits = {});

  bool valid() const noexcept;

  FtIngressStatus addRaw(
      const space_assembly_msgs::FtWrenchStamped &sample,
      std::chrono::steady_clock::time_point receipt);

  FtIngressStatus addState(
      const franka_msgs::FrankaState &sample,
      std::chrono::steady_clock::time_point receipt);

  // 以 Franka state 为输出节拍。仅当 raw 源时间水位达到待配对 state
  // 时间戳后，才从 raw 历史中选择最近且未使用的样本。
  FtPairStatus takeNext(
      const ros::Time &ros_now,
      std::chrono::steady_clock::time_point steady_now,
      FtSamplePair *output);

  void reset() noexcept;

 private:
  using SteadyTime = std::chrono::steady_clock::time_point;

  struct SourceOrder {
    std::uint64_t sequence = 0U;
    ros::Time stamp;
    SteadyTime receipt;
  };

  struct RawEntry {
    space_assembly_msgs::FtWrenchStamped sample;
    SteadyTime receipt;
    std::uint64_t receipt_id = 0U;
    std::uint64_t source_epoch = 0U;
  };

  struct StateEntry {
    franka_msgs::FrankaState sample;
    SteadyTime receipt;
    std::uint64_t receipt_id = 0U;
    std::uint64_t source_epoch = 0U;
  };

  enum class SourceOrderStatus : std::uint8_t {
    kFirst = 0,
    kIncreasing,
    kDuplicate,
    kSequenceConflict,
    kOutOfOrder,
    kRestart,
    kReceiptRegression,
  };

  static bool validLimits(const FtPairingLimits &limits) noexcept;
  static bool validStamp(const ros::Time &stamp) noexcept;
  static bool finiteRaw(
      const space_assembly_msgs::FtWrenchStamped &sample) noexcept;
  static bool finiteState(const franka_msgs::FrankaState &sample) noexcept;
  static SourceOrderStatus classifySourceOrder(
      std::uint64_t sequence, const ros::Time &stamp, SteadyTime receipt,
      const std::optional<SourceOrder> &last) noexcept;

  bool reserveReceiptId(std::uint64_t *receipt_id) noexcept;
  bool advanceSourceEpoch(bool clear_clock_history) noexcept;
  void clearSourceData() noexcept;
  FtIngressStatus orderStatusToIngress(SourceOrderStatus status) const noexcept;

  FtPairingLimits limits_;
  bool limits_valid_ = false;
  bool generation_exhausted_ = false;
  std::uint64_t source_epoch_ = 1U;
  std::uint64_t next_receipt_id_ = 0U;
  bool reset_filter_pending_ = true;

  std::optional<SourceOrder> last_raw_order_;
  std::optional<SourceOrder> last_state_order_;
  std::deque<RawEntry> raws_;
  std::deque<StateEntry> states_;

  std::optional<SteadyTime> last_delivery_receipt_;
  std::optional<ros::Time> last_ros_now_;
  std::optional<SteadyTime> last_steady_now_;
};

}  // namespace space_assembly_sensor

#include <string>

#include <Eigen/Core>
#include <xmlrpcpp/XmlRpcValue.h>

#include <space_assembly_common/robot_config.h>

#include "space_assembly_sensor/ft_calibration.h"

namespace ros {
class NodeHandle;
}

namespace space_assembly_sensor {

struct FtSensorMountProfile {
  space_assembly_common::RobotKinematicsProfile robot;
  std::string sensor_frame_id;
  std::string sensor_id;
  Eigen::Matrix3d rotation_tcp_sensor = Eigen::Matrix3d::Identity();
  Eigen::Vector3d position_tcp_sensor = Eigen::Vector3d::Zero();
  Eigen::Vector3d gravity_base = Eigen::Vector3d(0.0, 0.0, -9.80665);
};

struct FtSensorProfile {
  space_assembly_common::RobotKinematicsProfile robot;
  std::string sensor_frame_id;
  std::string sensor_id;
  Eigen::Matrix3d rotation_tcp_sensor = Eigen::Matrix3d::Identity();
  Eigen::Vector3d position_tcp_sensor = Eigen::Vector3d::Zero();
  Eigen::Vector3d gravity_base = Eigen::Vector3d(0.0, 0.0, -9.80665);
  FtSensorCalibrationResult calibration;
};

struct FtSensorCompensationLimits {
  int min_sample_count = 4;
  double max_condition_number = 100.0;
  double max_force_rmse = 0.5;
  double max_torque_rmse = 0.02;
};

// 日常维护配置只保留采样过程真正会调整的参数；安全上限固定在代码中。
struct FtCalibrationMaintenanceConfig {
  int sample_count = 0;
  double sample_rate_hz = 0.0;
  double settle_time_s = 0.0;
  double wait_timeout_s = 0.0;
  std::string calibration_path;
  std::string samples_csv;
};

bool parseFtCalibrationMaintenanceConfig(
    const XmlRpc::XmlRpcValue &maintenance_config,
    FtCalibrationMaintenanceConfig *config, std::string *detail);
bool loadFtCalibrationMaintenanceConfig(
    const ros::NodeHandle &maintenance_nh,
    FtCalibrationMaintenanceConfig *config, std::string *detail);

bool parseFtSensorMountProfile(const XmlRpc::XmlRpcValue &robot_profile,
                               FtSensorMountProfile *profile,
                               std::string *detail);
bool loadFtSensorMountProfile(const ros::NodeHandle &robot_nh,
                              FtSensorMountProfile *profile,
                              std::string *detail);

FtSensorCalibrationDatasetIdentity makeFtSensorCalibrationDatasetIdentity(
    const FtSensorMountProfile &profile);

bool parseFtSensorProfile(const XmlRpc::XmlRpcValue &robot_profile,
                          FtSensorProfile *profile, std::string *detail);
bool loadFtSensorProfile(const ros::NodeHandle &robot_nh,
                         FtSensorProfile *profile, std::string *detail);

FtSensorCompensationLimits defaultFtSensorCompensationLimits();
bool validateFtSensorCompensationReadiness(
    const FtSensorProfile &profile, const FtSensorCompensationLimits &limits,
    std::string *detail);

}  // namespace space_assembly_sensor

#include <space_assembly_sensor/ft_calibration.h>

namespace space_assembly_sensor {

// 多姿态标定负责工具重力与长期零偏；本类只吸收每轮实验开始前的热零漂。
class FtSessionTare {
public:
  explicit FtSessionTare(std::size_t sample_count) noexcept;

  bool valid() const noexcept;
  bool collecting() const noexcept;
  bool ready() const noexcept;
  std::size_t collectedSampleCount() const noexcept;
  std::size_t requiredSampleCount() const noexcept;

  void start() noexcept;
  // 返回 true 表示本帧使本轮 tare 完成并更新了 session bias。
  bool observe(const FtSensorWrenchTcp &wrench) noexcept;
  FtSensorWrenchTcp correct(const FtSensorWrenchTcp &wrench) const noexcept;

  const FtSensorWrenchTcp &bias() const noexcept;

private:
  const std::size_t sample_count_;
  std::size_t collected_sample_count_ = 0U;
  bool collecting_ = false;
  bool ready_ = false;
  FtSensorWrenchTcp sum_;
  FtSensorWrenchTcp bias_;
};

// 按源时间间隔计算一阶低通；截止频率固定，首个样本用于初始化。
class FtWrenchFilter {
public:
  explicit FtWrenchFilter(double cutoff_hz) noexcept;

  bool valid() const noexcept;

  // 无效输入不改变内部状态和输出。
  bool seed(const FtSensorWrenchTcp &input,
            FtSensorWrenchTcp *output) noexcept;

  bool update(const FtSensorWrenchTcp &input, double source_dt_s,
              FtSensorWrenchTcp *output) noexcept;

  void reset() noexcept;

private:
  const double cutoff_hz_;
  const bool valid_;
  FtSensorWrenchTcp filtered_wrench_;
  bool seeded_ = false;
};

} // namespace space_assembly_sensor
