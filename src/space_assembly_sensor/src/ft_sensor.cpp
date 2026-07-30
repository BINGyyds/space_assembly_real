#include "space_assembly_sensor/ft_sensor.h"

#include <cmath>
#include <iterator>
#include <limits>
#include <utility>

#include <space_assembly_common/ros_utils.h>

namespace space_assembly_sensor {
namespace {

constexpr std::uint64_t kNanosecondsPerSecond = 1000000000ULL;
constexpr std::size_t kMaximumRawSamples = 4096U;
constexpr std::size_t kMaximumStateSamples = 256U;

std::uint64_t stampNanoseconds(const ros::Time &stamp) noexcept {
  return static_cast<std::uint64_t>(stamp.sec) * kNanosecondsPerSecond +
         static_cast<std::uint64_t>(stamp.nsec);
}

double nanosecondsToSeconds(std::uint64_t nanoseconds) noexcept {
  return static_cast<double>(nanoseconds) * 1.0e-9;
}

double absoluteStampDifferenceSeconds(const ros::Time &left,
                                      const ros::Time &right) noexcept {
  const std::uint64_t left_ns = stampNanoseconds(left);
  const std::uint64_t right_ns = stampNanoseconds(right);
  return nanosecondsToSeconds(left_ns >= right_ns ? left_ns - right_ns
                                                   : right_ns - left_ns);
}

double signedStampDifferenceSeconds(const ros::Time &left,
                                    const ros::Time &right) noexcept {
  const std::uint64_t left_ns = stampNanoseconds(left);
  const std::uint64_t right_ns = stampNanoseconds(right);
  if (left_ns >= right_ns) {
    return nanosecondsToSeconds(left_ns - right_ns);
  }
  return -nanosecondsToSeconds(right_ns - left_ns);
}

double steadyDifferenceSeconds(
    std::chrono::steady_clock::time_point later,
    std::chrono::steady_clock::time_point earlier) noexcept {
  return std::chrono::duration<double>(later - earlier).count();
}

bool exceedsFutureLimit(const ros::Time &stamp, const ros::Time &ros_now,
                        double limit_seconds) noexcept {
  const std::uint64_t stamp_ns = stampNanoseconds(stamp);
  const std::uint64_t now_ns = stampNanoseconds(ros_now);
  return stamp_ns > now_ns &&
         nanosecondsToSeconds(stamp_ns - now_ns) > limit_seconds;
}

bool exceedsPastLimit(const ros::Time &stamp, const ros::Time &ros_now,
                      double limit_seconds) noexcept {
  const std::uint64_t stamp_ns = stampNanoseconds(stamp);
  const std::uint64_t now_ns = stampNanoseconds(ros_now);
  return now_ns > stamp_ns &&
         nanosecondsToSeconds(now_ns - stamp_ns) > limit_seconds;
}

}  // namespace

FtSamplePairer::FtSamplePairer(FtPairingLimits limits)
    : limits_(limits), limits_valid_(validLimits(limits)) {}

bool FtSamplePairer::valid() const noexcept {
  return limits_valid_ && !generation_exhausted_;
}

bool FtSamplePairer::validLimits(const FtPairingLimits &limits) noexcept {
  return std::isfinite(limits.max_source_skew_s) &&
         limits.max_source_skew_s > 0.0 &&
         std::isfinite(limits.receipt_ttl_s) && limits.receipt_ttl_s > 0.0 &&
         std::isfinite(limits.max_future_offset_s) &&
         limits.max_future_offset_s > 0.0 && limits.max_raw_samples >= 1U &&
         limits.max_raw_samples <= kMaximumRawSamples &&
         limits.max_state_samples >= 1U &&
         limits.max_state_samples <= kMaximumStateSamples;
}

bool FtSamplePairer::validStamp(const ros::Time &stamp) noexcept {
  return (stamp.sec != 0U || stamp.nsec != 0U) &&
         stamp.nsec < kNanosecondsPerSecond;
}

bool FtSamplePairer::finiteRaw(
    const space_assembly_msgs::FtWrenchStamped &sample) noexcept {
  const double values[] = {
      sample.wrench.force.x,  sample.wrench.force.y,
      sample.wrench.force.z,  sample.wrench.torque.x,
      sample.wrench.torque.y, sample.wrench.torque.z,
  };
  for (const double value : values) {
    if (!std::isfinite(value)) {
      return false;
    }
  }
  return true;
}

bool FtSamplePairer::finiteState(
    const franka_msgs::FrankaState &sample) noexcept {
  for (const double value : sample.O_T_EE) {
    if (!std::isfinite(value)) {
      return false;
    }
  }
  return true;
}

FtSamplePairer::SourceOrderStatus FtSamplePairer::classifySourceOrder(
    std::uint64_t sequence, const ros::Time &stamp, SteadyTime receipt,
    const std::optional<SourceOrder> &last) noexcept {
  if (!last.has_value()) {
    return SourceOrderStatus::kFirst;
  }

  const std::uint64_t stamp_ns = stampNanoseconds(stamp);
  const std::uint64_t last_stamp_ns = stampNanoseconds(last->stamp);
  if (sequence == last->sequence) {
    return stamp_ns == last_stamp_ns ? SourceOrderStatus::kDuplicate
                                     : SourceOrderStatus::kSequenceConflict;
  }
  if (receipt < last->receipt) {
    return SourceOrderStatus::kReceiptRegression;
  }
  if (sequence > last->sequence) {
    return stamp_ns > last_stamp_ns ? SourceOrderStatus::kIncreasing
                                    : SourceOrderStatus::kOutOfOrder;
  }
  return stamp_ns > last_stamp_ns ? SourceOrderStatus::kRestart
                                  : SourceOrderStatus::kOutOfOrder;
}

FtIngressStatus FtSamplePairer::orderStatusToIngress(
    SourceOrderStatus status) const noexcept {
  switch (status) {
    case SourceOrderStatus::kDuplicate:
      return FtIngressStatus::kDuplicate;
    case SourceOrderStatus::kSequenceConflict:
      return FtIngressStatus::kSequenceConflict;
    case SourceOrderStatus::kOutOfOrder:
      return FtIngressStatus::kOutOfOrder;
    case SourceOrderStatus::kReceiptRegression:
      return FtIngressStatus::kReceiptRegression;
    case SourceOrderStatus::kFirst:
    case SourceOrderStatus::kIncreasing:
    case SourceOrderStatus::kRestart:
      return FtIngressStatus::kAccepted;
  }
  return FtIngressStatus::kOutOfOrder;
}

bool FtSamplePairer::reserveReceiptId(std::uint64_t *receipt_id) noexcept {
  if (receipt_id == nullptr ||
      next_receipt_id_ == std::numeric_limits<std::uint64_t>::max()) {
    generation_exhausted_ = true;
    clearSourceData();
    return false;
  }
  ++next_receipt_id_;
  *receipt_id = next_receipt_id_;
  return true;
}

void FtSamplePairer::clearSourceData() noexcept {
  last_raw_order_.reset();
  last_state_order_.reset();
  raws_.clear();
  states_.clear();
  last_delivery_receipt_.reset();
  reset_filter_pending_ = true;
}

bool FtSamplePairer::advanceSourceEpoch(bool clear_clock_history) noexcept {
  clearSourceData();
  if (source_epoch_ == std::numeric_limits<std::uint64_t>::max()) {
    generation_exhausted_ = true;
    return false;
  }
  ++source_epoch_;
  if (clear_clock_history) {
    last_ros_now_.reset();
    last_steady_now_.reset();
  }
  return true;
}

FtIngressStatus FtSamplePairer::addRaw(
    const space_assembly_msgs::FtWrenchStamped &sample, SteadyTime receipt) {
  if (!valid()) {
    return FtIngressStatus::kInvalidPairer;
  }
  if (!validStamp(sample.header.stamp)) {
    return FtIngressStatus::kInvalidStamp;
  }
  if (!finiteRaw(sample)) {
    return FtIngressStatus::kNonFinite;
  }

  const SourceOrderStatus order = classifySourceOrder(
      sample.source_frame_number, sample.header.stamp, receipt,
      last_raw_order_);
  if (order != SourceOrderStatus::kFirst &&
      order != SourceOrderStatus::kIncreasing &&
      order != SourceOrderStatus::kRestart) {
    return orderStatusToIngress(order);
  }

  const bool restarted = order == SourceOrderStatus::kRestart;
  if (restarted && !advanceSourceEpoch(false)) {
    return FtIngressStatus::kGenerationOverflow;
  }

  std::uint64_t receipt_id = 0U;
  if (!reserveReceiptId(&receipt_id)) {
    return FtIngressStatus::kGenerationOverflow;
  }
  raws_.push_back(RawEntry{sample, receipt, receipt_id, source_epoch_});
  const bool replaced = raws_.size() > limits_.max_raw_samples;
  while (raws_.size() > limits_.max_raw_samples) {
    raws_.pop_front();
    reset_filter_pending_ = true;
  }
  last_raw_order_ =
      SourceOrder{sample.source_frame_number, sample.header.stamp, receipt};

  if (restarted) {
    return FtIngressStatus::kSourceRestart;
  }
  return replaced ? FtIngressStatus::kReplacedPendingRaw
                  : FtIngressStatus::kAccepted;
}

FtIngressStatus FtSamplePairer::addState(
    const franka_msgs::FrankaState &sample, SteadyTime receipt) {
  if (!valid()) {
    return FtIngressStatus::kInvalidPairer;
  }
  if (!validStamp(sample.header.stamp)) {
    return FtIngressStatus::kInvalidStamp;
  }
  if (!finiteState(sample)) {
    return FtIngressStatus::kNonFinite;
  }

  const SourceOrderStatus order = classifySourceOrder(
      sample.header.seq, sample.header.stamp, receipt, last_state_order_);
  if (order != SourceOrderStatus::kFirst &&
      order != SourceOrderStatus::kIncreasing &&
      order != SourceOrderStatus::kRestart) {
    return orderStatusToIngress(order);
  }

  const bool restarted = order == SourceOrderStatus::kRestart;
  if (restarted && !advanceSourceEpoch(false)) {
    return FtIngressStatus::kGenerationOverflow;
  }

  std::uint64_t receipt_id = 0U;
  if (!reserveReceiptId(&receipt_id)) {
    return FtIngressStatus::kGenerationOverflow;
  }
  states_.push_back(StateEntry{sample, receipt, receipt_id, source_epoch_});
  while (states_.size() > limits_.max_state_samples) {
    states_.pop_front();
  }
  last_state_order_ =
      SourceOrder{sample.header.seq, sample.header.stamp, receipt};
  return restarted ? FtIngressStatus::kSourceRestart
                   : FtIngressStatus::kAccepted;
}

FtPairStatus FtSamplePairer::takeNext(const ros::Time &ros_now,
                                      SteadyTime steady_now,
                                      FtSamplePair *output) {
  if (!valid()) {
    return generation_exhausted_ ? FtPairStatus::kGenerationOverflow
                                 : FtPairStatus::kInvalidPairer;
  }
  if (output == nullptr) {
    return FtPairStatus::kNullOutput;
  }

  bool steady_regression =
      last_steady_now_.has_value() && steady_now < *last_steady_now_;
  for (const RawEntry &raw : raws_) {
    steady_regression = steady_regression || steady_now < raw.receipt;
  }
  for (const StateEntry &state : states_) {
    steady_regression = steady_regression || steady_now < state.receipt;
  }
  if (steady_regression) {
    if (!advanceSourceEpoch(false)) {
      return FtPairStatus::kGenerationOverflow;
    }
    last_ros_now_ = ros_now;
    last_steady_now_ = steady_now;
    return FtPairStatus::kSteadyClockRegression;
  }

  if (last_ros_now_.has_value() &&
      stampNanoseconds(ros_now) < stampNanoseconds(*last_ros_now_)) {
    if (!advanceSourceEpoch(false)) {
      return FtPairStatus::kGenerationOverflow;
    }
    last_ros_now_ = ros_now;
    last_steady_now_ = steady_now;
    return FtPairStatus::kRosClockRollback;
  }
  last_ros_now_ = ros_now;
  last_steady_now_ = steady_now;

  if (!raws_.empty() &&
      exceedsFutureLimit(raws_.back().sample.header.stamp, ros_now,
                         limits_.max_future_offset_s)) {
    if (!advanceSourceEpoch(false)) {
      return FtPairStatus::kGenerationOverflow;
    }
    return FtPairStatus::kRawFuture;
  }
  if (!states_.empty() &&
      exceedsFutureLimit(states_.back().sample.header.stamp, ros_now,
                         limits_.max_future_offset_s)) {
    if (!advanceSourceEpoch(false)) {
      return FtPairStatus::kGenerationOverflow;
    }
    return FtPairStatus::kStateFuture;
  }

  bool removed_stale_raw = false;
  while (!raws_.empty()) {
    const RawEntry &raw = raws_.front();
    if (raw.source_epoch == source_epoch_ &&
        !exceedsPastLimit(raw.sample.header.stamp, ros_now,
                          limits_.receipt_ttl_s) &&
        steadyDifferenceSeconds(steady_now, raw.receipt) <=
            limits_.receipt_ttl_s) {
      break;
    }
    raws_.pop_front();
    removed_stale_raw = true;
  }
  if (removed_stale_raw) {
    reset_filter_pending_ = true;
  }

  bool removed_stale_state = false;
  while (!states_.empty()) {
    const StateEntry &state = states_.front();
    if (state.source_epoch == source_epoch_ &&
        !exceedsPastLimit(state.sample.header.stamp, ros_now,
                          limits_.receipt_ttl_s) &&
        steadyDifferenceSeconds(steady_now, state.receipt) <=
            limits_.receipt_ttl_s) {
      break;
    }
    states_.pop_front();
    removed_stale_state = true;
  }
  if (removed_stale_state) {
    reset_filter_pending_ = true;
  }

  if (raws_.empty()) {
    return removed_stale_raw ? FtPairStatus::kRawStale
                             : FtPairStatus::kNoPendingRaw;
  }
  if (states_.empty()) {
    if (removed_stale_state) {
      return FtPairStatus::kStateStale;
    }
    return FtPairStatus::kWaitingForState;
  }

  const StateEntry &state = states_.front();
  if (stampNanoseconds(raws_.back().sample.header.stamp) <
      stampNanoseconds(state.sample.header.stamp)) {
    return FtPairStatus::kWaitingForState;
  }

  auto best_raw = raws_.end();
  double best_absolute_skew = std::numeric_limits<double>::infinity();
  for (auto raw = raws_.begin(); raw != raws_.end(); ++raw) {
    const double absolute_skew = absoluteStampDifferenceSeconds(
        state.sample.header.stamp, raw->sample.header.stamp);
    if (absolute_skew <= limits_.max_source_skew_s &&
        (best_raw == raws_.end() || absolute_skew < best_absolute_skew ||
         (absolute_skew == best_absolute_skew &&
          stampNanoseconds(raw->sample.header.stamp) >
              stampNanoseconds(best_raw->sample.header.stamp)))) {
      best_raw = raw;
      best_absolute_skew = absolute_skew;
    }
    if (stampNanoseconds(raw->sample.header.stamp) >
            stampNanoseconds(state.sample.header.stamp) &&
        absolute_skew > best_absolute_skew) {
      break;
    }
  }

  if (best_raw == raws_.end()) {
    states_.pop_front();
    reset_filter_pending_ = true;
    return FtPairStatus::kSourceSkewExceeded;
  }

  FtSamplePair candidate;
  candidate.raw = best_raw->sample;
  candidate.state = state.sample;
  candidate.source_epoch = source_epoch_;
  candidate.source_skew_s = signedStampDifferenceSeconds(
      state.sample.header.stamp, best_raw->sample.header.stamp);
  candidate.reset_filter = reset_filter_pending_;
  if (last_delivery_receipt_.has_value() &&
      steadyDifferenceSeconds(best_raw->receipt, *last_delivery_receipt_) >
          limits_.receipt_ttl_s) {
    candidate.reset_filter = true;
  }

  last_delivery_receipt_ = best_raw->receipt;
  reset_filter_pending_ = false;
  raws_.erase(raws_.begin(), std::next(best_raw));
  states_.pop_front();
  *output = std::move(candidate);
  return FtPairStatus::kReady;
}

void FtSamplePairer::reset() noexcept {
  if (generation_exhausted_) {
    return;
  }
  static_cast<void>(advanceSourceEpoch(true));
}

}  // namespace space_assembly_sensor
#include "space_assembly_sensor/ft_sensor.h"

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <sstream>
#include <utility>
#include <vector>

#include <ros/node_handle.h>

namespace space_assembly_sensor {
namespace {

using XmlValue = XmlRpc::XmlRpcValue;
constexpr double kSo3Tolerance = 1.0e-6;
constexpr int kMaximumCalibrationSampleCount = 100000;
constexpr double kMinimumCalibrationSampleRateHz = 1.0;
constexpr double kMaximumCalibrationSampleRateHz = 1000.0;
constexpr double kMaximumCalibrationSettleTimeSeconds = 60.0;
constexpr double kMinimumCalibrationWaitTimeoutSeconds = 0.1;
constexpr double kMaximumCalibrationWaitTimeoutSeconds = 600.0;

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
        std::any_of(allowed.begin(), allowed.end(), [&](const char *key) {
          return iterator->first == key;
        });
    if (!known) {
      return fail(detail, path + "." + iterator->first + ": unknown key");
    }
  }
  return true;
}

bool requireMember(const XmlValue &value, const std::string &key,
                   const std::string &path, std::string *detail) {
  return value.hasMember(key) ||
         fail(detail, path + "." + key + ": missing required key");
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

bool parseNumber(const XmlValue &value, const std::string &path, double *output,
                 std::string *detail) {
  double candidate = 0.0;
  if (value.getType() == XmlValue::TypeInt) {
    candidate = static_cast<int>(value);
  } else if (value.getType() == XmlValue::TypeDouble) {
    candidate = static_cast<double>(value);
  } else {
    return fail(detail, path + ": expected int or double");
  }
  if (!std::isfinite(candidate)) {
    return fail(detail, path + ": value must be finite");
  }
  *output = candidate;
  return true;
}

bool parseNumberArray(const XmlValue &value, int size, const std::string &path,
                      std::vector<double> *output, std::string *detail) {
  if (value.getType() != XmlValue::TypeArray || value.size() != size) {
    std::ostringstream message;
    message << path << ": expected numeric array length " << size;
    return fail(detail, message.str());
  }
  std::vector<double> candidate(static_cast<std::size_t>(size));
  for (int index = 0; index < size; ++index) {
    std::ostringstream element_path;
    element_path << path << '[' << index << ']';
    if (!parseNumber(value[index], element_path.str(),
                     &candidate[static_cast<std::size_t>(index)], detail)) {
      return false;
    }
  }
  *output = std::move(candidate);
  return true;
}

bool parseBool(const XmlValue &value, const std::string &path, bool *output,
               std::string *detail) {
  if (value.getType() != XmlValue::TypeBoolean) {
    return fail(detail, path + ": expected bool");
  }
  *output = static_cast<bool>(value);
  return true;
}

bool parseExactInteger(const XmlValue &value, const std::string &path,
                       int expected, int *output, std::string *detail) {
  if (value.getType() != XmlValue::TypeInt) {
    return fail(detail, path + ": expected integer");
  }
  const int candidate = static_cast<int>(value);
  if (candidate != expected) {
    std::ostringstream message;
    message << path << ": expected exact integer " << expected;
    return fail(detail, message.str());
  }
  *output = candidate;
  return true;
}

bool parsePositiveInteger(const XmlValue &value, const std::string &path,
                          int maximum, int *output, std::string *detail) {
  if (value.getType() != XmlValue::TypeInt) {
    return fail(detail, path + ": expected integer");
  }
  const int candidate = static_cast<int>(value);
  if (candidate <= 0 || candidate > maximum) {
    std::ostringstream message;
    message << path << ": value must be in [1, " << maximum << ']';
    return fail(detail, message.str());
  }
  *output = candidate;
  return true;
}

bool parseBoundedNumber(const XmlValue &value, const std::string &path,
                        double minimum, bool minimum_inclusive,
                        double maximum, double *output,
                        std::string *detail) {
  double candidate = 0.0;
  if (!parseNumber(value, path, &candidate, detail)) {
    return false;
  }
  const bool above_minimum =
      minimum_inclusive ? candidate >= minimum : candidate > minimum;
  if (!above_minimum || candidate > maximum) {
    std::ostringstream message;
    message << path << ": value must be "
            << (minimum_inclusive ? "in [" : "in (") << minimum << ", "
            << maximum << ']';
    return fail(detail, message.str());
  }
  *output = candidate;
  return true;
}

bool validateRotation(const Eigen::Matrix3d &rotation, const std::string &path,
                      std::string *detail) {
  const double orthogonality_error =
      (rotation.transpose() * rotation - Eigen::Matrix3d::Identity()).norm();
  if (!std::isfinite(orthogonality_error) ||
      !(orthogonality_error < kSo3Tolerance)) {
    return fail(detail, path + ": orthogonality error must be < 1e-6");
  }
  const double determinant_error = std::abs(rotation.determinant() - 1.0);
  if (!std::isfinite(determinant_error) ||
      !(determinant_error < kSo3Tolerance)) {
    return fail(detail, path + ": determinant error must be < 1e-6");
  }
  return true;
}

void copyMount(const FtSensorMountProfile &mount, FtSensorProfile *profile) {
  profile->robot = mount.robot;
  profile->sensor_frame_id = mount.sensor_frame_id;
  profile->sensor_id = mount.sensor_id;
  profile->rotation_tcp_sensor = mount.rotation_tcp_sensor;
  profile->position_tcp_sensor = mount.position_tcp_sensor;
  profile->gravity_base = mount.gravity_base;
}

template <typename Profile, typename Parser>
bool loadProfile(const ros::NodeHandle &robot_nh, Profile *profile,
                 std::string *detail, Parser parser) {
  if (profile == nullptr) {
    return fail(detail, "FT sensor profile output: profile pointer is null");
  }
  const std::string profile_namespace = robot_nh.getNamespace();
  std::string namespace_detail;
  if (!space_assembly_common::validateAbsoluteRobotConfigNamespace(
          profile_namespace, &namespace_detail)) {
    return fail(detail, "fixed robot.yaml namespace '" + profile_namespace +
                            "': " + namespace_detail);
  }
  XmlValue root;
  if (!robot_nh.getParam("", root)) {
    return fail(detail, "fixed robot.yaml namespace '" + profile_namespace +
                            "': namespace root is missing");
  }
  Profile candidate;
  std::string parse_detail;
  if (!parser(root, &candidate, &parse_detail)) {
    return fail(detail, "fixed robot.yaml namespace '" + profile_namespace +
                            "': " + parse_detail);
  }
  *profile = std::move(candidate);
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

bool finiteCalibrationVectors(const FtSensorCalibrationResult &calibration) {
  return calibration.center_of_mass_tcp.allFinite() &&
         calibration.force_bias_tcp.allFinite() &&
         calibration.torque_bias_tcp.allFinite();
}

}  // namespace

bool parseFtCalibrationMaintenanceConfig(
    const XmlRpc::XmlRpcValue &maintenance_config,
    FtCalibrationMaintenanceConfig *config, std::string *detail) {
  if (config == nullptr) {
    return fail(detail, "maintenance calibration output: config pointer is null");
  }
  if (!space_assembly_common::validateMaintenanceConfigEnvelope(
          maintenance_config, detail) ||
      !requireMember(maintenance_config, "ft_calibration", "maintenance",
                     detail)) {
    return false;
  }

  const XmlValue &calibration = maintenance_config["ft_calibration"];
  if (!hasOnlyKeys(calibration,
                   {"sample_count", "sample_rate_hz", "settle_time",
                    "wait_timeout", "calibration_path", "samples_csv"},
                   "maintenance.ft_calibration", detail)) {
    return false;
  }
  for (const char *key : {"sample_count", "sample_rate_hz", "settle_time",
                          "wait_timeout", "calibration_path",
                          "samples_csv"}) {
    if (!requireMember(calibration, key, "maintenance.ft_calibration",
                       detail)) {
      return false;
    }
  }

  FtCalibrationMaintenanceConfig candidate;
  if (!parsePositiveInteger(
          calibration["sample_count"],
          "maintenance.ft_calibration.sample_count",
          kMaximumCalibrationSampleCount, &candidate.sample_count, detail) ||
      !parseBoundedNumber(
          calibration["sample_rate_hz"],
          "maintenance.ft_calibration.sample_rate_hz",
          kMinimumCalibrationSampleRateHz, true,
          kMaximumCalibrationSampleRateHz, &candidate.sample_rate_hz,
          detail) ||
      !parseBoundedNumber(
          calibration["settle_time"],
          "maintenance.ft_calibration.settle_time", 0.0, true,
          kMaximumCalibrationSettleTimeSeconds, &candidate.settle_time_s,
          detail) ||
      !parseBoundedNumber(
          calibration["wait_timeout"],
          "maintenance.ft_calibration.wait_timeout",
          kMinimumCalibrationWaitTimeoutSeconds, true,
          kMaximumCalibrationWaitTimeoutSeconds, &candidate.wait_timeout_s,
          detail) ||
      !parseString(calibration["calibration_path"],
                   "maintenance.ft_calibration.calibration_path",
                   &candidate.calibration_path, detail) ||
      !parseString(calibration["samples_csv"],
                   "maintenance.ft_calibration.samples_csv",
                   &candidate.samples_csv, detail)) {
    return false;
  }

  *config = std::move(candidate);
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

bool loadFtCalibrationMaintenanceConfig(
    const ros::NodeHandle &maintenance_nh,
    FtCalibrationMaintenanceConfig *config, std::string *detail) {
  XmlValue root;
  if (!space_assembly_common::loadFixedMaintenanceConfig(
          maintenance_nh, &root, detail)) {
    return false;
  }
  return parseFtCalibrationMaintenanceConfig(root, config, detail);
}

bool parseFtSensorMountProfile(const XmlRpc::XmlRpcValue &robot_profile,
                               FtSensorMountProfile *profile,
                               std::string *detail) {
  if (profile == nullptr) {
    return fail(detail, "FT sensor mount output: profile pointer is null");
  }

  FtSensorMountProfile candidate;
  std::string envelope_detail;
  if (!space_assembly_common::parseRobotKinematicsProfile(
          robot_profile, &candidate.robot, &envelope_detail)) {
    return fail(detail, envelope_detail);
  }
  if (!robot_profile.hasMember("sensor_extrinsics") ||
      !robot_profile.hasMember("gravity")) {
    return fail(detail,
                "robot_profile: sensor_extrinsics and gravity are required");
  }

  const XmlValue &sensor = robot_profile["sensor_extrinsics"];
  if (!hasOnlyKeys(sensor,
                   {"sensor_frame_id", "sensor_id", "rotation_tcp_sensor",
                    "position_tcp_sensor"},
                   "robot_profile.sensor_extrinsics", detail)) {
    return false;
  }
  for (const char *key :
       {"sensor_frame_id", "rotation_tcp_sensor", "position_tcp_sensor"}) {
    if (!requireMember(sensor, key, "robot_profile.sensor_extrinsics", detail)) {
      return false;
    }
  }
  if (!parseString(sensor["sensor_frame_id"],
                   "robot_profile.sensor_extrinsics.sensor_frame_id",
                   &candidate.sensor_frame_id, detail)) {
    return false;
  }
  if (candidate.sensor_frame_id.front() == '/') {
    return fail(detail,
                "robot_profile.sensor_extrinsics.sensor_frame_id: TF frame "
                "must not start with '/'");
  }
  if (candidate.sensor_frame_id == candidate.robot.base_frame_id ||
      candidate.sensor_frame_id == candidate.robot.ee_frame_id ||
      candidate.sensor_frame_id == candidate.robot.tcp.frame_id) {
    return fail(detail,
                "robot_profile.sensor_extrinsics.sensor_frame_id: sensor "
                "frame must differ from base, EE and TCP frames");
  }
  if (sensor.hasMember("sensor_id") &&
      !parseString(sensor["sensor_id"],
                   "robot_profile.sensor_extrinsics.sensor_id",
                   &candidate.sensor_id, detail)) {
    return false;
  }

  std::vector<double> rotation;
  std::vector<double> position;
  if (!parseNumberArray(sensor["rotation_tcp_sensor"], 9,
                        "robot_profile.sensor_extrinsics.rotation_tcp_sensor",
                        &rotation, detail) ||
      !parseNumberArray(sensor["position_tcp_sensor"], 3,
                        "robot_profile.sensor_extrinsics.position_tcp_sensor",
                        &position, detail)) {
    return false;
  }
  for (Eigen::Index row = 0; row < 3; ++row) {
    for (Eigen::Index column = 0; column < 3; ++column) {
      candidate.rotation_tcp_sensor(row, column) =
          rotation[static_cast<std::size_t>(3 * row + column)];
    }
  }
  if (!validateRotation(candidate.rotation_tcp_sensor,
                        "robot_profile.sensor_extrinsics.rotation_tcp_sensor",
                        detail)) {
    return false;
  }
  candidate.position_tcp_sensor =
      Eigen::Vector3d(position[0], position[1], position[2]);

  const XmlValue &gravity = robot_profile["gravity"];
  if (!hasOnlyKeys(gravity, {"base"}, "robot_profile.gravity", detail) ||
      !requireMember(gravity, "base", "robot_profile.gravity", detail)) {
    return false;
  }
  std::vector<double> gravity_values;
  if (!parseNumberArray(gravity["base"], 3, "robot_profile.gravity.base",
                        &gravity_values, detail)) {
    return false;
  }
  candidate.gravity_base = Eigen::Vector3d(
      gravity_values[0], gravity_values[1], gravity_values[2]);
  const double gravity_norm = candidate.gravity_base.norm();
  if (!std::isfinite(gravity_norm) || !(gravity_norm > 0.0)) {
    return fail(detail,
                "robot_profile.gravity.base: norm must be finite and positive");
  }

  *profile = std::move(candidate);
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

bool loadFtSensorMountProfile(const ros::NodeHandle &robot_nh,
                              FtSensorMountProfile *profile,
                              std::string *detail) {
  return loadProfile(robot_nh, profile, detail, parseFtSensorMountProfile);
}

FtSensorCalibrationDatasetIdentity makeFtSensorCalibrationDatasetIdentity(
    const FtSensorMountProfile &profile) {
  FtSensorCalibrationDatasetIdentity identity;
  identity.sensor_id = profile.sensor_id;
  identity.robot_profile_name = profile.robot.profile_name;
  identity.sensor_frame_id = profile.sensor_frame_id;
  identity.tcp_frame_id = profile.robot.tcp.frame_id;
  identity.rotation_tcp_sensor = profile.rotation_tcp_sensor;
  identity.position_tcp_sensor = profile.position_tcp_sensor;
  identity.gravity_base = profile.gravity_base;
  identity.transform_ee_tcp = profile.robot.tcp.transform_ee_tcp;
  return identity;
}

bool parseFtSensorProfile(const XmlRpc::XmlRpcValue &robot_profile,
                          FtSensorProfile *profile, std::string *detail) {
  if (profile == nullptr) {
    return fail(detail, "FT sensor profile output: profile pointer is null");
  }
  FtSensorMountProfile mount;
  std::string mount_detail;
  if (!parseFtSensorMountProfile(robot_profile, &mount, &mount_detail)) {
    return fail(detail, mount_detail);
  }
  if (!robot_profile.hasMember("ft_compensation_calibration")) {
    return fail(detail,
                "robot_profile.ft_compensation_calibration: missing required "
                "key");
  }
  const XmlValue &calibration = robot_profile["ft_compensation_calibration"];
  if (!hasOnlyKeys(
          calibration,
          {"approved", "valid", "source", "mass", "center_of_mass_tcp",
           "force_bias_tcp", "torque_bias_tcp", "sensor_id",
           "calibration_version", "force_rmse", "torque_rmse",
           "condition_number", "sample_count"},
          "robot_profile.ft_compensation_calibration", detail)) {
    return false;
  }
  for (const char *key : {"approved", "valid", "mass", "center_of_mass_tcp",
                          "force_bias_tcp", "torque_bias_tcp"}) {
    if (!requireMember(calibration, key,
                       "robot_profile.ft_compensation_calibration", detail)) {
      return false;
    }
  }

  FtSensorProfile candidate;
  copyMount(mount, &candidate);
  if (!parseBool(calibration["approved"],
                 "robot_profile.ft_compensation_calibration.approved",
                 &candidate.calibration.approved, detail) ||
      !parseBool(calibration["valid"],
                 "robot_profile.ft_compensation_calibration.valid",
                 &candidate.calibration.valid, detail) ||
      !parseNumber(calibration["mass"],
                   "robot_profile.ft_compensation_calibration.mass",
                   &candidate.calibration.mass, detail)) {
    return false;
  }

  std::vector<double> center;
  std::vector<double> force_bias;
  std::vector<double> torque_bias;
  if (!parseNumberArray(
          calibration["center_of_mass_tcp"], 3,
          "robot_profile.ft_compensation_calibration.center_of_mass_tcp",
          &center, detail) ||
      !parseNumberArray(
          calibration["force_bias_tcp"], 3,
          "robot_profile.ft_compensation_calibration.force_bias_tcp",
          &force_bias, detail) ||
      !parseNumberArray(
          calibration["torque_bias_tcp"], 3,
          "robot_profile.ft_compensation_calibration.torque_bias_tcp",
          &torque_bias, detail)) {
    return false;
  }
  candidate.calibration.center_of_mass_tcp =
      Eigen::Vector3d(center[0], center[1], center[2]);
  candidate.calibration.force_bias_tcp =
      Eigen::Vector3d(force_bias[0], force_bias[1], force_bias[2]);
  candidate.calibration.torque_bias_tcp =
      Eigen::Vector3d(torque_bias[0], torque_bias[1], torque_bias[2]);

  constexpr const char *metadata[] = {
      "sensor_id",       "calibration_version", "force_rmse",
      "torque_rmse",     "condition_number",    "sample_count",
  };
  int metadata_count = 0;
  for (const char *key : metadata) {
    metadata_count += calibration.hasMember(key) ? 1 : 0;
  }
  const bool complete_metadata = metadata_count == 6;
  if (metadata_count != 0 && !complete_metadata) {
    return fail(detail,
                "robot_profile.ft_compensation_calibration: verification "
                "metadata must be all present or all absent");
  }
  if ((candidate.calibration.approved || candidate.calibration.valid) &&
      !complete_metadata) {
    return fail(detail,
                "robot_profile.ft_compensation_calibration: approved or valid "
                "calibration requires complete verification metadata");
  }
  if (complete_metadata) {
    if (!parseString(calibration["sensor_id"],
                     "robot_profile.ft_compensation_calibration.sensor_id",
                     &candidate.calibration.sensor_id, detail) ||
        !parseExactInteger(
            calibration["calibration_version"],
            "robot_profile.ft_compensation_calibration.calibration_version", 1,
            &candidate.calibration.calibration_version, detail) ||
        !parseNumber(calibration["force_rmse"],
                     "robot_profile.ft_compensation_calibration.force_rmse",
                     &candidate.calibration.force_rmse, detail) ||
        !parseNumber(calibration["torque_rmse"],
                     "robot_profile.ft_compensation_calibration.torque_rmse",
                     &candidate.calibration.torque_rmse, detail) ||
        !parseNumber(
            calibration["condition_number"],
            "robot_profile.ft_compensation_calibration.condition_number",
            &candidate.calibration.condition_number, detail)) {
      return false;
    }
    if (calibration["sample_count"].getType() != XmlValue::TypeInt) {
      return fail(detail,
                  "robot_profile.ft_compensation_calibration.sample_count: "
                  "expected integer");
    }
    const int count = static_cast<int>(calibration["sample_count"]);
    if (count <= 0) {
      return fail(detail,
                  "robot_profile.ft_compensation_calibration.sample_count: "
                  "value must be positive");
    }
    candidate.calibration.sample_count = static_cast<std::size_t>(count);
    if (candidate.calibration.force_rmse < 0.0 ||
        candidate.calibration.torque_rmse < 0.0 ||
        candidate.calibration.condition_number < 0.0) {
      return fail(detail,
                  "robot_profile.ft_compensation_calibration: RMSE must be "
                  "nonnegative and condition_number must be nonnegative");
    }
  }
  if (calibration.hasMember("source") &&
      !parseString(calibration["source"],
                   "robot_profile.ft_compensation_calibration.source",
                   &candidate.calibration.source, detail)) {
    return false;
  }

  *profile = std::move(candidate);
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

bool loadFtSensorProfile(const ros::NodeHandle &robot_nh,
                         FtSensorProfile *profile, std::string *detail) {
  return loadProfile(robot_nh, profile, detail, parseFtSensorProfile);
}

FtSensorCompensationLimits defaultFtSensorCompensationLimits() {
  return FtSensorCompensationLimits{};
}

bool validateFtSensorCompensationReadiness(
    const FtSensorProfile &profile, const FtSensorCompensationLimits &limits,
    std::string *detail) {
  const FtSensorCompensationLimits hard = defaultFtSensorCompensationLimits();
  if (limits.min_sample_count < hard.min_sample_count ||
      !std::isfinite(limits.max_condition_number) ||
      !std::isfinite(limits.max_force_rmse) ||
      !std::isfinite(limits.max_torque_rmse) ||
      limits.max_condition_number <= 0.0 || limits.max_force_rmse < 0.0 ||
      limits.max_torque_rmse < 0.0 ||
      limits.max_condition_number > hard.max_condition_number ||
      limits.max_force_rmse > hard.max_force_rmse ||
      limits.max_torque_rmse > hard.max_torque_rmse) {
    return fail(detail,
                "FT compensation limits may only tighten immutable hard "
                "quality bounds");
  }

  const FtSensorCalibrationResult &calibration = profile.calibration;
  const double gravity_norm = profile.gravity_base.norm();
  if (profile.sensor_frame_id.empty() ||
      !validateRotation(profile.rotation_tcp_sensor,
                        "FT compensation rotation_tcp_sensor", detail) ||
      !profile.position_tcp_sensor.allFinite() ||
      !profile.gravity_base.allFinite() || !std::isfinite(gravity_norm) ||
      !(gravity_norm > 0.0)) {
    return fail(detail, "FT compensation mount contains invalid values");
  }
  if (!calibration.approved || !calibration.valid) {
    return fail(detail,
                "FT compensation calibration must be approved and valid");
  }
  if (profile.sensor_id.empty() || calibration.sensor_id.empty() ||
      profile.sensor_id != calibration.sensor_id) {
    return fail(detail,
                "FT compensation sensor_id must be nonempty and exactly match "
                "the mounted physical sensor");
  }
  if (calibration.calibration_version != 1) {
    return fail(detail,
                "FT compensation calibration_version must be exact integer 1");
  }
  if (!std::isfinite(calibration.mass) || !(calibration.mass > 0.0) ||
      !finiteCalibrationVectors(calibration) ||
      !std::isfinite(calibration.force_rmse) ||
      !std::isfinite(calibration.torque_rmse) ||
      !std::isfinite(calibration.condition_number) ||
      calibration.force_rmse < 0.0 || calibration.torque_rmse < 0.0 ||
      calibration.condition_number < 1.0) {
    return fail(detail,
                "FT compensation calibration contains invalid numeric values");
  }
  const double gravity_force_magnitude = calibration.mass * gravity_norm;
  const double center_of_mass_norm = calibration.center_of_mass_tcp.norm();
  const double gravity_torque_magnitude =
      center_of_mass_norm * gravity_force_magnitude;
  if (!std::isfinite(gravity_force_magnitude) ||
      !std::isfinite(center_of_mass_norm) ||
      !std::isfinite(gravity_torque_magnitude)) {
    return fail(detail,
                "FT compensation gravity force or torque magnitude is "
                "nonfinite");
  }
  if (calibration.sample_count <
          static_cast<std::size_t>(limits.min_sample_count) ||
      calibration.condition_number > limits.max_condition_number ||
      calibration.force_rmse > limits.max_force_rmse ||
      calibration.torque_rmse > limits.max_torque_rmse) {
    return fail(detail,
                "FT compensation calibration exceeds approved quality bounds");
  }
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

}  // namespace space_assembly_sensor
#include "space_assembly_sensor/ft_sensor.h"

#include <algorithm>
#include <cmath>

namespace space_assembly_sensor {
namespace {

constexpr double kTwoPi = 6.283185307179586476925286766559005768;

bool wrenchFinite(const FtSensorWrenchTcp &wrench) noexcept {
  return wrench.force.allFinite() && wrench.torque.allFinite();
}

double scaledPositiveProduct(const double first, const double second,
                             const double third) noexcept {
  int first_exponent = 0;
  int second_exponent = 0;
  int third_exponent = 0;
  const double first_fraction = std::frexp(first, &first_exponent);
  const double second_fraction = std::frexp(second, &second_exponent);
  const double third_fraction = std::frexp(third, &third_exponent);
  const double fraction_product =
      first_fraction * second_fraction * third_fraction;
  return std::ldexp(
      fraction_product,
      first_exponent + second_exponent + third_exponent);
}

} // namespace

FtSessionTare::FtSessionTare(const std::size_t sample_count) noexcept
    : sample_count_(sample_count) {}

bool FtSessionTare::valid() const noexcept { return sample_count_ > 0U; }

bool FtSessionTare::collecting() const noexcept { return collecting_; }

bool FtSessionTare::ready() const noexcept { return ready_; }

std::size_t FtSessionTare::collectedSampleCount() const noexcept {
  return collected_sample_count_;
}

std::size_t FtSessionTare::requiredSampleCount() const noexcept {
  return sample_count_;
}

void FtSessionTare::start() noexcept {
  if (!valid()) {
    return;
  }
  collected_sample_count_ = 0U;
  collecting_ = true;
  ready_ = false;
  sum_ = FtSensorWrenchTcp{};
}

bool FtSessionTare::observe(const FtSensorWrenchTcp &wrench) noexcept {
  if (!collecting_ || !wrenchFinite(wrench)) {
    return false;
  }
  sum_.force += wrench.force;
  sum_.torque += wrench.torque;
  ++collected_sample_count_;
  if (collected_sample_count_ < sample_count_) {
    return false;
  }

  const double inverse_count = 1.0 / static_cast<double>(sample_count_);
  bias_.force = inverse_count * sum_.force;
  bias_.torque = inverse_count * sum_.torque;
  collecting_ = false;
  ready_ = true;
  return true;
}

FtSensorWrenchTcp
FtSessionTare::correct(const FtSensorWrenchTcp &wrench) const noexcept {
  if (!ready_) {
    return wrench;
  }
  FtSensorWrenchTcp corrected;
  corrected.force = wrench.force - bias_.force;
  corrected.torque = wrench.torque - bias_.torque;
  return corrected;
}

const FtSensorWrenchTcp &FtSessionTare::bias() const noexcept { return bias_; }

FtWrenchFilter::FtWrenchFilter(const double cutoff_hz) noexcept
    : cutoff_hz_(cutoff_hz),
      valid_(std::isfinite(cutoff_hz_) && cutoff_hz_ > 0.0) {}

bool FtWrenchFilter::valid() const noexcept { return valid_; }

bool FtWrenchFilter::seed(const FtSensorWrenchTcp &input,
                          FtSensorWrenchTcp *output) noexcept {
  if (!valid_ || output == nullptr || !wrenchFinite(input)) {
    return false;
  }

  const FtSensorWrenchTcp candidate = input;
  filtered_wrench_ = candidate;
  seeded_ = true;
  *output = candidate;
  return true;
}

bool FtWrenchFilter::update(const FtSensorWrenchTcp &input,
                            const double source_dt_s,
                            FtSensorWrenchTcp *output) noexcept {
  if (!valid_ || !seeded_ || output == nullptr || !wrenchFinite(input) ||
      !std::isfinite(source_dt_s) || source_dt_s <= 0.0) {
    return false;
  }

  const double exponent =
      scaledPositiveProduct(kTwoPi, cutoff_hz_, source_dt_s);
  const double alpha =
      std::clamp(-std::expm1(-exponent), 0.0, 1.0);
  FtSensorWrenchTcp candidate;
  candidate.force =
      alpha * input.force + (1.0 - alpha) * filtered_wrench_.force;
  candidate.torque =
      alpha * input.torque + (1.0 - alpha) * filtered_wrench_.torque;
  if (!std::isfinite(alpha) || !wrenchFinite(candidate)) {
    return false;
  }

  filtered_wrench_ = candidate;
  *output = candidate;
  return true;
}

void FtWrenchFilter::reset() noexcept {
  filtered_wrench_ = FtSensorWrenchTcp{};
  seeded_ = false;
}

} // namespace space_assembly_sensor
