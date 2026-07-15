#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <Eigen/Geometry>
#include <xmlrpcpp/XmlRpcValue.h>
#include <franka/exception.h>
#include <franka/robot.h>
#include <ros/ros.h>
#include <space_assembly_common/ros_utils.h>
#include <space_assembly_common/geometry.h>
#include <space_assembly_msgs/FtWrenchStamped.h>
#include <space_assembly_sensor/ft_calibration.h>
#include <space_assembly_sensor/ft_sensor.h>

#include "space_assembly_runtime/policies.h"
#include "space_assembly_runtime/recording.h"

namespace {

constexpr std::size_t kJointCount = 7;
constexpr const char *kRobotConfigRoot = "/space_assembly/config/robot";
constexpr const char *kMaintenanceConfigRoot =
    "/space_assembly/config/maintenance";
constexpr const char *kInterfaceRoot = "/space_assembly";

namespace tcp_frame = space_assembly_common::tcp_frame;
namespace transformations = space_assembly_common::transformations;
namespace recording = space_assembly_runtime::recording;
namespace calibration = space_assembly_runtime::calibration;

using JointTarget = calibration::JointPoseTarget;
using space_assembly_sensor::FtSensorCalibrationConfig;
using space_assembly_sensor::FtSensorCalibrationResult;
using space_assembly_sensor::FtSensorMountProfile;
using space_assembly_sensor::FtSensorStaticSample;

Eigen::Matrix4d
transformFromLibfrankaArray(const std::array<double, 16> &values) {
  return Eigen::Map<const Eigen::Matrix<double, 4, 4, Eigen::ColMajor>>(
      values.data());
}

bool xmlRpcNumberToDouble(const XmlRpc::XmlRpcValue &value, double *output) {
  if (value.getType() == XmlRpc::XmlRpcValue::TypeInt) {
    *output = static_cast<int>(value);
    return true;
  }
  if (value.getType() == XmlRpc::XmlRpcValue::TypeDouble) {
    *output = static_cast<double>(value);
    return true;
  }
  return false;
}

bool fail(std::string *detail, const std::string &message) {
  if (detail != nullptr) {
    *detail = message;
  }
  return false;
}

bool readJointCalibrationConfig(const XmlRpc::XmlRpcValue &maintenance,
                                double *speed_factor,
                                std::vector<JointTarget> *targets,
                                std::string *detail) {
  if (speed_factor == nullptr || targets == nullptr) {
    return fail(detail, "joint-pose calibration output pointer is null");
  }
  if (maintenance.getType() != XmlRpc::XmlRpcValue::TypeStruct ||
      !maintenance.hasMember("ft_joint_calibration")) {
    return fail(detail, "maintenance.ft_joint_calibration: required config is missing");
  }
  const XmlRpc::XmlRpcValue &joint_config =
      maintenance["ft_joint_calibration"];
  if (joint_config.getType() != XmlRpc::XmlRpcValue::TypeStruct) {
    return fail(detail,
                "maintenance.ft_joint_calibration: expected struct");
  }
  for (auto iterator = joint_config.begin(); iterator != joint_config.end();
       ++iterator) {
    if (iterator->first != "speed_factor" &&
        iterator->first != "joint_targets") {
      return fail(detail, "maintenance.ft_joint_calibration." +
                              iterator->first + ": unknown key");
    }
  }
  if (!joint_config.hasMember("speed_factor") ||
      !joint_config.hasMember("joint_targets")) {
    return fail(detail,
                "maintenance.ft_joint_calibration: speed_factor and "
                    "joint_targets are both required");
  }

  double candidate_speed_factor = 0.0;
  if (!xmlRpcNumberToDouble(joint_config["speed_factor"],
                            &candidate_speed_factor) ||
      !std::isfinite(candidate_speed_factor)) {
    return fail(detail,
                "maintenance.ft_joint_calibration.speed_factor: "
                            "expected finite number");
  }

  const XmlRpc::XmlRpcValue &values = joint_config["joint_targets"];
  if (values.getType() != XmlRpc::XmlRpcValue::TypeArray) {
    return fail(detail,
                "maintenance.ft_joint_calibration.joint_targets: expected array");
  }
  std::vector<JointTarget> candidate_targets;
  candidate_targets.reserve(static_cast<std::size_t>(values.size()));
  for (int target_index = 0; target_index < values.size(); ++target_index) {
    const XmlRpc::XmlRpcValue &row = values[target_index];
    if (row.getType() != XmlRpc::XmlRpcValue::TypeArray ||
        row.size() != static_cast<int>(kJointCount)) {
      return fail(detail,
                  "maintenance.ft_joint_calibration.joint_targets[" +
                      std::to_string(target_index) + "]: expected 7 numbers");
    }

    JointTarget target{};
    for (int joint_index = 0; joint_index < row.size(); ++joint_index) {
      if (!xmlRpcNumberToDouble(
              row[joint_index],
              &target[static_cast<std::size_t>(joint_index)]) ||
          !std::isfinite(target[static_cast<std::size_t>(joint_index)])) {
        return fail(detail,
                    "maintenance.ft_joint_calibration.joint_targets[" +
                        std::to_string(target_index) + "][" +
                        std::to_string(joint_index) + "]: expected finite number");
      }
    }
    candidate_targets.push_back(target);
  }

  if (candidate_targets.empty()) {
    return fail(detail,
                "maintenance.ft_joint_calibration.joint_targets: "
                            "must not be empty");
  }
  *speed_factor = candidate_speed_factor;
  *targets = std::move(candidate_targets);
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

bool readMaintenanceConfig(
    const ros::NodeHandle &maintenance_nh,
    space_assembly_sensor::FtCalibrationMaintenanceConfig *shared_config,
    double *speed_factor, std::vector<JointTarget> *targets,
    std::string *detail) {
  XmlRpc::XmlRpcValue maintenance;
  if (!space_assembly_common::loadFixedMaintenanceConfig(
          maintenance_nh, &maintenance, detail)) {
    return false;
  }
  space_assembly_sensor::FtCalibrationMaintenanceConfig candidate_shared;
  if (!space_assembly_sensor::parseFtCalibrationMaintenanceConfig(
          maintenance, &candidate_shared, detail)) {
    return false;
  }
  double candidate_speed_factor = 0.0;
  std::vector<JointTarget> candidate_targets;
  if (!readJointCalibrationConfig(maintenance, &candidate_speed_factor,
                                  &candidate_targets, detail)) {
    return false;
  }
  *shared_config = std::move(candidate_shared);
  *speed_factor = candidate_speed_factor;
  *targets = std::move(candidate_targets);
  return true;
}

class RawWrenchCollector {
public:
  explicit RawWrenchCollector(std::string canonical_sensor_frame_id)
      : canonical_sensor_frame_id_(std::move(canonical_sensor_frame_id)) {}

  void callback(const space_assembly_msgs::FtWrenchStampedConstPtr &message) {
    if (!message) {
      return;
    }
    if (!calibration::rawWrenchFrameMatches(canonical_sensor_frame_id_,
                                            message->header.frame_id)) {
      ROS_WARN_THROTTLE(
          1.0,
          "ft_sensor_joint_pose_calibrator: raw wrench frame "
                     "does not match fixed sensor frame; rejected");
      return;
    }
    const auto receipt_steady_time = std::chrono::steady_clock::now();
    const double receipt_steady_seconds =
        steadySeconds(receipt_steady_time);
    if (!recording::isFreshSourceSample(
            message->header.stamp, receipt_steady_seconds, ros::Time::now(),
            receipt_steady_seconds)) {
      ROS_WARN_THROTTLE(
          1.0, "ft_sensor_joint_pose_calibrator: stale raw "
                                   "wrench or invalid timestamp; rejected");
      return;
    }
    const auto raw_wrench =
        transformations::vectorFromWrench(message->wrench);
    if (!raw_wrench.allFinite()) {
      ROS_WARN_THROTTLE(
          1.0, "ft_sensor_joint_pose_calibrator: raw wrench "
                              "contains non-finite values; rejected");
      return;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    const std::uint64_t previous_source_epoch = source_order_.epoch();
    const calibration::SourceSampleOrderStatus order_status =
        source_order_.update(message->source_frame_number,
                             stampNanoseconds(message->header.stamp),
                             steadyNanoseconds(receipt_steady_time));
    if (!calibration::sourceSampleAccepted(order_status)) {
      ROS_WARN_THROTTLE(
          1.0,
          "ft_sensor_joint_pose_calibrator: duplicate, "
                     "conflicting, or out-of-order raw wrench; rejected");
      return;
    }
    if (source_order_.epoch() != previous_source_epoch) {
      ROS_WARN_THROTTLE(
          1.0,
          "ft_sensor_joint_pose_calibrator: raw wrench source "
                     "epoch changed; discarding partial pose samples");
    }
    latest_wrench_ = *message;
    latest_receipt_steady_seconds_ = receipt_steady_seconds;
    latest_source_epoch_ = source_order_.epoch();
    ++sequence_;
  }

  bool waitForFreshSample(double wait_timeout) const {
    const auto deadline =
        std::chrono::steady_clock::now() +
        std::chrono::duration<double>(wait_timeout);
    ros::WallRate rate(100.0);
    while (ros::ok() && std::chrono::steady_clock::now() < deadline) {
      const ros::Time ros_now = ros::Time::now();
      const double steady_now_seconds = steadyNowSeconds();
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (sequence_ != 0U && recording::isFreshSourceSample(
                                  latest_wrench_.header.stamp,
                                  latest_receipt_steady_seconds_, ros_now,
                                  steady_now_seconds)) {
          return true;
        }
      }
      rate.sleep();
    }
    return false;
  }

  bool collectStaticWindow(
      int sample_count, double sample_rate, double wait_timeout,
      FtSensorStaticSample *sample,
      space_assembly_sensor::FtSensorStaticWindowQuality *quality,
      std::string *detail) {
    ros::WallRate rate(sample_rate);
    const auto deadline =
        std::chrono::steady_clock::now() +
        std::chrono::duration<double>(wait_timeout);
    const CollectorCursor initial_cursor = currentCursor();
    std::uint64_t last_sequence = initial_cursor.sequence;
    std::uint64_t collection_epoch = initial_cursor.source_epoch;
    int collected = 0;
    std::vector<space_assembly_sensor::FtSensorStaticWindowObservation>
        observations;
    observations.reserve(static_cast<std::size_t>(
        std::max(0, sample_count)));

    while (ros::ok() && collected < sample_count &&
           std::chrono::steady_clock::now() < deadline) {
      space_assembly_msgs::FtWrenchStamped wrench_snapshot;
      bool has_new_wrench = false;
      const ros::Time ros_now = ros::Time::now();
      const double steady_now_seconds = steadyNowSeconds();
      {
        std::lock_guard<std::mutex> lock(mutex_);
        has_new_wrench = sequence_ != last_sequence;
        if (has_new_wrench) {
          last_sequence = sequence_;
          if (latest_source_epoch_ != collection_epoch) {
            collection_epoch = latest_source_epoch_;
            collected = 0;
            observations.clear();
          }
          has_new_wrench = recording::isFreshSourceSample(
              latest_wrench_.header.stamp,
              latest_receipt_steady_seconds_, ros_now,
              steady_now_seconds);
          if (has_new_wrench) {
            wrench_snapshot = latest_wrench_;
          }
        }
      }

      if (has_new_wrench) {
        const auto raw_wrench =
            transformations::vectorFromWrench(wrench_snapshot.wrench);
        space_assembly_sensor::FtSensorStaticWindowObservation observation;
        observation.force_sensor = raw_wrench.head<3>();
        observation.torque_sensor = raw_wrench.tail<3>();
        // 直连 FCI 的位姿稳定性由 1 kHz 控制回调独立检查；这里先检查 wrench。
        observation.transform_base_tcp.setIdentity();
        observations.push_back(std::move(observation));
        ++collected;
      }
      rate.sleep();
    }

    return space_assembly_sensor::summarizeFtSensorStaticWindow(
        observations, static_cast<std::size_t>(sample_count), sample, quality,
        detail);
  }

private:
  using SteadyClock = std::chrono::steady_clock;

  static double steadySeconds(SteadyClock::time_point time) {
    return std::chrono::duration<double>(time.time_since_epoch()).count();
  }

  static std::int64_t steadyNanoseconds(SteadyClock::time_point time) {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               time.time_since_epoch())
        .count();
  }

  static double steadyNowSeconds() {
    return steadySeconds(SteadyClock::now());
  }

  static std::uint64_t stampNanoseconds(const ros::Time &stamp) {
    return static_cast<std::uint64_t>(stamp.sec) * 1000000000ULL +
           static_cast<std::uint64_t>(stamp.nsec);
  }

  struct CollectorCursor {
    std::uint64_t sequence = 0U;
    std::uint64_t source_epoch = 0U;
  };

  CollectorCursor currentCursor() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return CollectorCursor{sequence_, source_order_.epoch()};
  }

  mutable std::mutex mutex_;
  const std::string canonical_sensor_frame_id_;
  space_assembly_msgs::FtWrenchStamped latest_wrench_;
  double latest_receipt_steady_seconds_ = recording::kNaN;
  calibration::SourceSampleOrderPolicy source_order_;
  std::uint64_t latest_source_epoch_ = source_order_.epoch();
  std::uint64_t sequence_ = 0;
};

bool moveToTargetAndCollect(franka::Robot &robot, const JointTarget &target,
                            std::size_t target_index, double speed_factor,
                            double settle_time, int sample_count,
                            double sample_rate, double wait_timeout,
                            RawWrenchCollector *collector,
                            const tcp_frame::TcpFrameConfig &tcp_config,
                            FtSensorStaticSample *sample) {
  std::atomic_bool reached{false};
  std::atomic_bool finish{false};
  std::atomic_bool control_done{false};
  std::atomic<double> planned_motion_duration_seconds{
      std::numeric_limits<double>::quiet_NaN()};
  std::exception_ptr control_exception;
  std::array<double, 16> latest_o_t_ee{};
  std::array<double, 16> hold_start_o_t_ee{};
  bool hold_pose_initialized = false;
  double max_hold_translation_span_m = 0.0;
  double max_hold_orientation_span_rad = 0.0;
  double max_hold_joint_velocity_rad_s = 0.0;

  std::thread control_thread([&]() {
    try {
      bool initialized = false;
      double elapsed_time = 0.0;
      calibration::JointMotionPlan motion_plan;

      robot.control([&](const franka::RobotState &robot_state,
                        franka::Duration period) -> franka::JointPositions {
        if (!calibration::pandaJointStateIsSafe(robot_state.q_d)) {
          throw std::runtime_error(
              "ft_sensor_joint_pose_calibrator: invalid Franka q_d");
        }
        latest_o_t_ee = robot_state.O_T_EE;

        if (!initialized) {
          const calibration::JointMotionStatus plan_status =
              calibration::makeJointMotionPlan(robot_state.q_d, target,
                                               speed_factor, &motion_plan);
          if (plan_status != calibration::JointMotionStatus::kValid) {
            throw std::runtime_error(
                std::string("ft_sensor_joint_pose_calibrator: "
                                        "motion planning "
                                        "failed: ") +
                calibration::jointMotionStatusName(plan_status));
          }
          planned_motion_duration_seconds.store(motion_plan.motion_duration_s,
                                                std::memory_order_release);
          initialized = true;
          ROS_INFO_STREAM("ft_sensor_joint_pose_calibrator: target "
                          << target_index + 1
                          << ", max joint delta = "
                          << motion_plan.max_delta_rad
                          << " rad, duration = "
                          << motion_plan.motion_duration_s << " s");
        }

        const double control_period_s = period.toSec();
        calibration::JointMotionStep motion_step;
        const calibration::JointMotionStatus step_status =
            calibration::advanceJointMotion(
                motion_plan, elapsed_time, control_period_s, &motion_step);
        if (step_status != calibration::JointMotionStatus::kValid) {
          throw std::runtime_error(
              std::string("ft_sensor_joint_pose_calibrator: motion period "
                            "check failed: ") +
              calibration::jointMotionStatusName(step_status));
        }
        elapsed_time = motion_step.elapsed_time_s;

        if (finish.load(std::memory_order_acquire)) {
          return franka::MotionFinished(
              franka::JointPositions(motion_step.command));
        }
        if (motion_step.phase >= 1.0) {
          if (!hold_pose_initialized) {
            hold_start_o_t_ee = robot_state.O_T_EE;
            hold_pose_initialized = true;
          }
          const Eigen::Matrix4d start_pose =
              transformFromLibfrankaArray(hold_start_o_t_ee);
          const Eigen::Matrix4d current_pose =
              transformFromLibfrankaArray(robot_state.O_T_EE);
          max_hold_translation_span_m = std::max(
              max_hold_translation_span_m,
              (current_pose.block<3, 1>(0, 3) -
               start_pose.block<3, 1>(0, 3))
                  .norm());
          max_hold_orientation_span_rad = std::max(
              max_hold_orientation_span_rad,
              space_assembly_common::lie_group::logRotation(
                  start_pose.block<3, 3>(0, 0).transpose() *
                  current_pose.block<3, 3>(0, 0))
                  .norm());
          for (double velocity : robot_state.dq) {
            max_hold_joint_velocity_rad_s = std::max(
                max_hold_joint_velocity_rad_s, std::abs(velocity));
          }
          reached.store(true, std::memory_order_release);
          return franka::JointPositions(target);
        }
        return franka::JointPositions(motion_step.command);
      });
    } catch (...) {
      control_exception = std::current_exception();
    }
    control_done.store(true, std::memory_order_release);
  });
  calibration::ControlThreadGuard control_thread_guard(finish,
                                                        control_thread);

  ros::WallRate wait_rate(100.0);
  auto reach_deadline =
      std::chrono::steady_clock::now() +
      std::chrono::duration<double>(wait_timeout);
  bool planned_deadline_set = false;
  bool reach_timed_out = false;
  while (ros::ok() && !reached.load(std::memory_order_acquire) &&
         !control_done.load(std::memory_order_acquire)) {
    const auto steady_now = std::chrono::steady_clock::now();
    const double planned_duration =
        planned_motion_duration_seconds.load(std::memory_order_acquire);
    if (!planned_deadline_set && std::isfinite(planned_duration)) {
      reach_deadline =
          steady_now +
          std::chrono::duration<double>(planned_duration + wait_timeout);
      planned_deadline_set = true;
    }
    if (steady_now >= reach_deadline) {
      reach_timed_out = true;
      break;
    }
    wait_rate.sleep();
  }

  bool success = false;
  FtSensorStaticSample collected_sample;
  space_assembly_sensor::FtSensorStaticWindowQuality window_quality;
  std::string window_detail;
  if (reached.load(std::memory_order_acquire)) {
    ROS_INFO_STREAM("ft_sensor_joint_pose_calibrator: reached target "
                    << target_index + 1 << ", waiting for stationary state for "
                    << settle_time << " s");
    ros::WallDuration(settle_time).sleep();

    success = collector->collectStaticWindow(
        sample_count, sample_rate, wait_timeout, &collected_sample,
        &window_quality, &window_detail);
    if (!success) {
      ROS_FATAL_STREAM("ft_sensor_joint_pose_calibrator: target "
                       << target_index + 1
                       << " stationary wrench window rejected: " << window_detail);
    }
  } else if (reach_timed_out) {
    ROS_FATAL_STREAM("ft_sensor_joint_pose_calibrator: target "
                     << target_index + 1
                     << " motion exceeded steady-clock deadline");
  } else {
    ROS_FATAL_STREAM("ft_sensor_joint_pose_calibrator: control ended before target "
                     << target_index + 1
                     << " was reached");
  }

  control_thread_guard.finishAndJoin();
  if (control_exception) {
    std::rethrow_exception(control_exception);
  }
  if (success &&
      (!hold_pose_initialized ||
       max_hold_translation_span_m >
           space_assembly_sensor::kFtStaticMaxTranslationSpanM ||
       max_hold_orientation_span_rad >
           space_assembly_sensor::kFtStaticMaxOrientationSpanRad ||
       max_hold_joint_velocity_rad_s >
           space_assembly_sensor::kFtStaticMaxJointVelocityRadPerS)) {
    ROS_FATAL_STREAM(
        "ft_sensor_joint_pose_calibrator: target " << target_index + 1
        << " did not remain stationary: translation_span = "
        << max_hold_translation_span_m << " m, orientation_span = "
        << max_hold_orientation_span_rad << " rad, max_dq = "
        << max_hold_joint_velocity_rad_s << " rad/s");
    success = false;
  }
  if (success) {
    sample->force_sensor = collected_sample.force_sensor;
    sample->torque_sensor = collected_sample.torque_sensor;
    const Eigen::Matrix4d transform_base_ee =
        transformFromLibfrankaArray(latest_o_t_ee);
    sample->rotation_base_tcp =
        tcp_frame::transformBaseTcp(transform_base_ee,
                                    tcp_config.transform_ee_tcp)
            .block<3, 3>(0, 0);
    ROS_INFO_STREAM("ft_sensor_joint_pose_calibrator: target "
                    << target_index + 1
                    << " sample force_S = "
                    << collected_sample.force_sensor.transpose()
                    << ", torque_S = "
                    << collected_sample.torque_sensor.transpose()
                    << ", force_std = " << window_quality.force_stddev_max
                    << ", torque_std = " << window_quality.torque_stddev_max);
  }
  return success;
}

} // namespace

int main(int argc, char **argv) {
  ros::init(argc, argv, "ft_sensor_joint_pose_calibrator");
  ros::NodeHandle private_nh("~");

  std::string robot_ip;
  std::string output_frame_id;
  double speed_factor = 0.0;
  std::vector<JointTarget> joint_targets;

  if (!private_nh.getParam("robot_ip", robot_ip) || robot_ip.empty()) {
    ROS_FATAL("ft_sensor_joint_pose_calibrator: missing required launch "
                  "parameter `robot_ip`");
    return 1;
  }
  space_assembly_common::InterfaceNames interface_names;
  std::string detail;
  if (!space_assembly_common::makeInterfaceNames(
          kInterfaceRoot, &interface_names, &detail)) {
    ROS_FATAL_STREAM(
        "ft_sensor_joint_pose_calibrator: invalid `interface_namespace`: "
        << detail);
    return 1;
  }
  ros::NodeHandle public_node_handle(kInterfaceRoot);
  ros::NodeHandle robot_profile_nh(kRobotConfigRoot);
  FtSensorMountProfile mount_profile;
  if (!space_assembly_sensor::loadFtSensorMountProfile(
          robot_profile_nh, &mount_profile, &detail)) {
    ROS_FATAL_STREAM(
        "ft_sensor_joint_pose_calibrator: failed to read fixed robot.yaml: "
        << detail);
    return 1;
  }
  tcp_frame::TcpFrameConfig tcp_config;
  tcp_config.frame_id = mount_profile.robot.tcp.frame_id;
  tcp_config.transform_ee_tcp = mount_profile.robot.tcp.transform_ee_tcp;
  output_frame_id = mount_profile.robot.tcp.frame_id;

  ros::NodeHandle maintenance_nh(kMaintenanceConfigRoot);
  space_assembly_sensor::FtCalibrationMaintenanceConfig maintenance_config;
  if (!readMaintenanceConfig(maintenance_nh, &maintenance_config,
                             &speed_factor, &joint_targets, &detail)) {
    ROS_FATAL_STREAM(
        "ft_sensor_joint_pose_calibrator: invalid "
                         "maintenance.yaml parameters: "
        << detail);
    return 1;
  }
  calibration::JointPoseCalibrationParameters parameters;
  parameters.speed_factor = speed_factor;
  parameters.settle_time_s = maintenance_config.settle_time_s;
  parameters.sample_count = maintenance_config.sample_count;
  parameters.sample_rate_hz = maintenance_config.sample_rate_hz;
  parameters.wait_timeout_s = maintenance_config.wait_timeout_s;
  parameters.joint_targets = joint_targets;
  const calibration::JointPoseParameterStatus parameter_status =
      calibration::validateJointPoseCalibrationParameters(parameters);
  if (parameter_status != calibration::JointPoseParameterStatus::kValid) {
    ROS_FATAL_STREAM(
        "ft_sensor_joint_pose_calibrator: invalid startup parameters: "
        << calibration::jointPoseParameterStatusName(parameter_status));
    return 1;
  }

  FtSensorCalibrationConfig config;
  config.sensor_id = mount_profile.sensor_id;
  config.rotation_tcp_sensor = mount_profile.rotation_tcp_sensor;
  config.position_tcp_sensor = mount_profile.position_tcp_sensor;
  config.gravity_base = mount_profile.gravity_base;
  if (config.sensor_id.empty()) {
    ROS_FATAL("ft_sensor_joint_pose_calibrator: robot.yaml has no physical "
            "sensor_id; refusing motion and untraceable calibration output");
    return 1;
  }
  const auto dataset_identity =
      space_assembly_sensor::makeFtSensorCalibrationDatasetIdentity(
          mount_profile);

  RawWrenchCollector collector(mount_profile.sensor_frame_id);
  ros::Subscriber wrench_subscriber = public_node_handle.subscribe(
      interface_names.raw_wrench, 100, &RawWrenchCollector::callback,
      &collector);
  ros::AsyncSpinner spinner(1);
  spinner.start();

  // 在连接 FCI 和发出任何运动命令前确认传感器链路真实可用。
  if (!collector.waitForFreshSample(maintenance_config.wait_timeout_s)) {
    ROS_FATAL("ft_sensor_joint_pose_calibrator: no fresh frame-matched raw "
                  "wrench before motion; refusing calibration");
    return 1;
  }

  std::vector<FtSensorStaticSample> samples;
  samples.reserve(joint_targets.size());

  try {
    ROS_INFO_STREAM("ft_sensor_joint_pose_calibrator: connecting to Franka at "
                    << robot_ip);
    ROS_INFO_STREAM("ft_sensor_joint_pose_calibrator: raw wrench topic = "
                    << wrench_subscriber.getTopic());
    ROS_INFO_STREAM("ft_sensor_joint_pose_calibrator: output frame = "
                    << output_frame_id);
    ROS_INFO_STREAM("ft_sensor_joint_pose_calibrator: target count = "
                    << joint_targets.size());
    franka::Robot robot(robot_ip);

    for (std::size_t target_index = 0;
         ros::ok() && target_index < joint_targets.size(); ++target_index) {
      FtSensorStaticSample sample;
      if (!moveToTargetAndCollect(robot, joint_targets[target_index],
                                  target_index, speed_factor,
                                  maintenance_config.settle_time_s,
                                  maintenance_config.sample_count,
                                  maintenance_config.sample_rate_hz,
                                  maintenance_config.wait_timeout_s,
                                  &collector, tcp_config, &sample)) {
        return 1;
      }
      samples.push_back(sample);
    }
  } catch (const franka::Exception &exception) {
    ROS_FATAL_STREAM("ft_sensor_joint_pose_calibrator: libfranka exception: "
                     << exception.what());
    return 1;
  } catch (const std::exception &exception) {
    ROS_FATAL_STREAM(
        "ft_sensor_joint_pose_calibrator: runtime exception: " << exception.what());
    return 1;
  }

  if (!space_assembly_sensor::writeFtSensorSamplesCsv(
          maintenance_config.samples_csv, dataset_identity, samples,
          &detail)) {
    ROS_FATAL_STREAM(
        "ft_sensor_joint_pose_calibrator: failed to write sample set: "
        << detail);
    return 1;
  }
  const FtSensorCalibrationResult result =
      space_assembly_sensor::solveFtSensorStaticCalibration(samples, config);
  if (!space_assembly_sensor::writeFtSensorCalibrationResultYaml(
          maintenance_config.calibration_path, result, &detail)) {
    ROS_FATAL_STREAM(
        "ft_sensor_joint_pose_calibrator: failed to write "
                         "calibration fragment: "
        << detail);
    return 1;
  }

  ROS_INFO_STREAM("ft_sensor_joint_pose_calibrator: sample set written to "
                  << maintenance_config.samples_csv);
  ROS_INFO_STREAM("ft_sensor_joint_pose_calibrator: calibration result written to "
                  << maintenance_config.calibration_path);
  ROS_INFO_STREAM("ft_sensor_joint_pose_calibrator: mass = "
                  << result.mass << " kg, center_of_mass_tcp = "
                  << result.center_of_mass_tcp.transpose());
  ROS_INFO_STREAM("ft_sensor_joint_pose_calibrator: force_rmse = "
                  << result.force_rmse
                  << ", torque_rmse = " << result.torque_rmse);
  if (!result.valid) {
    ROS_WARN_STREAM("ft_sensor_joint_pose_calibrator: " << result.detail);
    return 2;
  }
  return 0;
}
