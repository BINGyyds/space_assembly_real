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
#include <XmlRpcValue.h>
#include <franka/exception.h>
#include <franka/robot.h>
#include <ros/ros.h>
#include <space_assembly_common/interface_names.h>
#include <space_assembly_common/tcp_frame.h>
#include <space_assembly_common/transformations.h>
#include <space_assembly_msgs/FtWrenchStamped.h>
#include <space_assembly_sensor/ft_sensor_calibration.h>
#include <space_assembly_sensor/ft_sensor_profile.h>

#include "space_assembly_runtime/joint_pose_calibrator_policy.h"
#include "space_assembly_runtime/recording/recording_utils.h"

namespace {

constexpr std::size_t kJointCount = 7;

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

bool readJointTargets(ros::NodeHandle &node_handle,
                      std::vector<JointTarget> *targets) {
  targets->clear();
  XmlRpc::XmlRpcValue values;
  if (!node_handle.getParam("joint_targets", values) ||
      values.getType() != XmlRpc::XmlRpcValue::TypeArray) {
    ROS_FATAL("ft_sensor_joint_pose_calibrator: missing `motion/joint_targets` "
              "array");
    return false;
  }

  for (int target_index = 0; target_index < values.size(); ++target_index) {
    XmlRpc::XmlRpcValue row = values[target_index];
    if (row.getType() != XmlRpc::XmlRpcValue::TypeArray ||
        row.size() != static_cast<int>(kJointCount)) {
      ROS_FATAL_STREAM("ft_sensor_joint_pose_calibrator: joint_targets["
                       << target_index << "] must contain 7 values");
      return false;
    }

    JointTarget target{};
    for (int joint_index = 0; joint_index < row.size(); ++joint_index) {
      if (!xmlRpcNumberToDouble(
              row[joint_index],
              &target[static_cast<std::size_t>(joint_index)])) {
        ROS_FATAL_STREAM("ft_sensor_joint_pose_calibrator: joint_targets["
                         << target_index << "][" << joint_index
                         << "] is not numeric");
        return false;
      }
    }
    targets->push_back(target);
  }

  if (targets->empty()) {
    ROS_FATAL("ft_sensor_joint_pose_calibrator: joint_targets is empty");
    return false;
  }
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
          "ft_sensor_joint_pose_calibrator: rejected raw wrench with "
          "non-canonical sensor frame");
      return;
    }
    const auto receipt_steady_time = std::chrono::steady_clock::now();
    const double receipt_steady_seconds =
        steadySeconds(receipt_steady_time);
    if (!recording::isFreshSourceSample(
            message->header.stamp, receipt_steady_seconds, ros::Time::now(),
            receipt_steady_seconds)) {
      ROS_WARN_THROTTLE(
          1.0, "ft_sensor_joint_pose_calibrator: rejected stale or invalid raw wrench");
      return;
    }
    const auto raw_wrench =
        transformations::vectorFromWrench(message->wrench);
    if (!raw_wrench.allFinite()) {
      ROS_WARN_THROTTLE(
          1.0, "ft_sensor_joint_pose_calibrator: rejected non-finite raw wrench");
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
          "ft_sensor_joint_pose_calibrator: rejected duplicate, conflicting, "
          "or out-of-order raw wrench");
      return;
    }
    if (source_order_.epoch() != previous_source_epoch) {
      ROS_WARN_THROTTLE(
          1.0,
          "ft_sensor_joint_pose_calibrator: raw wrench source epoch changed; "
          "discarding any partial pose sample");
    }
    latest_wrench_ = *message;
    latest_receipt_steady_seconds_ = receipt_steady_seconds;
    latest_source_epoch_ = source_order_.epoch();
    ++sequence_;
  }

  bool collectMean(int sample_count, double sample_rate, double wait_timeout,
                   Eigen::Vector3d *mean_force_sensor,
                   Eigen::Vector3d *mean_torque_sensor) {
    ros::WallRate rate(sample_rate);
    const auto deadline =
        std::chrono::steady_clock::now() +
        std::chrono::duration<double>(wait_timeout);
    const CollectorCursor initial_cursor = currentCursor();
    std::uint64_t last_sequence = initial_cursor.sequence;
    std::uint64_t collection_epoch = initial_cursor.source_epoch;
    int collected = 0;
    Eigen::Vector3d force_sum = Eigen::Vector3d::Zero();
    Eigen::Vector3d torque_sum = Eigen::Vector3d::Zero();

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
            force_sum.setZero();
            torque_sum.setZero();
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
        force_sum += raw_wrench.head<3>();
        torque_sum += raw_wrench.tail<3>();
        ++collected;
      }
      rate.sleep();
    }

    if (collected <= 0) {
      return false;
    }

    *mean_force_sensor = force_sum / static_cast<double>(collected);
    *mean_torque_sensor = torque_sum / static_cast<double>(collected);
    return collected == sample_count;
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
                std::string("ft_sensor_joint_pose_calibrator: motion plan: ") +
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
              std::string("ft_sensor_joint_pose_calibrator: motion step: ") +
              calibration::jointMotionStatusName(step_status));
        }
        elapsed_time = motion_step.elapsed_time_s;

        if (finish.load(std::memory_order_acquire)) {
          return franka::MotionFinished(
              franka::JointPositions(motion_step.command));
        }
        if (motion_step.phase >= 1.0) {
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
  Eigen::Vector3d mean_force_sensor = Eigen::Vector3d::Zero();
  Eigen::Vector3d mean_torque_sensor = Eigen::Vector3d::Zero();
  if (reached.load(std::memory_order_acquire)) {
    ROS_INFO_STREAM("ft_sensor_joint_pose_calibrator: target "
                    << target_index + 1 << " reached, settling for "
                    << settle_time << " s");
    ros::WallDuration(settle_time).sleep();

    success = collector->collectMean(sample_count, sample_rate, wait_timeout,
                                     &mean_force_sensor, &mean_torque_sensor);
    if (!success) {
      ROS_FATAL_STREAM("ft_sensor_joint_pose_calibrator: target "
                       << target_index + 1 << " raw wrench sampling timeout");
    }
  } else if (reach_timed_out) {
    ROS_FATAL_STREAM("ft_sensor_joint_pose_calibrator: target "
                     << target_index + 1
                     << " motion wait exceeded the steady-clock deadline");
  } else {
    ROS_FATAL_STREAM("ft_sensor_joint_pose_calibrator: target "
                     << target_index + 1
                     << " control ended before reaching target");
  }

  control_thread_guard.finishAndJoin();
  if (control_exception) {
    std::rethrow_exception(control_exception);
  }
  if (success) {
    sample->force_sensor = mean_force_sensor;
    sample->torque_sensor = mean_torque_sensor;
    const Eigen::Matrix4d transform_base_ee =
        transformFromLibfrankaArray(latest_o_t_ee);
    sample->rotation_base_tcp =
        tcp_frame::transformBaseTcp(transform_base_ee,
                                    tcp_config.transform_ee_tcp)
            .block<3, 3>(0, 0);
    ROS_INFO_STREAM("ft_sensor_joint_pose_calibrator: target "
                    << target_index + 1
                    << " sample force_S = " << mean_force_sensor.transpose()
                    << ", torque_S = " << mean_torque_sensor.transpose());
  }
  return success;
}

} // namespace

int main(int argc, char **argv) {
  ros::init(argc, argv, "ft_sensor_joint_pose_calibrator");
  ros::NodeHandle private_nh("~");

  std::string robot_ip;
  std::string robot_config_ns;
  std::string output_frame_id;
  std::string calibration_path;
  std::string samples_csv_path;
  std::string sensor_id_override;
  double speed_factor = 0.10;
  double settle_time = 1.0;
  double sample_rate = 100.0;
  double wait_timeout = 30.0;
  int sample_count = 100;
  std::vector<JointTarget> joint_targets;

  private_nh.param<std::string>("robot_ip", robot_ip, "");
  std::string interface_namespace;
  private_nh.param<std::string>("interface_namespace", interface_namespace,
                                "/space_assembly");
  space_assembly_common::InterfaceNames interface_names;
  std::string detail;
  if (!space_assembly_common::makeInterfaceNames(
          interface_namespace, &interface_names, &detail)) {
    ROS_FATAL_STREAM(
        "ft_sensor_joint_pose_calibrator: invalid `interface_namespace`: "
        << detail);
    return 1;
  }
  ros::NodeHandle public_node_handle(interface_namespace);
  if (!private_nh.getParam("robot_config_ns", robot_config_ns)) {
    ROS_FATAL("ft_sensor_joint_pose_calibrator: required parameter "
              "`robot_config_ns` is missing");
    return 1;
  }
  if (!space_assembly_common::validateAbsoluteRobotConfigNamespace(
          robot_config_ns, &detail)) {
    ROS_FATAL_STREAM(
        "ft_sensor_joint_pose_calibrator: invalid `robot_config_ns`: "
        << detail);
    return 1;
  }
  ros::NodeHandle robot_profile_nh(robot_config_ns);
  FtSensorMountProfile mount_profile;
  if (!space_assembly_sensor::loadFtSensorMountProfile(
          robot_profile_nh, &mount_profile, &detail)) {
    ROS_FATAL_STREAM(
        "ft_sensor_joint_pose_calibrator: failed to load robot profile from `"
        << robot_config_ns << "`: " << detail);
    return 1;
  }
  tcp_frame::TcpFrameConfig tcp_config;
  tcp_config.frame_id = mount_profile.robot.tcp.frame_id;
  tcp_config.transform_ee_tcp = mount_profile.robot.tcp.transform_ee_tcp;
  output_frame_id = mount_profile.robot.tcp.frame_id;

  ros::NodeHandle selected_config_nh = private_nh;
  std::string legacy_config_ns;
  private_nh.param<std::string>("legacy_config_ns", legacy_config_ns, "");
  if (!legacy_config_ns.empty()) {
    if (!space_assembly_common::validateAbsoluteRobotConfigNamespace(
            legacy_config_ns, &detail)) {
      ROS_FATAL_STREAM(
          "ft_sensor_joint_pose_calibrator: invalid legacy_config_ns: "
          << detail);
      return 1;
    }
    selected_config_nh = ros::NodeHandle(legacy_config_ns);
    XmlRpc::XmlRpcValue legacy_root;
    if (!selected_config_nh.getParam("", legacy_root) ||
        legacy_root.getType() != XmlRpc::XmlRpcValue::TypeStruct) {
      ROS_FATAL("ft_sensor_joint_pose_calibrator: explicit legacy config is "
                "missing");
      return 1;
    }
    ROS_WARN_STREAM(
        "ft_sensor_joint_pose_calibrator: using explicit legacy config `"
        << legacy_config_ns << "`");
  }

  ros::NodeHandle motion_nh(selected_config_nh, "motion");
  ros::NodeHandle sampling_nh(selected_config_nh, "sampling");
  ros::NodeHandle outputs_nh(selected_config_nh, "outputs");

  motion_nh.param("speed_factor", speed_factor, speed_factor);
  sampling_nh.param("settle_time", settle_time, settle_time);
  sampling_nh.param("sample_count", sample_count, sample_count);
  sampling_nh.param("sample_rate", sample_rate, sample_rate);
  sampling_nh.param("wait_timeout", wait_timeout, wait_timeout);
  outputs_nh.param<std::string>(
      "calibration_path", calibration_path,
      "/tmp/space_assembly_ft_sensor_calibration.yaml");
  outputs_nh.param<std::string>("samples_csv_path", samples_csv_path,
                                "/tmp/space_assembly_ft_sensor_samples.csv");
  std::string override_config_ns;
  private_nh.param<std::string>(
      "override_config_ns", override_config_ns,
      interface_namespace + "/overrides/ft_sensor_joint_pose_calibrator");
  if (!space_assembly_common::validateAbsoluteRobotConfigNamespace(
          override_config_ns, &detail)) {
    ROS_FATAL_STREAM(
        "ft_sensor_joint_pose_calibrator: invalid override_config_ns: "
        << detail);
    return 1;
  }
  ros::NodeHandle override_nh(override_config_ns);
  override_nh.param<std::string>("sensor_id_override", sensor_id_override,
                                 sensor_id_override);

  if (robot_ip.empty()) {
    ROS_FATAL("ft_sensor_joint_pose_calibrator: `robot_ip` is empty");
    return 1;
  }
  if (!readJointTargets(motion_nh, &joint_targets)) {
    return 1;
  }
  calibration::JointPoseCalibrationParameters parameters;
  parameters.speed_factor = speed_factor;
  parameters.settle_time_s = settle_time;
  parameters.sample_count = sample_count;
  parameters.sample_rate_hz = sample_rate;
  parameters.wait_timeout_s = wait_timeout;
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
  config.sensor_id =
      sensor_id_override.empty() ? mount_profile.sensor_id : sensor_id_override;
  config.rotation_tcp_sensor = mount_profile.rotation_tcp_sensor;
  config.position_tcp_sensor = mount_profile.position_tcp_sensor;
  config.gravity_base = mount_profile.gravity_base;
  if (config.sensor_id.empty()) {
    ROS_FATAL("ft_sensor_joint_pose_calibrator: calibration requires a physical "
              "sensor_id in the robot profile or ~sensor_id_override");
    return 1;
  }

  RawWrenchCollector collector(mount_profile.sensor_frame_id);
  ros::Subscriber wrench_subscriber = public_node_handle.subscribe(
      interface_names.raw_wrench, 100, &RawWrenchCollector::callback,
      &collector);
  ros::AsyncSpinner spinner(1);
  spinner.start();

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
                                  target_index, speed_factor, settle_time,
                                  sample_count, sample_rate, wait_timeout,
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
        "ft_sensor_joint_pose_calibrator: exception: " << exception.what());
    return 1;
  }

  space_assembly_sensor::writeFtSensorSamplesCsv(samples_csv_path, samples);
  const FtSensorCalibrationResult result =
      space_assembly_sensor::solveFtSensorStaticCalibration(samples, config);
  if (!space_assembly_sensor::writeFtSensorCalibrationResultYaml(
          calibration_path, result, &detail)) {
    ROS_FATAL_STREAM(
        "ft_sensor_joint_pose_calibrator: failed to write calibration fragment: "
        << detail);
    return 1;
  }

  ROS_INFO_STREAM("ft_sensor_joint_pose_calibrator: samples written to "
                  << samples_csv_path);
  ROS_INFO_STREAM("ft_sensor_joint_pose_calibrator: calibration written to "
                  << calibration_path);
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
