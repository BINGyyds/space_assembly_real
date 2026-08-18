#include <chrono>
#include <cmath>
#include <cstddef>
#include <deque>
#include <string>
#include <utility>

#include <Eigen/Geometry>
#include <franka_msgs/FrankaState.h>
#include <ros/ros.h>
#include <space_assembly_common/geometry.h>
#include <space_assembly_common/ros_utils.h>
#include <space_assembly_msgs/FtWrenchStamped.h>

#include "space_assembly_sensor/ft_calibration.h"
#include "space_assembly_sensor/ft_sensor.h"

namespace {

namespace transformations = space_assembly_common::transformations;
namespace tcp_frame = space_assembly_common::tcp_frame;

using space_assembly_sensor::FtIngressStatus;
using space_assembly_sensor::FtPairStatus;
using space_assembly_sensor::FtSamplePair;
using space_assembly_sensor::FtSamplePairer;
using space_assembly_sensor::FtSensorCalibrationConfig;
using space_assembly_sensor::FtSensorCalibrationResult;
using space_assembly_sensor::FtSensorProfile;
using space_assembly_sensor::FtSensorWrenchTcp;
using space_assembly_sensor::FtWrenchFilter;

constexpr const char *kDefaultRobotConfigRoot = "/space_assembly/config/robot";
constexpr const char *kDefaultExperimentConfigRoot =
    "/space_assembly/config/experiment";
// 仅吸收一个发布周期内的抖动。更深的队列会在负载升高后稳定地输出陈旧力数据。
constexpr std::size_t kOutputQueueCapacity = 2U;
constexpr std::size_t kOutputPrebufferSamples = 1U;
constexpr double kPacingPollRateHz = 500.0;
constexpr double kStatePeriodFilterAlpha = 0.05;
constexpr double kMinimumStatePeriodSeconds = 0.005;
constexpr double kMaximumStatePeriodSeconds = 0.025;
// 给下游 50 ms 新鲜度门限预留 ROS 传输与回调调度余量。
constexpr double kMaximumQueuedSourceAgeSeconds = 0.040;

bool ingressAccepted(FtIngressStatus status) {
  return status == FtIngressStatus::kAccepted ||
         status == FtIngressStatus::kReplacedPendingRaw ||
         status == FtIngressStatus::kSourceRestart;
}

struct FtOutputPair {
  space_assembly_msgs::FtWrenchStamped control;
  space_assembly_msgs::FtWrenchStamped detection;
};

// 按当前 attachment TCP 姿态扣除零偏与工具重力，输出同坐标系下的接触 wrench。
class FtSensorCompensator {
public:
  FtSensorCompensator(FtSensorCalibrationConfig config,
                      FtSensorCalibrationResult calibration,
                      tcp_frame::TcpFrameConfig tcp_config,
                      double control_filter_cutoff_hz,
                      double detection_filter_cutoff_hz,
                      double output_rate_hz,
                      std::string output_frame_id, std::string sensor_frame_id,
                      std::string base_frame_id)
      : config_(std::move(config)), calibration_(std::move(calibration)),
        tcp_config_(std::move(tcp_config)),
        output_frame_id_(std::move(output_frame_id)),
        sensor_frame_id_(std::move(sensor_frame_id)),
        base_frame_id_(std::move(base_frame_id)),
        control_filter_(control_filter_cutoff_hz),
        detection_filter_(detection_filter_cutoff_hz),
        nominal_output_period_s_(1.0 / output_rate_hz),
        estimated_output_period_s_(nominal_output_period_s_) {}

  bool valid() const noexcept {
    return pairer_.valid() && control_filter_.valid() &&
           detection_filter_.valid() &&
           std::isfinite(nominal_output_period_s_) &&
           nominal_output_period_s_ > 0.0;
  }

  void
  wrenchCallback(const space_assembly_msgs::FtWrenchStampedConstPtr &message) {
    const auto steady_now = std::chrono::steady_clock::now();
    if (message->header.frame_id != sensor_frame_id_) {
      ROS_ERROR_STREAM_THROTTLE(
          1.0, "ft_sensor_contact_wrench_publisher: raw wrench frame `"
                   << message->header.frame_id
                   << "` does not match fixed sensor frame `"
                   << sensor_frame_id_ << "`");
      tryPublish(steady_now);
      return;
    }
    reportIngress("raw wrench", pairer_.addRaw(*message, steady_now));
    tryPublish(steady_now);
  }

  void stateCallback(const franka_msgs::FrankaStateConstPtr &message) {
    const auto steady_now = std::chrono::steady_clock::now();
    reportIngress("Franka state", pairer_.addState(*message, steady_now));
    tryPublish(steady_now);
  }

  void setPublishers(const ros::Publisher &control_publisher,
                     const ros::Publisher &detection_publisher) {
    control_publisher_ = control_publisher;
    detection_publisher_ = detection_publisher;
  }

  void outputTimerCallback(const ros::WallTimerEvent &) {
    const ros::WallTime wall_now = ros::WallTime::now();
    dropExpiredOutputs(ros::Time::now());
    if (!pacing_active_) {
      if (output_queue_.size() < kOutputPrebufferSamples) {
        return;
      }
      pacing_active_ = true;
      next_output_time_ = wall_now;
    }

    if (output_queue_.empty()) {
      pacing_active_ = false;
      return;
    }
    if (wall_now < next_output_time_) {
      return;
    }

    // 检测支路优先发布。两条消息共享相同源帧身份和配对 TCP 位姿，
    // 只允许滤波带宽不同。
    detection_publisher_.publish(output_queue_.front().detection);
    control_publisher_.publish(output_queue_.front().control);
    output_queue_.pop_front();

    const ros::WallDuration output_period(estimated_output_period_s_);
    next_output_time_ += output_period;
    if (next_output_time_ <= wall_now) {
      next_output_time_ = wall_now + output_period;
    }
  }

private:
  void dropExpiredOutputs(const ros::Time &ros_now) {
    std::size_t dropped = 0U;
    while (!output_queue_.empty()) {
      const ros::Time &source_stamp =
          output_queue_.front().control.header.stamp;
      if (source_stamp.isZero() || ros_now < source_stamp ||
          (ros_now - source_stamp).toSec() <= kMaximumQueuedSourceAgeSeconds) {
        break;
      }
      output_queue_.pop_front();
      ++dropped;
    }
    if (dropped > 0U) {
      ROS_WARN_STREAM_THROTTLE(
          1.0, "ft_sensor_contact_wrench_publisher: dropped "
                   << dropped << " expired paced output sample(s)");
    }
  }

  void reportIngress(const char *source, FtIngressStatus status) const {
    if (!ingressAccepted(status)) {
      ROS_WARN_STREAM_THROTTLE(
          1.0, "ft_sensor_contact_wrench_publisher: rejected "
                   << source
                   << " sample, ingress status = " << static_cast<int>(status));
    }
  }

  void resetFilterHistory() {
    control_filter_.reset();
    detection_filter_.reset();
    has_filter_history_ = false;
    last_filtered_raw_stamp_ = ros::Time();
    output_queue_.clear();
    pacing_active_ = false;
    next_output_time_ = ros::WallTime();
    last_pair_state_stamp_ = ros::Time();
    estimated_output_period_s_ = nominal_output_period_s_;
  }

  void updateOutputPeriod(const ros::Time &state_stamp) {
    if (!last_pair_state_stamp_.isZero()) {
      const double source_period_s =
          (state_stamp - last_pair_state_stamp_).toSec();
      if (std::isfinite(source_period_s) &&
          source_period_s >= kMinimumStatePeriodSeconds &&
          source_period_s <= kMaximumStatePeriodSeconds) {
        estimated_output_period_s_ =
            (1.0 - kStatePeriodFilterAlpha) * estimated_output_period_s_ +
            kStatePeriodFilterAlpha * source_period_s;
      }
    }
    last_pair_state_stamp_ = state_stamp;
  }

  void enqueueOutput(FtOutputPair output) {
    if (output_queue_.size() >= kOutputQueueCapacity) {
      output_queue_.pop_front();
      ROS_WARN_THROTTLE(
          1.0, "ft_sensor_contact_wrench_publisher: bounded paced output "
               "queue full; dropped oldest contact sample");
    }
    output_queue_.push_back(std::move(output));
  }

  void tryPublish(std::chrono::steady_clock::time_point steady_now) {
    FtSamplePair pair;
    const FtPairStatus pair_status =
        pairer_.takeNext(ros::Time::now(), steady_now, &pair);
    if (pair_status != FtPairStatus::kReady) {
      if (pair_status != FtPairStatus::kNoPendingRaw &&
          pair_status != FtPairStatus::kWaitingForState) {
        ROS_WARN_STREAM_THROTTLE(1.0, "ft_sensor_contact_wrench_publisher: "
                                      "wrench/state pair rejected, status = "
                                          << static_cast<int>(pair_status));
      }
      return;
    }

    const Eigen::Matrix4d transform_base_ee =
        transformations::transformFromFrankaArray(pair.state.O_T_EE);
    const Eigen::Matrix4d transform_base_tcp = tcp_frame::transformBaseTcp(
        transform_base_ee, tcp_config_.transform_ee_tcp);
    const Eigen::Matrix3d rotation_base_tcp =
        transform_base_tcp.block<3, 3>(0, 0);

    // 使用当前 TCP 姿态计算工具重力项，再从原始六维力中扣除。
    const auto raw_wrench = transformations::vectorFromWrench(pair.raw.wrench);
    const Eigen::Vector3d raw_force_sensor = raw_wrench.head<3>();
    const Eigen::Vector3d raw_torque_sensor = raw_wrench.tail<3>();
    FtSensorWrenchTcp contact;
    if (!space_assembly_sensor::compensateFtSensorWrenchChecked(
            config_, calibration_, rotation_base_tcp, raw_force_sensor,
            raw_torque_sensor, &contact)) {
      ROS_ERROR_THROTTLE(1.0, "ft_sensor_contact_wrench_publisher: FT "
                              "compensation rejected current sample");
      resetFilterHistory();
      return;
    }

    FtSensorWrenchTcp control_contact;
    FtSensorWrenchTcp detection_contact;
    bool control_filter_ok = false;
    bool detection_filter_ok = false;
    if (pair.reset_filter || !has_filter_history_) {
      resetFilterHistory();
      control_filter_ok = control_filter_.seed(contact, &control_contact);
      detection_filter_ok =
          detection_filter_.seed(contact, &detection_contact);
    } else {
      const double source_dt =
          (pair.raw.header.stamp - last_filtered_raw_stamp_).toSec();
      control_filter_ok =
          control_filter_.update(contact, source_dt, &control_contact);
      detection_filter_ok =
          detection_filter_.update(contact, source_dt, &detection_contact);
    }
    if (!control_filter_ok || !detection_filter_ok) {
      ROS_ERROR_THROTTLE(
          1.0, "ft_sensor_contact_wrench_publisher: control/detection "
               "low-pass filter rejected current sample");
      resetFilterHistory();
      return;
    }

    space_assembly_msgs::FtWrenchStamped base_output;
    base_output.header = pair.raw.header;
    base_output.header.frame_id = output_frame_id_;
    base_output.source_frame_number = pair.raw.source_frame_number;
    base_output.paired_tcp_pose.header = pair.state.header;
    base_output.paired_tcp_pose.header.frame_id = base_frame_id_;
    base_output.paired_tcp_pose.pose =
        transformations::poseFromTransform(transform_base_tcp);

    FtOutputPair output;
    output.control = base_output;
    output.control.wrench.force.x = control_contact.force.x();
    output.control.wrench.force.y = control_contact.force.y();
    output.control.wrench.force.z = control_contact.force.z();
    output.control.wrench.torque.x = control_contact.torque.x();
    output.control.wrench.torque.y = control_contact.torque.y();
    output.control.wrench.torque.z = control_contact.torque.z();
    output.detection = base_output;
    output.detection.wrench.force.x = detection_contact.force.x();
    output.detection.wrench.force.y = detection_contact.force.y();
    output.detection.wrench.force.z = detection_contact.force.z();
    output.detection.wrench.torque.x = detection_contact.torque.x();
    output.detection.wrench.torque.y = detection_contact.torque.y();
    output.detection.wrench.torque.z = detection_contact.torque.z();
    updateOutputPeriod(pair.state.header.stamp);
    enqueueOutput(std::move(output));
    has_filter_history_ = true;
    last_filtered_raw_stamp_ = pair.raw.header.stamp;
  }

  FtSensorCalibrationConfig config_;
  FtSensorCalibrationResult calibration_;
  tcp_frame::TcpFrameConfig tcp_config_;
  std::string output_frame_id_;
  std::string sensor_frame_id_;
  std::string base_frame_id_;
  ros::Publisher control_publisher_;
  ros::Publisher detection_publisher_;
  FtSamplePairer pairer_;
  FtWrenchFilter control_filter_;
  FtWrenchFilter detection_filter_;
  bool has_filter_history_ = false;
  ros::Time last_filtered_raw_stamp_;
  std::deque<FtOutputPair> output_queue_;
  const double nominal_output_period_s_;
  double estimated_output_period_s_;
  ros::Time last_pair_state_stamp_;
  bool pacing_active_ = false;
  ros::WallTime next_output_time_;
};

} // namespace

int main(int argc, char **argv) {
  ros::init(argc, argv, "ft_sensor_contact_wrench_publisher");
  ros::NodeHandle nh;
  ros::NodeHandle private_nh("~");

  std::string interface_namespace;
  std::string robot_config_root;
  std::string experiment_config_root;
  std::string output_frame_id;
  double control_filter_cutoff_hz = 0.0;
  double detection_filter_cutoff_hz = 0.0;
  double output_rate_hz = 0.0;

  private_nh.param<std::string>("interface_namespace", interface_namespace,
                                "/space_assembly");
  private_nh.param<std::string>("robot_config_root", robot_config_root,
                                kDefaultRobotConfigRoot);
  private_nh.param<std::string>("experiment_config_root",
                                experiment_config_root,
                                kDefaultExperimentConfigRoot);
  space_assembly_common::InterfaceNames interface_names;
  std::string detail;
  if (!space_assembly_common::makeInterfaceNames(interface_namespace,
                                                 &interface_names, &detail)) {
    ROS_FATAL_STREAM("ft_sensor_contact_wrench_publisher: invalid "
                     "`interface_namespace`: "
                     << detail);
    return 1;
  }
  ros::NodeHandle public_node_handle(interface_namespace);
  // 安装外参、标定结果与实验滤波参数均从本进程快照读取一次。
  ros::NodeHandle robot_profile_nh(robot_config_root);
  FtSensorProfile sensor_profile;
  if (!space_assembly_sensor::loadFtSensorProfile(robot_profile_nh,
                                                  &sensor_profile, &detail)) {
    ROS_FATAL_STREAM("ft_sensor_contact_wrench_publisher: failed to read "
                     "robot.yaml from config root `"
                     << robot_config_root << "`: " << detail);
    return 1;
  }
  if (!space_assembly_sensor::validateFtSensorCompensationReadiness(
          sensor_profile,
          space_assembly_sensor::defaultFtSensorCompensationLimits(),
          &detail)) {
    ROS_FATAL_STREAM(
        "ft_sensor_contact_wrench_publisher: calibration is not ready: "
        << detail);
    return 1;
  }
  tcp_frame::TcpFrameConfig tcp_config = sensor_profile.robot.tcp;
  output_frame_id = sensor_profile.robot.tcp.frame_id;

  ros::NodeHandle experiment_nh(experiment_config_root);
  if (!experiment_nh.getParam("ft_contact/control_filter_cutoff_hz",
                              control_filter_cutoff_hz) ||
      !experiment_nh.getParam("ft_contact/detection_filter_cutoff_hz",
                              detection_filter_cutoff_hz) ||
      !experiment_nh.getParam("ft_contact/output_rate_hz", output_rate_hz)) {
    ROS_FATAL_STREAM(
        "ft_sensor_contact_wrench_publisher: missing required ft_contact "
        "control/detection filter or output-rate parameter under `"
        << experiment_config_root << "`");
    return 1;
  }

  FtSensorCalibrationConfig config;
  config.sensor_id = sensor_profile.sensor_id;
  config.rotation_tcp_sensor = sensor_profile.rotation_tcp_sensor;
  config.position_tcp_sensor = sensor_profile.position_tcp_sensor;
  config.gravity_base = sensor_profile.gravity_base;
  const FtSensorCalibrationResult calibration = sensor_profile.calibration;

  FtSensorCompensator compensator(
      config, calibration, tcp_config, control_filter_cutoff_hz,
      detection_filter_cutoff_hz, output_rate_hz, output_frame_id,
      sensor_profile.sensor_frame_id,
      sensor_profile.robot.base_frame_id);
  if (!compensator.valid()) {
    ROS_FATAL_STREAM(
        "ft_sensor_contact_wrench_publisher: "
        "ft_contact filter and output rates must be finite and positive, "
        "control_filter_cutoff_hz = "
        << control_filter_cutoff_hz
        << ", detection_filter_cutoff_hz = "
        << detection_filter_cutoff_hz
        << ", output_rate_hz = " << output_rate_hz);
    return 1;
  }
  ros::Subscriber wrench_subscriber = public_node_handle.subscribe(
      interface_names.raw_wrench, 20, &FtSensorCompensator::wrenchCallback,
      &compensator);
  ros::Subscriber state_subscriber = nh.subscribe(
      "franka_states", 20, &FtSensorCompensator::stateCallback, &compensator);
  ros::Publisher control_publisher =
      public_node_handle.advertise<space_assembly_msgs::FtWrenchStamped>(
          interface_names.contact_wrench, 10);
  ros::Publisher detection_publisher =
      public_node_handle.advertise<space_assembly_msgs::FtWrenchStamped>(
          interface_names.contact_detection_wrench, 10);
  compensator.setPublishers(control_publisher, detection_publisher);
  ros::WallTimer output_timer = nh.createWallTimer(
      ros::WallDuration(1.0 / kPacingPollRateHz),
      &FtSensorCompensator::outputTimerCallback, &compensator);

  ROS_INFO_STREAM("ft_sensor_contact_wrench_publisher: raw wrench topic = "
                  << wrench_subscriber.getTopic());
  ROS_INFO_STREAM("ft_sensor_contact_wrench_publisher: Franka state topic = "
                  << state_subscriber.getTopic());
  ROS_INFO_STREAM("ft_sensor_contact_wrench_publisher: control output topic = "
                  << control_publisher.getTopic());
  ROS_INFO_STREAM(
      "ft_sensor_contact_wrench_publisher: detection output topic = "
      << detection_publisher.getTopic());
  ROS_INFO_STREAM(
      "ft_sensor_contact_wrench_publisher: control_filter_cutoff_hz = "
      << control_filter_cutoff_hz
      << ", detection_filter_cutoff_hz = "
      << detection_filter_cutoff_hz);
  ROS_INFO_STREAM(
      "ft_sensor_contact_wrench_publisher: paced output initial_rate_hz = "
      << output_rate_hz << ", queue_capacity = " << kOutputQueueCapacity
      << ", prebuffer_samples = " << kOutputPrebufferSamples);
  ROS_INFO_STREAM("ft_sensor_contact_wrench_publisher: robot config root = "
                  << robot_config_root);
  ROS_INFO_STREAM(
      "ft_sensor_contact_wrench_publisher: experiment config root = "
      << experiment_config_root);
  ros::spin();
  return 0;
}
