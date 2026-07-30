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
#include <std_msgs/Bool.h>
#include <std_srvs/Trigger.h>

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
using space_assembly_sensor::FtSessionTare;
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

// 按当前 attachment TCP 姿态扣除零偏与工具重力，输出同坐标系下的接触 wrench。
class FtSensorCompensator {
public:
  FtSensorCompensator(FtSensorCalibrationConfig config,
                      FtSensorCalibrationResult calibration,
                      tcp_frame::TcpFrameConfig tcp_config,
                      double filter_cutoff_hz, double output_rate_hz,
                      std::size_t session_tare_samples,
                      std::string output_frame_id, std::string sensor_frame_id,
                      std::string base_frame_id)
      : config_(std::move(config)), calibration_(std::move(calibration)),
        tcp_config_(std::move(tcp_config)),
        output_frame_id_(std::move(output_frame_id)),
        sensor_frame_id_(std::move(sensor_frame_id)),
        base_frame_id_(std::move(base_frame_id)), filter_(filter_cutoff_hz),
        session_tare_(session_tare_samples),
        nominal_output_period_s_(1.0 / output_rate_hz),
        estimated_output_period_s_(nominal_output_period_s_) {}

  bool valid() const noexcept {
    return pairer_.valid() && filter_.valid() && session_tare_.valid() &&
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

  void setPublisher(const ros::Publisher &publisher) { publisher_ = publisher; }

  void setTareStatePublisher(const ros::Publisher &publisher) {
    tare_state_publisher_ = publisher;
    publishTareReady(false);
  }

  bool tareCallback(std_srvs::Trigger::Request &,
                    std_srvs::Trigger::Response &response) {
    session_tare_.start();
    publishTareReady(false);
    response.success = true;
    response.message = "collecting " +
                       std::to_string(session_tare_.requiredSampleCount()) +
                       " fresh stationary no-contact wrench samples";
    ROS_INFO_STREAM("ft_sensor_contact_wrench_publisher: session tare started; "
                    << response.message);
    return true;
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

    publisher_.publish(output_queue_.front());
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
      const ros::Time &source_stamp = output_queue_.front().header.stamp;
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
    filter_.reset();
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

  void enqueueOutput(space_assembly_msgs::FtWrenchStamped output) {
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

    if (session_tare_.observe(contact)) {
      resetFilterHistory();
      publishTareReady(true);
      ROS_INFO_STREAM(
          "ft_sensor_contact_wrench_publisher: session tare complete, force_"
          "bias="
          << session_tare_.bias().force.transpose()
          << ", torque_bias=" << session_tare_.bias().torque.transpose());
    }
    const FtSensorWrenchTcp corrected_contact = session_tare_.correct(contact);

    FtSensorWrenchTcp filtered_contact;
    bool filter_ok = false;
    if (pair.reset_filter || !has_filter_history_) {
      resetFilterHistory();
      filter_ok = filter_.seed(corrected_contact, &filtered_contact);
    } else {
      const double source_dt =
          (pair.raw.header.stamp - last_filtered_raw_stamp_).toSec();
      filter_ok =
          filter_.update(corrected_contact, source_dt, &filtered_contact);
    }
    if (!filter_ok) {
      ROS_ERROR_THROTTLE(1.0, "ft_sensor_contact_wrench_publisher: physical "
                              "low-pass filter rejected current sample");
      resetFilterHistory();
      return;
    }

    space_assembly_msgs::FtWrenchStamped output;
    output.header = pair.raw.header;
    output.header.frame_id = output_frame_id_;
    output.source_frame_number = pair.raw.source_frame_number;
    output.paired_tcp_pose.header = pair.state.header;
    output.paired_tcp_pose.header.frame_id = base_frame_id_;
    output.paired_tcp_pose.pose =
        transformations::poseFromTransform(transform_base_tcp);
    output.wrench.force.x = filtered_contact.force.x();
    output.wrench.force.y = filtered_contact.force.y();
    output.wrench.force.z = filtered_contact.force.z();
    output.wrench.torque.x = filtered_contact.torque.x();
    output.wrench.torque.y = filtered_contact.torque.y();
    output.wrench.torque.z = filtered_contact.torque.z();
    updateOutputPeriod(pair.state.header.stamp);
    enqueueOutput(std::move(output));
    has_filter_history_ = true;
    last_filtered_raw_stamp_ = pair.raw.header.stamp;
  }

  void publishTareReady(bool ready) {
    if (!tare_state_publisher_) {
      return;
    }
    std_msgs::Bool message;
    message.data = ready;
    tare_state_publisher_.publish(message);
  }

  FtSensorCalibrationConfig config_;
  FtSensorCalibrationResult calibration_;
  tcp_frame::TcpFrameConfig tcp_config_;
  std::string output_frame_id_;
  std::string sensor_frame_id_;
  std::string base_frame_id_;
  ros::Publisher publisher_;
  ros::Publisher tare_state_publisher_;
  FtSamplePairer pairer_;
  FtWrenchFilter filter_;
  FtSessionTare session_tare_;
  bool has_filter_history_ = false;
  ros::Time last_filtered_raw_stamp_;
  std::deque<space_assembly_msgs::FtWrenchStamped> output_queue_;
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
  double filter_cutoff_hz = 0.0;
  double output_rate_hz = 0.0;
  int session_tare_samples = 0;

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
  if (!experiment_nh.getParam("ft_contact/filter_cutoff_hz",
                              filter_cutoff_hz) ||
      !experiment_nh.getParam("ft_contact/output_rate_hz", output_rate_hz) ||
      !experiment_nh.getParam("ft_contact/session_tare_samples",
                              session_tare_samples) ||
      session_tare_samples <= 0) {
    ROS_FATAL_STREAM(
        "ft_sensor_contact_wrench_publisher: missing required ft_contact "
        "filter, output-rate, or positive session-tare parameter under `"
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
      config, calibration, tcp_config, filter_cutoff_hz, output_rate_hz,
      static_cast<std::size_t>(session_tare_samples), output_frame_id,
      sensor_profile.sensor_frame_id, sensor_profile.robot.base_frame_id);
  if (!compensator.valid()) {
    ROS_FATAL_STREAM(
        "ft_sensor_contact_wrench_publisher: "
        "ft_contact filter and output rates must be finite and positive, "
        "filter_cutoff_hz = "
        << filter_cutoff_hz << ", output_rate_hz = " << output_rate_hz);
    return 1;
  }
  ros::Subscriber wrench_subscriber = public_node_handle.subscribe(
      interface_names.raw_wrench, 20, &FtSensorCompensator::wrenchCallback,
      &compensator);
  ros::Subscriber state_subscriber = nh.subscribe(
      "franka_states", 20, &FtSensorCompensator::stateCallback, &compensator);
  ros::Publisher publisher =
      public_node_handle.advertise<space_assembly_msgs::FtWrenchStamped>(
          interface_names.contact_wrench, 10);
  compensator.setPublisher(publisher);
  ros::Publisher tare_state_publisher =
      public_node_handle.advertise<std_msgs::Bool>(
          interface_names.contact_wrench_tare_ready, 1, true);
  compensator.setTareStatePublisher(tare_state_publisher);
  ros::ServiceServer tare_service = public_node_handle.advertiseService(
      interface_names.contact_wrench_tare, &FtSensorCompensator::tareCallback,
      &compensator);
  ros::WallTimer output_timer = nh.createWallTimer(
      ros::WallDuration(1.0 / kPacingPollRateHz),
      &FtSensorCompensator::outputTimerCallback, &compensator);

  ROS_INFO_STREAM("ft_sensor_contact_wrench_publisher: raw wrench topic = "
                  << wrench_subscriber.getTopic());
  ROS_INFO_STREAM("ft_sensor_contact_wrench_publisher: Franka state topic = "
                  << state_subscriber.getTopic());
  ROS_INFO_STREAM("ft_sensor_contact_wrench_publisher: output topic = "
                  << publisher.getTopic());
  ROS_INFO_STREAM("ft_sensor_contact_wrench_publisher: session tare service = "
                  << tare_service.getService());
  ROS_INFO_STREAM("ft_sensor_contact_wrench_publisher: session tare state = "
                  << tare_state_publisher.getTopic());
  ROS_INFO_STREAM(
      "ft_sensor_contact_wrench_publisher: contact wrench filter_cutoff_hz = "
      << filter_cutoff_hz);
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
