#include <chrono>
#include <cmath>
#include <cstddef>
#include <iomanip>
#include <iostream>
#include <string>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <franka_msgs/Errors.h>
#include <franka_msgs/FrankaState.h>
#include <ros/ros.h>

#include "space_assembly_common/geometry.h"
#include "space_assembly_common/robot_config.h"
#include "space_assembly_runtime/benchmark.h"

namespace benchmark = space_assembly_runtime::benchmark;
namespace tcp_frame = space_assembly_common::tcp_frame;
namespace transformations = space_assembly_common::transformations;

namespace {

constexpr const char *kDefaultRobotConfigRoot = "/space_assembly/config/robot";
constexpr std::size_t kSampleCount = 100U;
constexpr double kMaxJointSpeed = 0.01;
constexpr double kWaitTimeout = 10.0;

class TargetCapture {
public:
  explicit TargetCapture(
      const space_assembly_common::RobotKinematicsProfile &robot_profile)
      : robot_profile_(robot_profile),
        accumulator_(kSampleCount, kMaxJointSpeed) {}

  void stateCallback(const franka_msgs::FrankaStateConstPtr &message) {
    if (failed_ || accumulator_.ready()) {
      return;
    }
    if (message->header.stamp.isZero()) {
      fail("FrankaState header.stamp is zero");
      return;
    }
    if (message->robot_mode == franka_msgs::FrankaState::ROBOT_MODE_REFLEX ||
        message->robot_mode ==
            franka_msgs::FrankaState::ROBOT_MODE_USER_STOPPED ||
        message->current_errors != franka_msgs::Errors{}) {
      fail("Franka is in error, reflex, or user-stopped state");
      return;
    }

    Eigen::Matrix<double, 7, 1> dq;
    for (Eigen::Index index = 0; index < dq.size(); ++index) {
      dq[index] = message->dq[static_cast<std::size_t>(index)];
    }
    const Eigen::Matrix4d transform_base_ee =
        transformations::transformFromFrankaArray(message->O_T_EE);
    const Eigen::Matrix4d transform_base_tcp = tcp_frame::transformBaseTcp(
        transform_base_ee, robot_profile_.tcp.transform_ee_tcp);
    if (!dq.allFinite() || !transform_base_tcp.allFinite()) {
      fail("FrankaState contains non-finite joint velocity or TCP pose");
      return;
    }
    accumulator_.add(dq, transform_base_tcp);
  }

  bool ready() const noexcept { return accumulator_.ready(); }
  bool failed() const noexcept { return failed_; }
  const std::string &failureReason() const noexcept { return failure_reason_; }
  Eigen::Matrix4d targetTransform() const {
    return accumulator_.meanTransform();
  }

private:
  void fail(const std::string &reason) {
    failed_ = true;
    failure_reason_ = reason;
  }

  space_assembly_common::RobotKinematicsProfile robot_profile_;
  benchmark::StableTcpPoseAccumulator accumulator_;
  bool failed_ = false;
  std::string failure_reason_;
};

void printTargetYaml(const std::string &frame_id,
                     const Eigen::Matrix4d &transform_base_tcp) {
  const geometry_msgs::Pose pose =
      transformations::poseFromTransform(transform_base_tcp);
  std::cout << std::fixed << std::setprecision(9) << "true_target:\n"
            << "  frame_id: " << frame_id << "\n"
            << "  approved: true\n"
            << "  position: [" << pose.position.x << ", " << pose.position.y
            << ", " << pose.position.z << "]\n"
            << "  orientation_xyzw: [" << pose.orientation.x << ", "
            << pose.orientation.y << ", " << pose.orientation.z << ", "
            << pose.orientation.w << "]\n";
}

} // namespace

int main(int argc, char **argv) {
  ros::init(argc, argv, "capture_benchmark_target");
  ros::NodeHandle private_nh("~");

  std::string robot_config_root;
  private_nh.param<std::string>("robot_config_root", robot_config_root,
                                kDefaultRobotConfigRoot);
  std::string detail;
  ros::NodeHandle robot_profile_nh(robot_config_root);
  space_assembly_common::RobotKinematicsProfile robot_profile;
  if (!space_assembly_common::loadRobotKinematicsProfile(
          robot_profile_nh, &robot_profile, &detail)) {
    ROS_FATAL_STREAM(
        "capture_benchmark_target: invalid robot.yaml: " << detail);
    return 1;
  }

  std::string franka_state_topic = "/franka_state_controller/franka_states";
  private_nh.param("franka_state_topic", franka_state_topic,
                   franka_state_topic);
  TargetCapture capture(robot_profile);
  const ros::Subscriber state_subscriber = private_nh.subscribe(
      franka_state_topic, 1, &TargetCapture::stateCallback, &capture);
  (void)state_subscriber;

  const auto start = std::chrono::steady_clock::now();
  ros::WallRate loop_rate(1000.0);
  while (ros::ok() && !capture.ready() && !capture.failed()) {
    ros::spinOnce();
    const double elapsed =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start)
            .count();
    if (elapsed > kWaitTimeout) {
      ROS_FATAL("capture_benchmark_target: timeout waiting for 100 stationary "
                "FrankaState samples");
      return 1;
    }
    loop_rate.sleep();
  }

  if (capture.failed()) {
    ROS_FATAL_STREAM("capture_benchmark_target: " << capture.failureReason());
    return 1;
  }
  if (!capture.ready()) {
    ROS_FATAL("capture_benchmark_target: ROS stopped before target capture "
              "completed");
    return 1;
  }

  printTargetYaml(robot_profile.base_frame_id, capture.targetTransform());
  return 0;
}
