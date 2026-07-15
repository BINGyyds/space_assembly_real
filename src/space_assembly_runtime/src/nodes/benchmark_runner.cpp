#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <utility>

#include <Eigen/Core>
#include <franka_msgs/Errors.h>
#include <franka_msgs/FrankaState.h>
#include <ros/ros.h>
#include <space_assembly_msgs/BenchmarkStatus.h>
#include <space_assembly_msgs/ControllerStatus.h>
#include <space_assembly_msgs/FtWrenchStamped.h>
#include <space_assembly_msgs/PlannerStatus.h>
#include <space_assembly_msgs/ReferenceTrajectory.h>
#include <space_assembly_msgs/TrajectoryCommand.h>
#include <std_msgs/Empty.h>

#include "space_assembly_common/geometry.h"
#include "space_assembly_common/robot_config.h"
#include "space_assembly_common/ros_utils.h"
#include "space_assembly_runtime/benchmark.h"

namespace benchmark = space_assembly_runtime::benchmark;
namespace tcp_frame = space_assembly_common::tcp_frame;
namespace transformations = space_assembly_common::transformations;

namespace {

constexpr const char *kDefaultRobotConfigRoot = "/space_assembly/config/robot";
constexpr const char *kDefaultExperimentConfigRoot =
    "/space_assembly/config/experiment";

volatile std::sig_atomic_t g_sigint_requested = 0;

void sigintHandler(int) { g_sigint_requested = 1; }

double steadyNowSeconds() {
  return std::chrono::duration<double>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

bool validPathToken(const std::string &value) {
  if (value.empty()) {
    return false;
  }
  return std::all_of(value.begin(), value.end(), [](unsigned char character) {
    return (character >= 'a' && character <= 'z') ||
           (character >= 'A' && character <= 'Z') ||
           (character >= '0' && character <= '9') || character == '_' ||
           character == '-';
  });
}

Eigen::Matrix<double, 7, 1>
jointPosition(const franka_msgs::FrankaState &state) {
  Eigen::Matrix<double, 7, 1> output;
  for (Eigen::Index index = 0; index < output.size(); ++index) {
    output[index] = state.q[static_cast<std::size_t>(index)];
  }
  return output;
}

bool robotStateHasError(const franka_msgs::FrankaState &state) {
  return state.robot_mode == franka_msgs::FrankaState::ROBOT_MODE_REFLEX ||
         state.robot_mode ==
             franka_msgs::FrankaState::ROBOT_MODE_USER_STOPPED ||
         state.current_errors != franka_msgs::Errors{};
}

geometry_msgs::Vector3 vectorMessage(const Eigen::Vector3d &value) {
  geometry_msgs::Vector3 output;
  output.x = value.x();
  output.y = value.y();
  output.z = value.z();
  return output;
}

std::uint8_t stateMessageValue(benchmark::TrialState state) {
  return static_cast<std::uint8_t>(state);
}

static_assert(static_cast<std::uint8_t>(benchmark::TrialState::kWaitingReady) ==
                  space_assembly_msgs::BenchmarkStatus::STATE_WAITING_READY,
              "Benchmark state message values must match the policy enum");
static_assert(static_cast<std::uint8_t>(benchmark::TrialState::kCheckingHome) ==
                  space_assembly_msgs::BenchmarkStatus::STATE_CHECKING_HOME,
              "Benchmark state message values must match the policy enum");
static_assert(
    static_cast<std::uint8_t>(benchmark::TrialState::kCapturingObservation) ==
        space_assembly_msgs::BenchmarkStatus::STATE_CAPTURING_OBSERVATION,
    "Benchmark state message values must match the policy enum");
static_assert(static_cast<std::uint8_t>(benchmark::TrialState::kExecuting) ==
                  space_assembly_msgs::BenchmarkStatus::STATE_EXECUTING,
              "Benchmark state message values must match the policy enum");
static_assert(static_cast<std::uint8_t>(benchmark::TrialState::kStabilizing) ==
                  space_assembly_msgs::BenchmarkStatus::STATE_STABILIZING,
              "Benchmark state message values must match the policy enum");
static_assert(static_cast<std::uint8_t>(benchmark::TrialState::kSuccess) ==
                  space_assembly_msgs::BenchmarkStatus::STATE_SUCCESS,
              "Benchmark state message values must match the policy enum");
static_assert(static_cast<std::uint8_t>(benchmark::TrialState::kFailed) ==
                  space_assembly_msgs::BenchmarkStatus::STATE_FAILED,
              "Benchmark state message values must match the policy enum");
static_assert(static_cast<std::uint8_t>(benchmark::TrialState::kAborted) ==
                  space_assembly_msgs::BenchmarkStatus::STATE_ABORTED,
              "Benchmark state message values must match the policy enum");

} // namespace

class BenchmarkRunner {
public:
  BenchmarkRunner(ros::NodeHandle node_handle,
                  ros::NodeHandle private_node_handle)
      : node_handle_(std::move(node_handle)),
        private_node_handle_(std::move(private_node_handle)),
        robot_profile_(loadRobotProfile(private_node_handle_)),
        configuration_(loadBenchmarkConfiguration(private_node_handle_)),
        evaluator_(configuration_.criteria) {
    loadParameters();
    validateConfiguration();
    configureRosInterfaces();
    decision_.state = benchmark::TrialState::kWaitingReady;
    trial_start_steady_time_ = steadyNowSeconds();
  }

  int run() {
    if (!waitForPreflight()) {
      publishTerminalWindow();
      return 0;
    }

    decision_.state = benchmark::TrialState::kCapturingObservation;
    const Eigen::Matrix4d transform_base_tcp = currentTcpTransform();
    const Eigen::Matrix4d transform_base_camera =
        transform_base_tcp * configuration_.transform_tcp_camera;
    targets_ = benchmark::computeBenchmarkTargets(
        transform_base_camera, configuration_.transform_base_true_target,
        *bias_, configuration_.approach_distance);
    targets_ready_ = true;
    publishStatus();
    publishTrajectoryCommand();

    const double trajectory_deadline =
        steadyNowSeconds() + configuration_.wait_timeout;
    ros::WallRate loop_rate(configuration_.status_publish_rate);
    while (ros::ok() && !trajectory_received_ && !decision_.terminal) {
      ros::spinOnce();
      handleManualAbort();
      handlePlannerRejection();
      if (!decision_.terminal && steadyNowSeconds() > trajectory_deadline) {
        abortTrial("planner_unavailable");
      }
      publishStatus();
      loop_rate.sleep();
    }

    while (ros::ok() && !decision_.terminal) {
      ros::spinOnce();
      handleManualAbort();
      handlePlannerRejection();
      if (!decision_.terminal && trajectory_received_) {
        updateEvaluation();
      }
      publishStatus();
      loop_rate.sleep();
    }
    publishTerminalWindow();
    return 0;
  }

private:
  static space_assembly_common::RobotKinematicsProfile
  loadRobotProfile(const ros::NodeHandle &private_node_handle) {
    std::string robot_config_root;
    private_node_handle.param<std::string>(
        "robot_config_root", robot_config_root, kDefaultRobotConfigRoot);
    ros::NodeHandle node_handle(robot_config_root);
    space_assembly_common::RobotKinematicsProfile profile;
    std::string detail;
    if (!space_assembly_common::loadRobotKinematicsProfile(node_handle,
                                                           &profile, &detail)) {
      throw std::runtime_error("benchmark_runner invalid robot.yaml: " +
                               detail);
    }
    return profile;
  }

  static benchmark::BenchmarkConfiguration
  loadBenchmarkConfiguration(const ros::NodeHandle &private_node_handle) {
    std::string experiment_config_root;
    private_node_handle.param<std::string>("experiment_config_root",
                                           experiment_config_root,
                                           kDefaultExperimentConfigRoot);
    ros::NodeHandle experiment_node(experiment_config_root);
    ros::NodeHandle node_handle(experiment_node, "benchmark");
    XmlRpc::XmlRpcValue value;
    if (!node_handle.getParam("", value)) {
      throw std::runtime_error(
          "benchmark_runner fixed benchmark config root is missing");
    }
    benchmark::BenchmarkConfiguration configuration;
    std::string detail;
    if (!benchmark::parseBenchmarkConfiguration(value, &configuration,
                                                &detail)) {
      throw std::runtime_error("benchmark_runner invalid benchmark config: " +
                               detail);
    }
    return configuration;
  }

  void loadParameters() {
    private_node_handle_.param<std::string>(
        "interface_namespace", interface_namespace_, "/space_assembly");
    private_node_handle_.param<std::string>("trial_id", trial_id_, "");
    private_node_handle_.param<std::string>("bias_id", bias_id_, "B00");
    int repeat_index = 0;
    private_node_handle_.param("repeat_index", repeat_index, repeat_index);
    if (repeat_index < 0) {
      throw std::invalid_argument("benchmark_runner repeat_index must be >= 0");
    }
    repeat_index_ = static_cast<std::uint32_t>(repeat_index);

    std::string detail;
    if (!space_assembly_common::makeInterfaceNames(
            interface_namespace_, &interface_names_, &detail)) {
      throw std::invalid_argument(
          "benchmark_runner invalid interface_namespace: " + detail);
    }
    bias_ = benchmark::findBias(configuration_, bias_id_);
  }

  void validateConfiguration() const {
    if (!validPathToken(trial_id_)) {
      throw std::invalid_argument("benchmark_runner trial_id must be a "
                                  "non-empty safe path token");
    }
    if (bias_ == nullptr) {
      throw std::invalid_argument("benchmark_runner unknown bias_id: " +
                                  bias_id_);
    }
    std::string detail;
    if (!benchmark::validateBenchmarkExecutionConfiguration(
            configuration_, robot_profile_, &detail)) {
      throw std::invalid_argument("benchmark_runner rejected execution: " +
                                  detail);
    }
  }

  void configureRosInterfaces() {
    ros::NodeHandle public_node_handle(interface_namespace_);
    state_subscriber_ = node_handle_.subscribe(
        "franka_states", 1, &BenchmarkRunner::stateCallback, this,
        ros::TransportHints().reliable().tcpNoDelay());
    wrench_subscriber_ = public_node_handle.subscribe(
        interface_names_.contact_wrench, 1, &BenchmarkRunner::wrenchCallback,
        this, ros::TransportHints().reliable().tcpNoDelay());
    controller_status_subscriber_ = public_node_handle.subscribe(
        interface_names_.controller_status, 1,
        &BenchmarkRunner::controllerStatusCallback, this,
        ros::TransportHints().reliable().tcpNoDelay());
    planner_status_subscriber_ = public_node_handle.subscribe(
        interface_names_.planner_status, 10,
        &BenchmarkRunner::plannerStatusCallback, this);
    trajectory_subscriber_ = public_node_handle.subscribe(
        interface_names_.trajectory, 1, &BenchmarkRunner::trajectoryCallback,
        this, ros::TransportHints().reliable().tcpNoDelay());
    benchmark_cancel_subscriber_ = public_node_handle.subscribe(
        interface_names_.benchmark_cancel, 1,
        &BenchmarkRunner::benchmarkCancelCallback, this);

    command_publisher_ =
        public_node_handle.advertise<space_assembly_msgs::TrajectoryCommand>(
            interface_names_.planner_command, 1, false);
    controller_cancel_publisher_ =
        public_node_handle.advertise<std_msgs::Empty>(
            interface_names_.controller_cancel, 1, false);
    status_publisher_ =
        public_node_handle.advertise<space_assembly_msgs::BenchmarkStatus>(
            interface_names_.benchmark_status, 1, true);
  }

  void stateCallback(const franka_msgs::FrankaStateConstPtr &message) {
    latest_state_ = *message;
    state_receipt_steady_time_ = steadyNowSeconds();
    has_state_ = true;
  }

  void
  wrenchCallback(const space_assembly_msgs::FtWrenchStampedConstPtr &message) {
    const Eigen::Vector3d force(message->wrench.force.x,
                                message->wrench.force.y,
                                message->wrench.force.z);
    latest_force_norm_ = force.norm();
    if (std::isfinite(latest_force_norm_)) {
      peak_force_norm_ = std::max(peak_force_norm_, latest_force_norm_);
    }
    wrench_receipt_steady_time_ = steadyNowSeconds();
    has_wrench_ = true;
  }

  void controllerStatusCallback(
      const space_assembly_msgs::ControllerStatusConstPtr &message) {
    latest_controller_status_ = *message;
    controller_receipt_steady_time_ = steadyNowSeconds();
    has_controller_status_ = true;
  }

  void plannerStatusCallback(
      const space_assembly_msgs::PlannerStatusConstPtr &message) {
    latest_planner_status_ = *message;
    planner_receipt_steady_time_ = steadyNowSeconds();
    has_planner_status_ = true;
  }

  void trajectoryCallback(
      const space_assembly_msgs::ReferenceTrajectoryConstPtr &message) {
    if (trajectory_received_ || !command_published_ ||
        message->trajectory_id != trial_id_) {
      return;
    }
    if (message->header.stamp.isZero() || message->points.empty() ||
        message->points.back().time_from_start.toSec() < 0.0) {
      abortTrial("invalid_trajectory");
      return;
    }
    const ros::Time ros_end =
        message->header.stamp + message->points.back().time_from_start;
    const double remaining =
        std::max(0.0, (ros_end - ros::Time::now()).toSec());
    const double trajectory_end_steady = steadyNowSeconds() + remaining;
    if (!evaluator_.startExecution(trajectory_end_steady)) {
      abortTrial("invalid_trajectory_time");
      return;
    }
    trajectory_received_ = true;
    decision_.state = benchmark::TrialState::kExecuting;
    ROS_INFO_STREAM("benchmark_runner: received trajectory `"
                    << message->trajectory_id << "`, remaining=" << remaining
                    << " s");
  }

  void benchmarkCancelCallback(const std_msgs::EmptyConstPtr &) {
    manual_abort_requested_ = true;
  }

  bool fresh(bool available, double receipt, double timeout, double now) const {
    return available && std::isfinite(receipt) && receipt <= now &&
           now - receipt <= timeout;
  }

  bool stateFresh(double now) const {
    if (!fresh(has_state_, state_receipt_steady_time_,
               configuration_.state_timeout, now) ||
        latest_state_.header.stamp.isZero() ||
        robotStateHasError(latest_state_)) {
      return false;
    }
    return jointPosition(latest_state_).allFinite() &&
           currentTcpTransform().allFinite();
  }

  bool wrenchFresh(double now) const {
    return fresh(has_wrench_, wrench_receipt_steady_time_,
                 configuration_.wrench_timeout, now) &&
           std::isfinite(latest_force_norm_);
  }

  bool controllerFresh(double now) const {
    return fresh(has_controller_status_, controller_receipt_steady_time_,
                 configuration_.controller_status_timeout, now);
  }

  bool plannerFresh(double now) const {
    return fresh(has_planner_status_, planner_receipt_steady_time_,
                 configuration_.planner_status_timeout, now);
  }

  bool controllerFault() const {
    return latest_controller_status_.hard_fault ||
           latest_controller_status_.stop_requested ||
           latest_controller_status_.state ==
               space_assembly_msgs::ControllerStatus::STATE_HARD_FAULT;
  }

  bool plannerReady() const {
    return latest_planner_status_.state == "idle" ||
           latest_planner_status_.state == "ready";
  }

  bool plannerRejectedCurrentCommand() const {
    return has_planner_status_ &&
           latest_planner_status_.active_command_id == trial_id_ &&
           latest_planner_status_.state == "error";
  }

  Eigen::Matrix4d currentTcpTransform() const {
    const Eigen::Matrix4d transform_base_ee =
        transformations::transformFromFrankaArray(latest_state_.O_T_EE);
    return tcp_frame::transformBaseTcp(transform_base_ee,
                                       robot_profile_.tcp.transform_ee_tcp);
  }

  bool preflightReady(double now) const {
    return stateFresh(now) && wrenchFresh(now) && controllerFresh(now) &&
           plannerFresh(now) && !controllerFault() && plannerReady() &&
           command_publisher_.getNumSubscribers() > 0U &&
           controller_cancel_publisher_.getNumSubscribers() > 0U &&
           status_publisher_.getNumSubscribers() > 0U &&
           benchmark::homeJointPositionMatches(
               jointPosition(latest_state_), robot_profile_.home_joint_position,
               configuration_.home_joint_tolerance) &&
           latest_force_norm_ <= configuration_.criteria.success_force_limit;
  }

  bool waitForPreflight() {
    const double deadline = steadyNowSeconds() + configuration_.wait_timeout;
    ros::WallRate loop_rate(configuration_.status_publish_rate);
    while (ros::ok() && !decision_.terminal) {
      ros::spinOnce();
      handleManualAbort();
      const double now = steadyNowSeconds();
      decision_.state = benchmark::TrialState::kCheckingHome;
      if (stateFresh(now) &&
          !benchmark::homeJointPositionMatches(
              jointPosition(latest_state_), robot_profile_.home_joint_position,
              configuration_.home_joint_tolerance)) {
        abortTrial("home_mismatch");
      } else if (wrenchFresh(now) &&
                 latest_force_norm_ >
                     configuration_.criteria.success_force_limit) {
        abortTrial("prestart_force_exceeded");
      } else if (controllerFresh(now) && controllerFault()) {
        abortTrial("controller_fault");
      } else if (preflightReady(now)) {
        return true;
      } else if (now > deadline) {
        abortTrial(preflightTimeoutReason(now));
      }
      publishStatus();
      loop_rate.sleep();
    }
    return false;
  }

  std::string preflightTimeoutReason(double now) const {
    if (!stateFresh(now)) {
      return "state_timeout";
    }
    if (!wrenchFresh(now)) {
      return "wrench_timeout";
    }
    if (!controllerFresh(now) ||
        controller_cancel_publisher_.getNumSubscribers() == 0U) {
      return "controller_unavailable";
    }
    if (!plannerFresh(now) || !plannerReady() ||
        command_publisher_.getNumSubscribers() == 0U) {
      return "planner_unavailable";
    }
    if (status_publisher_.getNumSubscribers() == 0U) {
      return "recorder_unavailable";
    }
    return "preflight_timeout";
  }

  void publishTrajectoryCommand() {
    space_assembly_msgs::TrajectoryCommand command;
    command.header.stamp = ros::Time::now();
    command.header.frame_id = robot_profile_.base_frame_id;
    command.command_id = trial_id_;
    command.mode = space_assembly_msgs::TrajectoryCommand::MODE_MULTI_CARTESIAN;
    command.target_type =
        space_assembly_msgs::TrajectoryCommand::TARGET_TYPE_ABSOLUTE;
    command.hold_last_point = true;
    command.waypoints.resize(2);
    command.waypoints[0].pose =
        transformations::poseFromTransform(targets_.transform_base_approach);
    command.waypoints[0].duration_from_previous =
        ros::Duration(configuration_.approach_duration);
    command.waypoints[1].pose = transformations::poseFromTransform(
        targets_.transform_base_estimated_target);
    command.waypoints[1].duration_from_previous =
        ros::Duration(configuration_.insertion_duration);
    command_publisher_.publish(command);
    command_published_ = true;
    ROS_INFO_STREAM("benchmark_runner: published trial `"
                    << trial_id_ << "`, bias=" << bias_id_);
  }

  void handleManualAbort() {
    if (manual_abort_requested_ || g_sigint_requested != 0) {
      abortTrial("manual_abort");
    }
  }

  void handlePlannerRejection() {
    if (!decision_.terminal && plannerRejectedCurrentCommand()) {
      abortTrial("planner_rejected");
    }
  }

  void updateEvaluation() {
    const double now = steadyNowSeconds();
    benchmark::TrialObservation observation;
    observation.steady_time = now;
    observation.state_valid = stateFresh(now);
    observation.wrench_valid = wrenchFresh(now);
    observation.controller_valid = controllerFresh(now);
    observation.planner_valid = plannerFresh(now);
    observation.controller_fault =
        observation.controller_valid && controllerFault();
    observation.planner_error = plannerRejectedCurrentCommand();
    observation.axial_error =
        observation.state_valid ? benchmark::computeAxialError(
                                      configuration_.transform_base_true_target,
                                      currentTcpTransform())
                                : 0.0;
    observation.force_norm =
        observation.wrench_valid ? latest_force_norm_ : 0.0;
    latest_axial_error_ = observation.axial_error;
    decision_ = evaluator_.update(observation);
    requestControllerCancelIfNeeded();
  }

  void abortTrial(const std::string &reason) {
    if (decision_.terminal) {
      return;
    }
    decision_ = evaluator_.abort(reason);
    requestControllerCancelIfNeeded();
    ROS_ERROR_STREAM("benchmark_runner: trial `" << trial_id_
                                                 << "` aborted: " << reason);
  }

  void requestControllerCancelIfNeeded() {
    if (decision_.request_cancel && !controller_cancel_published_) {
      controller_cancel_publisher_.publish(std_msgs::Empty{});
      controller_cancel_published_ = true;
    }
  }

  void publishStatus() {
    space_assembly_msgs::BenchmarkStatus message;
    message.header.stamp = ros::Time::now();
    message.header.frame_id = robot_profile_.base_frame_id;
    message.trial_id = trial_id_;
    message.bias_id = bias_id_;
    message.repeat_index = repeat_index_;
    message.state = stateMessageValue(decision_.state);
    message.terminal = decision_.terminal;
    message.success = decision_.success;
    message.failure_reason = decision_.failure_reason;
    message.elapsed_time =
        std::max(0.0, steadyNowSeconds() - trial_start_steady_time_);
    message.axial_error = latest_axial_error_;
    message.force_norm = latest_force_norm_;
    message.peak_force_norm = peak_force_norm_;
    message.stable_elapsed_time = decision_.stable_elapsed_time;
    message.bias_translation_camera = vectorMessage(bias_->translation_camera);
    message.bias_rpy_camera_deg = vectorMessage(bias_->rpy_camera_deg);
    message.true_target_pose = transformations::poseFromTransform(
        configuration_.transform_base_true_target);
    if (targets_ready_) {
      message.home_camera_target_distance =
          targets_.home_camera_target_distance;
      message.estimated_target_pose = transformations::poseFromTransform(
          targets_.transform_base_estimated_target);
    }
    status_publisher_.publish(message);
  }

  void publishTerminalWindow() {
    requestControllerCancelIfNeeded();
    const double deadline =
        steadyNowSeconds() + configuration_.terminal_publish_duration;
    ros::WallRate rate(configuration_.status_publish_rate);
    do {
      publishStatus();
      ros::spinOnce();
      rate.sleep();
    } while (ros::ok() && steadyNowSeconds() < deadline);
    ros::shutdown();
  }

  ros::NodeHandle node_handle_;
  ros::NodeHandle private_node_handle_;
  const space_assembly_common::RobotKinematicsProfile robot_profile_;
  const benchmark::BenchmarkConfiguration configuration_;
  benchmark::BenchmarkTrialEvaluator evaluator_;
  benchmark::TrialDecision decision_;
  const benchmark::BenchmarkBias *bias_ = nullptr;
  benchmark::BenchmarkTargets targets_;

  std::string interface_namespace_;
  space_assembly_common::InterfaceNames interface_names_;
  std::string trial_id_;
  std::string bias_id_;
  std::uint32_t repeat_index_ = 0;

  franka_msgs::FrankaState latest_state_;
  space_assembly_msgs::ControllerStatus latest_controller_status_;
  space_assembly_msgs::PlannerStatus latest_planner_status_;
  bool has_state_ = false;
  bool has_wrench_ = false;
  bool has_controller_status_ = false;
  bool has_planner_status_ = false;
  double state_receipt_steady_time_ = 0.0;
  double wrench_receipt_steady_time_ = 0.0;
  double controller_receipt_steady_time_ = 0.0;
  double planner_receipt_steady_time_ = 0.0;
  double latest_force_norm_ = 0.0;
  double peak_force_norm_ = 0.0;
  double latest_axial_error_ = 0.0;
  double trial_start_steady_time_ = 0.0;
  bool targets_ready_ = false;
  bool command_published_ = false;
  bool trajectory_received_ = false;
  bool controller_cancel_published_ = false;
  bool manual_abort_requested_ = false;

  ros::Subscriber state_subscriber_;
  ros::Subscriber wrench_subscriber_;
  ros::Subscriber controller_status_subscriber_;
  ros::Subscriber planner_status_subscriber_;
  ros::Subscriber trajectory_subscriber_;
  ros::Subscriber benchmark_cancel_subscriber_;
  ros::Publisher command_publisher_;
  ros::Publisher controller_cancel_publisher_;
  ros::Publisher status_publisher_;
};

int main(int argc, char **argv) {
  ros::init(argc, argv, "benchmark_runner", ros::init_options::NoSigintHandler);
  std::signal(SIGINT, sigintHandler);
  try {
    BenchmarkRunner runner(ros::NodeHandle{}, ros::NodeHandle{"~"});
    return runner.run();
  } catch (const std::exception &error) {
    ROS_FATAL_STREAM("benchmark_runner: " << error.what());
    return 1;
  }
}
