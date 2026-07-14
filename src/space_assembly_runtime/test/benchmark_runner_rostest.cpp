#include <gtest/gtest.h>

#include <atomic>
#include <cstdint>
#include <mutex>

#include <franka_msgs/FrankaState.h>
#include <ros/ros.h>
#include <space_assembly_msgs/BenchmarkStatus.h>
#include <space_assembly_msgs/ControllerStatus.h>
#include <space_assembly_msgs/FtWrenchStamped.h>
#include <space_assembly_msgs/PlannerStatus.h>
#include <space_assembly_msgs/ReferenceTrajectory.h>
#include <space_assembly_msgs/TrajectoryCommand.h>
#include <std_msgs/Empty.h>

namespace {

class BenchmarkRunnerRosTest : public testing::Test {
 protected:
  void SetUp() override {
    state_publisher_ =
        node_handle_.advertise<franka_msgs::FrankaState>("/test/franka_states", 1);
    wrench_publisher_ =
        node_handle_.advertise<space_assembly_msgs::FtWrenchStamped>(
            "/space_assembly/ft_sensor/contact_wrench", 1);
    controller_status_publisher_ =
        node_handle_.advertise<space_assembly_msgs::ControllerStatus>(
            "/space_assembly/control/status", 1);
    planner_status_publisher_ =
        node_handle_.advertise<space_assembly_msgs::PlannerStatus>(
            "/space_assembly/planner/status", 1);
    trajectory_publisher_ =
        node_handle_.advertise<space_assembly_msgs::ReferenceTrajectory>(
            "/space_assembly/control/trajectory", 1);

    command_subscriber_ = node_handle_.subscribe(
        "/space_assembly/planner/command", 1,
        &BenchmarkRunnerRosTest::commandCallback, this);
    cancel_subscriber_ = node_handle_.subscribe(
        "/space_assembly/control/cancel", 10,
        &BenchmarkRunnerRosTest::cancelCallback, this);
    status_subscriber_ = node_handle_.subscribe(
        "/space_assembly/benchmark/status", 10,
        &BenchmarkRunnerRosTest::statusCallback, this);

    publish_timer_ = node_handle_.createTimer(
        ros::Duration(0.01), &BenchmarkRunnerRosTest::publishTimerCallback, this);
    spinner_.start();
  }

  void TearDown() override {
    publish_timer_.stop();
    spinner_.stop();
  }

  void commandCallback(
      const space_assembly_msgs::TrajectoryCommandConstPtr &message) {
    std::lock_guard<std::mutex> lock(mutex_);
    latest_command_ = *message;
    ++command_count_;
    if (!trajectory_ready_) {
      trajectory_.header.stamp = ros::Time::now() + ros::Duration(0.05);
      trajectory_.header.frame_id = "panda_link0";
      trajectory_.trajectory_id = message->command_id;
      trajectory_.hold_last_point = true;
      trajectory_.points.resize(2);
      trajectory_.points[0].pose.orientation.w = 1.0;
      trajectory_.points[0].time_from_start = ros::Duration(0.0);
      trajectory_.points[1].pose.orientation.w = 1.0;
      trajectory_.points[1].time_from_start = ros::Duration(0.1);
      trajectory_ready_ = true;
    }
  }

  void cancelCallback(const std_msgs::EmptyConstPtr &) { ++cancel_count_; }

  void statusCallback(
      const space_assembly_msgs::BenchmarkStatusConstPtr &message) {
    if (!message->terminal) {
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    terminal_status_ = *message;
    terminal_received_ = true;
  }

  void publishTimerCallback(const ros::TimerEvent &) {
    const ros::Time now = ros::Time::now();

    franka_msgs::FrankaState state;
    state.header.stamp = now;
    state.robot_mode = franka_msgs::FrankaState::ROBOT_MODE_MOVE;
    for (std::size_t index = 0; index < state.O_T_EE.size(); ++index) {
      state.O_T_EE[index] = 0.0;
    }
    state.O_T_EE[0] = 1.0;
    state.O_T_EE[5] = 1.0;
    state.O_T_EE[10] = 1.0;
    state.O_T_EE[15] = 1.0;
    state_publisher_.publish(state);

    space_assembly_msgs::FtWrenchStamped wrench;
    wrench.header.stamp = now;
    wrench.header.frame_id = "attachment";
    wrench.source_frame_number = ++source_frame_number_;
    wrench_publisher_.publish(wrench);

    space_assembly_msgs::ControllerStatus controller_status;
    controller_status.header.stamp = now;
    controller_status.state =
        space_assembly_msgs::ControllerStatus::STATE_HOLD;
    controller_status.fault_code =
        space_assembly_msgs::ControllerStatus::FAULT_NONE;
    controller_status_publisher_.publish(controller_status);

    space_assembly_msgs::PlannerStatus planner_status;
    planner_status.header.stamp = now;
    planner_status.state = "idle";
    planner_status.progress = 0.0F;
    planner_status_publisher_.publish(planner_status);

    std::lock_guard<std::mutex> lock(mutex_);
    if (trajectory_ready_ && trajectory_publisher_.getNumSubscribers() > 0U) {
      trajectory_publisher_.publish(trajectory_);
    }
  }

  ros::NodeHandle node_handle_;
  ros::AsyncSpinner spinner_{2};
  ros::Timer publish_timer_;
  ros::Publisher state_publisher_;
  ros::Publisher wrench_publisher_;
  ros::Publisher controller_status_publisher_;
  ros::Publisher planner_status_publisher_;
  ros::Publisher trajectory_publisher_;
  ros::Subscriber command_subscriber_;
  ros::Subscriber cancel_subscriber_;
  ros::Subscriber status_subscriber_;

  std::mutex mutex_;
  space_assembly_msgs::TrajectoryCommand latest_command_;
  space_assembly_msgs::ReferenceTrajectory trajectory_;
  space_assembly_msgs::BenchmarkStatus terminal_status_;
  bool trajectory_ready_{false};
  std::atomic<bool> terminal_received_{false};
  std::atomic<int> command_count_{0};
  std::atomic<int> cancel_count_{0};
  std::uint64_t source_frame_number_{0U};
};

TEST_F(BenchmarkRunnerRosTest, PublishesOneCommandAndSucceedsOnAlignedInputs) {
  const ros::WallTime deadline = ros::WallTime::now() + ros::WallDuration(5.0);
  while (ros::ok() && !terminal_received_ && ros::WallTime::now() < deadline) {
    ros::WallDuration(0.01).sleep();
  }

  ASSERT_TRUE(terminal_received_);
  EXPECT_EQ(1, command_count_);
  EXPECT_GE(cancel_count_.load(), 1);

  std::lock_guard<std::mutex> lock(mutex_);
  EXPECT_EQ("benchmark_B00_r0", latest_command_.command_id);
  EXPECT_EQ(space_assembly_msgs::TrajectoryCommand::MODE_MULTI_CARTESIAN,
            latest_command_.mode);
  EXPECT_EQ(space_assembly_msgs::TrajectoryCommand::TARGET_TYPE_ABSOLUTE,
            latest_command_.target_type);
  EXPECT_EQ(2U, latest_command_.waypoints.size());
  EXPECT_EQ(space_assembly_msgs::BenchmarkStatus::STATE_SUCCESS,
            terminal_status_.state);
  EXPECT_TRUE(terminal_status_.terminal);
  EXPECT_TRUE(terminal_status_.success);
  EXPECT_EQ("none", terminal_status_.failure_reason);
}

} // namespace

int main(int argc, char **argv) {
  ros::init(argc, argv, "benchmark_runner_rostest");
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
