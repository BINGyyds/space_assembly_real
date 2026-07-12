#include <gtest/gtest.h>

#include <stdexcept>

#include <space_assembly_common/transformations.h>
#include <space_assembly_runtime/trajectory/cartesian_trajectory_builder.h>
#include <space_assembly_runtime/trajectory/decoupled_trajectory.h>

namespace runtime = space_assembly_runtime;
namespace transformations = space_assembly_common::transformations;

TEST(DecoupledTrajectory, BodyTwistMatchesPoseFiniteDifference) {
  Eigen::Matrix4d start = Eigen::Matrix4d::Identity();
  start.block<3, 1>(0, 3) = Eigen::Vector3d(0.4, -0.2, 0.5);
  Eigen::Matrix4d goal = start;
  goal.block<3, 3>(0, 0) =
      Eigen::AngleAxisd(0.4, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  goal.block<3, 1>(0, 3) += Eigen::Vector3d(0.1, 0.05, -0.02);

  const runtime::DecoupledTrajectory trajectory({start, goal}, {2.0});
  constexpr double kTime = 0.8;
  constexpr double kDt = 1.0e-5;
  const auto sample = trajectory.sample(kTime);
  const auto before = trajectory.sample(kTime - kDt);
  const auto after = trajectory.sample(kTime + kDt);

  space_assembly_common::lie_group::Vector6d world_twist;
  world_twist.head<3>() =
      (after.transform.block<3, 1>(0, 3) - before.transform.block<3, 1>(0, 3)) /
      (2.0 * kDt);
  world_twist.tail<3>() = space_assembly_common::lie_group::logRotation(
                              after.transform.block<3, 3>(0, 0) *
                              before.transform.block<3, 3>(0, 0).transpose()) /
                          (2.0 * kDt);
  const auto expected = transformations::bodyGeometricTwistFromWorld(
      sample.transform, world_twist);
  EXPECT_TRUE(sample.body_twist.isApprox(expected, 1.0e-5));
}

TEST(CartesianTrajectoryBuilder,
     AddsConfiguredStartDelayAndStartsAtCurrentPose) {
  ros::Time::init();
  runtime::CartesianTrajectoryBuilderConfig config;
  config.base_frame_id = "test_base";
  config.trajectory_start_delay = 0.1;
  config.default_segment_durations = {2.0};

  runtime::CartesianTrajectoryRequest request;
  request.start_transform = Eigen::Matrix4d::Identity();
  request.command.command_id = "single_test";
  request.command.mode =
      space_assembly_msgs::TrajectoryCommand::MODE_SINGLE_CARTESIAN;
  request.command.target_type = space_assembly_msgs::TrajectoryCommand::
      TARGET_TYPE_RELATIVE_TO_CURRENT_TCP;
  request.command.relative_delta_body[0] = 0.02;

  ros::Time::setNow(ros::Time(5.0));
  const runtime::CartesianTrajectoryBuilder builder(config);
  const auto trajectory = builder.build(request);
  ASSERT_FALSE(trajectory.points.empty());
  EXPECT_EQ(trajectory.header.stamp, ros::Time(5.1));
  EXPECT_TRUE(transformations::transformFromPose(trajectory.points.front().pose)
                  .isApprox(request.start_transform, 1.0e-12));
}

TEST(CartesianTrajectoryBuilder, SpiralStartsAndReturnsAtRestAtCurrentPose) {
  ros::Time::init();
  runtime::CartesianTrajectoryBuilderConfig config;
  config.base_frame_id = "test_base";
  config.trajectory_dt = 0.01;

  runtime::CartesianTrajectoryRequest request;
  request.start_transform = Eigen::Matrix4d::Identity();
  request.start_transform.block<3, 1>(0, 3) = Eigen::Vector3d(0.4, -0.1, 0.5);
  request.command.command_id = "spiral_test";
  request.command.mode = space_assembly_msgs::TrajectoryCommand::MODE_PROFILE;
  request.profile = YAML::Load(R"(
mode: spiral_exploration
hold_last_point: true
spiral:
  approach_z: 0.01
  approach_duration: 0.5
  stage1_duration: 1.0
  stage2_duration: 1.0
  return_duration: 0.5
  stage1_z: 0.0
  stage2_z: -0.005
  stage1_radius: 0.01
  stage2_radius: 0.005
  spiral_frequency: 0.5
  stage1_rotation_amplitude: [0.0, 0.0, 0.0]
  stage2_rotation_amplitude: [0.0, 0.0, 0.0]
  rotation_frequency: [0.0, 0.0, 0.0]
  trajectory_dt: 0.01
)");

  const runtime::CartesianTrajectoryBuilder builder(config);
  const auto trajectory = builder.build(request);
  ASSERT_GT(trajectory.points.size(), 2U);

  const auto &first = trajectory.points.front();
  const auto &last = trajectory.points.back();
  EXPECT_TRUE(transformations::transformFromPose(first.pose)
                  .isApprox(request.start_transform, 1.0e-12));
  EXPECT_DOUBLE_EQ(first.body_twist.linear.x, 0.0);
  EXPECT_DOUBLE_EQ(first.body_twist.linear.y, 0.0);
  EXPECT_DOUBLE_EQ(first.body_twist.linear.z, 0.0);
  EXPECT_TRUE(transformations::transformFromPose(last.pose).isApprox(
      request.start_transform, 1.0e-9));
  EXPECT_NEAR(last.body_twist.linear.x, 0.0, 1.0e-9);
  EXPECT_NEAR(last.body_twist.linear.y, 0.0, 1.0e-9);
  EXPECT_NEAR(last.body_twist.linear.z, 0.0, 1.0e-9);

  for (std::size_t index = 1; index < trajectory.points.size(); ++index) {
    EXPECT_GT(trajectory.points[index].time_from_start.toSec(),
              trajectory.points[index - 1].time_from_start.toSec());
  }
}

TEST(CartesianTrajectoryBuilder, HoldKeepsCurrentPose) {
  runtime::CartesianTrajectoryBuilderConfig config;
  config.base_frame_id = "test_base";
  runtime::CartesianTrajectoryRequest request;
  request.start_transform = Eigen::Matrix4d::Identity();
  request.start_transform(1, 3) = 0.25;
  request.command.mode =
      space_assembly_msgs::TrajectoryCommand::MODE_HOLD_CURRENT_TCP;

  const auto trajectory =
      runtime::CartesianTrajectoryBuilder(config).build(request);
  ASSERT_FALSE(trajectory.points.empty());
  for (const auto &point : trajectory.points) {
    EXPECT_TRUE(transformations::transformFromPose(point.pose)
                    .isApprox(request.start_transform, 1.0e-12));
  }
}

TEST(CartesianTrajectoryBuilder,
     MultiCartesianVisitsConfiguredRelativeWaypoints) {
  runtime::CartesianTrajectoryBuilderConfig config;
  config.base_frame_id = "test_base";
  config.trajectory_dt = 0.01;
  runtime::CartesianTrajectoryRequest request;
  request.start_transform = Eigen::Matrix4d::Identity();
  request.command.mode = space_assembly_msgs::TrajectoryCommand::MODE_PROFILE;
  request.command.target_type = space_assembly_msgs::TrajectoryCommand::
      TARGET_TYPE_RELATIVE_TO_CURRENT_TCP;
  request.profile = YAML::Load(R"(
mode: multi_cartesian
prepend_current_pose: true
segment_durations: [0.5, 0.5]
waypoints:
  - position: [0.01, 0.0, 0.0]
    orientation: [0.0, 0.0, 0.0]
  - position: [0.02, 0.01, 0.0]
    orientation: [0.0, 0.0, 0.1]
)");

  const auto trajectory =
      runtime::CartesianTrajectoryBuilder(config).build(request);
  ASSERT_FALSE(trajectory.points.empty());
  EXPECT_TRUE(transformations::transformFromPose(trajectory.points.front().pose)
                  .isApprox(request.start_transform, 1.0e-12));
  const Eigen::Matrix4d final =
      transformations::transformFromPose(trajectory.points.back().pose);
  EXPECT_TRUE((final.block<3, 1>(0, 3).isApprox(
      Eigen::Vector3d(0.02, 0.01, 0.0), 1.0e-9)));
  EXPECT_NEAR(trajectory.points.back().body_twist.linear.x, 0.0, 1.0e-12);
  EXPECT_NEAR(trajectory.points.back().body_twist.angular.z, 0.0, 1.0e-12);
}

TEST(CartesianTrajectoryBuilder, CircleStartsAndReturnsAtCurrentPose) {
  runtime::CartesianTrajectoryBuilderConfig config;
  config.base_frame_id = "test_base";
  config.trajectory_dt = 0.01;
  runtime::CartesianTrajectoryRequest request;
  request.start_transform = Eigen::Matrix4d::Identity();
  request.command.mode = space_assembly_msgs::TrajectoryCommand::MODE_PROFILE;
  request.profile = YAML::Load(R"(
mode: circle_xy
circle:
  radius: 0.01
  approach_duration: 0.2
  duration: 0.4
  return_duration: 0.2
  revolutions: 1.0
  direction: ccw
  trajectory_dt: 0.01
)");

  const auto trajectory =
      runtime::CartesianTrajectoryBuilder(config).build(request);
  ASSERT_GT(trajectory.points.size(), 2U);
  EXPECT_TRUE(transformations::transformFromPose(trajectory.points.front().pose)
                  .isApprox(request.start_transform, 1.0e-12));
  EXPECT_TRUE(transformations::transformFromPose(trajectory.points.back().pose)
                  .isApprox(request.start_transform, 1.0e-9));
  EXPECT_NEAR(trajectory.points.front().body_twist.linear.x, 0.0, 1.0e-12);
  EXPECT_NEAR(trajectory.points.back().body_twist.linear.x, 0.0, 1.0e-12);
}

TEST(CartesianTrajectoryBuilder, RejectsEmptyBaseFrame) {
  runtime::CartesianTrajectoryBuilderConfig config;
  config.base_frame_id.clear();

  EXPECT_THROW(runtime::CartesianTrajectoryBuilder{config}, std::runtime_error);
}

int main(int argc, char **argv) {
  ros::Time::init();
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
