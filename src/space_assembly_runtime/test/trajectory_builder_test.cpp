#include <gtest/gtest.h>

#include <ros/time.h>
#include <space_assembly_common/geometry.h>
#include <space_assembly_msgs/TrajectoryCommand.h>
#include <yaml-cpp/yaml.h>

#include "space_assembly_runtime/trajectory.h"

namespace {

namespace lie = space_assembly_common::lie_group;
namespace transformations = space_assembly_common::transformations;

space_assembly_runtime::CartesianTrajectoryRequest benchmarkRequest() {
  space_assembly_runtime::CartesianTrajectoryRequest request;
  request.command.mode =
      space_assembly_msgs::TrajectoryCommand::MODE_PROFILE;
  // 故意保留命令入口的相对目标默认值，验证 profile frame 能覆盖它。
  request.command.target_type = space_assembly_msgs::TrajectoryCommand::
      TARGET_TYPE_RELATIVE_TO_CURRENT_TCP;
  request.command.command_id = "benchmark_test";
  request.start_transform.setIdentity();
  request.start_transform.block<3, 1>(0, 3) =
      Eigen::Vector3d(0.4, 0.2, 0.5);
  request.start_transform.block<3, 3>(0, 0) =
      lie::expRotation(Eigen::Vector3d(0.2, -0.1, 0.3));
  request.profile = YAML::Load(R"(
mode: multi_cartesian
frame_id: panda_link0
orientation_type: rotation_vector
prepend_current_pose: true
hold_last_point: true
segment_durations: [2.0]
trajectory_dt: 0.1
waypoints:
  - position: [-0.107439320, -0.094432253, 0.235264111]
    orientation: [-0.037002647, -0.011199266, 0.287840776]
)");
  return request;
}

TEST(CartesianTrajectoryBuilderTest,
     BaseFrameProfileOverridesRelativeCommandTargetType) {
  space_assembly_runtime::CartesianTrajectoryBuilderConfig config;
  config.base_frame_id = "panda_link0";
  config.trajectory_start_delay = 0.0;

  const auto request = benchmarkRequest();
  const space_assembly_runtime::CartesianTrajectoryBuilder builder(config);
  const auto trajectory = builder.build(request);

  ASSERT_FALSE(trajectory.points.empty());
  EXPECT_EQ(trajectory.header.frame_id, "panda_link0");
  const Eigen::Matrix4d first =
      transformations::transformFromPose(trajectory.points.front().pose);
  const Eigen::Matrix4d last =
      transformations::transformFromPose(trajectory.points.back().pose);
  EXPECT_TRUE(first.isApprox(request.start_transform, 1.0e-12));
  EXPECT_TRUE((last.block<3, 1>(0, 3).isApprox(
      Eigen::Vector3d(-0.107439320, -0.094432253, 0.235264111), 1.0e-12)));
  EXPECT_TRUE((last.block<3, 3>(0, 0).isApprox(
      lie::expRotation(
          Eigen::Vector3d(-0.037002647, -0.011199266, 0.287840776)),
      1.0e-12)));
  EXPECT_NEAR(trajectory.points.back().time_from_start.toSec(), 2.0, 1.0e-12);
}

TEST(CartesianTrajectoryBuilderTest, RejectsUnknownAbsoluteProfileFrame) {
  space_assembly_runtime::CartesianTrajectoryBuilderConfig config;
  config.base_frame_id = "panda_link0";
  auto request = benchmarkRequest();
  request.profile["frame_id"] = "attachment";

  const space_assembly_runtime::CartesianTrajectoryBuilder builder(config);
  EXPECT_THROW(builder.build(request), std::runtime_error);
}

} // namespace

int main(int argc, char **argv) {
  ros::Time::init();
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
