#include <gtest/gtest.h>

#include <space_assembly_common/reference_trajectory_sampler.h>
#include <space_assembly_common/transformations.h>

namespace sampler = space_assembly_common::reference_trajectory;
namespace transformations = space_assembly_common::transformations;

namespace {

space_assembly_msgs::ReferenceTrajectory makeTrajectory() {
  space_assembly_msgs::ReferenceTrajectory trajectory;
  trajectory.header.stamp = ros::Time(10.0);
  trajectory.hold_last_point = true;

  space_assembly_msgs::ReferenceTrajectoryPoint start;
  start.time_from_start = ros::Duration(0.0);
  start.pose.orientation.w = 1.0;
  start.body_twist.linear.x = 0.0;

  space_assembly_msgs::ReferenceTrajectoryPoint end = start;
  end.time_from_start = ros::Duration(2.0);
  end.pose.position.x = 2.0;
  end.body_twist.linear.x = 2.0;
  trajectory.points = {start, end};
  return trajectory;
}

} // namespace

TEST(ReferenceTrajectorySampler, HoldsFirstPointBeforeStartStamp) {
  const auto trajectory = makeTrajectory();
  sampler::ReferenceTrajectorySample sample;
  ASSERT_TRUE(sampler::sample(trajectory, ros::Time(9.9), 0.25, &sample));
  EXPECT_DOUBLE_EQ(sample.elapsed, 0.0);
  EXPECT_NEAR(sample.transform(0, 3), 0.0, 1.0e-12);
}

TEST(ReferenceTrajectorySampler, InterpolatesPoseAndBodyTwist) {
  const auto trajectory = makeTrajectory();
  sampler::ReferenceTrajectorySample sample;
  ASSERT_TRUE(sampler::sample(trajectory, ros::Time(11.0), 0.25, &sample));
  EXPECT_DOUBLE_EQ(sample.elapsed, 1.0);
  EXPECT_NEAR(sample.transform(0, 3), 1.0, 1.0e-12);
  EXPECT_NEAR(sample.body_twist.x(), 1.0, 1.0e-12);
}

TEST(ReferenceTrajectorySampler, HoldsLastPointWhenRequested) {
  const auto trajectory = makeTrajectory();
  sampler::ReferenceTrajectorySample sample;
  ASSERT_TRUE(sampler::sample(trajectory, ros::Time(20.0), 0.25, &sample));
  EXPECT_NEAR(sample.transform(0, 3), 2.0, 1.0e-12);
}

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
