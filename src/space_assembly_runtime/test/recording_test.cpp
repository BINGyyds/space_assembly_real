#include <gtest/gtest.h>

#include <space_assembly_runtime/recording/recording_utils.h>

namespace recording = space_assembly_runtime::recording;

TEST(RecordingUtils, InterpolatesThresholdCrossing) {
  recording::ContactSample previous;
  previous.valid = true;
  previous.stamp = ros::Time(1.0);
  previous.force_norm = 2.0;
  previous.transform(0, 3) = 0.1;
  previous.wrench.fx = 2.0;

  recording::ContactSample current;
  current.valid = true;
  current.stamp = ros::Time(1.02);
  current.force_norm = 6.0;
  current.transform(0, 3) = 0.2;
  current.wrench.fx = 6.0;

  const recording::ContactBoundary boundary =
      recording::interpolateContactBoundary(previous, current, 4.0);
  EXPECT_DOUBLE_EQ(boundary.alpha, 0.5);
  EXPECT_NEAR(boundary.stamp.toSec(), 1.01, 1.0e-12);
  EXPECT_NEAR(boundary.transform(0, 3), 0.15, 1.0e-12);
  EXPECT_NEAR(boundary.force_norm, 4.0, 1.0e-12);
  EXPECT_NEAR(boundary.wrench.fx, 4.0, 1.0e-12);
}

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
