#include <cmath>
#include <string>

#include <geometry_msgs/TransformStamped.h>
#include <gtest/gtest.h>
#include <ros/ros.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace {

constexpr char kEeFrame[] = "fixture_ee";
constexpr char kTcpFrame[] = "fixture_tcp";
constexpr double kTolerance = 1.0e-12;

TEST(RobotProfileStaticTf, LateListenerReceivesExactEeToTcpTransform) {
  // The publisher must use /tf_static latched semantics: construct the
  // listener only after the one-shot publication has already happened.
  ros::WallDuration(0.5).sleep();
  tf2_ros::Buffer buffer;
  tf2_ros::TransformListener listener(buffer);

  std::string detail;
  ASSERT_TRUE(buffer.canTransform(kEeFrame, kTcpFrame, ros::Time(0),
                                  ros::Duration(5.0), &detail))
      << detail;
  const geometry_msgs::TransformStamped transform =
      buffer.lookupTransform(kEeFrame, kTcpFrame, ros::Time(0));

  EXPECT_EQ(transform.header.frame_id, kEeFrame);
  EXPECT_EQ(transform.child_frame_id, kTcpFrame);
  EXPECT_NEAR(transform.transform.translation.x, 0.125, kTolerance);
  EXPECT_NEAR(transform.transform.translation.y, -0.25, kTolerance);
  EXPECT_NEAR(transform.transform.translation.z, 0.375, kTolerance);

  const double half_sqrt_two = std::sqrt(0.5);
  EXPECT_NEAR(transform.transform.rotation.x, 0.0, kTolerance);
  EXPECT_NEAR(transform.transform.rotation.y, 0.0, kTolerance);
  EXPECT_NEAR(transform.transform.rotation.z, half_sqrt_two, kTolerance);
  EXPECT_NEAR(transform.transform.rotation.w, half_sqrt_two, kTolerance);
}

} // namespace

int main(int argc, char **argv) {
  ros::init(argc, argv, "robot_profile_static_tf_rostest");
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
