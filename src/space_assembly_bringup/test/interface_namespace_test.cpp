#include <atomic>
#include <string>

#include <gtest/gtest.h>
#include <ros/ros.h>
#include <std_msgs/Empty.h>

#include "space_assembly_common/interface_names.h"

namespace common = space_assembly_common;

namespace {

std::atomic<bool> message_received{false};

void trajectoryCallback(const std_msgs::EmptyConstPtr &) {
  message_received.store(true);
}

TEST(InterfaceNamespaceRostest,
     CrossPrivateNamespaceProbesResolveSamePublicTrajectory) {
  ros::NodeHandle private_nh("~");
  ros::NodeHandle planner_private_nh(private_nh, "planner");
  ros::NodeHandle controller_private_nh(private_nh, "controller");
  EXPECT_NE(planner_private_nh.getNamespace(),
            controller_private_nh.getNamespace());

  std::string planner_interface_namespace;
  std::string controller_interface_namespace;
  ASSERT_TRUE(planner_private_nh.getParam("interface_namespace",
                                         planner_interface_namespace));
  ASSERT_TRUE(controller_private_nh.getParam("interface_namespace",
                                            controller_interface_namespace));

  common::InterfaceNames planner_names;
  common::InterfaceNames controller_names;
  std::string detail;
  ASSERT_TRUE(common::makeInterfaceNames(planner_interface_namespace,
                                         &planner_names, &detail))
      << detail;
  ASSERT_TRUE(common::makeInterfaceNames(controller_interface_namespace,
                                         &controller_names, &detail))
      << detail;

  ros::NodeHandle planner_public_nh(planner_interface_namespace);
  ros::NodeHandle controller_public_nh(controller_interface_namespace);
  EXPECT_EQ(planner_names.trajectory, controller_names.trajectory);
  EXPECT_EQ(planner_names.trajectory,
            planner_public_nh.resolveName("control/trajectory"));
  EXPECT_EQ(controller_names.trajectory,
            controller_public_nh.resolveName("control/trajectory"));

  const ros::Subscriber controller_subscriber =
      controller_public_nh.subscribe<std_msgs::Empty>(
          controller_names.trajectory, 1, trajectoryCallback);
  const ros::Publisher planner_publisher =
      planner_public_nh.advertise<std_msgs::Empty>(planner_names.trajectory, 1,
                                                   true);
  EXPECT_EQ(controller_subscriber.getTopic(), controller_names.trajectory);
  EXPECT_EQ(planner_publisher.getTopic(), planner_names.trajectory);

  for (int attempt = 0;
       attempt < 200 && planner_publisher.getNumSubscribers() == 0U;
       ++attempt) {
    ros::spinOnce();
    ros::WallDuration(0.01).sleep();
  }
  ASSERT_GT(planner_publisher.getNumSubscribers(), 0U);

  message_received.store(false);
  planner_publisher.publish(std_msgs::Empty{});
  for (int attempt = 0; attempt < 200 && !message_received.load(); ++attempt) {
    ros::spinOnce();
    ros::WallDuration(0.01).sleep();
  }
  EXPECT_TRUE(message_received.load());
}

}  // namespace

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  ros::init(argc, argv, "interface_namespace_rostest");
  return RUN_ALL_TESTS();
}
