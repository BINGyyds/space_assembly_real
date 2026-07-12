#include <string>

#include <Eigen/Geometry>
#include <geometry_msgs/TransformStamped.h>
#include <ros/ros.h>
#include <space_assembly_common/robot_profile.h>
#include <tf2_ros/static_transform_broadcaster.h>

int main(int argc, char **argv) {
  ros::init(argc, argv, "robot_profile_static_tf_publisher");
  ros::NodeHandle private_node_handle("~");

  std::string robot_config_ns;
  if (!private_node_handle.getParam("robot_config_ns", robot_config_ns)) {
    ROS_FATAL("robot_profile_static_tf_publisher: required private parameter "
              "`robot_config_ns` is missing");
    return 1;
  }

  std::string detail;
  if (!space_assembly_common::validateAbsoluteRobotConfigNamespace(
          robot_config_ns, &detail)) {
    ROS_FATAL_STREAM(
        "robot_profile_static_tf_publisher: invalid `robot_config_ns`: "
        << detail);
    return 1;
  }

  ros::NodeHandle robot_profile_node_handle(robot_config_ns);
  space_assembly_common::RobotKinematicsProfile robot_profile;
  if (!space_assembly_common::loadRobotKinematicsProfile(
          robot_profile_node_handle, &robot_profile, &detail)) {
    ROS_FATAL_STREAM(
        "robot_profile_static_tf_publisher: failed to load robot profile from `"
        << robot_config_ns << "`: " << detail);
    return 1;
  }

  const Eigen::Matrix4d &transform_ee_tcp =
      robot_profile.tcp.transform_ee_tcp;
  Eigen::Quaterniond quaternion(transform_ee_tcp.block<3, 3>(0, 0));
  quaternion.normalize();
  if (quaternion.w() < 0.0) {
    quaternion.coeffs() *= -1.0;
  }

  geometry_msgs::TransformStamped transform;
  transform.header.stamp = ros::Time::now();
  transform.header.frame_id = robot_profile.ee_frame_id;
  transform.child_frame_id = robot_profile.tcp.frame_id;
  transform.transform.translation.x = transform_ee_tcp(0, 3);
  transform.transform.translation.y = transform_ee_tcp(1, 3);
  transform.transform.translation.z = transform_ee_tcp(2, 3);
  transform.transform.rotation.x = quaternion.x();
  transform.transform.rotation.y = quaternion.y();
  transform.transform.rotation.z = quaternion.z();
  transform.transform.rotation.w = quaternion.w();

  tf2_ros::StaticTransformBroadcaster broadcaster;
  broadcaster.sendTransform(transform);
  ROS_INFO_STREAM("robot_profile_static_tf_publisher: published "
                  << transform.header.frame_id << " -> "
                  << transform.child_frame_id << " from `" << robot_config_ns
                  << "`");
  ros::spin();
  return 0;
}
