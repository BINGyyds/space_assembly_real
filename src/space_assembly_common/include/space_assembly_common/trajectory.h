#pragma once

#include "space_assembly_common/geometry.h"

// 参考轨迹采样。
#include <Eigen/Core>
#include <ros/time.h>
#include <space_assembly_msgs/ReferenceTrajectory.h>


namespace space_assembly_common {
namespace reference_trajectory {

struct ReferenceTrajectorySample {
  double elapsed = 0.0;
  Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
  lie_group::Vector6d body_twist = lie_group::Vector6d::Zero();
  lie_group::Vector6d body_acceleration = lie_group::Vector6d::Zero();
  bool has_feedforward_wrench = false;
  // 前馈 wrench 表达在该采样点的期望 TCP 坐标系中。
  lie_group::Vector6d feedforward_wrench_desired_tcp =
      lie_group::Vector6d::Zero();
};

bool sample(const space_assembly_msgs::ReferenceTrajectory &trajectory,
            const ros::Time &time, double command_timeout,
            ReferenceTrajectorySample *output);

} // namespace reference_trajectory
} // namespace space_assembly_common
