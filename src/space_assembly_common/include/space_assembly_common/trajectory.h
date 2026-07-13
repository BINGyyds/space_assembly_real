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
  // 表达坐标由控制器启动时固定的 force_frame 决定。
  lie_group::Vector6d feedforward_wrench_compliance_frame =
      lie_group::Vector6d::Zero();
};

bool sample(const space_assembly_msgs::ReferenceTrajectory &trajectory,
            const ros::Time &time, double command_timeout,
            ReferenceTrajectorySample *output);

} // namespace reference_trajectory
} // namespace space_assembly_common
