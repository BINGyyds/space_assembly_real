#pragma once

// 非实时七关节 PTP 规划：TCP 位姿 IK、模型一致性检查和期望 TCP 轨迹生成。

#include <string>
#include <vector>

#include <Eigen/Core>
#include <kdl/chain.hpp>
#include <space_assembly_msgs/ReferenceTrajectory.h>

namespace space_assembly_runtime {

using JointVector7d = Eigen::Matrix<double, 7, 1>;

struct JointPtpPlannerConfig {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  std::string base_frame_id;
  std::string kinematic_tip_frame_id;
  std::vector<std::string> joint_names;
  Eigen::Matrix4d transform_ee_tcp = Eigen::Matrix4d::Identity();
  JointVector7d position_lower = JointVector7d::Constant(-1.0);
  JointVector7d position_upper = JointVector7d::Constant(1.0);
  double model_position_tolerance = 0.005;
  double model_orientation_tolerance = 0.02;
};

/**
 * @brief 使用 robot_description 中的 KDL chain 求解 TCP 目标并生成关节 PTP。
 *
 * 该类只在 planner ROS 回调中运行，不进入 1 kHz 控制周期。
 */
class JointPtpPlanner {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  JointPtpPlanner(const std::string &robot_description,
                  JointPtpPlannerConfig config);

  /** 检查 KDL FK 与 Franka state 报告的当前 TCP 是否一致。 */
  bool modelMatches(const JointVector7d &joint_position,
                    const Eigen::Matrix4d &observed_transform_base_tcp,
                    std::string *detail) const;

  /** 用 seed 保持当前冗余构型，求解给定 base_T_TCP 的关节位置。 */
  bool solve(const JointVector7d &seed,
             const Eigen::Matrix4d &transform_base_tcp, JointVector7d *solution,
             std::string *detail) const;

  /**
   * 将 q_start -> q_goal 的五次时间律经 FK 转成完整 TCP 参考时间轴。
   * 输出包含 t=0 和 t=duration；controller 将其作为普通 TCP 轨迹，经
   * 导纳、DLS 和关节参考积分执行。
   */
  bool appendReference(const JointVector7d &q_start,
                       const JointVector7d &q_goal, double duration,
                       double trajectory_dt,
                       space_assembly_msgs::ReferenceTrajectory *trajectory,
                       std::string *detail) const;

private:
  bool forwardKinematics(const JointVector7d &joint_position,
                         Eigen::Matrix4d *transform_base_tcp) const;

  JointPtpPlannerConfig config_;
  KDL::Chain chain_;
};

} // namespace space_assembly_runtime
