#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <space_assembly_common/se3_lie.h>

namespace space_assembly_planner {

/**
 * @brief SE(3) 轨迹采样结果。
 */
struct Se3TrajectorySample
{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
    space_assembly_common::se3_lie::Vector6d body_twist =
        space_assembly_common::se3_lie::Vector6d::Zero();
    space_assembly_common::se3_lie::Vector6d body_acceleration =
        space_assembly_common::se3_lie::Vector6d::Zero();
    bool finished = false;
};

/**
 * @brief 基于五次时间律的单段 SE(3) body-frame 相对轨迹。
 *
 * 轨迹形式为 T(t) = T_start * Exp(alpha(t) * delta_xi)，其中 delta_xi
 * 表达在起始 TCP body frame，顺序为 [x, y, z, rx, ry, rz]。
 */
class Se3QuinticTrajectory
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    /**
     * @brief 构造 SE(3) 五次轨迹。
     * @param start_transform 起始 TCP 位姿 T_O_T0。
     * @param delta_body 起始 TCP body frame 下的相对 SE(3) 位姿增量。
     * @param duration 轨迹持续时间，单位 s。
     */
    Se3QuinticTrajectory(const Eigen::Matrix4d& start_transform,
                         const space_assembly_common::se3_lie::Vector6d& delta_body,
                         double duration);

    /**
     * @brief 采样指定时刻的参考位姿和 body 速度/加速度。
     * @param time_from_start 从轨迹开始算起的时间，单位 s。
     * @return 对应时刻的轨迹采样结果；超过 duration 后返回终点且速度/加速度为零。
     */
    Se3TrajectorySample sample(double time_from_start) const;

    /**
     * @brief 获取轨迹持续时间。
     * @return 轨迹持续时间，单位 s。
     */
    double duration() const;

private:
    Eigen::Matrix4d start_transform_;
    space_assembly_common::se3_lie::Vector6d delta_body_;
    double duration_;
};

}  // namespace space_assembly_planner
