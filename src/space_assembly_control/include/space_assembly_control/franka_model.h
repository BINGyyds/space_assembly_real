#pragma once

#include <array>
#include <cstddef>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <franka/robot_state.h>
#include <franka_hw/franka_model_interface.h>
#include <space_assembly_common/geometry.h>

namespace space_assembly_control {
namespace math {

constexpr std::size_t kJointDof = 7;
constexpr std::size_t kTaskDof = space_assembly_common::lie_group::kTaskDof;

using Vector7d = Eigen::Matrix<double, 7, 1>;
using Vector6d = space_assembly_common::lie_group::Vector6d;
using Matrix6d = space_assembly_common::lie_group::Matrix6d;
using Matrix6x7d = Eigen::Matrix<double, 6, 7>;
using Matrix7x6d = Eigen::Matrix<double, 7, 6>;

/**
 * @brief 关节位置导纳每周期需要的最小运动学状态。
 *
 * 该结构只保留 TCP 位姿、body Jacobian 和 body twist，避免位置控制实时路径
 * 计算或复制不参与命令的动力学量。
 */
struct KinematicData {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Matrix6x7d body_jacobian = Matrix6x7d::Zero();
  Vector6d body_twist = Vector6d::Zero();
  Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
};

Vector7d arrayToVector7(const std::array<double, 7> &values);

Matrix6x7d arrayToMatrix6x7(const std::array<double, 42> &values);

/**
 * @brief 将列主序的 16 维 libfranka 数组映射为 4x4 齐次变换矩阵。
 */
Eigen::Matrix4d arrayToMatrix4(const std::array<double, 16> &values);

/** @brief 只整理位置导纳所需的 O_T_EE、关节速度和 body Jacobian。 */
KinematicData buildKinematicData(const franka::RobotState &robot_state,
                                 franka_hw::FrankaModelHandle &model_handle);

/** @brief 将最小运动学状态从 O_T_EE 固定变换到业务 TCP。 */
KinematicData
transformKinematicDataToTcp(const KinematicData &ee_data,
                            const Eigen::Matrix4d &transform_ee_tcp);

bool allFinite(const Vector7d &values);

bool allFinite(const KinematicData &data) noexcept;

} // namespace math
} // namespace space_assembly_control
