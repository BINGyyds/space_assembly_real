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
using Matrix7d = Eigen::Matrix<double, 7, 7>;
using Matrix6d = space_assembly_common::lie_group::Matrix6d;
using Matrix6x7d = Eigen::Matrix<double, 6, 7>;
using Matrix7x6d = Eigen::Matrix<double, 7, 6>;

/**
 * @brief 每个 1 kHz 控制周期从 Franka state/model handle 整理出的动力学数据。
 */
struct ModelData {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Vector7d q = Vector7d::Zero();
  Vector7d dq = Vector7d::Zero();
  Vector7d coriolis = Vector7d::Zero();
  Vector7d tau_ext = Vector7d::Zero();
  Vector7d tau_commanded = Vector7d::Zero();
  Matrix7d mass = Matrix7d::Identity();
  Matrix6x7d jacobian = Matrix6x7d::Zero();
  Matrix6x7d body_jacobian = Matrix6x7d::Zero();
  Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
  Vector6d twist = Vector6d::Zero();
  Vector6d body_twist = Vector6d::Zero();
  bool robot_mode_move = false;
  bool has_robot_error = false;
  double control_command_success_rate = 1.0;
};

/**
 * @brief 关节位置导纳每周期需要的最小运动学状态。
 *
 * 该结构不包含质量矩阵、Coriolis 和 base Jacobian，避免位置控制实时路径
 * 计算不参与关节位置命令的动力学量。
 */
struct KinematicData {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Vector7d q = Vector7d::Zero();
  Vector7d dq = Vector7d::Zero();
  Vector7d q_commanded = Vector7d::Zero();
  Vector7d tau_ext = Vector7d::Zero();
  Matrix6x7d body_jacobian = Matrix6x7d::Zero();
  Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
  Vector6d body_twist = Vector6d::Zero();
  bool robot_mode_move = false;
  bool has_robot_error = false;
  double control_command_success_rate = 1.0;
};

Vector7d arrayToVector7(const std::array<double, 7> &values);

Matrix7d arrayToMatrix7(const std::array<double, 49> &values);

Matrix6x7d arrayToMatrix6x7(const std::array<double, 42> &values);

/**
 * @brief 将列主序的 16 维 libfranka 数组映射为 4x4 齐次变换矩阵。
 */
Eigen::Matrix4d arrayToMatrix4(const std::array<double, 16> &values);

std::array<double, 7> vectorToArray7(const Vector7d &values);

/**
 * @brief 从 Franka state/model handle 整理当前控制周期的关节量、动力学量、
 * O_T_EE body Jacobian 与末端位姿。
 */
ModelData buildModelData(const franka::RobotState &robot_state,
                         franka_hw::FrankaModelHandle &model_handle);

/** @brief 只整理位置导纳所需的 Franka 关节状态、O_T_EE 和 body Jacobian。 */
KinematicData buildKinematicData(const franka::RobotState &robot_state,
                                 franka_hw::FrankaModelHandle &model_handle);

/**
 * @brief 用固定变换 T_E_T 将 kEndEffector/O_T_EE 模型数据换算到 TCP；
 * 输出 pose、body Jacobian 与 body twist 均在 TCP 坐标系表达。
 */
ModelData transformModelDataToTcp(const ModelData &ee_model_data,
                                  const Eigen::Matrix4d &transform_ee_tcp);

/** @brief 将最小运动学状态从 O_T_EE 固定变换到业务 TCP。 */
KinematicData
transformKinematicDataToTcp(const KinematicData &ee_data,
                            const Eigen::Matrix4d &transform_ee_tcp);

/** 限制相邻周期的统一力矩增量；仅保留给非安全关键离线工具使用。 */
Vector7d saturateTorqueRate(const Vector7d &desired, const Vector7d &previous,
                            double max_delta_torque);

/** 对向量执行统一绝对值限幅；实时控制器使用逐轴 TorqueSafetyGuard。 */
Vector7d clampAbs(const Vector7d &values, double limit);

bool allFinite(const Vector7d &values);

bool allFinite(const ModelData &data) noexcept;

bool allFinite(const KinematicData &data) noexcept;

} // namespace math
} // namespace space_assembly_control
