#pragma once

#include <array>

#include <franka/robot_state.h>
#include <franka_hw/franka_model_interface.h>

#include "space_assembly_control/control_types.h"

namespace space_assembly_control {
namespace math {

Vector7d arrayToVector7(const std::array<double, 7> &values);

Matrix6x7d arrayToMatrix6x7(const std::array<double, 42> &values);

/** @brief 将列主序的 16 维 libfranka 数组映射为 4x4 齐次变换矩阵。 */
Eigen::Matrix4d arrayToMatrix4(const std::array<double, 16> &values);

/** @brief 只整理位置导纳所需的 O_T_EE、关节速度和 body Jacobian。 */
KinematicData buildKinematicData(const franka::RobotState &robot_state,
                                 franka_hw::FrankaModelHandle &model_handle);

/** @brief 将最小运动学状态从 O_T_EE 固定变换到业务 TCP。 */
KinematicData
transformKinematicDataToTcp(const KinematicData &ee_data,
                            const Eigen::Matrix4d &transform_ee_tcp);

} // namespace math
} // namespace space_assembly_control
