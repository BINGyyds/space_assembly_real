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

/** @brief 从 libfranka 状态构造业务 attachment 的最小运动学状态。 */
KinematicData
buildAttachmentKinematicData(const franka::RobotState &robot_state,
                             franka_hw::FrankaModelHandle &model_handle,
                             const Eigen::Matrix4d &transform_ee_attachment);

} // namespace math
} // namespace space_assembly_control
