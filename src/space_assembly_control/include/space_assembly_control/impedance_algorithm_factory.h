#pragma once

#include <memory>
#include <string>

#include <Eigen/Core>

#include "space_assembly_control/impedance_algorithm.h"

namespace space_assembly_control {

/** @brief controller 选择轨迹采样后传给阻抗输入构造层的目标状态。 */
struct ImpedanceReference {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Eigen::Matrix4d desired_transform = Eigen::Matrix4d::Identity();
  math::Vector6d desired_body_twist = math::Vector6d::Zero();
  math::Vector6d desired_body_acceleration = math::Vector6d::Zero();
  // 固定表达在期望 attachment/TCP 坐标轴下。
  math::Vector6d feedforward_wrench_desired_tcp = math::Vector6d::Zero();
  math::Vector7d q_nominal = math::Vector7d::Zero();
};

/**
 * @brief 将期望 attachment 轴参数转换到所选算法原生坐标并构造输入。
 */
bool buildImpedanceInput(const math::ModelData &model,
                         const ImpedanceReference &reference,
                         const math::Matrix6d &desired_tcp_stiffness,
                         const math::Matrix6d &desired_tcp_damping,
                         ImpedanceAlgorithmType algorithm_type, double dt,
                         ImpedanceInput *output) noexcept;

struct AlgorithmProfile;

std::unique_ptr<ImpedanceAlgorithm>
makeImpedanceAlgorithm(const AlgorithmProfile &profile, std::string *detail);

} // namespace space_assembly_control
