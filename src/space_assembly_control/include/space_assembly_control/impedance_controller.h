#pragma once

#include <cstdint>
#include <memory>
#include <string>

#include <Eigen/Core>

#include "space_assembly_control/impedance_algorithm.h"

namespace space_assembly_control {

// 迁移期间保留；controller 切换到固定期望 TCP 轴后删除。
enum class ComplianceFrame : std::uint8_t {
  kBase = 0,
  kTool = 1,
};

struct ComplianceFrameInput {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Eigen::Matrix3d current_rotation_base_tcp = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d desired_rotation_base_tcp = Eigen::Matrix3d::Identity();
  math::Matrix6d nominal_stiffness = math::Matrix6d::Identity();
  math::Matrix6d nominal_damping = math::Matrix6d::Identity();
  math::Vector6d feedforward_wrench_compliance_frame =
      math::Vector6d::Zero();
};

struct ComplianceFrameOutput {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  math::Matrix6d native_stiffness = math::Matrix6d::Identity();
  math::Matrix6d native_damping = math::Matrix6d::Identity();
  math::Vector6d native_feedforward_wrench = math::Vector6d::Zero();
};

class ComplianceFrameAdapter {
public:
  ComplianceFrameAdapter(ControllerType controller_type,
                         ComplianceFrame compliance_frame) noexcept;

  bool adapt(const ComplianceFrameInput &input,
             ComplianceFrameOutput *output) const noexcept;

private:
  using AdaptFunction = bool (*)(const ComplianceFrameInput &,
                                 ComplianceFrameOutput *) noexcept;

  const AdaptFunction adapt_function_;
};

/** @brief controller 选择轨迹采样后传给阻抗输入构造层的目标状态。 */
struct ImpedanceReference {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Eigen::Matrix4d desired_transform = Eigen::Matrix4d::Identity();
  math::Vector6d desired_body_twist = math::Vector6d::Zero();
  math::Vector6d desired_body_acceleration = math::Vector6d::Zero();
  // 固定表达在期望 attachment/TCP 坐标轴下。
  math::Vector6d feedforward_wrench_desired_tcp = math::Vector6d::Zero();
  // 迁移期间保留；全链路字段重命名后删除。
  math::Vector6d feedforward_wrench_compliance_frame =
      math::Vector6d::Zero();
  math::Vector7d q_nominal = math::Vector7d::Zero();
};

bool buildImpedanceInput(
    const math::ModelData &model, const ImpedanceReference &reference,
    const math::Matrix6d &nominal_stiffness,
    const math::Matrix6d &nominal_damping, double dt,
    const ComplianceFrameAdapter &adapter, ImpedanceInput *output) noexcept;

/**
 * @brief 将期望 attachment 轴参数转换到所选算法原生坐标并构造输入。
 */
bool buildImpedanceInput(
    const math::ModelData &model, const ImpedanceReference &reference,
    const math::Matrix6d &desired_tcp_stiffness,
    const math::Matrix6d &desired_tcp_damping, ControllerType controller_type,
    double dt, ImpedanceInput *output) noexcept;

struct AlgorithmProfile;

std::unique_ptr<ImpedanceAlgorithm>
makeImpedanceAlgorithm(const AlgorithmProfile &profile, std::string *detail);

} // namespace space_assembly_control
