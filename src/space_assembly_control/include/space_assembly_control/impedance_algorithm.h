#pragma once

#include <Eigen/Core>

#include "space_assembly_control/controller_types.h"
#include "space_assembly_control/franka_model.h"

namespace space_assembly_control {

struct ImpedanceInput {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  math::ModelData model;
  Eigen::Matrix4d desired_transform = Eigen::Matrix4d::Identity();
  math::Vector6d desired_body_twist = math::Vector6d::Zero();
  math::Vector6d desired_body_acceleration = math::Vector6d::Zero();
  math::Matrix6d native_stiffness = math::Matrix6d::Identity();
  math::Matrix6d native_damping = math::Matrix6d::Identity();
  math::Vector6d native_feedforward_wrench = math::Vector6d::Zero();
  math::Vector7d q_nominal = math::Vector7d::Zero();
  double dt = 0.001;
};

struct ImpedanceOutput {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  math::Vector7d torque = math::Vector7d::Zero();
  math::Vector6d error = math::Vector6d::Zero();
  math::Vector6d error_dot = math::Vector6d::Zero();
  math::Vector7d task_torque = math::Vector7d::Zero();
  math::Vector7d nullspace_torque = math::Vector7d::Zero();
  math::Vector6d jacobian_dot_q_dot = math::Vector6d::Zero();
};

class ImpedanceAlgorithm {
public:
  virtual ~ImpedanceAlgorithm() = default;
  virtual ControllerType type() const noexcept = 0;
  virtual void reset() noexcept = 0;
  virtual bool update(const ImpedanceInput &input,
                      ImpedanceOutput *output) noexcept = 0;
};

struct NullspaceParameters {
  double stiffness = 1.0;
  double damping = 0.5;
};

struct ClassicalAlgorithmConfig {
  NullspaceParameters nullspace;
  double pseudoinverse_damping = 1.0e-4;
  double jacobian_dot_cutoff_hz = 10.0;
};

struct Se3AlgorithmConfig {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  math::Matrix6d native_apparent_inertia = math::Matrix6d::Identity();
  NullspaceParameters nullspace;
  double pseudoinverse_damping = 1.0e-4;
  double operational_space_damping = 1.0e-4;
  double jacobian_dot_cutoff_hz = 10.0;
};

} // namespace space_assembly_control
