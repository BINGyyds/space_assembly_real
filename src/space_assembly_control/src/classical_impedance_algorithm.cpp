#include "space_assembly_control/classical_impedance_algorithm.h"

#include <algorithm>
#include <cmath>

#include <space_assembly_common/lie_group.h>

namespace space_assembly_control {

namespace lie = space_assembly_common::lie_group;

namespace {

Eigen::Vector3d clampSymmetric(const Eigen::Vector3d& value, double limit)
{
    if (!std::isfinite(limit) || limit <= 0.0) {
        return value;
    }
    return value.cwiseMax(Eigen::Vector3d::Constant(-limit))
        .cwiseMin(Eigen::Vector3d::Constant(limit));
}

math::Matrix7d regularizeMass(const math::Matrix7d& mass)
{
    return 0.5 * (mass + mass.transpose());
}

math::Matrix7x6d computeMassWeightedPseudoInverse(const math::Matrix6x7d& jacobian,
                                                  const math::Matrix7d& mass,
                                                  double damping)
{
    const math::Matrix7d mass_inverse = regularizeMass(mass).ldlt().solve(math::Matrix7d::Identity());
    const math::Matrix6d lambda_inverse =
        jacobian * mass_inverse * jacobian.transpose() +
        std::max(0.0, damping) * math::Matrix6d::Identity();
    return mass_inverse * jacobian.transpose() *
           lambda_inverse.ldlt().solve(math::Matrix6d::Identity());
}

math::Matrix7d computeTorqueNullspaceProjector(const math::Matrix6x7d& jacobian,
                                               const math::Matrix7x6d& pseudo_inverse)
{
    return math::Matrix7d::Identity() - jacobian.transpose() * pseudo_inverse.transpose();
}

}  // 匿名命名空间

void ClassicalImpedanceAlgorithm::reset() {}

bool ClassicalImpedanceAlgorithm::update(const ImpedanceInput& input, ImpedanceOutput& output)
{
    output = ImpedanceOutput{};

    const Eigen::Vector3d position = input.model.transform.block<3, 1>(0, 3);
    const Eigen::Vector3d desired_position = input.desired_transform.block<3, 1>(0, 3);
    const Eigen::Matrix3d rotation = input.model.transform.block<3, 3>(0, 0);
    const Eigen::Matrix3d desired_rotation = input.desired_transform.block<3, 3>(0, 0);

    output.error.head<3>() =
        clampSymmetric(position - desired_position, input.parameters.translational_error_clip);
    output.error.tail<3>() =
        clampSymmetric(lie::logRotation(rotation * desired_rotation.transpose()),
                       input.parameters.rotational_error_clip);

    const math::Vector6d desired_twist =
        lie::adjoint(input.desired_transform) * input.desired_body_twist;
    output.error_dot = input.model.twist - desired_twist;

    const math::Vector6d task_wrench =
        -input.parameters.stiffness * output.error -
        input.parameters.damping * output.error_dot +
        input.parameters.wrench_feedforward_scale * input.desired_external_wrench;
    output.tau_task = input.model.jacobian.transpose() * task_wrench;

    const math::Matrix7x6d pseudo_inverse =
        computeMassWeightedPseudoInverse(input.model.jacobian,
                                         input.model.mass,
                                         input.parameters.pseudoinverse_damping);
    const math::Matrix7d null_projector =
        computeTorqueNullspaceProjector(input.model.jacobian, pseudo_inverse);
    const math::Vector7d tau_null_base =
        -input.parameters.nullspace_stiffness * (input.model.q - input.q_nominal) -
        input.parameters.nullspace_damping * input.model.dq;
    output.tau_null = null_projector * tau_null_base;

    output.torque = output.tau_task + input.model.coriolis + output.tau_null;
    return true;
}

}  // 命名空间 space_assembly_control
