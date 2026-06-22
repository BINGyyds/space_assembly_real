#include "on_orbit_control/lib_class.h"

#include <algorithm>
#include <cmath>

#include <Eigen/SVD>

namespace on_orbit_control {
namespace control {

}  // namespace control

namespace math {

using control::CartesianReference;
using control::FrankaModelData;
using control::ImpedanceMatrices;
using control::Matrix6d;
using control::Matrix6x7d;
using control::Matrix7d;
using control::Matrix7x6d;
using control::TrackingError6d;
using control::Vector6d;
using control::Vector7d;
using control::VelocityProjectionConfig;

namespace {

Matrix7d regularizeMass(const Matrix7d& mass) {
  return 0.5 * (mass + mass.transpose());
}

Eigen::Vector3d clampSymmetric(const Eigen::Vector3d& value, double limit) {
  if (!std::isfinite(limit) || limit <= 0.0) {
    return value;
  }
  return value.cwiseMax(Eigen::Vector3d::Constant(-limit))
      .cwiseMin(Eigen::Vector3d::Constant(limit));
}

double leftJacobianInverseQuadraticCoeff(double theta) {
  const double theta2 = theta * theta;
  if (theta < 1e-4) {
    const double theta4 = theta2 * theta2;
    const double theta6 = theta4 * theta2;
    // Bernoulli-series expansion of J^{-1} = I - 0.5*A + c(theta)*A^2.
    return (1.0 / 12.0) + (theta2 / 720.0) + (theta4 / 30240.0) + (theta6 / 1209600.0);
  }

  const double half_theta = 0.5 * theta;
  return (1.0 - (half_theta / std::tan(half_theta))) / theta2;
}

}  // namespace

FrankaModelData buildModelData(const franka::RobotState& robot_state,
                               franka_hw::FrankaModelHandle& model_handle) {
  FrankaModelData data;
  data.q = Eigen::Map<const Vector7d>(robot_state.q.data());
  data.dq = Eigen::Map<const Vector7d>(robot_state.dq.data());
  data.tau_ext = Eigen::Map<const Vector7d>(robot_state.tau_ext_hat_filtered.data());
  data.tau_commanded = Eigen::Map<const Vector7d>(robot_state.tau_J_d.data());
  data.mass = arrayToMatrix7(model_handle.getMass());
  data.coriolis = arrayToVector7(model_handle.getCoriolis());
  data.gravity = arrayToVector7(model_handle.getGravity());
  data.jacobian = arrayToMatrix6x7(model_handle.getZeroJacobian(franka::Frame::kEndEffector));
  data.jacobian_body = arrayToMatrix6x7(model_handle.getBodyJacobian(franka::Frame::kEndEffector));
  data.F_T_EE = robot_state.F_T_EE;
  data.EE_T_K = robot_state.EE_T_K;

  const Eigen::Affine3d pose = arrayToAffine(model_handle.getPose(franka::Frame::kEndEffector));
  data.position = pose.translation();
  data.orientation = canonicalizeQuaternion(Eigen::Quaterniond(pose.linear()));
  data.twist = data.jacobian * data.dq;
  data.body_twist = data.jacobian_body * data.dq;

  return data;
}

Vector7d arrayToVector7(const std::array<double, 7>& values) {
  return Eigen::Map<const Vector7d>(values.data());
}

Vector6d arrayToVector6(const std::array<double, 6>& values) {
  return Eigen::Map<const Vector6d>(values.data());
}

std::array<double, 7> vectorToArray(const Vector7d& values) {
  std::array<double, 7> result{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
  for (size_t i = 0; i < result.size(); ++i) {
    result[i] = values[static_cast<Eigen::Index>(i)];
  }
  return result;
}

std::array<double, 6> vectorToArray(const Vector6d& values) {
  std::array<double, 6> result{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
  for (size_t i = 0; i < result.size(); ++i) {
    result[i] = values[static_cast<Eigen::Index>(i)];
  }
  return result;
}

Matrix7d arrayToMatrix7(const std::array<double, 49>& values) {
  return Eigen::Map<const Matrix7d>(values.data());
}

Matrix6x7d arrayToMatrix6x7(const std::array<double, 42>& values) {
  return Eigen::Map<const Matrix6x7d>(values.data());
}

Eigen::Affine3d arrayToAffine(const std::array<double, 16>& values) {
  return Eigen::Affine3d(Eigen::Matrix4d::Map(values.data()));
}

Eigen::Matrix4d makePoseMatrix(const Eigen::Vector3d& position, const Eigen::Quaterniond& orientation) {
  Eigen::Matrix4d pose = Eigen::Matrix4d::Identity();
  pose.topLeftCorner<3, 3>() = orientation.toRotationMatrix();
  pose.topRightCorner<3, 1>() = position;
  return pose;
}

Eigen::Quaterniond canonicalizeQuaternion(const Eigen::Quaterniond& quaternion) {
  Eigen::Quaterniond normalized = quaternion;
  if (normalized.norm() < 1e-9) {
    return Eigen::Quaterniond::Identity();
  }
  normalized.normalize();
  if (normalized.w() < 0.0) {
    normalized.coeffs() *= -1.0;
  }
  return normalized;
}

Eigen::Quaterniond normalizedQuaternion(double x, double y, double z, double w) {
  return canonicalizeQuaternion(Eigen::Quaterniond(w, x, y, z));
}

Eigen::Matrix3d Skew(const Eigen::Vector3d& w) {
  Eigen::Matrix3d W;
  W <<     0.0, -w.z(),  w.y(),
        w.z(),     0.0, -w.x(),
       -w.y(),  w.x(),     0.0;
  return W;
}

Eigen::Vector3d LogSO3(const Eigen::Matrix3d& R) {
  const double trace = R.trace();
  double cos_theta = 0.5 * (trace - 1.0);
  cos_theta = std::min(1.0, std::max(-1.0, cos_theta));

  const double theta = std::acos(cos_theta);
  Eigen::Vector3d phi = Eigen::Vector3d::Zero();

  if (theta < 1e-12) {
    phi << (R(2, 1) - R(1, 2)),
           (R(0, 2) - R(2, 0)),
           (R(1, 0) - R(0, 1));
    return 0.5 * phi;
  }

  constexpr double kPi = 3.14159265358979323846;
  if (kPi - theta < 1e-6) {
    const Eigen::Matrix3d A = 0.5 * (R + Eigen::Matrix3d::Identity());
    Eigen::Index idx = 0;
    A.diagonal().maxCoeff(&idx);

    Eigen::Vector3d axis = Eigen::Vector3d::Zero();
    axis(idx) = std::sqrt(std::max(0.0, A(idx, idx)));

    const Eigen::Index j = (idx + 1) % 3;
    const Eigen::Index k = (idx + 2) % 3;
    if (axis(idx) > 1e-12) {
      axis(j) = A(j, idx) / axis(idx);
      axis(k) = A(k, idx) / axis(idx);
    }

    axis.normalize();
    return theta * axis;
  }

  phi << (R(2, 1) - R(1, 2)),
         (R(0, 2) - R(2, 0)),
         (R(1, 0) - R(0, 1));
  return phi * (theta / (2.0 * std::sin(theta)));
}

Eigen::Vector3d R_to_so3(const Eigen::Matrix3d& R) {
  return LogSO3(R);
}

Vector6d T_to_se3(const Eigen::Matrix4d& T) {
  const Eigen::Vector3d p = T.block<3, 1>(0, 3);
  const Eigen::Matrix3d R = T.block<3, 3>(0, 0);
  const Eigen::Vector3d phi = LogSO3(R);

  const double theta = phi.norm();
  const Eigen::Matrix3d A = Skew(phi);

  Eigen::Matrix3d J_inv = Eigen::Matrix3d::Identity();
  J_inv -= 0.5 * A;
  J_inv += leftJacobianInverseQuadraticCoeff(theta) * (A * A);

  Vector6d xi = Vector6d::Zero();
  xi.head<3>() = J_inv * p;
  xi.tail<3>() = phi;
  return xi;
}

Vector6d desiredBodyTwist(const CartesianReference& reference) {
  if (reference.has_body_twist) {
    return reference.body_twist;
  }
  return Vector6d::Zero();
}

Vector6d desiredBodyAcceleration(const CartesianReference& reference) {
  if (reference.has_body_acceleration) {
    return reference.body_acceleration;
  }
  return Vector6d::Zero();
}

TrackingError6d computeDecoupledWorldTrackingError(const FrankaModelData& model_data,
                                                   const CartesianReference& reference,
                                                   double translational_clip,
                                                   double rotational_clip) {
  TrackingError6d error;

  if (reference.has_pose) {
    error.pose.head<3>() =
        clampSymmetric(model_data.position - reference.position, translational_clip);

    const Eigen::Matrix3d R = model_data.orientation.toRotationMatrix();
    const Eigen::Matrix3d Rd = reference.orientation.toRotationMatrix();
    error.pose.tail<3>() =
        clampSymmetric(LogSO3(R * Rd.transpose()), rotational_clip);
  }

  error.twist = model_data.twist;
  return error;
}

Vector6d computeUnifiedBodyPoseError(const FrankaModelData& model_data,
                                     const CartesianReference& reference) {
  if (!reference.has_pose) {
    return Vector6d::Zero();
  }

  const Eigen::Matrix4d current_pose = makePoseMatrix(model_data.position, model_data.orientation);
  const Eigen::Matrix4d desired_pose = makePoseMatrix(reference.position, reference.orientation);
  return T_to_se3(desired_pose.inverse() * current_pose);
}

TrackingError6d computeUnifiedBodyTrackingError(const FrankaModelData& model_data,
                                                const CartesianReference& reference) {
  TrackingError6d error;
  error.pose = computeUnifiedBodyPoseError(model_data, reference);
  error.twist = model_data.body_twist - desiredBodyTwist(reference);
  return error;
}

ImpedanceMatrices createImpedanceMatrices(const Eigen::Vector3d& translational_stiffness,
                                          const Eigen::Vector3d& rotational_stiffness,
                                          const Eigen::Vector3d& translational_damping,
                                          const Eigen::Vector3d& rotational_damping) {
  ImpedanceMatrices matrices;
  matrices.stiffness.topLeftCorner<3, 3>() = translational_stiffness.asDiagonal();
  matrices.stiffness.bottomRightCorner<3, 3>() = rotational_stiffness.asDiagonal();
  matrices.damping.topLeftCorner<3, 3>() = translational_damping.asDiagonal();
  matrices.damping.bottomRightCorner<3, 3>() = rotational_damping.asDiagonal();
  return matrices;
}

Matrix6d makeDiagonalTaskMatrix(double translational_value, double rotational_value) {
  Matrix6d matrix = Matrix6d::Zero();
  matrix.topLeftCorner<3, 3>() = Eigen::Vector3d::Constant(translational_value).asDiagonal();
  matrix.bottomRightCorner<3, 3>() = Eigen::Vector3d::Constant(rotational_value).asDiagonal();
  return matrix;
}

Matrix6d computeOperationalSpaceInertia(const Matrix6x7d& jacobian,
                                        const Matrix7d& mass,
                                        double damping) {
  const Matrix7d mass_inverse = regularizeMass(mass).ldlt().solve(Matrix7d::Identity());
  const Matrix6d lambda_inverse = jacobian * mass_inverse * jacobian.transpose() +
                                  damping * Matrix6d::Identity();
  return lambda_inverse.ldlt().solve(Matrix6d::Identity());
}

Matrix7x6d computeMassWeightedPseudoInverse(const Matrix6x7d& jacobian,
                                            const Matrix7d& mass,
                                            double damping) {
  const Matrix7d mass_inverse = regularizeMass(mass).ldlt().solve(Matrix7d::Identity());
  const Matrix6d lambda_inverse = jacobian * mass_inverse * jacobian.transpose() +
                                  damping * Matrix6d::Identity();
  return mass_inverse * jacobian.transpose() *
         lambda_inverse.ldlt().solve(Matrix6d::Identity());
}

Matrix7x6d computeDampedPseudoInverse(const Matrix6x7d& jacobian,
                                      double damping) {
  const Matrix6d regularized = jacobian * jacobian.transpose() + damping * Matrix6d::Identity();
  return jacobian.transpose() * regularized.ldlt().solve(Matrix6d::Identity());
}

Matrix7d computeNullspaceProjector(const Matrix6x7d& jacobian,
                                   const Matrix7x6d& pseudo_inverse) {
  return Matrix7d::Identity() - pseudo_inverse * jacobian;
}

Vector6d estimateCartesianWrench(const Matrix6x7d& jacobian,
                                 const Vector7d& joint_torque,
                                 double damping) {
  const Matrix6d regularized = jacobian * jacobian.transpose() + damping * Matrix6d::Identity();
  return -regularized.ldlt().solve(jacobian * joint_torque);
}

double computeContactAlpha(const Vector6d& wrench,
                           double wrench_gain,
                           double max_alpha) {
  if (wrench_gain <= 0.0 || max_alpha <= 0.0) {
    return 0.0;
  }

  const double scaled_energy = wrench_gain * wrench.squaredNorm();
  const double alpha = std::tanh(scaled_energy);
  return std::max(0.0, std::min(alpha, max_alpha));
}

double computeManipulability(const Matrix6x7d& jacobian) {
  const Matrix6d jjt = jacobian * jacobian.transpose();
  return std::sqrt(std::max(jjt.determinant(), 1e-12));
}

double computeSigmaMin(const Matrix6x7d& jacobian) {
  Eigen::JacobiSVD<Eigen::MatrixXd> svd(jacobian, Eigen::ComputeThinU | Eigen::ComputeThinV);
  return svd.singularValues()(svd.singularValues().size() - 1);
}

Vector7d computeSigmaMinGradient(const Vector7d& q_current,
                                 const FrankaModelData& model_data,
                                 const franka_hw::FrankaModelHandle& model_handle,
                                 double delta_q) {
  Vector7d gradient = Vector7d::Zero();
  if (delta_q <= 0.0) {
    return gradient;
  }

  for (Eigen::Index i = 0; i < static_cast<Eigen::Index>(control::kJointDof); ++i) {
    Vector7d q_plus = q_current;
    Vector7d q_minus = q_current;
    q_plus[i] += delta_q;
    q_minus[i] -= delta_q;

    const Matrix6x7d jacobian_plus =
        arrayToMatrix6x7(model_handle.getBodyJacobian(franka::Frame::kEndEffector,
                                                      vectorToArray(q_plus),
                                                      model_data.F_T_EE,
                                                      model_data.EE_T_K));
    const Matrix6x7d jacobian_minus =
        arrayToMatrix6x7(model_handle.getBodyJacobian(franka::Frame::kEndEffector,
                                                      vectorToArray(q_minus),
                                                      model_data.F_T_EE,
                                                      model_data.EE_T_K));

    gradient[i] = (computeSigmaMin(jacobian_plus) - computeSigmaMin(jacobian_minus)) / (2.0 * delta_q);
  }

  return gradient;
}

Vector7d projectTaskTwistToJointVelocity(const Matrix6x7d& jacobian,
                                         const Matrix7d& mass,
                                         const Vector6d& desired_twist,
                                         const Vector7d& joint_position,
                                         const Vector7d& joint_velocity,
                                         const Vector7d* desired_joint_position,
                                         const VelocityProjectionConfig& config) {
  const Matrix7x6d pseudo_inverse =
      computeMassWeightedPseudoInverse(jacobian, mass, config.pseudoinverse_damping);
  const Matrix7d nullspace = computeNullspaceProjector(jacobian, pseudo_inverse);

  Vector7d command = pseudo_inverse * desired_twist;
  command -= config.nullspace_damping * nullspace * joint_velocity;

  if (desired_joint_position != nullptr) {
    command += config.nullspace_stiffness * nullspace * (*desired_joint_position - joint_position);
  }

  return command;
}

Vector7d clampJointVelocity(const Vector7d& joint_velocity, double limit) {
  Vector7d clamped = joint_velocity;
  for (Eigen::Index i = 0; i < clamped.size(); ++i) {
    clamped[i] = std::max(-limit, std::min(clamped[i], limit));
  }
  return clamped;
}

Vector7d buildVelocityTrackingTorque(const FrankaModelData& model_data,
                                     const Vector7d& desired_joint_velocity,
                                     double velocity_feedback_gain) {
  return model_data.coriolis + velocity_feedback_gain * (desired_joint_velocity - model_data.dq);
}

Vector7d saturateTorqueRate(const Vector7d& desired_joint_torque,
                            const Vector7d& previous_joint_torque,
                            double max_delta_torque) {
  if (max_delta_torque <= 0.0) {
    return desired_joint_torque;
  }

  Vector7d saturated = desired_joint_torque;
  for (Eigen::Index i = 0; i < saturated.size(); ++i) {
    const double delta = desired_joint_torque[i] - previous_joint_torque[i];
    saturated[i] = previous_joint_torque[i] +
                   std::max(-max_delta_torque, std::min(delta, max_delta_torque));
  }
  return saturated;
}

}  // namespace math
}  // namespace on_orbit_control
