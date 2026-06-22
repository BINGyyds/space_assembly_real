#pragma once

#include <array>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <franka/robot_state.h>
#include <franka_hw/franka_model_interface.h>

namespace on_orbit_control {
namespace control {

constexpr size_t kJointDof = 7;
constexpr size_t kTaskDof  = 6;

using Vector7d   = Eigen::Matrix<double, 7, 1>;
using Vector6d   = Eigen::Matrix<double, 6, 1>;
using Matrix7d   = Eigen::Matrix<double, 7, 7>;
using Matrix6d   = Eigen::Matrix<double, 6, 6>;
using Matrix6x7d = Eigen::Matrix<double, 6, 7>;
using Matrix7x6d = Eigen::Matrix<double, 7, 6>;

struct FrankaModelData
{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    Vector7d                q             = Vector7d::Zero();
    Vector7d                dq            = Vector7d::Zero();
    Vector7d                coriolis      = Vector7d::Zero();
    Vector7d                gravity       = Vector7d::Zero();
    Vector7d                tau_ext       = Vector7d::Zero();
    Vector7d                tau_commanded = Vector7d::Zero();
    Matrix7d                mass          = Matrix7d::Identity();
    Matrix6x7d              jacobian      = Matrix6x7d::Zero();
    Matrix6x7d              jacobian_body = Matrix6x7d::Zero();
    Eigen::Vector3d         position      = Eigen::Vector3d::Zero();
    Eigen::Quaterniond      orientation   = Eigen::Quaterniond::Identity();
    Vector6d                twist         = Vector6d::Zero();
    Vector6d                body_twist    = Vector6d::Zero();
    std::array<double, 16>  F_T_EE{};
    std::array<double, 16>  EE_T_K{};
};

struct CartesianReference
{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    bool has_pose              = false;
    bool has_twist             = false;
    bool has_acceleration      = false;
    bool has_body_twist        = false;
    bool has_body_acceleration = false;
    bool has_wrench            = false;
    bool has_joint_position    = false;

    Eigen::Vector3d    position          = Eigen::Vector3d::Zero();
    Eigen::Quaterniond orientation       = Eigen::Quaterniond::Identity();
    Vector6d           twist             = Vector6d::Zero();
    Vector6d           acceleration      = Vector6d::Zero();
    Vector6d           body_twist        = Vector6d::Zero();
    Vector6d           body_acceleration = Vector6d::Zero();
    Vector6d           wrench            = Vector6d::Zero();
    Vector7d           joint_position    = Vector7d::Zero();
};

struct TrackingError6d
{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    // Pose error is represented as the current pose relative to the desired pose.
    Vector6d pose  = Vector6d::Zero();
    // Twist error is represented as current twist minus desired twist.
    Vector6d twist = Vector6d::Zero();
};

struct ImpedanceMatrices
{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    Matrix6d stiffness = Matrix6d::Zero();
    Matrix6d damping   = Matrix6d::Zero();
};

struct VelocityProjectionConfig
{
    double pseudoinverse_damping = 1e-4;
    double nullspace_damping     = 0.0;
    double nullspace_stiffness   = 0.0;
};

}   // namespace control

namespace math {

/** @brief Build aggregated model data from the current Franka robot state and model handle. */
control::FrankaModelData buildModelData(const franka::RobotState& robot_state,
                                        franka_hw::FrankaModelHandle& model_handle);

/** @brief Convert a 7-element array into a joint-space vector. */
control::Vector7d arrayToVector7(const std::array<double, 7>& values);

/** @brief Convert a 6-element array into a task-space vector. */
control::Vector6d arrayToVector6(const std::array<double, 6>& values);

/** @brief Convert a joint-space vector into a 7-element array. */
std::array<double, 7> vectorToArray(const control::Vector7d& values);

/** @brief Convert a task-space vector into a 6-element array. */
std::array<double, 6> vectorToArray(const control::Vector6d& values);

/** @brief Convert a flattened 7x7 column-major array into an Eigen matrix. */
control::Matrix7d arrayToMatrix7(const std::array<double, 49>& values);

/** @brief Convert a flattened 6x7 column-major array into an Eigen matrix. */
control::Matrix6x7d arrayToMatrix6x7(const std::array<double, 42>& values);

/** @brief Convert a flattened homogeneous transform array into an affine transform. */
Eigen::Affine3d arrayToAffine(const std::array<double, 16>& values);

/** @brief Construct a homogeneous pose matrix from position and quaternion orientation. */
Eigen::Matrix4d makePoseMatrix(const Eigen::Vector3d& position, const Eigen::Quaterniond& orientation);

/** @brief Normalize a quaternion and flip its sign so the scalar component is non-negative. */
Eigen::Quaterniond canonicalizeQuaternion(const Eigen::Quaterniond& quaternion);

/** @brief Build a normalized quaternion from xyzw components. */
Eigen::Quaterniond normalizedQuaternion(double x, double y, double z, double w);

/** @brief Construct the skew-symmetric matrix of a 3D vector. */
Eigen::Matrix3d Skew(const Eigen::Vector3d& w);

/** @brief Compute the logarithm map from SO(3) into its rotation-vector form. */
Eigen::Vector3d LogSO3(const Eigen::Matrix3d& R);

/** @brief Convert a rotation matrix into its so(3) vector representation. */
Eigen::Vector3d R_to_so3(const Eigen::Matrix3d& R);

/** @brief Convert a homogeneous transform into its se(3) twist coordinates. */
control::Vector6d T_to_se3(const Eigen::Matrix4d& T);

/** @brief Select the desired body-frame twist from a Cartesian reference. */
control::Vector6d desiredBodyTwist(const control::CartesianReference& reference);

/** @brief Select the desired body-frame acceleration from a Cartesian reference. */
control::Vector6d desiredBodyAcceleration(const control::CartesianReference& reference);

/** @brief Compute decoupled world-frame tracking errors for impedance control. */
control::TrackingError6d computeDecoupledWorldTrackingError(const control::FrankaModelData& model_data,
                                                            const control::CartesianReference& reference,
                                                            double translational_clip,
                                                            double rotational_clip);

/** @brief Compute the unified body-frame SE(3) pose error from desired pose to current pose. */
control::Vector6d computeUnifiedBodyPoseError(const control::FrankaModelData& model_data,
                                              const control::CartesianReference& reference);

/** @brief Compute unified body-frame tracking errors for HQP control. */
control::TrackingError6d computeUnifiedBodyTrackingError(const control::FrankaModelData& model_data,
                                                         const control::CartesianReference& reference);

/** @brief Build Cartesian stiffness and damping matrices from diagonal gains. */
control::ImpedanceMatrices createImpedanceMatrices(const Eigen::Vector3d& translational_stiffness,
                                                   const Eigen::Vector3d& rotational_stiffness,
                                                   const Eigen::Vector3d& translational_damping,
                                                   const Eigen::Vector3d& rotational_damping);

/** @brief Build a 6x6 diagonal task matrix from translational and rotational scalar gains. */
control::Matrix6d makeDiagonalTaskMatrix(double translational_value, double rotational_value);

/** @brief Compute the operational-space inertia matrix. */
control::Matrix6d computeOperationalSpaceInertia(const control::Matrix6x7d& jacobian,
                                                 const control::Matrix7d& mass,
                                                 double damping = 1e-6);

/** @brief Compute the mass-weighted Jacobian pseudo-inverse. */
control::Matrix7x6d computeMassWeightedPseudoInverse(const control::Matrix6x7d& jacobian,
                                                     const control::Matrix7d& mass,
                                                     double damping = 1e-6);

/** @brief Compute a damped Moore-Penrose pseudo-inverse. */
control::Matrix7x6d computeDampedPseudoInverse(const control::Matrix6x7d& jacobian,
                                               double damping = 1e-6);

/** @brief Compute the nullspace projector associated with a pseudo-inverse. */
control::Matrix7d computeNullspaceProjector(const control::Matrix6x7d& jacobian,
                                            const control::Matrix7x6d& pseudo_inverse);

/** @brief Estimate the Cartesian wrench corresponding to a joint-space torque vector.
 *
 * The returned wrench follows the controller-side contact convention used in this repository,
 * which is the negative of the direct `J * tau_ext` mapping.
 */
control::Vector6d estimateCartesianWrench(const control::Matrix6x7d& jacobian,
                                          const control::Vector7d& joint_torque,
                                          double damping = 1e-6);

/** @brief Compute the contact adaptation factor from the external wrench energy. */
double computeContactAlpha(const control::Vector6d& wrench, double wrench_gain, double max_alpha);

/** @brief Compute the manipulability measure from a 6x7 Jacobian. */
double computeManipulability(const control::Matrix6x7d& jacobian);

/** @brief Compute the minimum singular value of a 6x7 Jacobian. */
double computeSigmaMin(const control::Matrix6x7d& jacobian);

/** @brief Estimate the sigma-min gradient via central differences on the body Jacobian. */
control::Vector7d computeSigmaMinGradient(const control::Vector7d& q_current,
                                          const control::FrankaModelData& model_data,
                                          const franka_hw::FrankaModelHandle& model_handle,
                                          double delta_q);

/** @brief Project a task-space twist command into joint-space velocity. */
control::Vector7d projectTaskTwistToJointVelocity(const control::Matrix6x7d& jacobian,
                                                  const control::Matrix7d& mass,
                                                  const control::Vector6d& desired_twist,
                                                  const control::Vector7d& joint_position,
                                                  const control::Vector7d& joint_velocity,
                                                  const control::Vector7d* desired_joint_position,
                                                  const control::VelocityProjectionConfig& config);

/** @brief Clamp each joint velocity component symmetrically. */
control::Vector7d clampJointVelocity(const control::Vector7d& joint_velocity, double limit);

/** @brief Build a torque command that tracks desired joint velocity. */
control::Vector7d buildVelocityTrackingTorque(const control::FrankaModelData& model_data,
                                              const control::Vector7d& desired_joint_velocity,
                                              double velocity_feedback_gain);

/** @brief Saturate the commanded torque rate element-wise. */
control::Vector7d saturateTorqueRate(const control::Vector7d& desired_joint_torque,
                                     const control::Vector7d& previous_joint_torque,
                                     double max_delta_torque);

}   // namespace math
}   // namespace on_orbit_control
