#include "space_assembly_model/robot_model.h"

#include <algorithm>
#include <stdexcept>
#include <vector>

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/spatial/explog.hpp>
#include <pinocchio/spatial/se3.hpp>

namespace space_assembly_model {

namespace {

/**
 * @brief 将 Pinocchio 位姿类型转换为 Eigen 4x4 齐次矩阵。
 * @param transform Pinocchio 位姿。
 * @return Eigen 4x4 齐次矩阵。
 */
Eigen::Matrix4d matrixFromPinocchioTransform(const pinocchio::SE3 &transform) {
    Eigen::Matrix4d matrix = Eigen::Matrix4d::Identity();
    matrix.block<3, 3>(0, 0) = transform.rotation();
    matrix.block<3, 1>(0, 3) = transform.translation();
    return matrix;
}

/**
 * @brief 将 Eigen 4x4 齐次矩阵转换为 Pinocchio 位姿类型。
 * @param transform Eigen 4x4 齐次矩阵。
 * @return Pinocchio 位姿。
 */
pinocchio::SE3 pinocchioTransformFromMatrix(const Eigen::Matrix4d &transform) {
    return pinocchio::SE3(transform.block<3, 3>(0, 0), transform.block<3, 1>(0, 3));
}

/**
 * @brief 根据 Franka arm_id 生成 URDF 关节名。
 * @param arm_id Franka arm 前缀，通常为 panda。
 * @return arm_id_joint1 到 arm_id_joint7，用于 URDF 兼容入口。
 */
std::vector<std::string> urdfJointNamesFromArmId(const std::string &arm_id) {
    std::vector<std::string> joint_names;
    joint_names.reserve(7);
    for (int index = 1; index <= 7; ++index) {
        joint_names.push_back(arm_id + "_joint" + std::to_string(index));
    }
    return joint_names;
}

} // namespace

RobotModel::RobotModel(const RobotModelConfig &config)
    : arm_id_(config.arm_id), base_frame_(config.base_frame), end_effector_frame_(config.end_effector_frame),
      model_(std::make_unique<pinocchio::Model>()) {
    if (config.urdf_xml.empty()) {
        throw std::runtime_error("RobotModel: urdf_xml is empty");
    }
    pinocchio::urdf::buildModelFromXML(config.urdf_xml, *model_);

    data_ = std::make_unique<pinocchio::Data>(*model_);
    joint_map_ = buildJointMap(config.joint_names);

    base_frame_id_ = static_cast<long>(model_->getFrameId(base_frame_));
    if (base_frame_id_ < 0 || base_frame_id_ >= static_cast<long>(model_->frames.size())) {
        throw std::runtime_error("RobotModel: missing base frame: " + base_frame_);
    }

    end_effector_frame_id_ = static_cast<long>(model_->getFrameId(end_effector_frame_));
    if (end_effector_frame_id_ < 0 || end_effector_frame_id_ >= static_cast<long>(model_->frames.size())) {
        throw std::runtime_error("RobotModel: missing end effector frame: " + end_effector_frame_);
    }
}

RobotModel::RobotModel(const std::string &urdf_xml, const std::string &arm_id, const std::string &base_frame,
                       const std::string &end_effector_frame)
    : RobotModel([&]() {
          RobotModelConfig config;
          config.urdf_xml = urdf_xml;
          config.arm_id = arm_id;
          config.joint_names = urdfJointNamesFromArmId(arm_id);
          config.base_frame = base_frame;
          config.end_effector_frame = end_effector_frame;
          return config;
      }()) {}

RobotModel::~RobotModel() = default;

Vector7d RobotModel::jointPositionFromFrankaState(const franka_msgs::FrankaState &state) {
    Vector7d joint_position = Vector7d::Zero();
    for (Eigen::Index index = 0; index < joint_position.size(); ++index) {
        joint_position[index] = state.q[static_cast<std::size_t>(index)];
    }
    return joint_position;
}

Eigen::Matrix4d RobotModel::forwardKinematics(const Vector7d &joint_position) const {
    return frameTransformInBase(buildFullConfiguration(joint_position));
}

bool RobotModel::inverseKinematics(const Eigen::Matrix4d &target_transform, const Vector7d &seed,
                                   const InverseKinematicsOptions &options, Vector7d *solution,
                                   double *final_error_norm) const {
    if (solution == nullptr) {
        throw std::runtime_error("RobotModel::inverseKinematics: solution is null");
    }

    Vector7d joint_position = seed;
    const int max_iterations = std::max(1, options.max_iterations);
    const double tolerance = std::max(0.0, options.tolerance);
    const double damping = std::max(0.0, options.damping);
    const double step_size = std::max(0.0, options.step_size);
    const pinocchio::SE3 target_pose = pinocchioTransformFromMatrix(target_transform);
    double error_norm = 0.0;

    for (int iteration = 0; iteration < max_iterations; ++iteration) {
        const Eigen::VectorXd full_configuration = buildFullConfiguration(joint_position);
        pinocchio::forwardKinematics(*model_, *data_, full_configuration);
        pinocchio::updateFramePlacements(*model_, *data_);

        const pinocchio::SE3 base_pose = data_->oMf[static_cast<pinocchio::FrameIndex>(base_frame_id_)];
        const pinocchio::SE3 ee_pose = data_->oMf[static_cast<pinocchio::FrameIndex>(end_effector_frame_id_)];
        const pinocchio::SE3 current_pose = base_pose.actInv(ee_pose);
        const Eigen::Matrix<double, 6, 1> error = pinocchio::log6(current_pose.actInv(target_pose)).toVector();
        error_norm = error.norm();
        if (error_norm <= tolerance) {
            *solution = joint_position;
            if (final_error_norm != nullptr) {
                *final_error_norm = error_norm;
            }
            return true;
        }

        const Eigen::Matrix<double, 6, 7> jacobian = frameJacobianInLocal(full_configuration);
        const Eigen::Matrix<double, 6, 6> lhs =
            jacobian * jacobian.transpose() + damping * Eigen::Matrix<double, 6, 6>::Identity();
        const Vector7d delta = jacobian.transpose() * lhs.ldlt().solve(error);
        joint_position += step_size * delta;
    }

    *solution = joint_position;
    if (final_error_norm != nullptr) {
        *final_error_norm = error_norm;
    }
    return false;
}

const std::string &RobotModel::endEffectorFrame() const { return end_effector_frame_; }

Eigen::VectorXd RobotModel::buildFullConfiguration(const Vector7d &joint_position) const {
    Eigen::VectorXd full_configuration = pinocchio::neutral(*model_);
    for (std::size_t index = 0; index < joint_map_.q_index.size(); ++index) {
        full_configuration[joint_map_.q_index[index]] = joint_position[static_cast<Eigen::Index>(index)];
    }
    return full_configuration;
}

RobotModel::JointMap RobotModel::buildJointMap(const std::vector<std::string> &joint_names) const {
    if (joint_names.size() != 7) {
        throw std::runtime_error("RobotModel: joint_names must contain exactly 7 names");
    }

    JointMap joint_map;
    for (std::size_t index = 0; index < joint_map.q_index.size(); ++index) {
        const std::string &joint_name = joint_names[index];
        if (!model_->existJointName(joint_name)) {
            throw std::runtime_error("RobotModel: missing joint: " + joint_name);
        }
        const pinocchio::JointIndex joint_id = model_->getJointId(joint_name);
        const auto &joint = model_->joints[joint_id];
        if (joint.nq() != 1 || joint.nv() != 1) {
            throw std::runtime_error("RobotModel: joint is not 1-DoF: " + joint_name);
        }
        joint_map.q_index[index] = joint.idx_q();
        joint_map.v_index[index] = joint.idx_v();
    }
    return joint_map;
}

Eigen::Matrix4d RobotModel::frameTransformInBase(const Eigen::VectorXd &full_configuration) const {
    pinocchio::forwardKinematics(*model_, *data_, full_configuration);
    pinocchio::updateFramePlacements(*model_, *data_);
    const pinocchio::SE3 base_pose = data_->oMf[static_cast<pinocchio::FrameIndex>(base_frame_id_)];
    const pinocchio::SE3 ee_pose = data_->oMf[static_cast<pinocchio::FrameIndex>(end_effector_frame_id_)];
    return matrixFromPinocchioTransform(base_pose.actInv(ee_pose));
}

Eigen::Matrix<double, 6, 7> RobotModel::frameJacobianInLocal(const Eigen::VectorXd &full_configuration) const {
    Eigen::MatrixXd full_jacobian = Eigen::MatrixXd::Zero(6, model_->nv);
    pinocchio::computeFrameJacobian(*model_, *data_, full_configuration,
                                    static_cast<pinocchio::FrameIndex>(end_effector_frame_id_), pinocchio::LOCAL,
                                    full_jacobian);
    Eigen::Matrix<double, 6, 7> arm_jacobian = Eigen::Matrix<double, 6, 7>::Zero();
    for (std::size_t index = 0; index < joint_map_.v_index.size(); ++index) {
        arm_jacobian.col(static_cast<Eigen::Index>(index)) = full_jacobian.col(joint_map_.v_index[index]);
    }
    return arm_jacobian;
}

} // namespace space_assembly_model
