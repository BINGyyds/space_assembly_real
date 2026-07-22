#include "space_assembly_runtime/joint_ptp.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainiksolverpos_lma.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <space_assembly_common/geometry.h>
#include <urdf/model.h>

namespace space_assembly_runtime {
namespace {

namespace lie = space_assembly_common::lie_group;
namespace transformations = space_assembly_common::transformations;

constexpr std::size_t kJointCount = 7;

void setDetail(std::string *detail, const std::string &value) {
  if (detail != nullptr) {
    *detail = value;
  }
}

Eigen::Matrix4d rigidInverse(const Eigen::Matrix4d &transform) {
  Eigen::Matrix4d inverse = Eigen::Matrix4d::Identity();
  const Eigen::Matrix3d rotation = transform.block<3, 3>(0, 0);
  inverse.block<3, 3>(0, 0) = rotation.transpose();
  inverse.block<3, 1>(0, 3) =
      -rotation.transpose() * transform.block<3, 1>(0, 3);
  return inverse;
}

KDL::Frame frameFromTransform(const Eigen::Matrix4d &transform) {
  return KDL::Frame(
      KDL::Rotation(transform(0, 0), transform(0, 1), transform(0, 2),
                    transform(1, 0), transform(1, 1), transform(1, 2),
                    transform(2, 0), transform(2, 1), transform(2, 2)),
      KDL::Vector(transform(0, 3), transform(1, 3), transform(2, 3)));
}

Eigen::Matrix4d transformFromFrame(const KDL::Frame &frame) {
  Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
  for (Eigen::Index row = 0; row < 3; ++row) {
    for (Eigen::Index column = 0; column < 3; ++column) {
      transform(row, column) = frame.M(static_cast<unsigned int>(row),
                                       static_cast<unsigned int>(column));
    }
  }
  transform(0, 3) = frame.p.x();
  transform(1, 3) = frame.p.y();
  transform(2, 3) = frame.p.z();
  return transform;
}

KDL::JntArray jointArray(const JointVector7d &value) {
  KDL::JntArray output(kJointCount);
  for (std::size_t index = 0; index < kJointCount; ++index) {
    output(static_cast<unsigned int>(index)) =
        value[static_cast<Eigen::Index>(index)];
  }
  return output;
}

JointVector7d jointVector(const KDL::JntArray &value) {
  JointVector7d output;
  for (std::size_t index = 0; index < kJointCount; ++index) {
    output[static_cast<Eigen::Index>(index)] =
        value(static_cast<unsigned int>(index));
  }
  return output;
}

double quinticBlend(double normalized_time) {
  const double tau = std::clamp(normalized_time, 0.0, 1.0);
  const double tau2 = tau * tau;
  const double tau3 = tau2 * tau;
  return 10.0 * tau3 - 15.0 * tau3 * tau + 6.0 * tau3 * tau2;
}

Eigen::Vector3d angularVelocityWorld(const Eigen::Matrix3d &rotation_previous,
                                     const Eigen::Matrix3d &rotation_current,
                                     const Eigen::Matrix3d &rotation_next,
                                     double time_span) {
  if (!std::isfinite(time_span) || time_span <= 1.0e-12) {
    return Eigen::Vector3d::Zero();
  }
  const Eigen::Matrix3d rotation_dot =
      (rotation_next - rotation_previous) / time_span;
  const Eigen::Matrix3d omega_hat = rotation_dot * rotation_current.transpose();
  const Eigen::Matrix3d skew = 0.5 * (omega_hat - omega_hat.transpose());
  return Eigen::Vector3d(skew(2, 1), skew(0, 2), skew(1, 0));
}

space_assembly_msgs::ReferenceTrajectoryPoint
makePoint(double time, const Eigen::Matrix4d &transform,
          const lie::Vector6d &body_twist,
          const lie::Vector6d &body_acceleration) {
  space_assembly_msgs::ReferenceTrajectoryPoint point;
  point.time_from_start = ros::Duration(time);
  point.pose = transformations::poseFromTransform(transform);
  point.body_twist.linear.x = body_twist[0];
  point.body_twist.linear.y = body_twist[1];
  point.body_twist.linear.z = body_twist[2];
  point.body_twist.angular.x = body_twist[3];
  point.body_twist.angular.y = body_twist[4];
  point.body_twist.angular.z = body_twist[5];
  point.body_acceleration.linear.x = body_acceleration[0];
  point.body_acceleration.linear.y = body_acceleration[1];
  point.body_acceleration.linear.z = body_acceleration[2];
  point.body_acceleration.angular.x = body_acceleration[3];
  point.body_acceleration.angular.y = body_acceleration[4];
  point.body_acceleration.angular.z = body_acceleration[5];
  return point;
}

} // namespace

JointPtpPlanner::JointPtpPlanner(const std::string &robot_description,
                                 JointPtpPlannerConfig config)
    : config_(std::move(config)) {
  if (robot_description.empty() || config_.base_frame_id.empty() ||
      config_.kinematic_tip_frame_id.empty() ||
      config_.joint_names.size() != kJointCount ||
      !config_.transform_ee_tcp.allFinite() ||
      !config_.position_lower.allFinite() ||
      !config_.position_upper.allFinite() ||
      (config_.position_lower.array() >= config_.position_upper.array())
          .any() ||
      !std::isfinite(config_.model_position_tolerance) ||
      config_.model_position_tolerance <= 0.0 ||
      !std::isfinite(config_.model_orientation_tolerance) ||
      config_.model_orientation_tolerance <= 0.0) {
    throw std::runtime_error("invalid joint PTP planner configuration");
  }

  urdf::Model model;
  if (!model.initString(robot_description)) {
    throw std::runtime_error("failed to parse robot_description for joint PTP");
  }
  KDL::Tree tree;
  if (!kdl_parser::treeFromUrdfModel(model, tree) ||
      !tree.getChain(config_.base_frame_id, config_.kinematic_tip_frame_id,
                     chain_)) {
    throw std::runtime_error("failed to build KDL chain " +
                             config_.base_frame_id + " -> " +
                             config_.kinematic_tip_frame_id);
  }
  if (chain_.getNrOfJoints() != kJointCount) {
    throw std::runtime_error("joint PTP KDL chain must contain seven joints");
  }

  std::vector<std::string> chain_joint_names;
  chain_joint_names.reserve(kJointCount);
  for (unsigned int index = 0; index < chain_.getNrOfSegments(); ++index) {
    const auto &joint = chain_.getSegment(index).getJoint();
    if (joint.getType() != KDL::Joint::None) {
      chain_joint_names.push_back(joint.getName());
    }
  }
  if (chain_joint_names != config_.joint_names) {
    throw std::runtime_error(
        "joint PTP KDL chain order does not match robot.yaml joint_names");
  }

  for (std::size_t index = 0; index < kJointCount; ++index) {
    const auto joint = model.getJoint(config_.joint_names[index]);
    if (joint == nullptr || joint->limits == nullptr) {
      throw std::runtime_error("missing URDF limits for " +
                               config_.joint_names[index]);
    }
    const double lower =
        config_.position_lower[static_cast<Eigen::Index>(index)];
    const double upper =
        config_.position_upper[static_cast<Eigen::Index>(index)];
    if (lower < joint->limits->lower - 1.0e-9 ||
        upper > joint->limits->upper + 1.0e-9) {
      throw std::runtime_error(
          "controller joint bounds exceed URDF limits for " +
          config_.joint_names[index]);
    }
  }
}

bool JointPtpPlanner::forwardKinematics(
    const JointVector7d &joint_position,
    Eigen::Matrix4d *transform_base_tcp) const {
  if (transform_base_tcp == nullptr || !joint_position.allFinite()) {
    return false;
  }
  KDL::ChainFkSolverPos_recursive solver(chain_);
  KDL::Frame frame_base_ee;
  if (solver.JntToCart(jointArray(joint_position), frame_base_ee) < 0) {
    return false;
  }
  *transform_base_tcp =
      transformFromFrame(frame_base_ee) * config_.transform_ee_tcp;
  return transform_base_tcp->allFinite();
}

bool JointPtpPlanner::modelMatches(
    const JointVector7d &joint_position,
    const Eigen::Matrix4d &observed_transform_base_tcp,
    std::string *detail) const {
  Eigen::Matrix4d predicted = Eigen::Matrix4d::Identity();
  if (!observed_transform_base_tcp.allFinite() ||
      !forwardKinematics(joint_position, &predicted)) {
    setDetail(detail, "joint_ptp_model_state_is_invalid");
    return false;
  }
  const lie::Vector6d error =
      lie::logTransform(rigidInverse(predicted) * observed_transform_base_tcp);
  if (!error.allFinite() ||
      error.head<3>().norm() > config_.model_position_tolerance ||
      error.tail<3>().norm() > config_.model_orientation_tolerance) {
    setDetail(detail, "joint_ptp_kdl_and_franka_frames_do_not_match");
    return false;
  }
  setDetail(detail, "ok");
  return true;
}

bool JointPtpPlanner::solve(const JointVector7d &seed,
                            const Eigen::Matrix4d &transform_base_tcp,
                            JointVector7d *solution,
                            std::string *detail) const {
  if (solution == nullptr || !seed.allFinite() ||
      !transform_base_tcp.allFinite() ||
      (seed.array() < config_.position_lower.array()).any() ||
      (seed.array() > config_.position_upper.array()).any()) {
    setDetail(detail, "joint_ptp_ik_input_is_invalid");
    return false;
  }

  const Eigen::Matrix4d transform_base_ee =
      transform_base_tcp * rigidInverse(config_.transform_ee_tcp);
  Eigen::Matrix<double, 6, 1> task_weights =
      Eigen::Matrix<double, 6, 1>::Ones();
  KDL::ChainIkSolverPos_LMA position_solver(chain_, task_weights, 1.0e-8, 1000,
                                            1.0e-15);
  KDL::JntArray result(kJointCount);
  const int status = position_solver.CartToJnt(
      jointArray(seed), frameFromTransform(transform_base_ee), result);

  const JointVector7d candidate = jointVector(result);
  Eigen::Matrix4d achieved = Eigen::Matrix4d::Identity();
  if (!candidate.allFinite() ||
      (candidate.array() < config_.position_lower.array()).any() ||
      (candidate.array() > config_.position_upper.array()).any() ||
      !forwardKinematics(candidate, &achieved)) {
    setDetail(detail, "joint_ptp_ik_solution_is_invalid");
    return false;
  }
  const lie::Vector6d residual =
      lie::logTransform(rigidInverse(achieved) * transform_base_tcp);
  constexpr double kAcceptedPositionResidual = 1.0e-4;
  constexpr double kAcceptedOrientationResidual = 1.0e-4;
  if (!residual.allFinite() ||
      residual.head<3>().norm() > kAcceptedPositionResidual ||
      residual.tail<3>().norm() > kAcceptedOrientationResidual) {
    setDetail(detail, "joint_ptp_ik_failed: " +
                          std::string(position_solver.strError(status)) +
                          ", position_residual=" +
                          std::to_string(residual.head<3>().norm()) +
                          ", orientation_residual=" +
                          std::to_string(residual.tail<3>().norm()));
    return false;
  }

  *solution = candidate;
  setDetail(detail, "ok");
  return true;
}

bool JointPtpPlanner::appendReference(
    const JointVector7d &q_start, const JointVector7d &q_goal, double duration,
    double trajectory_dt, space_assembly_msgs::ReferenceTrajectory *trajectory,
    std::string *detail) const {
  if (trajectory == nullptr || !trajectory->points.empty() ||
      !q_start.allFinite() || !q_goal.allFinite() ||
      (q_start.array() < config_.position_lower.array()).any() ||
      (q_start.array() > config_.position_upper.array()).any() ||
      (q_goal.array() < config_.position_lower.array()).any() ||
      (q_goal.array() > config_.position_upper.array()).any() ||
      !std::isfinite(duration) || duration <= 0.0 ||
      !std::isfinite(trajectory_dt) || trajectory_dt <= 0.0) {
    setDetail(detail, "joint_ptp_trajectory_input_is_invalid");
    return false;
  }

  const std::size_t steps =
      static_cast<std::size_t>(std::ceil(duration / trajectory_dt));
  if (steps == 0U) {
    setDetail(detail, "joint_ptp_trajectory_has_no_steps");
    return false;
  }

  std::vector<double> times(steps + 1U, 0.0);
  std::vector<Eigen::Matrix4d, Eigen::aligned_allocator<Eigen::Matrix4d>>
      transforms(steps + 1U, Eigen::Matrix4d::Identity());
  std::vector<lie::Vector6d, Eigen::aligned_allocator<lie::Vector6d>> twists(
      steps + 1U, lie::Vector6d::Zero());
  std::vector<lie::Vector6d, Eigen::aligned_allocator<lie::Vector6d>>
      accelerations(steps + 1U, lie::Vector6d::Zero());

  for (std::size_t index = 0; index <= steps; ++index) {
    const double time =
        index == steps
            ? duration
            : std::min(duration, static_cast<double>(index) * trajectory_dt);
    const double alpha = quinticBlend(time / duration);
    const JointVector7d joint_position = q_start + alpha * (q_goal - q_start);
    times[index] = time;
    if (!forwardKinematics(joint_position, &transforms[index])) {
      setDetail(detail, "joint_ptp_fk_failed_while_sampling");
      return false;
    }
  }

  for (std::size_t index = 1; index < steps; ++index) {
    const double time_span = times[index + 1U] - times[index - 1U];
    if (time_span <= 1.0e-12) {
      setDetail(detail, "joint_ptp_sample_times_are_not_strict");
      return false;
    }
    const Eigen::Matrix3d rotation = transforms[index].block<3, 3>(0, 0);
    const Eigen::Vector3d linear_velocity_world =
        (transforms[index + 1U].block<3, 1>(0, 3) -
         transforms[index - 1U].block<3, 1>(0, 3)) /
        time_span;
    const Eigen::Vector3d angular_velocity_world = angularVelocityWorld(
        transforms[index - 1U].block<3, 3>(0, 0), rotation,
        transforms[index + 1U].block<3, 3>(0, 0), time_span);
    twists[index].head<3>() = rotation.transpose() * linear_velocity_world;
    twists[index].tail<3>() = rotation.transpose() * angular_velocity_world;
  }
  for (std::size_t index = 1; index < steps; ++index) {
    const double time_span = times[index + 1U] - times[index - 1U];
    accelerations[index] =
        (twists[index + 1U] - twists[index - 1U]) / time_span;
  }

  trajectory->has_leading_joint_ptp = true;
  trajectory->joint_ptp_duration = ros::Duration(duration);
  for (std::size_t index = 0; index < kJointCount; ++index) {
    trajectory->joint_ptp_start[index] =
        q_start[static_cast<Eigen::Index>(index)];
    trajectory->joint_ptp_goal[index] =
        q_goal[static_cast<Eigen::Index>(index)];
  }
  trajectory->points.reserve(steps + 1U);
  for (std::size_t index = 0; index <= steps; ++index) {
    trajectory->points.push_back(makePoint(
        times[index], transforms[index], twists[index], accelerations[index]));
  }
  setDetail(detail, "ok");
  return true;
}

} // namespace space_assembly_runtime
