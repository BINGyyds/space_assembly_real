#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <franka/exception.h>
#include <franka/model.h>
#include <franka/robot.h>
#include <franka/robot_state.h>

#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/spatial/se3.hpp>

#include <ros/ros.h>

#include "on_orbit_control/lib_class.h"

namespace {

using on_orbit_control::control::Matrix6x7d;
using on_orbit_control::control::Matrix7d;
using on_orbit_control::control::Vector7d;

struct JointMap {
  std::array<int, 7> q_index{};
  std::array<int, 7> v_index{};
};

struct ScalarStats {
  double sum = 0.0;
  double max = 0.0;
  std::size_t count = 0;

  void add(double value) {
    sum += value;
    max = std::max(max, value);
    ++count;
  }

  double mean() const {
    return count == 0 ? 0.0 : sum / static_cast<double>(count);
  }
};

struct ComparisonStats {
  ScalarStats max_abs;
  ScalarStats norm;
  ScalarStats relative;

  template <typename DerivedA, typename DerivedB>
  void add(const Eigen::MatrixBase<DerivedA>& reference,
           const Eigen::MatrixBase<DerivedB>& candidate) {
    const Eigen::MatrixXd diff = candidate.template cast<double>() - reference.template cast<double>();
    const double max_abs_value = diff.cwiseAbs().maxCoeff();
    const double norm_value = diff.norm();
    const double reference_norm = reference.template cast<double>().norm();
    const double relative_value = norm_value / std::max(1e-12, reference_norm);
    max_abs.add(max_abs_value);
    norm.add(norm_value);
    relative.add(relative_value);
  }
};

struct PoseStats {
  ScalarStats translation_error;
  ScalarStats rotation_angle_rad;

  void add(const Eigen::Isometry3d& reference,
           const Eigen::Isometry3d& candidate) {
    const double translation = (candidate.translation() - reference.translation()).norm();
    Eigen::Matrix3d rotation_error = reference.linear().transpose() * candidate.linear();
    const double trace_value = std::max(-1.0, std::min(1.0, 0.5 * (rotation_error.trace() - 1.0)));
    const double angle = std::acos(trace_value);
    translation_error.add(translation);
    rotation_angle_rad.add(angle);
  }
};

struct SummaryStats {
  ComparisonStats mass_nominal;
  ComparisonStats mass_loaded;
  ComparisonStats coriolis_nominal;
  ComparisonStats coriolis_loaded;
  ComparisonStats gravity_nominal;
  ComparisonStats gravity_loaded;
  ComparisonStats flange_zero_jacobian;
  ComparisonStats flange_body_jacobian;
  ComparisonStats ee_zero_jacobian;
  ComparisonStats ee_body_jacobian;
  PoseStats flange_pose;
  PoseStats ee_pose;
};

Matrix7d arrayToMatrix7(const std::array<double, 49>& values) {
  return Eigen::Map<const Matrix7d>(values.data());
}

Matrix6x7d arrayToMatrix6x7(const std::array<double, 42>& values) {
  return Eigen::Map<const Matrix6x7d>(values.data());
}

Vector7d arrayToVector7(const std::array<double, 7>& values) {
  return Eigen::Map<const Vector7d>(values.data());
}

Eigen::Isometry3d arrayToIsometry(const std::array<double, 16>& values) {
  return Eigen::Isometry3d(Eigen::Matrix4d::Map(values.data()));
}

pinocchio::SE3 arrayToSE3(const std::array<double, 16>& values) {
  const Eigen::Matrix4d transform = Eigen::Matrix4d::Map(values.data());
  return pinocchio::SE3(transform.topLeftCorner<3, 3>(), transform.topRightCorner<3, 1>());
}

JointMap buildArmJointMap(const pinocchio::Model& model) {
  JointMap joint_map;
  for (int i = 0; i < 7; ++i) {
    const std::string joint_name = "panda_joint" + std::to_string(i + 1);
    if (!model.existJointName(joint_name)) {
      throw std::runtime_error("Pinocchio model is missing joint: " + joint_name);
    }
    const pinocchio::JointIndex joint_id = model.getJointId(joint_name);
    const auto& joint = model.joints[joint_id];
    if (joint.nq() != 1 || joint.nv() != 1) {
      throw std::runtime_error("Joint " + joint_name + " is not 1-DoF in the loaded model.");
    }
    joint_map.q_index[static_cast<std::size_t>(i)] = joint.idx_q();
    joint_map.v_index[static_cast<std::size_t>(i)] = joint.idx_v();
  }
  return joint_map;
}

Eigen::VectorXd buildPinocchioConfiguration(const JointMap& joint_map,
                                            const std::array<double, 7>& q,
                                            int nq) {
  Eigen::VectorXd pin_q = Eigen::VectorXd::Zero(nq);
  for (std::size_t i = 0; i < joint_map.q_index.size(); ++i) {
    pin_q[joint_map.q_index[i]] = q[i];
  }
  return pin_q;
}

Eigen::VectorXd buildPinocchioVelocity(const JointMap& joint_map,
                                       const std::array<double, 7>& dq,
                                       int nv) {
  Eigen::VectorXd pin_v = Eigen::VectorXd::Zero(nv);
  for (std::size_t i = 0; i < joint_map.v_index.size(); ++i) {
    pin_v[joint_map.v_index[i]] = dq[i];
  }
  return pin_v;
}

Matrix7d selectArmBlock(const Eigen::MatrixXd& matrix, const JointMap& joint_map) {
  Matrix7d selected = Matrix7d::Zero();
  for (std::size_t row = 0; row < joint_map.v_index.size(); ++row) {
    for (std::size_t col = 0; col < joint_map.v_index.size(); ++col) {
      selected(static_cast<Eigen::Index>(row), static_cast<Eigen::Index>(col)) =
          matrix(joint_map.v_index[row], joint_map.v_index[col]);
    }
  }
  return selected;
}

Vector7d selectArmVector(const Eigen::VectorXd& vector, const JointMap& joint_map) {
  Vector7d selected = Vector7d::Zero();
  for (std::size_t i = 0; i < joint_map.v_index.size(); ++i) {
    selected[static_cast<Eigen::Index>(i)] = vector[joint_map.v_index[i]];
  }
  return selected;
}

Matrix6x7d selectArmColumns(const Eigen::MatrixXd& matrix, const JointMap& joint_map) {
  Matrix6x7d selected = Matrix6x7d::Zero();
  for (std::size_t i = 0; i < joint_map.v_index.size(); ++i) {
    selected.col(static_cast<Eigen::Index>(i)) = matrix.col(joint_map.v_index[i]);
  }
  return selected;
}

std::string formatStatsLine(const std::string& name, const ComparisonStats& stats) {
  std::ostringstream stream;
  stream << std::left << std::setw(26) << name
         << " mean|max_abs=" << std::scientific << std::setprecision(3) << stats.max_abs.mean()
         << "|" << stats.max_abs.max
         << " mean|norm=" << stats.norm.mean() << "|" << stats.norm.max
         << " mean|rel=" << stats.relative.mean() << "|" << stats.relative.max;
  return stream.str();
}

std::string formatPoseLine(const std::string& name, const PoseStats& stats) {
  std::ostringstream stream;
  stream << std::left << std::setw(26) << name
         << " mean|trans=" << std::scientific << std::setprecision(3)
         << stats.translation_error.mean() << "|" << stats.translation_error.max
         << " mean|rot_rad=" << stats.rotation_angle_rad.mean() << "|" << stats.rotation_angle_rad.max;
  return stream.str();
}

std::string formatArray(const std::array<double, 3>& values) {
  std::ostringstream stream;
  stream << "[" << values[0] << ", " << values[1] << ", " << values[2] << "]";
  return stream.str();
}

void maybeLogSampleDifferences(bool enabled,
                               int sample_index,
                               const Matrix7d& franka_mass_nominal,
                               const Matrix7d& pin_mass,
                               const Vector7d& franka_coriolis_nominal,
                               const Vector7d& pin_coriolis,
                               const Vector7d& franka_gravity_nominal,
                               const Vector7d& pin_gravity,
                               const Eigen::Isometry3d& franka_flange_pose,
                               const Eigen::Isometry3d& pin_flange_pose,
                               const Eigen::Isometry3d& franka_ee_pose,
                               const Eigen::Isometry3d& pin_ee_pose) {
  if (!enabled) {
    return;
  }

  const double mass_norm = (pin_mass - franka_mass_nominal).norm();
  const double coriolis_norm = (pin_coriolis - franka_coriolis_nominal).norm();
  const double gravity_norm = (pin_gravity - franka_gravity_nominal).norm();
  const double flange_translation =
      (pin_flange_pose.translation() - franka_flange_pose.translation()).norm();
  const double ee_translation = (pin_ee_pose.translation() - franka_ee_pose.translation()).norm();

  ROS_INFO_STREAM("[compare_franka_pinocchio] sample=" << sample_index
                  << " mass_norm=" << mass_norm
                  << " coriolis_norm=" << coriolis_norm
                  << " gravity_norm=" << gravity_norm
                  << " flange_trans=" << flange_translation
                  << " ee_trans=" << ee_translation);
}

}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "compare_franka_pinocchio");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  std::string robot_ip;
  if (!pnh.getParam("robot_ip", robot_ip) || robot_ip.empty()) {
    ROS_ERROR("~robot_ip is required.");
    return 1;
  }

  std::string urdf_param = "/robot_description";
  pnh.param<std::string>("urdf_param", urdf_param, urdf_param);

  std::string flange_frame = "panda_link8";
  pnh.param<std::string>("flange_frame", flange_frame, flange_frame);

  int sample_count = 200;
  pnh.param("samples", sample_count, sample_count);

  double rate_hz = 10.0;
  pnh.param("rate_hz", rate_hz, rate_hz);
  rate_hz = std::max(0.1, rate_hz);

  bool print_each_sample = false;
  pnh.param("print_each_sample", print_each_sample, print_each_sample);

  std::string urdf_xml;
  if (!nh.getParam(urdf_param, urdf_xml) || urdf_xml.empty()) {
    ROS_ERROR_STREAM("Failed to read URDF XML from parameter: " << urdf_param);
    return 1;
  }

  try {
    franka::Robot robot(robot_ip, franka::RealtimeConfig::kIgnore);
    franka::Model franka_model = robot.loadModel();

    pinocchio::Model pin_model;
    pinocchio::urdf::buildModelFromXML(urdf_xml, pin_model);
    pinocchio::Data pin_data(pin_model);

    if (!pin_model.existFrame(flange_frame)) {
      ROS_ERROR_STREAM("Pinocchio model does not contain frame '" << flange_frame << "'.");
      return 1;
    }
    const pinocchio::FrameIndex flange_frame_id = pin_model.getFrameId(flange_frame);
    const pinocchio::Frame& flange_pin_frame = pin_model.frames[flange_frame_id];
    const JointMap joint_map = buildArmJointMap(pin_model);

    const std::array<double, 9> zero_inertia{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
    const std::array<double, 3> zero_com{{0.0, 0.0, 0.0}};

    SummaryStats summary;
    ros::Rate rate(rate_hz);
    double last_total_mass = 0.0;
    std::array<double, 3> last_total_com{{0.0, 0.0, 0.0}};

    const bool infinite_run = sample_count <= 0;
    int sample_index = 0;
    while (ros::ok() && (infinite_run || sample_index < sample_count)) {
      const franka::RobotState state = robot.readOnce();

      const Matrix7d franka_mass_loaded = arrayToMatrix7(franka_model.mass(state));
      const Matrix7d franka_mass_nominal =
          arrayToMatrix7(franka_model.mass(state.q, zero_inertia, 0.0, zero_com));
      const Vector7d franka_coriolis_loaded = arrayToVector7(franka_model.coriolis(state));
      const Vector7d franka_coriolis_nominal =
          arrayToVector7(franka_model.coriolis(state.q, state.dq, zero_inertia, 0.0, zero_com));
      const Vector7d franka_gravity_loaded = arrayToVector7(franka_model.gravity(state));
      const Vector7d franka_gravity_nominal =
          arrayToVector7(franka_model.gravity(state.q, 0.0, zero_com));

      const Eigen::Isometry3d franka_flange_pose = arrayToIsometry(franka_model.pose(franka::Frame::kFlange, state));
      const Eigen::Isometry3d franka_ee_pose = arrayToIsometry(franka_model.pose(franka::Frame::kEndEffector, state));
      const Matrix6x7d franka_flange_zero_jacobian =
          arrayToMatrix6x7(franka_model.zeroJacobian(franka::Frame::kFlange, state));
      const Matrix6x7d franka_flange_body_jacobian =
          arrayToMatrix6x7(franka_model.bodyJacobian(franka::Frame::kFlange, state));
      const Matrix6x7d franka_ee_zero_jacobian =
          arrayToMatrix6x7(franka_model.zeroJacobian(franka::Frame::kEndEffector, state));
      const Matrix6x7d franka_ee_body_jacobian =
          arrayToMatrix6x7(franka_model.bodyJacobian(franka::Frame::kEndEffector, state));

      const Eigen::VectorXd pin_q = buildPinocchioConfiguration(joint_map, state.q, pin_model.nq);
      const Eigen::VectorXd pin_v = buildPinocchioVelocity(joint_map, state.dq, pin_model.nv);

      pinocchio::framesForwardKinematics(pin_model, pin_data, pin_q);
      pinocchio::computeJointJacobians(pin_model, pin_data, pin_q);

      pinocchio::crba(pin_model, pin_data, pin_q);
      pin_data.M.triangularView<Eigen::StrictlyLower>() =
          pin_data.M.transpose().triangularView<Eigen::StrictlyLower>();
      const Matrix7d pin_mass = selectArmBlock(pin_data.M, joint_map);
      const Vector7d pin_gravity =
          selectArmVector(pinocchio::computeGeneralizedGravity(pin_model, pin_data, pin_q), joint_map);
      pinocchio::computeCoriolisMatrix(pin_model, pin_data, pin_q, pin_v);
      const Vector7d pin_coriolis = selectArmVector(pin_data.C * pin_v, joint_map);

      const Eigen::Isometry3d pin_flange_pose(pin_data.oMf[flange_frame_id].toHomogeneousMatrix());
      const Matrix6x7d pin_flange_zero_jacobian =
          selectArmColumns(pinocchio::getFrameJacobian(pin_model,
                                                       pin_data,
                                                       flange_frame_id,
                                                       pinocchio::LOCAL_WORLD_ALIGNED),
                           joint_map);
      const Matrix6x7d pin_flange_body_jacobian =
          selectArmColumns(pinocchio::getFrameJacobian(pin_model,
                                                       pin_data,
                                                       flange_frame_id,
                                                       pinocchio::LOCAL),
                           joint_map);

      const pinocchio::SE3 flange_to_ee = arrayToSE3(state.F_T_EE);
      const pinocchio::SE3 pin_ee_placement = flange_pin_frame.placement * flange_to_ee;
      const Eigen::Isometry3d pin_ee_pose((pin_data.oMf[flange_frame_id] * flange_to_ee).toHomogeneousMatrix());
      Eigen::Matrix<double, 6, Eigen::Dynamic> pin_ee_zero_full(6, pin_model.nv);
      Eigen::Matrix<double, 6, Eigen::Dynamic> pin_ee_body_full(6, pin_model.nv);
      pin_ee_zero_full.setZero();
      pin_ee_body_full.setZero();
      pinocchio::getFrameJacobian(pin_model,
                                  pin_data,
                                  flange_pin_frame.parentJoint,
                                  pin_ee_placement,
                                  pinocchio::LOCAL_WORLD_ALIGNED,
                                  pin_ee_zero_full);
      pinocchio::getFrameJacobian(pin_model,
                                  pin_data,
                                  flange_pin_frame.parentJoint,
                                  pin_ee_placement,
                                  pinocchio::LOCAL,
                                  pin_ee_body_full);
      const Matrix6x7d pin_ee_zero_jacobian = selectArmColumns(pin_ee_zero_full, joint_map);
      const Matrix6x7d pin_ee_body_jacobian = selectArmColumns(pin_ee_body_full, joint_map);

      summary.mass_nominal.add(franka_mass_nominal, pin_mass);
      summary.mass_loaded.add(franka_mass_loaded, pin_mass);
      summary.coriolis_nominal.add(franka_coriolis_nominal, pin_coriolis);
      summary.coriolis_loaded.add(franka_coriolis_loaded, pin_coriolis);
      summary.gravity_nominal.add(franka_gravity_nominal, pin_gravity);
      summary.gravity_loaded.add(franka_gravity_loaded, pin_gravity);
      summary.flange_zero_jacobian.add(franka_flange_zero_jacobian, pin_flange_zero_jacobian);
      summary.flange_body_jacobian.add(franka_flange_body_jacobian, pin_flange_body_jacobian);
      summary.ee_zero_jacobian.add(franka_ee_zero_jacobian, pin_ee_zero_jacobian);
      summary.ee_body_jacobian.add(franka_ee_body_jacobian, pin_ee_body_jacobian);
      summary.flange_pose.add(franka_flange_pose, pin_flange_pose);
      summary.ee_pose.add(franka_ee_pose, pin_ee_pose);

      maybeLogSampleDifferences(print_each_sample,
                                sample_index,
                                franka_mass_nominal,
                                pin_mass,
                                franka_coriolis_nominal,
                                pin_coriolis,
                                franka_gravity_nominal,
                                pin_gravity,
                                franka_flange_pose,
                                pin_flange_pose,
                                franka_ee_pose,
                                pin_ee_pose);

      last_total_mass = state.m_total;
      last_total_com = state.F_x_Ctotal;

      if (sample_index == 0) {
        ROS_INFO_STREAM("[compare_franka_pinocchio] loaded pinocchio model with nq=" << pin_model.nq
                        << ", nv=" << pin_model.nv
                        << ", flange_frame='" << flange_frame << "'");
        ROS_INFO_STREAM("[compare_franka_pinocchio] current load: m_total=" << state.m_total
                        << " F_x_Ctotal=" << formatArray(state.F_x_Ctotal));
      }

      ++sample_index;
      rate.sleep();
    }

    std::ostringstream summary_stream;
    summary_stream << "[compare_franka_pinocchio] completed " << sample_index << " samples\n"
                   << "  Note: nominal dynamics comparisons use Franka with zero attached load; loaded comparisons use the current robot state load.\n"
                   << "  Jacobian convention: Pinocchio LOCAL_WORLD_ALIGNED is used to approximate Franka zeroJacobian, and LOCAL is used for bodyJacobian.\n"
                   << "  Last observed load: m_total=" << last_total_mass
                   << " F_x_Ctotal=" << formatArray(last_total_com);
    ROS_INFO_STREAM(summary_stream.str());

    ROS_INFO_STREAM(formatStatsLine("mass_nominal", summary.mass_nominal));
    ROS_INFO_STREAM(formatStatsLine("mass_loaded", summary.mass_loaded));
    ROS_INFO_STREAM(formatStatsLine("coriolis_nominal", summary.coriolis_nominal));
    ROS_INFO_STREAM(formatStatsLine("coriolis_loaded", summary.coriolis_loaded));
    ROS_INFO_STREAM(formatStatsLine("gravity_nominal", summary.gravity_nominal));
    ROS_INFO_STREAM(formatStatsLine("gravity_loaded", summary.gravity_loaded));
    ROS_INFO_STREAM(formatPoseLine("flange_pose", summary.flange_pose));
    ROS_INFO_STREAM(formatStatsLine("flange_zero_jacobian", summary.flange_zero_jacobian));
    ROS_INFO_STREAM(formatStatsLine("flange_body_jacobian", summary.flange_body_jacobian));
    ROS_INFO_STREAM(formatPoseLine("ee_pose", summary.ee_pose));
    ROS_INFO_STREAM(formatStatsLine("ee_zero_jacobian", summary.ee_zero_jacobian));
    ROS_INFO_STREAM(formatStatsLine("ee_body_jacobian", summary.ee_body_jacobian));
    return 0;
  } catch (const franka::Exception& exception) {
    ROS_ERROR_STREAM("libfranka exception: " << exception.what());
    return 1;
  } catch (const std::exception& exception) {
    ROS_ERROR_STREAM("compare_franka_pinocchio failed: " << exception.what());
    return 1;
  }
}
