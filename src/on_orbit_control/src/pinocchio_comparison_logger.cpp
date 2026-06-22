#include "on_orbit_control/pinocchio_comparison_logger.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cctype>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <stdexcept>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <franka/robot_state.h>
#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/spatial/se3.hpp>
#include <realtime_tools/realtime_buffer.h>
#include <ros/node_handle.h>
#include <ros/time.h>
#include <ros/console.h>
#include <ros/timer.h>

#include "on_orbit_control/lib_class.h"

namespace on_orbit_control {

namespace {

using control::FrankaModelData;
using control::Matrix6x7d;
using control::Matrix7d;
using control::Vector7d;

struct JointMap
{
    std::array<int, 7> q_index{};
    std::array<int, 7> v_index{};
};

struct ScalarStats
{
    double      sum   = 0.0;
    double      max   = 0.0;
    std::size_t count = 0;

    void add(double value)
    {
        sum += value;
        max = std::max(max, value);
        ++count;
    }

    double mean() const
    {
        return count == 0 ? 0.0 : sum / static_cast<double>(count);
    }
};

struct ComparisonStats
{
    ScalarStats max_abs;
    ScalarStats norm;
    ScalarStats relative;

    template <typename DerivedA, typename DerivedB>
    void add(const Eigen::MatrixBase<DerivedA>& reference, const Eigen::MatrixBase<DerivedB>& candidate)
    {
        const Eigen::MatrixXd diff           = candidate.template cast<double>() - reference.template cast<double>();
        const double          max_abs_value  = diff.cwiseAbs().maxCoeff();
        const double          norm_value     = diff.norm();
        const double          reference_norm = reference.template cast<double>().norm();
        const double          relative_value = norm_value / std::max(1e-12, reference_norm);
        max_abs.add(max_abs_value);
        norm.add(norm_value);
        relative.add(relative_value);
    }
};

struct PoseStats
{
    ScalarStats translation_error;
    ScalarStats rotation_angle_rad;

    void add(const Eigen::Isometry3d& reference, const Eigen::Isometry3d& candidate)
    {
        const double translation = (candidate.translation() - reference.translation()).norm();
        const Eigen::Matrix3d rotation_error = reference.linear().transpose() * candidate.linear();
        const double rotation_trace = std::max(-1.0, std::min(1.0, 0.5 * (rotation_error.trace() - 1.0)));
        const double angle          = std::acos(rotation_trace);
        translation_error.add(translation);
        rotation_angle_rad.add(angle);
    }
};

struct SummaryStats
{
    ComparisonStats mass;
    ComparisonStats world_jacobian;
    ComparisonStats body_jacobian;
    PoseStats       ee_pose;
};

std::string sanitizeFileStem(const std::string& input)
{
    std::string output = input;
    std::replace_if(output.begin(), output.end(), [](char c) { return !(std::isalnum(c) || c == '_' || c == '-'); }, '_');
    return output;
}

JointMap buildArmJointMap(const pinocchio::Model& model, const std::string& arm_id)
{
    JointMap joint_map;
    for (int i = 0; i < 7; ++i) {
        const std::string joint_name = arm_id + "_joint" + std::to_string(i + 1);
        if (!model.existJointName(joint_name)) {
            throw std::runtime_error("Pinocchio model is missing joint: " + joint_name);
        }
        const pinocchio::JointIndex joint_id = model.getJointId(joint_name);
        const auto&                 joint    = model.joints[joint_id];
        if (joint.nq() != 1 || joint.nv() != 1) {
            throw std::runtime_error("Joint " + joint_name + " is not 1-DoF in the loaded model.");
        }
        joint_map.q_index[static_cast<std::size_t>(i)] = joint.idx_q();
        joint_map.v_index[static_cast<std::size_t>(i)] = joint.idx_v();
    }
    return joint_map;
}

Eigen::VectorXd buildPinocchioConfiguration(const JointMap& joint_map, const Vector7d& q, int nq)
{
    Eigen::VectorXd pin_q = Eigen::VectorXd::Zero(nq);
    for (std::size_t i = 0; i < joint_map.q_index.size(); ++i) {
        pin_q[joint_map.q_index[i]] = q[static_cast<Eigen::Index>(i)];
    }
    return pin_q;
}

Matrix7d selectArmBlock(const Eigen::MatrixXd& matrix, const JointMap& joint_map)
{
    Matrix7d selected = Matrix7d::Zero();
    for (std::size_t row = 0; row < joint_map.v_index.size(); ++row) {
        for (std::size_t col = 0; col < joint_map.v_index.size(); ++col) {
            selected(static_cast<Eigen::Index>(row), static_cast<Eigen::Index>(col)) =
                matrix(joint_map.v_index[row], joint_map.v_index[col]);
        }
    }
    return selected;
}

Matrix6x7d selectArmColumns(const Eigen::MatrixXd& matrix, const JointMap& joint_map)
{
    Matrix6x7d selected = Matrix6x7d::Zero();
    for (std::size_t i = 0; i < joint_map.v_index.size(); ++i) {
        selected.col(static_cast<Eigen::Index>(i)) = matrix.col(joint_map.v_index[i]);
    }
    return selected;
}

pinocchio::SE3 arrayToSE3(const std::array<double, 16>& values)
{
    const Eigen::Matrix4d transform = Eigen::Matrix4d::Map(values.data());
    return pinocchio::SE3(transform.topLeftCorner<3, 3>(), transform.topRightCorner<3, 1>());
}

Eigen::Isometry3d makePose(const Eigen::Vector3d& position, const Eigen::Quaterniond& orientation)
{
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.linear()          = orientation.normalized().toRotationMatrix();
    pose.translation()     = position;
    return pose;
}

std::string formatStatsLine(const std::string& name, const ComparisonStats& stats)
{
    std::ostringstream stream;
    stream << std::left << std::setw(20) << name << " mean|max_abs=" << std::scientific << std::setprecision(3)
           << stats.max_abs.mean() << "|" << stats.max_abs.max << " mean|norm=" << stats.norm.mean() << "|"
           << stats.norm.max << " mean|rel=" << stats.relative.mean() << "|" << stats.relative.max;
    return stream.str();
}

std::string formatPoseLine(const std::string& name, const PoseStats& stats)
{
    std::ostringstream stream;
    stream << std::left << std::setw(20) << name << " mean|trans=" << std::scientific << std::setprecision(3)
           << stats.translation_error.mean() << "|" << stats.translation_error.max << " mean|rot_rad="
           << stats.rotation_angle_rad.mean() << "|" << stats.rotation_angle_rad.max;
    return stream.str();
}

template <typename Derived>
void appendVectorCsvHeader(std::ostream& stream, const std::string& prefix, const Eigen::MatrixBase<Derived>& values)
{
    for (Eigen::Index i = 0; i < values.size(); ++i) {
        stream << "," << prefix << (i + 1);
    }
}

void appendQuaternionCsvHeader(std::ostream& stream, const std::string& prefix)
{
    stream << "," << prefix << "_x"
           << "," << prefix << "_y"
           << "," << prefix << "_z"
           << "," << prefix << "_w";
}

template <typename Derived>
void appendMatrixCsvHeader(std::ostream& stream,
                           const std::string& prefix,
                           const Eigen::MatrixBase<Derived>& values)
{
    for (Eigen::Index row = 0; row < values.rows(); ++row) {
        for (Eigen::Index col = 0; col < values.cols(); ++col) {
            stream << "," << prefix << "_r" << (row + 1) << "c" << (col + 1);
        }
    }
}

template <typename Derived>
void writeVectorCsv(std::ostream& stream, const Eigen::MatrixBase<Derived>& values)
{
    for (Eigen::Index i = 0; i < values.size(); ++i) {
        stream << "," << values(i);
    }
}

void writeQuaternionCsv(std::ostream& stream, const Eigen::Quaterniond& quaternion)
{
    stream << "," << quaternion.x()
           << "," << quaternion.y()
           << "," << quaternion.z()
           << "," << quaternion.w();
}

template <typename Derived>
void writeMatrixCsv(std::ostream& stream, const Eigen::MatrixBase<Derived>& values)
{
    for (Eigen::Index row = 0; row < values.rows(); ++row) {
        for (Eigen::Index col = 0; col < values.cols(); ++col) {
            stream << "," << values(row, col);
        }
    }
}

struct PoseSample
{
    Eigen::Vector3d    franka_position             = Eigen::Vector3d::Zero();
    Eigen::Quaterniond franka_orientation          = Eigen::Quaterniond::Identity();
    Eigen::Vector3d    pinocchio_position          = Eigen::Vector3d::Zero();
    Eigen::Quaterniond pinocchio_orientation       = Eigen::Quaterniond::Identity();
    Eigen::Vector3d    position_error              = Eigen::Vector3d::Zero();
    Eigen::Vector3d    rotation_error              = Eigen::Vector3d::Zero();
    double             position_error_norm         = 0.0;
    double             rotation_error_angle_rad    = 0.0;
};

PoseSample buildPoseSample(const Eigen::Isometry3d& franka_pose, const Eigen::Isometry3d& pinocchio_pose)
{
    PoseSample sample;
    sample.franka_position      = franka_pose.translation();
    sample.franka_orientation   = math::canonicalizeQuaternion(Eigen::Quaterniond(franka_pose.linear()));
    sample.pinocchio_position   = pinocchio_pose.translation();
    sample.pinocchio_orientation = math::canonicalizeQuaternion(Eigen::Quaterniond(pinocchio_pose.linear()));
    sample.position_error       = sample.pinocchio_position - sample.franka_position;

    const Eigen::Matrix3d rotation_error =
        franka_pose.linear().transpose() * pinocchio_pose.linear();
    sample.rotation_error           = math::LogSO3(rotation_error);
    sample.position_error_norm      = sample.position_error.norm();
    sample.rotation_error_angle_rad = sample.rotation_error.norm();
    return sample;
}

}  // namespace

struct PinocchioComparisonLogger::Impl
{
    struct Snapshot
    {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW

        ros::Time               stamp;
        std::uint64_t           sequence = 0;
        Vector7d                q        = Vector7d::Zero();
        Vector7d                dq       = Vector7d::Zero();
        Matrix7d                mass     = Matrix7d::Zero();
        Matrix6x7d              jacobian = Matrix6x7d::Zero();
        Matrix6x7d              jacobian_body = Matrix6x7d::Zero();
        Eigen::Vector3d         position      = Eigen::Vector3d::Zero();
        Eigen::Quaterniond      orientation   = Eigen::Quaterniond::Identity();
        std::array<double, 16>  F_T_EE{};
    };

    bool        enabled = false;
    bool        running = false;
    std::string controller_name;
    std::string arm_id;
    std::string urdf_param;
    std::string flange_frame;
    std::string csv_path;
    double      sample_rate_hz = 5.0;

    ros::NodeHandle node_handle;
    ros::Duration   sample_period;
    ros::Time       last_sample_time;
    ros::Timer      timer;

    std::uint64_t next_sequence         = 1;
    std::uint64_t last_written_sequence = 0;

    realtime_tools::RealtimeBuffer<Snapshot> snapshot_buffer;

    pinocchio::Model                   pin_model;
    std::unique_ptr<pinocchio::Data>   pin_data;
    JointMap                           joint_map;
    pinocchio::FrameIndex              flange_frame_id = 0;
    pinocchio::Frame                   flange_pin_frame;

    std::ofstream csv_stream;
    SummaryStats summary;

    void timerCallback(const ros::TimerEvent&)
    {
        if (!enabled || !running) {
            return;
        }

        const Snapshot* snapshot = snapshot_buffer.readFromNonRT();
        if (snapshot == nullptr || snapshot->sequence == 0 || snapshot->sequence == last_written_sequence) {
            return;
        }

        try {
            const Eigen::VectorXd pin_q = buildPinocchioConfiguration(joint_map, snapshot->q, pin_model.nq);

            pinocchio::framesForwardKinematics(pin_model, *pin_data, pin_q);
            pinocchio::computeJointJacobians(pin_model, *pin_data, pin_q);

            pinocchio::crba(pin_model, *pin_data, pin_q);
            pin_data->M.triangularView<Eigen::StrictlyLower>() =
                pin_data->M.transpose().triangularView<Eigen::StrictlyLower>();
            const Matrix7d pin_mass = selectArmBlock(pin_data->M, joint_map);

            const pinocchio::SE3 flange_to_ee = arrayToSE3(snapshot->F_T_EE);
            const Eigen::Isometry3d pin_ee_pose((pin_data->oMf[flange_frame_id] * flange_to_ee).toHomogeneousMatrix());

            Eigen::Matrix<double, 6, Eigen::Dynamic> pin_zero_full(6, pin_model.nv);
            Eigen::Matrix<double, 6, Eigen::Dynamic> pin_body_full(6, pin_model.nv);
            pin_zero_full.setZero();
            pin_body_full.setZero();

            pinocchio::getFrameJacobian(pin_model,
                                        *pin_data,
                                        flange_pin_frame.parentJoint,
                                        flange_pin_frame.placement * flange_to_ee,
                                        pinocchio::LOCAL_WORLD_ALIGNED,
                                        pin_zero_full);
            pinocchio::getFrameJacobian(pin_model,
                                        *pin_data,
                                        flange_pin_frame.parentJoint,
                                        flange_pin_frame.placement * flange_to_ee,
                                        pinocchio::LOCAL,
                                        pin_body_full);

            const Matrix6x7d pin_zero_jacobian = selectArmColumns(pin_zero_full, joint_map);
            const Matrix6x7d pin_body_jacobian = selectArmColumns(pin_body_full, joint_map);
            const Eigen::Isometry3d franka_ee_pose = makePose(snapshot->position, snapshot->orientation);
            const PoseSample        pose_sample    = buildPoseSample(franka_ee_pose, pin_ee_pose);

            const Matrix7d   mass_error          = pin_mass - snapshot->mass;
            const Matrix6x7d world_jacobian_error = pin_zero_jacobian - snapshot->jacobian;
            const Matrix6x7d body_jacobian_error  = pin_body_jacobian - snapshot->jacobian_body;

            summary.mass.add(snapshot->mass, pin_mass);
            summary.world_jacobian.add(snapshot->jacobian, pin_zero_jacobian);
            summary.body_jacobian.add(snapshot->jacobian_body, pin_body_jacobian);
            summary.ee_pose.add(franka_ee_pose, pin_ee_pose);

            csv_stream << std::fixed << std::setprecision(9) << snapshot->stamp.toSec() << "," << snapshot->sequence;
            writeVectorCsv(csv_stream, snapshot->q);
            writeVectorCsv(csv_stream, snapshot->dq);
            writeVectorCsv(csv_stream, pose_sample.franka_position);
            writeQuaternionCsv(csv_stream, pose_sample.franka_orientation);
            writeVectorCsv(csv_stream, pose_sample.pinocchio_position);
            writeQuaternionCsv(csv_stream, pose_sample.pinocchio_orientation);
            writeVectorCsv(csv_stream, pose_sample.position_error);
            csv_stream << "," << pose_sample.position_error_norm;
            writeVectorCsv(csv_stream, pose_sample.rotation_error);
            csv_stream << "," << pose_sample.rotation_error_angle_rad;
            writeMatrixCsv(csv_stream, snapshot->mass);
            writeMatrixCsv(csv_stream, pin_mass);
            writeMatrixCsv(csv_stream, mass_error);
            writeMatrixCsv(csv_stream, snapshot->jacobian);
            writeMatrixCsv(csv_stream, pin_zero_jacobian);
            writeMatrixCsv(csv_stream, world_jacobian_error);
            writeMatrixCsv(csv_stream, snapshot->jacobian_body);
            writeMatrixCsv(csv_stream, pin_body_jacobian);
            writeMatrixCsv(csv_stream, body_jacobian_error);
            csv_stream << "\n";
            csv_stream.flush();

            last_written_sequence = snapshot->sequence;
        }
        catch (const std::exception& exception) {
            ROS_ERROR_STREAM("[" << controller_name << "] Pinocchio comparison callback failed: " << exception.what());
            enabled = false;
            running = false;
            timer.stop();
        }
    }
};

PinocchioComparisonLogger::PinocchioComparisonLogger()
    : impl_(std::make_unique<Impl>())
{
    impl_->snapshot_buffer.writeFromNonRT(Impl::Snapshot{});
}

PinocchioComparisonLogger::~PinocchioComparisonLogger() = default;

void PinocchioComparisonLogger::configure(ros::NodeHandle& node_handle,
                                          const std::string& controller_name,
                                          const std::string& arm_id)
{
    impl_->controller_name = controller_name;
    impl_->arm_id          = arm_id;
    impl_->node_handle     = node_handle;

    node_handle.param("pinocchio_compare_enabled", impl_->enabled, false);
    if (!impl_->enabled) {
        return;
    }

    node_handle.param("pinocchio_compare_rate", impl_->sample_rate_hz, 5.0);
    impl_->sample_rate_hz = std::max(0.1, impl_->sample_rate_hz);
    impl_->sample_period  = ros::Duration(1.0 / impl_->sample_rate_hz);

    node_handle.param<std::string>("pinocchio_compare_urdf_param", impl_->urdf_param, "/robot_description");
    node_handle.param<std::string>("pinocchio_compare_flange_frame",
                                   impl_->flange_frame,
                                   arm_id + std::string("_link8"));
    node_handle.param<std::string>("pinocchio_compare_csv_path",
                                   impl_->csv_path,
                                   std::string("/tmp/") + sanitizeFileStem(controller_name) + "_pinocchio_compare.csv");

    std::string urdf_xml;
    if (!node_handle.getParam(impl_->urdf_param, urdf_xml) || urdf_xml.empty()) {
        ROS_ERROR_STREAM("[" << controller_name << "] pinocchio_compare_enabled=true but failed to read URDF from `"
                              << impl_->urdf_param << "`; comparison logger disabled.");
        impl_->enabled = false;
        return;
    }

    try {
        pinocchio::urdf::buildModelFromXML(urdf_xml, impl_->pin_model);
        impl_->pin_data = std::make_unique<pinocchio::Data>(impl_->pin_model);
        if (!impl_->pin_model.existFrame(impl_->flange_frame)) {
            ROS_ERROR_STREAM("[" << controller_name << "] flange frame `" << impl_->flange_frame
                                  << "` does not exist in /robot_description; comparison logger disabled.");
            impl_->enabled = false;
            return;
        }
        impl_->flange_frame_id = impl_->pin_model.getFrameId(impl_->flange_frame);
        impl_->flange_pin_frame = impl_->pin_model.frames[impl_->flange_frame_id];
        impl_->joint_map = buildArmJointMap(impl_->pin_model, arm_id);
    }
    catch (const std::exception& exception) {
        ROS_ERROR_STREAM("[" << controller_name << "] failed to initialize Pinocchio comparison logger: "
                         << exception.what());
        impl_->enabled = false;
        return;
    }

    impl_->csv_stream.open(impl_->csv_path, std::ios::out | std::ios::trunc);
    if (!impl_->csv_stream.is_open()) {
        ROS_ERROR_STREAM("[" << controller_name << "] failed to open comparison CSV `" << impl_->csv_path
                              << "`; comparison logger disabled.");
        impl_->enabled = false;
        return;
    }

    impl_->csv_stream << "stamp,sequence";
    appendVectorCsvHeader(impl_->csv_stream, "q", Vector7d::Zero());
    appendVectorCsvHeader(impl_->csv_stream, "dq", Vector7d::Zero());
    impl_->csv_stream << ",franka_position_x,franka_position_y,franka_position_z";
    appendQuaternionCsvHeader(impl_->csv_stream, "franka_quaternion");
    impl_->csv_stream << ",pinocchio_position_x,pinocchio_position_y,pinocchio_position_z";
    appendQuaternionCsvHeader(impl_->csv_stream, "pinocchio_quaternion");
    impl_->csv_stream << ",pose_position_error_x,pose_position_error_y,pose_position_error_z,pose_position_error_norm";
    impl_->csv_stream << ",pose_rotation_error_x,pose_rotation_error_y,pose_rotation_error_z,pose_rotation_error_angle_rad";
    appendMatrixCsvHeader(impl_->csv_stream, "franka_mass", Matrix7d::Zero());
    appendMatrixCsvHeader(impl_->csv_stream, "pinocchio_mass", Matrix7d::Zero());
    appendMatrixCsvHeader(impl_->csv_stream, "mass_error", Matrix7d::Zero());
    appendMatrixCsvHeader(impl_->csv_stream, "franka_world_jacobian", Matrix6x7d::Zero());
    appendMatrixCsvHeader(impl_->csv_stream, "pinocchio_world_jacobian", Matrix6x7d::Zero());
    appendMatrixCsvHeader(impl_->csv_stream, "world_jacobian_error", Matrix6x7d::Zero());
    appendMatrixCsvHeader(impl_->csv_stream, "franka_body_jacobian", Matrix6x7d::Zero());
    appendMatrixCsvHeader(impl_->csv_stream, "pinocchio_body_jacobian", Matrix6x7d::Zero());
    appendMatrixCsvHeader(impl_->csv_stream, "body_jacobian_error", Matrix6x7d::Zero());
    impl_->csv_stream << "\n";
    impl_->csv_stream.flush();

    impl_->timer = node_handle.createTimer(impl_->sample_period,
                                           &PinocchioComparisonLogger::Impl::timerCallback,
                                           impl_.get(),
                                           false,
                                           false);

    ROS_INFO_STREAM("[" << controller_name << "] Pinocchio comparison logger enabled"
                    << " rate=" << impl_->sample_rate_hz << " Hz"
                    << " urdf_param=" << impl_->urdf_param
                    << " flange_frame=" << impl_->flange_frame
                    << " csv=" << impl_->csv_path);
}

void PinocchioComparisonLogger::start()
{
    if (!impl_->enabled) {
        return;
    }
    impl_->running               = true;
    impl_->summary               = SummaryStats{};
    impl_->last_sample_time      = ros::Time(0);
    impl_->next_sequence         = 1;
    impl_->last_written_sequence = 0;
    impl_->snapshot_buffer.writeFromNonRT(Impl::Snapshot{});
    impl_->timer.start();
}

void PinocchioComparisonLogger::stop()
{
    if (!impl_->enabled) {
        return;
    }

    impl_->running = false;
    impl_->timer.stop();
    if (impl_->csv_stream.is_open()) {
        impl_->csv_stream.flush();
    }

    if (impl_->summary.mass.max_abs.count == 0) {
        ROS_INFO_STREAM("[" << impl_->controller_name << "] Pinocchio comparison logger stopped with no recorded samples.");
        return;
    }

    ROS_INFO_STREAM("[" << impl_->controller_name << "] Pinocchio comparison summary from `" << impl_->csv_path << "`");
    ROS_INFO_STREAM("[" << impl_->controller_name << "] " << formatStatsLine("mass", impl_->summary.mass));
    ROS_INFO_STREAM("[" << impl_->controller_name << "] " << formatPoseLine("ee_pose", impl_->summary.ee_pose));
    ROS_INFO_STREAM("[" << impl_->controller_name << "] "
                    << formatStatsLine("world_jacobian", impl_->summary.world_jacobian));
    ROS_INFO_STREAM("[" << impl_->controller_name << "] "
                    << formatStatsLine("body_jacobian", impl_->summary.body_jacobian));
}

void PinocchioComparisonLogger::update(const ros::Time&                time,
                                       const control::FrankaModelData& model_data,
                                       const franka::RobotState&       robot_state)
{
    if (!impl_->enabled || !impl_->running) {
        return;
    }

    if (!impl_->last_sample_time.isZero() && (time - impl_->last_sample_time) < impl_->sample_period) {
        return;
    }

    Impl::Snapshot snapshot;
    snapshot.stamp       = time;
    snapshot.sequence    = impl_->next_sequence++;
    snapshot.q           = model_data.q;
    snapshot.dq          = model_data.dq;
    snapshot.mass        = model_data.mass;
    snapshot.jacobian    = model_data.jacobian;
    snapshot.jacobian_body = model_data.jacobian_body;
    snapshot.position    = model_data.position;
    snapshot.orientation = model_data.orientation;
    snapshot.F_T_EE      = robot_state.F_T_EE;

    impl_->snapshot_buffer.writeFromNonRT(snapshot);
    impl_->last_sample_time = time;
}

bool PinocchioComparisonLogger::enabled() const
{
    return impl_->enabled;
}

}  // namespace on_orbit_control
