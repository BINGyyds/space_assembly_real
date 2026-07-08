#include <algorithm>
#include <array>
#include <atomic>
#include <cstdint>
#include <cmath>
#include <exception>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Geometry>
#include <XmlRpcValue.h>
#include <franka/exception.h>
#include <franka/robot.h>
#include <geometry_msgs/WrenchStamped.h>
#include <ros/ros.h>
#include <space_assembly_common/ros_params.h>
#include <space_assembly_common/tcp_frame.h>
#include <space_assembly_common/transformations.h>
#include <space_assembly_sensor/ft_sensor_calibration.h>

namespace {

constexpr std::size_t kJointCount = 7;
constexpr double kNominalMaxJointVelocity = 0.5;
constexpr double kMinimumMotionDuration = 5.0;

namespace ros_params = space_assembly_common::ros_params;
namespace tcp_frame = space_assembly_common::tcp_frame;
namespace transformations = space_assembly_common::transformations;

using JointTarget = std::array<double, kJointCount>;
using space_assembly_sensor::FtSensorCalibrationConfig;
using space_assembly_sensor::FtSensorCalibrationResult;
using space_assembly_sensor::FtSensorStaticSample;

Eigen::Matrix4d transformFromLibfrankaArray(const std::array<double, 16>& values)
{
    return Eigen::Map<const Eigen::Matrix<double, 4, 4, Eigen::ColMajor>>(values.data());
}

bool xmlRpcNumberToDouble(const XmlRpc::XmlRpcValue& value, double* output)
{
    if (value.getType() == XmlRpc::XmlRpcValue::TypeInt) {
        *output = static_cast<int>(value);
        return true;
    }
    if (value.getType() == XmlRpc::XmlRpcValue::TypeDouble) {
        *output = static_cast<double>(value);
        return true;
    }
    return false;
}

bool readJointTargets(ros::NodeHandle& node_handle, std::vector<JointTarget>* targets)
{
    targets->clear();
    XmlRpc::XmlRpcValue values;
    if (!node_handle.getParam("joint_targets", values) || values.getType() != XmlRpc::XmlRpcValue::TypeArray) {
        ROS_FATAL("ft_sensor_joint_pose_calibrator: missing `motion/joint_targets` array");
        return false;
    }

    for (int target_index = 0; target_index < values.size(); ++target_index) {
        XmlRpc::XmlRpcValue row = values[target_index];
        if (row.getType() != XmlRpc::XmlRpcValue::TypeArray || row.size() != static_cast<int>(kJointCount)) {
            ROS_FATAL_STREAM("ft_sensor_joint_pose_calibrator: joint_targets[" << target_index
                                                                               << "] must contain 7 values");
            return false;
        }

        JointTarget target{};
        for (int joint_index = 0; joint_index < row.size(); ++joint_index) {
            if (!xmlRpcNumberToDouble(row[joint_index], &target[static_cast<std::size_t>(joint_index)])) {
                ROS_FATAL_STREAM("ft_sensor_joint_pose_calibrator: joint_targets[" << target_index << "]["
                                                                                   << joint_index
                                                                                   << "] is not numeric");
                return false;
            }
        }
        targets->push_back(target);
    }

    if (targets->empty()) {
        ROS_FATAL("ft_sensor_joint_pose_calibrator: joint_targets is empty");
        return false;
    }
    return true;
}

class RawWrenchCollector {
public:
    void callback(const geometry_msgs::WrenchStampedConstPtr& message)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_wrench_ = *message;
        ++sequence_;
    }

    bool collectMean(int sample_count, double sample_rate, double wait_timeout, Eigen::Vector3d* mean_force_sensor,
                     Eigen::Vector3d* mean_torque_sensor)
    {
        ros::Rate rate(std::max(1.0, sample_rate));
        const ros::Time deadline = ros::Time::now() + ros::Duration(wait_timeout);
        std::uint64_t last_sequence = currentSequence();
        int collected = 0;
        Eigen::Vector3d force_sum = Eigen::Vector3d::Zero();
        Eigen::Vector3d torque_sum = Eigen::Vector3d::Zero();

        while (ros::ok() && collected < sample_count && ros::Time::now() < deadline) {
            geometry_msgs::WrenchStamped wrench_snapshot;
            bool has_new_wrench = false;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                has_new_wrench = sequence_ > last_sequence;
                if (has_new_wrench) {
                    wrench_snapshot = latest_wrench_;
                    last_sequence = sequence_;
                }
            }

            if (has_new_wrench) {
                force_sum += transformations::forceFromWrenchStamped(wrench_snapshot);
                torque_sum += transformations::torqueFromWrenchStamped(wrench_snapshot);
                ++collected;
            }
            rate.sleep();
        }

        if (collected <= 0) {
            return false;
        }

        *mean_force_sensor = force_sum / static_cast<double>(collected);
        *mean_torque_sensor = torque_sum / static_cast<double>(collected);
        return collected == sample_count;
    }

private:
    std::uint64_t currentSequence() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return sequence_;
    }

    mutable std::mutex mutex_;
    geometry_msgs::WrenchStamped latest_wrench_;
    std::uint64_t sequence_ = 0;
};

bool moveToTargetAndCollect(franka::Robot& robot, const JointTarget& target, std::size_t target_index,
                            double speed_factor, double settle_time, int sample_count, double sample_rate,
                            double wait_timeout, RawWrenchCollector* collector,
                            const tcp_frame::TcpFrameConfig& tcp_config, FtSensorStaticSample* sample)
{
    std::atomic_bool reached{false};
    std::atomic_bool finish{false};
    std::atomic_bool control_done{false};
    std::exception_ptr control_exception;
    std::array<double, 16> latest_o_t_ee{};

    std::thread control_thread([&]() {
        try {
            bool initialized = false;
            double elapsed_time = 0.0;
            double motion_duration = kMinimumMotionDuration;
            JointTarget start{};

            robot.control([&](const franka::RobotState& robot_state,
                              franka::Duration period) -> franka::JointPositions {
                latest_o_t_ee = robot_state.O_T_EE;

                if (!initialized) {
                    start = robot_state.q_d;
                    double max_delta = 0.0;
                    for (std::size_t i = 0; i < kJointCount; ++i) {
                        max_delta = std::max(max_delta, std::abs(target[i] - start[i]));
                    }
                    const double max_velocity = std::max(1.0e-3, kNominalMaxJointVelocity * speed_factor);
                    motion_duration = std::max(kMinimumMotionDuration, max_delta / max_velocity);
                    initialized = true;
                    ROS_INFO_STREAM("ft_sensor_joint_pose_calibrator: target " << target_index + 1
                                                                                << ", max joint delta = "
                                                                                << max_delta
                                                                                << " rad, duration = "
                                                                                << motion_duration << " s");
                }

                elapsed_time += period.toSec();
                const double phase = std::clamp(elapsed_time / motion_duration, 0.0, 1.0);
                const double ratio = 10.0 * std::pow(phase, 3) - 15.0 * std::pow(phase, 4) +
                                     6.0 * std::pow(phase, 5);

                JointTarget command{};
                for (std::size_t i = 0; i < kJointCount; ++i) {
                    command[i] = start[i] + ratio * (target[i] - start[i]);
                }

                if (phase >= 1.0) {
                    reached.store(true, std::memory_order_release);
                    if (finish.load(std::memory_order_acquire)) {
                        return franka::MotionFinished(franka::JointPositions(target));
                    }
                    return franka::JointPositions(target);
                }
                return franka::JointPositions(command);
            });
        } catch (...) {
            control_exception = std::current_exception();
        }
        control_done.store(true, std::memory_order_release);
    });

    ros::Rate wait_rate(100.0);
    while (ros::ok() && !reached.load(std::memory_order_acquire) &&
           !control_done.load(std::memory_order_acquire)) {
        wait_rate.sleep();
    }

    bool success = false;
    Eigen::Vector3d mean_force_sensor = Eigen::Vector3d::Zero();
    Eigen::Vector3d mean_torque_sensor = Eigen::Vector3d::Zero();
    if (reached.load(std::memory_order_acquire)) {
        ROS_INFO_STREAM("ft_sensor_joint_pose_calibrator: target " << target_index + 1
                                                                    << " reached, settling for "
                                                                    << settle_time << " s");
        ros::Duration(settle_time).sleep();

        success = collector->collectMean(sample_count, sample_rate, wait_timeout, &mean_force_sensor,
                                         &mean_torque_sensor);
        if (!success) {
            ROS_FATAL_STREAM("ft_sensor_joint_pose_calibrator: target " << target_index + 1
                                                                        << " raw wrench sampling timeout");
        }
    } else {
        ROS_FATAL_STREAM("ft_sensor_joint_pose_calibrator: target " << target_index + 1
                                                                    << " control ended before reaching target");
    }

    finish.store(true, std::memory_order_release);
    if (control_thread.joinable()) {
        control_thread.join();
    }
    if (control_exception) {
        std::rethrow_exception(control_exception);
    }
    if (success) {
        sample->force_sensor = mean_force_sensor;
        sample->torque_sensor = mean_torque_sensor;
        const Eigen::Matrix4d transform_base_ee = transformFromLibfrankaArray(latest_o_t_ee);
        sample->rotation_base_tcp =
            tcp_frame::transformBaseTcp(transform_base_ee, tcp_config.transform_ee_tcp).block<3, 3>(0, 0);
        ROS_INFO_STREAM("ft_sensor_joint_pose_calibrator: target " << target_index + 1
                                                                    << " sample force_S = "
                                                                    << mean_force_sensor.transpose()
                                                                    << ", torque_S = "
                                                                    << mean_torque_sensor.transpose());
    }
    return success;
}

} // namespace

int main(int argc, char** argv)
{
    ros::init(argc, argv, "ft_sensor_joint_pose_calibrator");
    ros::NodeHandle nh;
    ros::NodeHandle private_nh("~");

    std::string robot_ip;
    std::string raw_wrench_topic;
    std::string state_topic;
    std::string output_topic;
    std::string output_frame_id;
    std::string calibration_path;
    std::string samples_csv_path;
    double speed_factor = 0.10;
    double settle_time = 1.0;
    double sample_rate = 100.0;
    double wait_timeout = 30.0;
    int sample_count = 100;
    std::vector<JointTarget> joint_targets;

    private_nh.param<std::string>("robot_ip", robot_ip, "");
    ros::NodeHandle motion_nh(private_nh, "motion");
    ros::NodeHandle topics_nh(private_nh, "topics");
    ros::NodeHandle frames_nh(private_nh, "frames");
    ros::NodeHandle tcp_nh(frames_nh, "tcp");
    ros::NodeHandle sensor_nh(frames_nh, "sensor");
    ros::NodeHandle gravity_nh(private_nh, "gravity");
    ros::NodeHandle sampling_nh(private_nh, "sampling");
    ros::NodeHandle outputs_nh(private_nh, "outputs");

    motion_nh.param("speed_factor", speed_factor, speed_factor);
    topics_nh.param<std::string>("raw_wrench", raw_wrench_topic, "/space_assembly/ft_sensor/raw");
    topics_nh.param<std::string>("state", state_topic, "/franka_state_controller/franka_states");
    topics_nh.param<std::string>("output", output_topic, "/space_assembly/ft_sensor/contact_wrench");
    frames_nh.param<std::string>("output_frame_id", output_frame_id, "attachment");
    sampling_nh.param("settle_time", settle_time, settle_time);
    sampling_nh.param("sample_count", sample_count, sample_count);
    sampling_nh.param("sample_rate", sample_rate, sample_rate);
    sampling_nh.param("wait_timeout", wait_timeout, wait_timeout);
    outputs_nh.param<std::string>("calibration_path", calibration_path, "/tmp/space_assembly_ft_sensor_calibration.yaml");
    outputs_nh.param<std::string>("samples_csv_path", samples_csv_path, "/tmp/space_assembly_ft_sensor_samples.csv");

    if (robot_ip.empty()) {
        ROS_FATAL("ft_sensor_joint_pose_calibrator: `robot_ip` is empty");
        return 1;
    }
    if (speed_factor <= 0.0 || speed_factor > 1.0) {
        ROS_FATAL_STREAM("ft_sensor_joint_pose_calibrator: speed_factor must be in (0, 1], got " << speed_factor);
        return 1;
    }
    if (sample_count <= 0 || sample_rate <= 0.0 || wait_timeout <= 0.0 || settle_time < 0.0) {
        ROS_FATAL("ft_sensor_joint_pose_calibrator: invalid sampling parameters");
        return 1;
    }
    if (!readJointTargets(motion_nh, &joint_targets)) {
        return 1;
    }

    FtSensorCalibrationConfig config;
    tcp_frame::TcpFrameConfig tcp_config;
    if (!tcp_frame::readTcpFrameParameters(tcp_nh, &tcp_config) ||
        !ros_params::readMatrix3Param(sensor_nh, "rotation_tcp_sensor", Eigen::Matrix3d::Identity(),
                                      &config.rotation_tcp_sensor) ||
        !ros_params::readVector3Param(sensor_nh, "position_tcp_sensor", Eigen::Vector3d::Zero(),
                                      &config.position_tcp_sensor) ||
        !ros_params::readVector3Param(gravity_nh, "base", Eigen::Vector3d(0.0, 0.0, -9.80665),
                                      &config.gravity_base)) {
        return 1;
    }

    RawWrenchCollector collector;
    ros::Subscriber wrench_subscriber =
        nh.subscribe(raw_wrench_topic, 100, &RawWrenchCollector::callback, &collector);
    ros::AsyncSpinner spinner(1);
    spinner.start();

    std::vector<FtSensorStaticSample> samples;
    samples.reserve(joint_targets.size());

    try {
        ROS_INFO_STREAM("ft_sensor_joint_pose_calibrator: connecting to Franka at " << robot_ip);
        ROS_INFO_STREAM("ft_sensor_joint_pose_calibrator: raw wrench topic = " << raw_wrench_topic);
        ROS_INFO_STREAM("ft_sensor_joint_pose_calibrator: target count = " << joint_targets.size());
        franka::Robot robot(robot_ip);

        for (std::size_t target_index = 0; ros::ok() && target_index < joint_targets.size(); ++target_index) {
            FtSensorStaticSample sample;
            if (!moveToTargetAndCollect(robot, joint_targets[target_index], target_index, speed_factor, settle_time,
                                        sample_count, sample_rate, wait_timeout, &collector, tcp_config, &sample)) {
                return 1;
            }
            samples.push_back(sample);
        }
    } catch (const franka::Exception& exception) {
        ROS_FATAL_STREAM("ft_sensor_joint_pose_calibrator: libfranka exception: " << exception.what());
        return 1;
    } catch (const std::exception& exception) {
        ROS_FATAL_STREAM("ft_sensor_joint_pose_calibrator: exception: " << exception.what());
        return 1;
    }

    space_assembly_sensor::writeFtSensorSamplesCsv(samples_csv_path, samples);
    const FtSensorCalibrationResult result = space_assembly_sensor::solveFtSensorStaticCalibration(samples, config);
    space_assembly_sensor::writeFtSensorCalibrationResultYaml(calibration_path, tcp_config, config, result,
                                                              raw_wrench_topic, state_topic, output_topic,
                                                              output_frame_id);

    ROS_INFO_STREAM("ft_sensor_joint_pose_calibrator: samples written to " << samples_csv_path);
    ROS_INFO_STREAM("ft_sensor_joint_pose_calibrator: calibration written to " << calibration_path);
    ROS_INFO_STREAM("ft_sensor_joint_pose_calibrator: mass = " << result.mass
                                                               << " kg, center_of_mass_tcp = "
                                                               << result.center_of_mass_tcp.transpose());
    ROS_INFO_STREAM("ft_sensor_joint_pose_calibrator: force_rmse = " << result.force_rmse
                                                                     << ", torque_rmse = "
                                                                     << result.torque_rmse);
    if (!result.valid) {
        ROS_WARN_STREAM("ft_sensor_joint_pose_calibrator: " << result.detail);
        return 2;
    }
    return 0;
}
