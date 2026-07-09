#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <franka_msgs/FrankaState.h>
#include <geometry_msgs/WrenchStamped.h>
#include <ros/ros.h>
#include <space_assembly_common/tcp_frame.h>
#include <space_assembly_common/transformations.h>
#include <space_assembly_msgs/ContactState.h>
#include <space_assembly_msgs/ReferenceTrajectory.h>
#include <sys/stat.h>
#include <sys/types.h>

namespace {

namespace tcp_frame = space_assembly_common::tcp_frame;
namespace transformations = space_assembly_common::transformations;

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

struct PoseRow
{
    double x = kNaN;
    double y = kNaN;
    double z = kNaN;
    double roll = kNaN;
    double pitch = kNaN;
    double yaw = kNaN;
};

struct WrenchRow
{
    double fx = kNaN;
    double fy = kNaN;
    double fz = kNaN;
    double tx = kNaN;
    double ty = kNaN;
    double tz = kNaN;
};

struct TrajectoryPoint
{
    ros::Duration time_from_start;
    Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
};

struct ActiveTrajectory
{
    bool valid = false;
    ros::Time start_time;
    double duration = 0.0;
    bool hold_last_point = true;
    std::vector<TrajectoryPoint> points;
};

struct Sample
{
    bool valid = false;
    ros::Time stamp;
    double t = 0.0;
    Eigen::Matrix4d transform_base_tcp = Eigen::Matrix4d::Identity();
    WrenchRow contact_wrench;
    double force_norm = kNaN;
};

double normalizeAngle(double angle)
{
    constexpr double pi = 3.14159265358979323846;
    constexpr double two_pi = 2.0 * pi;
    while (angle > pi) {
        angle -= two_pi;
    }
    while (angle < -pi) {
        angle += two_pi;
    }
    return angle;
}

std::array<double, 3> rollPitchYawFromRotation(const Eigen::Matrix3d& rotation)
{
    const double pitch = std::asin(std::max(-1.0, std::min(1.0, -rotation(2, 0))));
    const double cos_pitch = std::cos(pitch);

    double roll = 0.0;
    double yaw = 0.0;
    if (std::abs(cos_pitch) > 1.0e-9) {
        roll = std::atan2(rotation(2, 1), rotation(2, 2));
        yaw = std::atan2(rotation(1, 0), rotation(0, 0));
    } else {
        roll = 0.0;
        yaw = std::atan2(-rotation(0, 1), rotation(1, 1));
    }
    return {roll, pitch, yaw};
}

PoseRow poseRowFromTransform(const Eigen::Matrix4d& transform)
{
    const auto rpy = rollPitchYawFromRotation(transform.block<3, 3>(0, 0));

    PoseRow row;
    row.x = transform(0, 3);
    row.y = transform(1, 3);
    row.z = transform(2, 3);
    row.roll = rpy[0];
    row.pitch = rpy[1];
    row.yaw = rpy[2];
    return row;
}

PoseRow poseError(const PoseRow& desired, const PoseRow& actual)
{
    PoseRow output;
    output.x = desired.x - actual.x;
    output.y = desired.y - actual.y;
    output.z = desired.z - actual.z;
    output.roll = normalizeAngle(desired.roll - actual.roll);
    output.pitch = normalizeAngle(desired.pitch - actual.pitch);
    output.yaw = normalizeAngle(desired.yaw - actual.yaw);
    return output;
}

WrenchRow wrenchRowFromMessage(const geometry_msgs::WrenchStamped& message)
{
    WrenchRow row;
    row.fx = message.wrench.force.x;
    row.fy = message.wrench.force.y;
    row.fz = message.wrench.force.z;
    row.tx = message.wrench.torque.x;
    row.ty = message.wrench.torque.y;
    row.tz = message.wrench.torque.z;
    return row;
}

double forceNorm(const WrenchRow& wrench)
{
    return std::sqrt(wrench.fx * wrench.fx + wrench.fy * wrench.fy + wrench.fz * wrench.fz);
}

WrenchRow interpolateWrench(const WrenchRow& start, const WrenchRow& end, double alpha)
{
    WrenchRow output;
    output.fx = (1.0 - alpha) * start.fx + alpha * end.fx;
    output.fy = (1.0 - alpha) * start.fy + alpha * end.fy;
    output.fz = (1.0 - alpha) * start.fz + alpha * end.fz;
    output.tx = (1.0 - alpha) * start.tx + alpha * end.tx;
    output.ty = (1.0 - alpha) * start.ty + alpha * end.ty;
    output.tz = (1.0 - alpha) * start.tz + alpha * end.tz;
    return output;
}

std::string localTimestampString()
{
    const std::time_t now = std::time(nullptr);
    std::tm local_time{};
    localtime_r(&now, &local_time);

    char buffer[32];
    std::strftime(buffer, sizeof(buffer), "%Y%m%d_%H%M%S", &local_time);
    return std::string(buffer);
}

std::string sanitizePathToken(const std::string& input)
{
    std::string output;
    output.reserve(input.size());
    for (const char character : input) {
        if ((character >= 'a' && character <= 'z') || (character >= 'A' && character <= 'Z') ||
            (character >= '0' && character <= '9') || character == '_' || character == '-') {
            output.push_back(character);
        } else {
            output.push_back('_');
        }
    }
    return output.empty() ? "run" : output;
}

bool directoryExists(const std::string& path)
{
    struct stat status {};
    return ::stat(path.c_str(), &status) == 0 && S_ISDIR(status.st_mode);
}

bool createDirectories(const std::string& path)
{
    if (path.empty() || directoryExists(path)) {
        return true;
    }

    std::string partial = (!path.empty() && path.front() == '/') ? "/" : "";
    std::stringstream stream(path);
    std::string part;
    while (std::getline(stream, part, '/')) {
        if (part.empty()) {
            continue;
        }
        if (!partial.empty() && partial.back() != '/') {
            partial += "/";
        }
        partial += part;
        if (directoryExists(partial)) {
            continue;
        }
        if (::mkdir(partial.c_str(), 0775) != 0 && errno != EEXIST) {
            return false;
        }
    }
    return directoryExists(path);
}

void writePoseColumns(std::ofstream& stream, const PoseRow& pose)
{
    stream << ',' << pose.x << ',' << pose.y << ',' << pose.z << ',' << pose.roll << ',' << pose.pitch << ','
           << pose.yaw;
}

void writeWrenchColumns(std::ofstream& stream, const WrenchRow& wrench)
{
    stream << ',' << wrench.fx << ',' << wrench.fy << ',' << wrench.fz << ',' << wrench.tx << ',' << wrench.ty
           << ',' << wrench.tz;
}

}  // namespace

class ExperimentRecorder
{
public:
    ExperimentRecorder(ros::NodeHandle node_handle, ros::NodeHandle private_node_handle)
        : node_handle_(std::move(node_handle)), private_node_handle_(std::move(private_node_handle))
    {
        loadParameters();
        openRunDirectory();
        writeMetadata();
        writeHeaders();

        state_subscriber_ = node_handle_.subscribe(state_topic_, 20, &ExperimentRecorder::stateCallback, this);
        contact_wrench_subscriber_ =
            node_handle_.subscribe(contact_wrench_topic_, 50, &ExperimentRecorder::contactWrenchCallback, this);
        contact_state_subscriber_ =
            node_handle_.subscribe(contact_state_topic_, 50, &ExperimentRecorder::contactStateCallback, this);
        trajectory_subscriber_ =
            node_handle_.subscribe(trajectory_topic_, 1, &ExperimentRecorder::trajectoryCallback, this);

        record_timer_ =
            node_handle_.createTimer(ros::Duration(record_interval_), &ExperimentRecorder::recordTimerCallback, this);

        ROS_INFO_STREAM("experiment_recorder: output directory = " << output_directory_);
    }

private:
    void loadParameters()
    {
        ros::NodeHandle topics_nh(private_node_handle_, "topics");
        ros::NodeHandle frames_nh(private_node_handle_, "frames");
        ros::NodeHandle tcp_nh(private_node_handle_, "tcp");
        ros::NodeHandle recorder_nh(private_node_handle_, "recorder");

        topics_nh.param<std::string>("state", state_topic_, "/franka_state_controller/franka_states");
        topics_nh.param<std::string>("contact_wrench", contact_wrench_topic_,
                                     "/space_assembly/ft_sensor/contact_wrench");
        topics_nh.param<std::string>("contact_state", contact_state_topic_, "/space_assembly/data/contact_state");
        topics_nh.param<std::string>("trajectory", trajectory_topic_, "/space_assembly/control/trajectory");

        frames_nh.param<std::string>("base_frame_id", base_frame_id_, "panda_link0");
        if (!tcp_frame::readTcpFrameParameters(tcp_nh, &tcp_config_)) {
            throw std::runtime_error("experiment_recorder failed to read TCP frame parameters");
        }

        recorder_nh.param<std::string>("output_root", output_root_, output_root_);
        recorder_nh.param<std::string>("run_id", run_id_, run_id_);
        recorder_nh.param("record_interval", record_interval_, record_interval_);
        recorder_nh.param("write_header", write_header_, write_header_);
        record_interval_ = std::max(1.0e-3, record_interval_);
        run_id_ = sanitizePathToken(run_id_);
    }

    void openRunDirectory()
    {
        output_directory_ = output_root_ + "/" + localTimestampString() + "_" + run_id_;
        if (!createDirectories(output_directory_)) {
            throw std::runtime_error("experiment_recorder failed to create output directory: " + output_directory_);
        }

        robot_stream_.open(output_directory_ + "/robot_timeseries.csv", std::ios::out | std::ios::trunc);
        boundary_stream_.open(output_directory_ + "/contact_boundary_points.csv", std::ios::out | std::ios::trunc);
        metadata_stream_.open(output_directory_ + "/metadata.yaml", std::ios::out | std::ios::trunc);
        if (!robot_stream_.is_open() || !boundary_stream_.is_open() || !metadata_stream_.is_open()) {
            throw std::runtime_error("experiment_recorder failed to open output files in: " + output_directory_);
        }
        robot_stream_ << std::fixed << std::setprecision(9);
        boundary_stream_ << std::fixed << std::setprecision(9);
    }

    void writeMetadata()
    {
        metadata_stream_ << "run_id: " << run_id_ << "\n";
        metadata_stream_ << "created_at: " << localTimestampString() << "\n";
        metadata_stream_ << "base_frame_id: " << base_frame_id_ << "\n";
        metadata_stream_ << "tcp_frame_id: " << tcp_config_.frame_id << "\n";
        metadata_stream_ << "record_interval: " << record_interval_ << "\n";
        metadata_stream_ << "topics:\n";
        metadata_stream_ << "  state: " << state_topic_ << "\n";
        metadata_stream_ << "  contact_wrench: " << contact_wrench_topic_ << "\n";
        metadata_stream_ << "  contact_state: " << contact_state_topic_ << "\n";
        metadata_stream_ << "  trajectory: " << trajectory_topic_ << "\n";
    }

    void writeHeaders()
    {
        if (!write_header_) {
            return;
        }

        robot_stream_ << "t,ros_time";
        robot_stream_ << ",actual_x,actual_y,actual_z,actual_roll,actual_pitch,actual_yaw";
        robot_stream_ << ",desired_x,desired_y,desired_z,desired_roll,desired_pitch,desired_yaw";
        robot_stream_ << ",error_x,error_y,error_z,error_roll,error_pitch,error_yaw";
        robot_stream_ << ",contact_fx,contact_fy,contact_fz,contact_tx,contact_ty,contact_tz";
        robot_stream_ << ",force_norm,in_contact\n";

        boundary_stream_ << "t,ros_time,alpha,force_norm,on_threshold";
        boundary_stream_ << ",O_T_attachment_x,O_T_attachment_y,O_T_attachment_z,O_T_attachment_roll,"
                            "O_T_attachment_pitch,O_T_attachment_yaw";
        boundary_stream_ << ",contact_fx,contact_fy,contact_fz,contact_tx,contact_ty,contact_tz\n";
    }

    void stateCallback(const franka_msgs::FrankaStateConstPtr& message)
    {
        latest_state_ = *message;
        has_state_ = true;
    }

    void contactWrenchCallback(const geometry_msgs::WrenchStampedConstPtr& message)
    {
        latest_contact_wrench_ = *message;
        has_contact_wrench_ = true;
    }

    void contactStateCallback(const space_assembly_msgs::ContactStateConstPtr& message)
    {
        latest_contact_state_ = *message;
        has_contact_state_ = true;
        if (message->rising_edge || message->falling_edge) {
            const Sample sample = makeCurrentSample(message->header.stamp.isZero() ? ros::Time::now()
                                                                                   : message->header.stamp);
            if (message->rising_edge && sample.valid) {
                writeBoundaryPoint(*message, sample);
            }
        }
    }

    void trajectoryCallback(const space_assembly_msgs::ReferenceTrajectoryConstPtr& message)
    {
        ActiveTrajectory trajectory;
        trajectory.start_time = message->header.stamp.isZero() ? ros::Time::now() : message->header.stamp;
        trajectory.hold_last_point = message->hold_last_point;

        for (const auto& point : message->points) {
            if (!point.has_pose) {
                continue;
            }
            TrajectoryPoint converted;
            converted.time_from_start = point.time_from_start;
            converted.transform = transformations::transformFromPose(point.pose);
            trajectory.points.push_back(converted);
        }
        std::sort(trajectory.points.begin(), trajectory.points.end(),
                  [](const TrajectoryPoint& lhs, const TrajectoryPoint& rhs) {
                      return lhs.time_from_start < rhs.time_from_start;
                  });
        if (!trajectory.points.empty()) {
            trajectory.duration = trajectory.points.back().time_from_start.toSec();
            trajectory.valid = true;
        }
        active_trajectory_ = trajectory;
    }

    void recordTimerCallback(const ros::TimerEvent& event)
    {
        const Sample sample = makeCurrentSample(event.current_real);
        writeRobotTimeseries(sample);
        if (sample.valid) {
            previous_sample_ = sample;
            has_previous_sample_ = true;
        }
    }

    Sample makeCurrentSample(const ros::Time& stamp) const
    {
        Sample sample;
        sample.stamp = stamp;
        sample.t = (stamp - run_start_time_).toSec();
        if (!has_state_) {
            return sample;
        }
        const Eigen::Matrix4d transform_base_ee = transformations::transformFromFrankaArray(latest_state_.O_T_EE);
        sample.transform_base_tcp = tcp_frame::transformBaseTcp(transform_base_ee, tcp_config_.transform_ee_tcp);
        if (has_contact_wrench_) {
            sample.contact_wrench = wrenchRowFromMessage(latest_contact_wrench_);
            sample.force_norm = forceNorm(sample.contact_wrench);
        }
        sample.valid = true;
        return sample;
    }

    bool sampleDesiredTransform(const ros::Time& stamp, Eigen::Matrix4d* transform) const
    {
        if (!active_trajectory_.valid || active_trajectory_.points.empty()) {
            return false;
        }
        const double elapsed = (stamp - active_trajectory_.start_time).toSec();
        if (elapsed < 0.0) {
            return false;
        }
        if (elapsed >= active_trajectory_.duration) {
            if (!active_trajectory_.hold_last_point) {
                return false;
            }
            *transform = active_trajectory_.points.back().transform;
            return true;
        }
        if (active_trajectory_.points.size() == 1 || elapsed <= active_trajectory_.points.front().time_from_start.toSec()) {
            *transform = active_trajectory_.points.front().transform;
            return true;
        }
        for (std::size_t index = 1; index < active_trajectory_.points.size(); ++index) {
            const auto& previous = active_trajectory_.points[index - 1];
            const auto& next = active_trajectory_.points[index];
            const double t0 = previous.time_from_start.toSec();
            const double t1 = next.time_from_start.toSec();
            if (elapsed <= t1) {
                const double alpha = (t1 > t0) ? (elapsed - t0) / (t1 - t0) : 0.0;
                *transform = transformations::interpolateTransform(previous.transform, next.transform, alpha);
                return true;
            }
        }
        *transform = active_trajectory_.points.back().transform;
        return true;
    }

    void writeRobotTimeseries(const Sample& sample)
    {
        const ros::Time stamp = sample.stamp.isZero() ? ros::Time::now() : sample.stamp;
        const double t = (stamp - run_start_time_).toSec();
        robot_stream_ << t << ',' << stamp.toSec();

        PoseRow actual_pose;
        if (sample.valid) {
            actual_pose = poseRowFromTransform(sample.transform_base_tcp);
            writePoseColumns(robot_stream_, actual_pose);
        } else {
            writeNaNColumns(robot_stream_, 6);
        }

        Eigen::Matrix4d desired_transform = Eigen::Matrix4d::Identity();
        const bool has_desired = sampleDesiredTransform(stamp, &desired_transform);
        PoseRow desired_pose;
        if (has_desired) {
            desired_pose = poseRowFromTransform(desired_transform);
            writePoseColumns(robot_stream_, desired_pose);
        } else {
            writeNaNColumns(robot_stream_, 6);
        }

        if (has_desired && sample.valid) {
            writePoseColumns(robot_stream_, poseError(desired_pose, actual_pose));
        } else {
            writeNaNColumns(robot_stream_, 6);
        }

        if (has_contact_wrench_) {
            writeWrenchColumns(robot_stream_, wrenchRowFromMessage(latest_contact_wrench_));
        } else {
            writeNaNColumns(robot_stream_, 6);
        }

        robot_stream_ << ',' << (has_contact_state_ ? latest_contact_state_.force_norm : kNaN);
        robot_stream_ << ',' << (has_contact_state_ && latest_contact_state_.in_contact ? 1 : 0) << '\n';
    }

    void writeNaNColumns(std::ofstream& stream, int count) const
    {
        for (int index = 0; index < count; ++index) {
            stream << ',' << kNaN;
        }
    }

    void writeBoundaryPoint(const space_assembly_msgs::ContactState& state, const Sample& current_sample)
    {
        double alpha = 1.0;
        Eigen::Matrix4d boundary_transform = current_sample.transform_base_tcp;
        WrenchRow boundary_wrench = current_sample.contact_wrench;
        double boundary_force_norm = current_sample.force_norm;
        ros::Time boundary_stamp = current_sample.stamp;

        if (has_previous_sample_ && previous_sample_.valid && std::isfinite(previous_sample_.force_norm) &&
            std::isfinite(current_sample.force_norm) && current_sample.force_norm > previous_sample_.force_norm) {
            alpha = (state.on_threshold - previous_sample_.force_norm) /
                    (current_sample.force_norm - previous_sample_.force_norm);
            alpha = std::max(0.0, std::min(1.0, alpha));
            boundary_transform = transformations::interpolateTransform(previous_sample_.transform_base_tcp,
                                                                        current_sample.transform_base_tcp, alpha);
            boundary_wrench = interpolateWrench(previous_sample_.contact_wrench, current_sample.contact_wrench, alpha);
            boundary_force_norm = (1.0 - alpha) * previous_sample_.force_norm + alpha * current_sample.force_norm;
            boundary_stamp = previous_sample_.stamp + (current_sample.stamp - previous_sample_.stamp) * alpha;
        }

        boundary_stream_ << (boundary_stamp - run_start_time_).toSec() << ',' << boundary_stamp.toSec() << ',' << alpha
                         << ',' << boundary_force_norm << ',' << state.on_threshold;
        writePoseColumns(boundary_stream_, poseRowFromTransform(boundary_transform));
        writeWrenchColumns(boundary_stream_, boundary_wrench);
        boundary_stream_ << '\n';
    }

    ros::NodeHandle node_handle_;
    ros::NodeHandle private_node_handle_;

    ros::Subscriber state_subscriber_;
    ros::Subscriber contact_wrench_subscriber_;
    ros::Subscriber contact_state_subscriber_;
    ros::Subscriber trajectory_subscriber_;
    ros::Timer record_timer_;

    std::string state_topic_;
    std::string contact_wrench_topic_;
    std::string contact_state_topic_;
    std::string trajectory_topic_;
    std::string base_frame_id_;
    tcp_frame::TcpFrameConfig tcp_config_;

    std::string output_root_{"/home/developer/catkin_ws/output/runs"};
    std::string run_id_{"experiment"};
    std::string output_directory_;
    double record_interval_ = 0.01;
    bool write_header_ = true;
    ros::Time run_start_time_{ros::Time::now()};

    std::ofstream robot_stream_;
    std::ofstream boundary_stream_;
    std::ofstream metadata_stream_;

    bool has_state_ = false;
    bool has_contact_wrench_ = false;
    bool has_contact_state_ = false;
    franka_msgs::FrankaState latest_state_;
    geometry_msgs::WrenchStamped latest_contact_wrench_;
    space_assembly_msgs::ContactState latest_contact_state_;
    ActiveTrajectory active_trajectory_;

    bool has_previous_sample_ = false;
    Sample previous_sample_;
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "experiment_recorder");
    try {
        ExperimentRecorder recorder(ros::NodeHandle{}, ros::NodeHandle{"~"});
        ros::spin();
    } catch (const std::exception& error) {
        ROS_FATAL_STREAM("experiment_recorder: " << error.what());
        return 1;
    }
    return 0;
}
