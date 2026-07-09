#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <franka_msgs/FrankaState.h>
#include <geometry_msgs/TwistStamped.h>
#include <ros/ros.h>
#include <space_assembly_common/tcp_frame.h>
#include <space_assembly_common/transformations.h>
#include <space_assembly_msgs/ReferenceTrajectory.h>
#include <sys/stat.h>
#include <sys/types.h>

namespace {

namespace tcp_frame = space_assembly_common::tcp_frame;
namespace transformations = space_assembly_common::transformations;

struct PoseRow
{
    double t = 0.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
};

struct TrajectoryPoint
{
    ros::Duration time_from_start;
    Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
};

struct ActiveTrajectory
{
    bool valid = false;
    std::string trajectory_id;
    ros::Time start_time;
    double duration = 0.0;
    std::vector<TrajectoryPoint> points;
};

double normalizeAngle(double angle) {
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

std::array<double, 3> rollPitchYawFromRotation(const Eigen::Matrix3d &rotation) {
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

PoseRow poseRowFromTransform(double t, const Eigen::Matrix4d &transform) {
    const std::array<double, 3> rpy = rollPitchYawFromRotation(transform.block<3, 3>(0, 0));

    PoseRow row;
    row.t = t;
    row.x = transform(0, 3);
    row.y = transform(1, 3);
    row.z = transform(2, 3);
    row.roll = rpy[0];
    row.pitch = rpy[1];
    row.yaw = rpy[2];
    return row;
}

PoseRow errorRowFromDesiredActual(const PoseRow &desired, const PoseRow &actual) {
    PoseRow error;
    error.t = desired.t;
    error.x = desired.x - actual.x;
    error.y = desired.y - actual.y;
    error.z = desired.z - actual.z;
    error.roll = normalizeAngle(desired.roll - actual.roll);
    error.pitch = normalizeAngle(desired.pitch - actual.pitch);
    error.yaw = normalizeAngle(desired.yaw - actual.yaw);
    return error;
}

std::string sanitizePathToken(const std::string &input) {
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
    return output.empty() ? "trajectory" : output;
}

std::string localTimestampString() {
    const std::time_t now = std::time(nullptr);
    std::tm local_time{};
    localtime_r(&now, &local_time);

    char buffer[32];
    std::strftime(buffer, sizeof(buffer), "%Y%m%d_%H%M%S", &local_time);
    return std::string(buffer);
}

bool directoryExists(const std::string &path) {
    struct stat status {};
    return ::stat(path.c_str(), &status) == 0 && S_ISDIR(status.st_mode);
}

bool createDirectories(const std::string &path) {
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

void writeHeader(std::ofstream &stream) { stream << "t,x,y,z,roll,pitch,yaw\n"; }

void writeRow(std::ofstream &stream, const PoseRow &row) {
    stream << std::fixed << std::setprecision(9) << row.t << ',' << row.x << ',' << row.y << ',' << row.z << ','
           << row.roll << ',' << row.pitch << ',' << row.yaw << '\n';
}

} // namespace

class TrajectoryTrackingRecorder
{
public:
    TrajectoryTrackingRecorder(ros::NodeHandle node_handle, ros::NodeHandle private_node_handle)
        : node_handle_(std::move(node_handle)), private_node_handle_(std::move(private_node_handle)) {
        loadParameters();

        trajectory_subscriber_ = node_handle_.subscribe(
            trajectory_topic_, 1, &TrajectoryTrackingRecorder::trajectoryCallback, this);
        state_subscriber_ =
            node_handle_.subscribe(state_topic_, 1, &TrajectoryTrackingRecorder::stateCallback, this);
        error_publisher_ = node_handle_.advertise<geometry_msgs::TwistStamped>(error_topic_, 10);
        record_timer_ = node_handle_.createTimer(ros::Duration(record_interval_),
                                                 &TrajectoryTrackingRecorder::recordTimerCallback, this);

        ROS_INFO_STREAM("trajectory_tracking_recorder: waiting for trajectory on " << trajectory_topic_);
        ROS_INFO_STREAM("trajectory_tracking_recorder: output root = " << output_root_);
    }

private:
    void loadParameters() {
        ros::NodeHandle topics_nh(private_node_handle_, "topics");
        ros::NodeHandle frames_nh(private_node_handle_, "frames");
        ros::NodeHandle tcp_nh(private_node_handle_, "tcp");
        ros::NodeHandle recorder_nh(private_node_handle_, "recorder");

        topics_nh.param<std::string>("trajectory", trajectory_topic_, "/space_assembly/control/trajectory");
        topics_nh.param<std::string>("state", state_topic_, "/franka_state_controller/franka_states");
        topics_nh.param<std::string>("error", error_topic_, "/space_assembly/data/trajectory_error");
        frames_nh.param<std::string>("base_frame_id", base_frame_id_, "panda_link0");

        if (!tcp_frame::readTcpFrameParameters(tcp_nh, &tcp_config_)) {
            throw std::runtime_error("trajectory_tracking_recorder failed to read TCP frame parameters");
        }

        recorder_nh.param<std::string>("output_root", output_root_, output_root_);
        recorder_nh.param("record_interval", record_interval_, record_interval_);
        recorder_nh.param("post_record_duration", post_record_duration_, post_record_duration_);
        recorder_nh.param("write_header", write_header_, write_header_);
        record_interval_ = std::max(1.0e-3, record_interval_);
        post_record_duration_ = std::max(0.0, post_record_duration_);
    }

    void trajectoryCallback(const space_assembly_msgs::ReferenceTrajectoryConstPtr &message) {
        ActiveTrajectory trajectory;
        trajectory.trajectory_id = message->trajectory_id.empty() ? "trajectory" : message->trajectory_id;
        trajectory.start_time = message->header.stamp.isZero() ? ros::Time::now() : message->header.stamp;

        for (const auto &point : message->points) {
            if (!point.has_pose) {
                continue;
            }
            TrajectoryPoint converted_point;
            converted_point.time_from_start = point.time_from_start;
            converted_point.transform = transformations::transformFromPose(point.pose);
            trajectory.points.push_back(converted_point);
        }

        if (trajectory.points.empty()) {
            ROS_WARN_STREAM("trajectory_tracking_recorder: ignored trajectory `" << trajectory.trajectory_id
                                                                                 << "` without pose points");
            return;
        }

        std::sort(trajectory.points.begin(), trajectory.points.end(),
                  [](const TrajectoryPoint &lhs, const TrajectoryPoint &rhs) {
                      return lhs.time_from_start < rhs.time_from_start;
                  });
        trajectory.duration = trajectory.points.back().time_from_start.toSec();
        trajectory.valid = true;

        closeFiles();
        active_trajectory_ = trajectory;
        final_sample_written_ = false;
        if (!openFiles(active_trajectory_)) {
            active_trajectory_ = ActiveTrajectory{};
            return;
        }

        ROS_INFO_STREAM("trajectory_tracking_recorder: recording trajectory `" << active_trajectory_.trajectory_id
                                                                               << "` to " << active_output_dir_);
    }

    void stateCallback(const franka_msgs::FrankaStateConstPtr &message) {
        latest_state_ = *message;
        has_state_ = true;
    }

    void recordTimerCallback(const ros::TimerEvent &event) {
        if (!active_trajectory_.valid || !files_open_ || !has_state_) {
            return;
        }

        const double elapsed = (event.current_real - active_trajectory_.start_time).toSec();
        if (elapsed < 0.0) {
            return;
        }

        const double stop_time = active_trajectory_.duration + post_record_duration_;
        if (elapsed >= stop_time) {
            if (!final_sample_written_) {
                writeSample(stop_time, event.current_real);
                final_sample_written_ = true;
            }
            closeFiles();
            active_trajectory_ = ActiveTrajectory{};
            ROS_INFO_STREAM("trajectory_tracking_recorder: finished " << active_output_dir_);
            return;
        }

        writeSample(elapsed, event.current_real);
    }

    bool openFiles(const ActiveTrajectory &trajectory) {
        const std::string directory =
            output_root_ + "/" + localTimestampString() + "_" + sanitizePathToken(trajectory.trajectory_id);
        if (!createDirectories(directory)) {
            ROS_ERROR_STREAM("trajectory_tracking_recorder: failed to create output directory " << directory);
            return false;
        }

        desired_stream_.open(directory + "/desired_trajectory.csv", std::ios::out | std::ios::trunc);
        actual_stream_.open(directory + "/actual_trajectory.csv", std::ios::out | std::ios::trunc);
        error_stream_.open(directory + "/tracking_error.csv", std::ios::out | std::ios::trunc);
        if (!desired_stream_.is_open() || !actual_stream_.is_open() || !error_stream_.is_open()) {
            ROS_ERROR_STREAM("trajectory_tracking_recorder: failed to open CSV files in " << directory);
            closeFiles();
            return false;
        }

        if (write_header_) {
            writeHeader(desired_stream_);
            writeHeader(actual_stream_);
            writeHeader(error_stream_);
        }
        active_output_dir_ = directory;
        files_open_ = true;
        return true;
    }

    void closeFiles() {
        if (desired_stream_.is_open()) {
            desired_stream_.close();
        }
        if (actual_stream_.is_open()) {
            actual_stream_.close();
        }
        if (error_stream_.is_open()) {
            error_stream_.close();
        }
        files_open_ = false;
    }

    void writeSample(double elapsed, const ros::Time &stamp) {
        const double desired_elapsed = std::min(std::max(0.0, elapsed), active_trajectory_.duration);
        const Eigen::Matrix4d desired_transform = sampleDesiredTransform(desired_elapsed);
        const Eigen::Matrix4d actual_transform = currentActualTransform();

        const PoseRow desired = poseRowFromTransform(elapsed, desired_transform);
        const PoseRow actual = poseRowFromTransform(elapsed, actual_transform);
        const PoseRow error = errorRowFromDesiredActual(desired, actual);

        writeRow(desired_stream_, desired);
        writeRow(actual_stream_, actual);
        writeRow(error_stream_, error);
        publishError(stamp, error);
    }

    Eigen::Matrix4d sampleDesiredTransform(double elapsed) const {
        const auto &points = active_trajectory_.points;
        if (elapsed <= points.front().time_from_start.toSec()) {
            return points.front().transform;
        }
        if (elapsed >= points.back().time_from_start.toSec()) {
            return points.back().transform;
        }

        const auto upper =
            std::lower_bound(points.begin(), points.end(), elapsed, [](const TrajectoryPoint &point, double seconds) {
                return point.time_from_start.toSec() < seconds;
            });
        if (upper == points.begin()) {
            return upper->transform;
        }
        if (upper == points.end()) {
            return points.back().transform;
        }

        const auto lower = std::prev(upper);
        const double lower_time = lower->time_from_start.toSec();
        const double upper_time = upper->time_from_start.toSec();
        const double alpha = (upper_time - lower_time > 1.0e-9) ? (elapsed - lower_time) / (upper_time - lower_time)
                                                                : 1.0;
        return transformations::interpolateTransform(lower->transform, upper->transform, alpha);
    }

    Eigen::Matrix4d currentActualTransform() const {
        const Eigen::Matrix4d transform_base_ee = transformations::transformFromFrankaArray(latest_state_.O_T_EE);
        return tcp_frame::transformBaseTcp(transform_base_ee, tcp_config_.transform_ee_tcp);
    }

    void publishError(const ros::Time &stamp, const PoseRow &error) {
        geometry_msgs::TwistStamped message;
        message.header.stamp = stamp;
        message.header.frame_id = base_frame_id_;
        message.twist.linear.x = error.x;
        message.twist.linear.y = error.y;
        message.twist.linear.z = error.z;
        message.twist.angular.x = error.roll;
        message.twist.angular.y = error.pitch;
        message.twist.angular.z = error.yaw;
        error_publisher_.publish(message);
    }

    ros::NodeHandle node_handle_;
    ros::NodeHandle private_node_handle_;

    std::string trajectory_topic_;
    std::string state_topic_;
    std::string error_topic_;
    std::string base_frame_id_;
    std::string output_root_{"/home/developer/catkin_ws/output/trajectory_tracking"};
    double record_interval_{0.01};
    double post_record_duration_{0.0};
    bool write_header_{true};
    tcp_frame::TcpFrameConfig tcp_config_;

    ActiveTrajectory active_trajectory_;
    bool final_sample_written_{false};
    bool has_state_{false};
    franka_msgs::FrankaState latest_state_;

    std::string active_output_dir_;
    bool files_open_{false};
    std::ofstream desired_stream_;
    std::ofstream actual_stream_;
    std::ofstream error_stream_;

    ros::Subscriber trajectory_subscriber_;
    ros::Subscriber state_subscriber_;
    ros::Publisher error_publisher_;
    ros::Timer record_timer_;
};

int main(int argc, char **argv) {
    ros::init(argc, argv, "trajectory_tracking_recorder");
    try {
        TrajectoryTrackingRecorder recorder(ros::NodeHandle{}, ros::NodeHandle{"~"});
        ros::spin();
    } catch (const std::exception &error) {
        ROS_FATAL_STREAM("trajectory_tracking_recorder: " << error.what());
        return 1;
    }
    return 0;
}
