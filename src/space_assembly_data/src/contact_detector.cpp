#include <algorithm>
#include <cmath>
#include <string>
#include <utility>

#include <geometry_msgs/WrenchStamped.h>
#include <ros/ros.h>
#include <space_assembly_msgs/ContactState.h>

namespace {

double forceNorm(const geometry_msgs::WrenchStamped& message)
{
    const double fx = message.wrench.force.x;
    const double fy = message.wrench.force.y;
    const double fz = message.wrench.force.z;
    return std::sqrt(fx * fx + fy * fy + fz * fz);
}

}  // namespace

class ContactDetector
{
public:
    ContactDetector(ros::NodeHandle node_handle, ros::NodeHandle private_node_handle)
        : node_handle_(std::move(node_handle)), private_node_handle_(std::move(private_node_handle))
    {
        loadParameters();
        contact_subscriber_ =
            node_handle_.subscribe(contact_wrench_topic_, 50, &ContactDetector::contactWrenchCallback, this);
        state_publisher_ = node_handle_.advertise<space_assembly_msgs::ContactState>(contact_state_topic_, 20);

        ROS_INFO_STREAM("contact_detector: contact wrench topic = " << contact_wrench_topic_);
        ROS_INFO_STREAM("contact_detector: contact state topic = " << contact_state_topic_);
        ROS_INFO_STREAM("contact_detector: on/off threshold = " << on_threshold_ << " / " << off_threshold_);
    }

private:
    void loadParameters()
    {
        ros::NodeHandle topics_nh(private_node_handle_, "topics");
        ros::NodeHandle detector_nh(private_node_handle_, "contact_detector");

        topics_nh.param<std::string>("contact_wrench", contact_wrench_topic_,
                                     "/space_assembly/ft_sensor/contact_wrench");
        topics_nh.param<std::string>("contact_state", contact_state_topic_, "/space_assembly/data/contact_state");

        detector_nh.param("contact_on_threshold", on_threshold_, on_threshold_);
        detector_nh.param("contact_off_threshold", off_threshold_, off_threshold_);
        detector_nh.param("contact_on_duration", on_duration_, on_duration_);
        detector_nh.param("contact_off_duration", off_duration_, off_duration_);

        on_threshold_ = std::max(0.0, on_threshold_);
        off_threshold_ = std::max(0.0, std::min(off_threshold_, on_threshold_));
        on_duration_ = std::max(0.0, on_duration_);
        off_duration_ = std::max(0.0, off_duration_);
    }

    void contactWrenchCallback(const geometry_msgs::WrenchStampedConstPtr& message)
    {
        const ros::Time stamp = message->header.stamp.isZero() ? ros::Time::now() : message->header.stamp;
        const double norm = forceNorm(*message);
        bool rising_edge = false;
        bool falling_edge = false;

        if (!in_contact_) {
            updateOnCandidate(stamp, norm);
            if (on_candidate_active_ && (stamp - on_candidate_start_).toSec() >= on_duration_) {
                in_contact_ = true;
                rising_edge = true;
                on_candidate_active_ = false;
                off_candidate_active_ = false;
            }
        } else {
            updateOffCandidate(stamp, norm);
            if (off_candidate_active_ && (stamp - off_candidate_start_).toSec() >= off_duration_) {
                in_contact_ = false;
                falling_edge = true;
                on_candidate_active_ = false;
                off_candidate_active_ = false;
            }
        }

        space_assembly_msgs::ContactState state;
        state.header = message->header;
        state.header.stamp = stamp;
        state.in_contact = in_contact_;
        state.rising_edge = rising_edge;
        state.falling_edge = falling_edge;
        state.force_norm = norm;
        state.on_threshold = on_threshold_;
        state.off_threshold = off_threshold_;
        state_publisher_.publish(state);
    }

    void updateOnCandidate(const ros::Time& stamp, double norm)
    {
        if (norm >= on_threshold_) {
            if (!on_candidate_active_) {
                on_candidate_active_ = true;
                on_candidate_start_ = stamp;
            }
        } else {
            on_candidate_active_ = false;
        }
    }

    void updateOffCandidate(const ros::Time& stamp, double norm)
    {
        if (norm <= off_threshold_) {
            if (!off_candidate_active_) {
                off_candidate_active_ = true;
                off_candidate_start_ = stamp;
            }
        } else {
            off_candidate_active_ = false;
        }
    }

    ros::NodeHandle node_handle_;
    ros::NodeHandle private_node_handle_;
    ros::Subscriber contact_subscriber_;
    ros::Publisher state_publisher_;

    std::string contact_wrench_topic_;
    std::string contact_state_topic_;
    double on_threshold_ = 5.0;
    double off_threshold_ = 3.0;
    double on_duration_ = 0.02;
    double off_duration_ = 0.05;

    bool in_contact_ = false;
    bool on_candidate_active_ = false;
    bool off_candidate_active_ = false;
    ros::Time on_candidate_start_;
    ros::Time off_candidate_start_;
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "contact_detector");
    ContactDetector detector(ros::NodeHandle{}, ros::NodeHandle{"~"});
    ros::spin();
    return 0;
}
