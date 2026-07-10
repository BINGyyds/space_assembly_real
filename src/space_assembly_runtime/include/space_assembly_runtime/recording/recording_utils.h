#pragma once

#include <limits>
#include <ostream>
#include <string>

#include <Eigen/Core>
#include <geometry_msgs/WrenchStamped.h>
#include <ros/time.h>

namespace space_assembly_runtime {
namespace recording {

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

struct PoseRow {
  double t = kNaN;
  double x = kNaN;
  double y = kNaN;
  double z = kNaN;
  double roll = kNaN;
  double pitch = kNaN;
  double yaw = kNaN;
};

struct WrenchRow {
  double fx = kNaN;
  double fy = kNaN;
  double fz = kNaN;
  double tx = kNaN;
  double ty = kNaN;
  double tz = kNaN;
};

struct ContactSample {
  bool valid = false;
  ros::Time stamp;
  Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
  WrenchRow wrench;
  double force_norm = kNaN;
};

struct ContactBoundary {
  double alpha = 1.0;
  ros::Time stamp;
  Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
  WrenchRow wrench;
  double force_norm = kNaN;
};

std::string sanitizePathToken(const std::string &value);
std::string localTimestampString();
bool createDirectories(const std::string &path);

PoseRow poseRowFromTransform(const Eigen::Matrix4d &transform, double t = kNaN);
PoseRow poseError(const PoseRow &desired, const PoseRow &actual);
WrenchRow wrenchRowFromMessage(const geometry_msgs::WrenchStamped &message);
double forceNorm(const WrenchRow &wrench);
ContactBoundary interpolateContactBoundary(const ContactSample &previous,
                                           const ContactSample &current,
                                           double threshold);

void writePoseCsvHeader(std::ostream &stream);
void writePoseCsvRow(std::ostream &stream, const PoseRow &row);
void writePoseColumns(std::ostream &stream, const PoseRow &pose);
void writeWrenchColumns(std::ostream &stream, const WrenchRow &wrench);
void writeNaNColumns(std::ostream &stream, int count);

} // namespace recording
} // namespace space_assembly_runtime
