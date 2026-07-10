#include "space_assembly_runtime/recording/recording_utils.h"

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <ctime>
#include <iomanip>
#include <sys/stat.h>
#include <sys/types.h>

#include <space_assembly_common/math_utils.h>
#include <space_assembly_common/transformations.h>

namespace space_assembly_runtime {
namespace recording {

namespace math_utils = space_assembly_common::math_utils;
namespace transformations = space_assembly_common::transformations;

std::string sanitizePathToken(const std::string &value) {
  std::string output;
  output.reserve(value.size());
  for (const unsigned char character : value) {
    output.push_back(std::isalnum(character) || character == '-' ||
                             character == '_'
                         ? static_cast<char>(character)
                         : '_');
  }
  return output.empty() ? "run" : output;
}

std::string localTimestampString() {
  const std::time_t now =
      std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
  std::tm local_time{};
  localtime_r(&now, &local_time);
  char buffer[32]{};
  std::strftime(buffer, sizeof(buffer), "%Y%m%d_%H%M%S", &local_time);
  return buffer;
}

bool createDirectories(const std::string &path) {
  if (path.empty()) {
    return false;
  }
  std::string current;
  if (path.front() == '/') {
    current = "/";
  }
  std::size_t begin = path.front() == '/' ? 1 : 0;
  while (begin <= path.size()) {
    const std::size_t end = path.find('/', begin);
    const std::string component = path.substr(begin, end - begin);
    if (!component.empty()) {
      if (!current.empty() && current.back() != '/') {
        current.push_back('/');
      }
      current += component;
      if (::mkdir(current.c_str(), 0755) != 0 && errno != EEXIST) {
        return false;
      }
    }
    if (end == std::string::npos) {
      break;
    }
    begin = end + 1;
  }
  return true;
}

PoseRow poseRowFromTransform(const Eigen::Matrix4d &transform, double t) {
  const Eigen::Vector3d rpy =
      transformations::rollPitchYawZyx(transform.block<3, 3>(0, 0));
  PoseRow row;
  row.t = t;
  row.x = transform(0, 3);
  row.y = transform(1, 3);
  row.z = transform(2, 3);
  row.roll = rpy.x();
  row.pitch = rpy.y();
  row.yaw = rpy.z();
  return row;
}

PoseRow poseError(const PoseRow &desired, const PoseRow &actual) {
  PoseRow error;
  error.t = desired.t;
  error.x = desired.x - actual.x;
  error.y = desired.y - actual.y;
  error.z = desired.z - actual.z;
  error.roll = math_utils::normalizeAngle(desired.roll - actual.roll);
  error.pitch = math_utils::normalizeAngle(desired.pitch - actual.pitch);
  error.yaw = math_utils::normalizeAngle(desired.yaw - actual.yaw);
  return error;
}

WrenchRow wrenchRowFromMessage(const geometry_msgs::WrenchStamped &message) {
  WrenchRow row;
  row.fx = message.wrench.force.x;
  row.fy = message.wrench.force.y;
  row.fz = message.wrench.force.z;
  row.tx = message.wrench.torque.x;
  row.ty = message.wrench.torque.y;
  row.tz = message.wrench.torque.z;
  return row;
}

double forceNorm(const WrenchRow &wrench) {
  return std::sqrt(wrench.fx * wrench.fx + wrench.fy * wrench.fy +
                   wrench.fz * wrench.fz);
}

ContactBoundary interpolateContactBoundary(const ContactSample &previous,
                                           const ContactSample &current,
                                           double threshold) {
  ContactBoundary boundary;
  boundary.stamp = current.stamp;
  boundary.transform = current.transform;
  boundary.wrench = current.wrench;
  boundary.force_norm = current.force_norm;

  if (!previous.valid || !current.valid ||
      !std::isfinite(previous.force_norm) ||
      !std::isfinite(current.force_norm) ||
      current.force_norm <= previous.force_norm) {
    return boundary;
  }

  boundary.alpha = std::clamp((threshold - previous.force_norm) /
                                  (current.force_norm - previous.force_norm),
                              0.0, 1.0);
  boundary.transform = transformations::interpolateTransform(
      previous.transform, current.transform, boundary.alpha);
  const auto interpolate = [alpha = boundary.alpha](double start, double end) {
    return (1.0 - alpha) * start + alpha * end;
  };
  boundary.wrench.fx = interpolate(previous.wrench.fx, current.wrench.fx);
  boundary.wrench.fy = interpolate(previous.wrench.fy, current.wrench.fy);
  boundary.wrench.fz = interpolate(previous.wrench.fz, current.wrench.fz);
  boundary.wrench.tx = interpolate(previous.wrench.tx, current.wrench.tx);
  boundary.wrench.ty = interpolate(previous.wrench.ty, current.wrench.ty);
  boundary.wrench.tz = interpolate(previous.wrench.tz, current.wrench.tz);
  boundary.force_norm = interpolate(previous.force_norm, current.force_norm);
  boundary.stamp =
      previous.stamp + (current.stamp - previous.stamp) * boundary.alpha;
  return boundary;
}

void writePoseCsvHeader(std::ostream &stream) {
  stream << "t,x,y,z,roll,pitch,yaw\n";
}

void writePoseCsvRow(std::ostream &stream, const PoseRow &row) {
  stream << std::fixed << std::setprecision(9) << row.t << ',' << row.x << ','
         << row.y << ',' << row.z << ',' << row.roll << ',' << row.pitch << ','
         << row.yaw << '\n';
}

void writePoseColumns(std::ostream &stream, const PoseRow &pose) {
  stream << ',' << pose.x << ',' << pose.y << ',' << pose.z << ',' << pose.roll
         << ',' << pose.pitch << ',' << pose.yaw;
}

void writeWrenchColumns(std::ostream &stream, const WrenchRow &wrench) {
  stream << ',' << wrench.fx << ',' << wrench.fy << ',' << wrench.fz << ','
         << wrench.tx << ',' << wrench.ty << ',' << wrench.tz;
}

void writeNaNColumns(std::ostream &stream, int count) {
  for (int index = 0; index < count; ++index) {
    stream << ',' << kNaN;
  }
}

} // namespace recording
} // namespace space_assembly_runtime
