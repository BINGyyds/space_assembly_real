#include "space_assembly_common/math_utils.h"

#include <algorithm>
#include <cmath>

namespace space_assembly_common {
namespace math_utils {

double normalizeAngle(double angle) {
  constexpr double kPi = 3.14159265358979323846;
  constexpr double kTwoPi = 2.0 * kPi;
  double normalized = std::fmod(angle + kPi, kTwoPi);
  if (normalized < 0.0) {
    normalized += kTwoPi;
  }
  return normalized - kPi;
}

lie_group::Vector6d taskVector(double translation, double rotation) {
  lie_group::Vector6d output = lie_group::Vector6d::Zero();
  output << translation, translation, translation, rotation, rotation, rotation;
  return output;
}

lie_group::Matrix6d diagonalMatrix(const lie_group::Vector6d &diagonal) {
  return diagonal.asDiagonal();
}

lie_group::Vector6d clampAbs(const lie_group::Vector6d &values,
                             const lie_group::Vector6d &limits) {
  lie_group::Vector6d output = values;
  for (Eigen::Index index = 0; index < output.size(); ++index) {
    const double limit = limits[index];
    if (std::isfinite(limit) && limit > 0.0) {
      output[index] = std::max(-limit, std::min(limit, output[index]));
    }
  }
  return output;
}

bool clampAbsFinite(const lie_group::Vector6d &values,
                    const lie_group::Vector6d &limits,
                    lie_group::Vector6d *output) {
  if (output == nullptr) {
    return false;
  }
  for (Eigen::Index index = 0; index < values.size(); ++index) {
    if (!std::isfinite(values[index]) || !std::isfinite(limits[index]) ||
        limits[index] < 0.0) {
      return false;
    }
  }

  lie_group::Vector6d limited = values;
  for (Eigen::Index index = 0; index < limited.size(); ++index) {
    limited[index] =
        std::max(-limits[index], std::min(limits[index], values[index]));
  }
  *output = limited;
  return true;
}

std::vector<double> vectorToStd(const Eigen::Vector3d &value) {
  return {value.x(), value.y(), value.z()};
}

std::vector<double> matrixToRowMajorStd(const Eigen::Matrix3d &matrix) {
  std::vector<double> values;
  values.reserve(9);
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      values.push_back(matrix(row, col));
    }
  }
  return values;
}

} // namespace math_utils
} // namespace space_assembly_common
