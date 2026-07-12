#include "space_assembly_runtime/resolved_config_summary.h"

#include <cmath>
#include <cstdint>
#include <cstring>
#include <iomanip>
#include <sstream>
#include <utility>

namespace space_assembly_runtime {
namespace {

constexpr std::uint64_t kFnvOffsetBasis = 14695981039346656037ULL;
constexpr std::uint64_t kFnvPrime = 1099511628211ULL;

bool fail(std::string *detail, const std::string &message) {
  if (detail != nullptr) {
    *detail = message;
  }
  return false;
}

bool isAsciiLetter(unsigned char character) {
  return (character >= static_cast<unsigned char>('a') &&
          character <= static_cast<unsigned char>('z')) ||
         (character >= static_cast<unsigned char>('A') &&
          character <= static_cast<unsigned char>('Z'));
}

bool isAsciiDigit(unsigned char character) {
  return character >= static_cast<unsigned char>('0') &&
         character <= static_cast<unsigned char>('9');
}

bool isValidIdentifier(const std::string &value) {
  if (value.empty() ||
      !isAsciiLetter(static_cast<unsigned char>(value.front()))) {
    return false;
  }
  for (std::size_t index = 1; index < value.size(); ++index) {
    const unsigned char character =
        static_cast<unsigned char>(value[index]);
    if (!isAsciiLetter(character) && !isAsciiDigit(character) &&
        character != static_cast<unsigned char>('_')) {
      return false;
    }
  }
  return true;
}

bool validateIdentifier(const std::string &value, const std::string &path,
                        std::string *detail) {
  return isValidIdentifier(value) ||
         fail(detail, path +
                          ": expected identifier beginning with an ASCII "
                          "letter and containing only letters, digits, and "
                          "underscores");
}

bool validateAbsoluteNamespace(const std::string &value,
                               const std::string &path,
                               std::string *detail) {
  if (value.size() <= 1U || value.front() != '/' || value.back() == '/') {
    return fail(detail, path +
                            ": expected absolute, non-root namespace without "
                            "a trailing slash");
  }

  std::size_t segment_begin = 1U;
  while (segment_begin < value.size()) {
    const std::size_t separator = value.find('/', segment_begin);
    const std::size_t segment_end =
        separator == std::string::npos ? value.size() : separator;
    if (segment_end == segment_begin ||
        !isAsciiLetter(
            static_cast<unsigned char>(value[segment_begin]))) {
      return fail(detail, path + ": invalid namespace segment");
    }
    for (std::size_t index = segment_begin + 1U; index < segment_end;
         ++index) {
      const unsigned char character =
          static_cast<unsigned char>(value[index]);
      if (!isAsciiLetter(character) && !isAsciiDigit(character) &&
          character != static_cast<unsigned char>('_')) {
        return fail(detail, path + ": invalid namespace segment");
      }
    }
    if (separator == std::string::npos) {
      break;
    }
    segment_begin = separator + 1U;
  }
  return true;
}

std::string namespaceLeaf(const std::string &value) {
  return value.substr(value.rfind('/') + 1U);
}

bool validateNamespaceLeaf(const std::string &value,
                           const std::string &expected,
                           const std::string &path,
                           std::string *detail) {
  if (!validateAbsoluteNamespace(value, path, detail)) {
    return false;
  }
  return namespaceLeaf(value) == expected ||
         fail(detail, path + ": leaf must equal " + expected);
}

template <std::size_t Size>
bool validateLimitPair(const std::array<double, Size> &soft,
                       const std::array<double, Size> &hard,
                       const std::string &path, std::string *detail) {
  for (std::size_t index = 0; index < Size; ++index) {
    if (!std::isfinite(soft[index]) || soft[index] <= 0.0 ||
        !std::isfinite(hard[index]) || hard[index] <= 0.0) {
      std::ostringstream message;
      message << path << '[' << index << "]: limits must be finite and positive";
      return fail(detail, message.str());
    }
    if (soft[index] > hard[index]) {
      std::ostringstream message;
      message << path << '[' << index << "]: soft limit must not exceed hard limit";
      return fail(detail, message.str());
    }
  }
  return true;
}

bool validateInput(const ResolvedConfigSummaryInput &input,
                   std::string *detail) {
  for (const auto &field : {
           std::pair<const std::string *, const char *>{
               &input.robot_profile_id, "robot.profile_id"},
           {&input.controller_profile_id, "controller.profile_id"},
           {&input.collision_profile_id, "collision.profile_id"},
           {&input.tcp_frame_id, "tcp.frame_id"},
           {&input.trajectory_profile_id, "trajectory.profile_id"},
           {&input.trajectory_catalog_id, "trajectory.catalog_id"},
           {&input.ft_calibration_id, "ft.calibration_id"},
       }) {
    if (!validateIdentifier(*field.first, field.second, detail)) {
      return false;
    }
  }

  if (!validateNamespaceLeaf(input.robot_config_namespace,
                             input.robot_profile_id,
                             "robot.config_namespace", detail) ||
      !validateNamespaceLeaf(input.controller_config_namespace,
                             input.controller_profile_id,
                             "controller.config_namespace", detail) ||
      !validateNamespaceLeaf(
          input.collision_config_namespace,
          input.collision_profile_id + "_v" +
              std::to_string(input.collision_profile_version),
          "collision.config_namespace", detail) ||
      !validateNamespaceLeaf(input.trajectory_config_namespace,
                             input.trajectory_catalog_id,
                             "trajectory.config_namespace", detail) ||
      !validateAbsoluteNamespace(input.interface_namespace,
                                 "interface.namespace", detail)) {
    return false;
  }

  if (input.controller_algorithm != "classical" &&
      input.controller_algorithm != "se3") {
    return fail(detail,
                "controller.algorithm: expected classical or se3");
  }
  if (input.compliance_frame != "base" &&
      input.compliance_frame != "tool") {
    return fail(detail,
                "controller.compliance_frame: expected base or tool");
  }
  if (input.collision_profile_version <= 0) {
    return fail(detail,
                "collision.profile_version: value must be positive");
  }
  for (std::size_t index = 0; index < input.tcp_transform.size(); ++index) {
    if (!std::isfinite(input.tcp_transform[index])) {
      std::ostringstream message;
      message << "tcp.transform[" << index << "]: value must be finite";
      return fail(detail, message.str());
    }
  }
  if (!validateLimitPair(input.soft_absolute_torque_limits,
                         input.hard_absolute_torque_limits,
                         "torque.absolute", detail) ||
      !validateLimitPair(input.soft_torque_rate_limits,
                         input.hard_torque_rate_limits, "torque.rate",
                         detail)) {
    return false;
  }
  if (!std::isfinite(input.ft_force_rmse) || input.ft_force_rmse < 0.0 ||
      !std::isfinite(input.ft_torque_rmse) || input.ft_torque_rmse < 0.0 ||
      !std::isfinite(input.ft_condition_number) ||
      input.ft_condition_number < 0.0) {
    return fail(detail,
                "ft.calibration.quality: values must be finite and "
                "nonnegative");
  }
  if (input.ft_calibration_valid &&
      (input.ft_calibration_sample_count == 0U ||
       input.ft_condition_number <= 0.0)) {
    return fail(detail,
                "ft.calibration.quality: valid calibration requires positive "
                "sample_count and condition_number");
  }
  return true;
}

std::string transformChecksum(const std::array<double, 16> &transform) {
  std::uint64_t hash = kFnvOffsetBasis;
  for (const double value : transform) {
    std::uint64_t bits = 0;
    static_assert(sizeof(bits) == sizeof(value),
                  "checksum requires 64-bit IEEE-754 doubles");
    std::memcpy(&bits, &value, sizeof(bits));
    for (int shift = 56; shift >= 0; shift -= 8) {
      hash ^= (bits >> shift) & 0xffU;
      hash *= kFnvPrime;
    }
  }

  std::ostringstream output;
  output << "fnv1a64:" << std::hex << std::nouppercase << std::setfill('0')
         << std::setw(16) << hash;
  return output.str();
}

template <std::size_t Size>
void appendArray(std::ostringstream *stream,
                 const std::array<double, Size> &values) {
  *stream << '[';
  for (std::size_t index = 0; index < Size; ++index) {
    if (index != 0U) {
      *stream << ',';
    }
    *stream << values[index];
  }
  *stream << ']';
}

const char *booleanText(bool value) { return value ? "true" : "false"; }

}  // namespace

bool buildResolvedConfigSummary(const ResolvedConfigSummaryInput &input,
                                std::string *output, std::string *detail) {
  if (output == nullptr) {
    return fail(detail, "resolved config summary output: pointer is null");
  }
  if (!validateInput(input, detail)) {
    return false;
  }

  std::ostringstream stream;
  stream << std::setprecision(12);
  stream << "resolved_config.schema_version=1\n";
  stream << "robot.profile_id=" << input.robot_profile_id << '\n';
  stream << "robot.config_namespace=" << input.robot_config_namespace << '\n';
  stream << "controller.profile_id=" << input.controller_profile_id << '\n';
  stream << "controller.config_namespace="
         << input.controller_config_namespace << '\n';
  stream << "controller.algorithm=" << input.controller_algorithm << '\n';
  stream << "controller.compliance_frame=" << input.compliance_frame << '\n';
  stream << "collision.profile_id=" << input.collision_profile_id << '\n';
  stream << "collision.profile_version=" << input.collision_profile_version
         << '\n';
  stream << "collision.approved="
         << booleanText(input.collision_profile_approved) << '\n';
  stream << "collision.config_namespace=" << input.collision_config_namespace
         << '\n';
  stream << "tcp.frame_id=" << input.tcp_frame_id << '\n';
  stream << "tcp.transform_checksum="
         << transformChecksum(input.tcp_transform) << '\n';
  stream << "torque.soft_absolute_nm=";
  appendArray(&stream, input.soft_absolute_torque_limits);
  stream << '\n';
  stream << "torque.hard_absolute_nm=";
  appendArray(&stream, input.hard_absolute_torque_limits);
  stream << '\n';
  stream << "torque.soft_rate_nm_per_s=";
  appendArray(&stream, input.soft_torque_rate_limits);
  stream << '\n';
  stream << "torque.hard_rate_nm_per_s=";
  appendArray(&stream, input.hard_torque_rate_limits);
  stream << '\n';
  stream << "trajectory.profile_id=" << input.trajectory_profile_id << '\n';
  stream << "trajectory.catalog_id=" << input.trajectory_catalog_id << '\n';
  stream << "trajectory.config_namespace="
         << input.trajectory_config_namespace << '\n';
  stream << "ft.calibration_id=" << input.ft_calibration_id << '\n';
  stream << "ft.calibration.valid=" << booleanText(input.ft_calibration_valid)
         << '\n';
  stream << "ft.calibration.approved="
         << booleanText(input.ft_calibration_approved) << '\n';
  stream << "ft.calibration.sample_count="
         << input.ft_calibration_sample_count << '\n';
  stream << "ft.calibration.force_rmse=" << input.ft_force_rmse << '\n';
  stream << "ft.calibration.torque_rmse=" << input.ft_torque_rmse << '\n';
  stream << "ft.calibration.condition_number=" << input.ft_condition_number
         << '\n';
  stream << "interface.namespace=" << input.interface_namespace << '\n';

  *output = stream.str();
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

}  // namespace space_assembly_runtime
